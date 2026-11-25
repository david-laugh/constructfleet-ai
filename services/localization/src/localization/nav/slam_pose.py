"""Live prior-map SLAM -> map-frame pose (plan steps b-d, 2026-11-25).

Reuses what exists: slam/session.SlamRun (live stream -> stella_vslam engine), nav/localization.LocalizationManager
(SLAM frame -> map pose through a Sim2, tracking/relocalisation status), nav/frames.Sim2.fit (E5 alignment).

    # b) build a prior map from the live camera (carry or walk the robot slowly around the test area, Ctrl+C ends)
    python -m localization slam-run live --map-out area-100x184.msg

    # c) E5: localisation-only on that map; put the robot on each floor reference point and press Enter
    python -m localization.nav.slam_pose align ../../config/blueprints/open-100x184.v1.json \
        --map-in area-100x184.msg --points "R1:10,174;R2:90,174;R3:90,10;R4:10,10"

    # watch the fused SLAM pose (no motion): compare it with a tape measurement
    python -m localization.nav.slam_pose watch ../../config/blueprints/open-100x184.v1.json \
        --map-in area-100x184.msg --align data/slam_maps/area-100x184.align.json

    # d/e) follow goals with the SLAM pose: nav/open_loop.py --slam-map ... --slam-align ...

The ESP32 camera serves ONE stream client at a time: do not run `localization preview` at the same time.
Nothing here sends a robot command.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import statistics
import threading
import time
from pathlib import Path

from localization.config import Settings
from localization.nav.frames import Sim2, base_pose_in_slam
from localization.spatial.frames import Extrinsics


def maps_dir(s: Settings | None = None) -> Path:
    return Path((s or Settings.from_env()).data_dir) / "slam_maps"


def slam_map_id(name: str, s: Settings | None = None) -> str:
    """Identity of a prior map file: name + sha256[:12] (an alignment is only valid for this exact file)."""
    p = maps_dir(s) / name
    if not p.is_file():
        raise FileNotFoundError(f"prior map not found: {p}")
    return f"{name}#{hashlib.sha256(p.read_bytes()).hexdigest()[:12]}"


def extrinsics(cam_x_m: float) -> Extrinsics:
    """Camera `cam_x_m` ahead of the body centre (measured on the robot; default 0 = existing assumption)."""
    if not cam_x_m:
        return Extrinsics()
    return Extrinsics(t_bc_m=[cam_x_m, 0.0, 0.0], note=f"camera {cam_x_m * 100:.0f} cm ahead of the body centre "
                                                       "(operator measured), pitch 0")


def fit_points(slam_xy: list[tuple[float, float]], map_xy: list[tuple[float, float]]) -> dict:
    """Sim2 fit + leave-one-out errors (a point's error when it is NOT used for the fit)."""
    sim = Sim2.fit(slam_xy, map_xy)
    fitted = [sim.apply_xy(*p) for p in slam_xy]
    res = [math.hypot(f[0] - m[0], f[1] - m[1]) for f, m in zip(fitted, map_xy)]
    loo = []
    if len(slam_xy) >= 4:  # 3 left: still over-determined
        for i in range(len(slam_xy)):
            s_i = Sim2.fit(slam_xy[:i] + slam_xy[i + 1:], map_xy[:i] + map_xy[i + 1:])
            f = s_i.apply_xy(*slam_xy[i])
            loo.append(math.hypot(f[0] - map_xy[i][0], f[1] - map_xy[i][1]))
    return {"sim": sim, "residual_m": res, "loo_m": loo}


class SlamFeed:
    """Live SLAM feeding a NavigationFoundation's LocalizationManager: localisation only on a prior map (map_in), or
    a new map built in this session (map_in None, mapping on; map_out saves it at the end)."""

    def __init__(self, nav, robot_id: str, map_in: str | None, url: str | None = None, engine: str | None = None,
                 cam_x_m: float = 0.0, mapping: bool = False, map_out: str | None = None,
                 max_fps: float | None = None, link=None):
        from localization.slam.api import engine_address, probe_engine
        from localization.slam.session import RunOptions, SlamRun

        self.s = Settings.from_env()
        if url:
            self.s.camera_url = url
        if engine:
            import os

            os.environ["LOC_SLAM_ENGINE"] = engine
        eng = probe_engine(engine_address())
        if not eng["reachable"]:
            raise RuntimeError(f"SLAM engine not reachable at {eng['address']}: {eng.get('error')}")
        self.nav, self.rid = nav, robot_id
        self.map_id = slam_map_id(map_in, self.s) if map_in else None
        if map_in is None:
            mapping = True
        self.ex = extrinsics(cam_x_m)
        self.lock = threading.Lock()
        self.raw: list[tuple[float, float, float, float, int]] = []  # (wall, x, y, yaw, epoch) tracked, slam frame
        self.last_state, self.last_n, self.frames = None, None, 0
        self.run = SlamRun(self.s, engine_address(), RunOptions(source="live", map_in=map_in, mapping=mapping,
                                                                map_out=map_out, annotated_every=0, max_fps=max_fps,
                                                                triggered=link is not None,
                                                                label=f"slam_pose/{map_in or 'new'}"))
        self.run.frame_listeners.append(self._on_frame)
        if link is not None:  # 11-26: camera frame sent together with each sonar telemetry (5 Hz)
            link.tel_listeners.append(self._on_tel)

    def _on_tel(self, now, d) -> None:
        live = self.run.live
        if live is not None:
            live.trigger({"t_ms": d.get("t_ms"), "seq": d.get("seq"),
                          "sonar_cm": d.get("sonar_cm") if d.get("sonar_valid", 1) else None, "state": d.get("state")})

    def pair_stats(self) -> dict:
        live = self.run.live
        if live is None or not live.triggered:
            return {"triggered": False}
        sk = sorted(abs(p[2]) for p in live.pairs)
        return {"triggered": True, "pairs": len(sk), "missed_triggers": live.missed_triggers,
                "skew_ms_median": sk[len(sk) // 2] if sk else None, "skew_ms_max": sk[-1] if sk else None}

    def _on_frame(self, rec: dict) -> None:
        st = rec.get("state")
        stamp = rec.get("pc_receive_wall") or time.time()
        with self.lock:
            self.frames += 1
            self.last_state, self.last_n = st, rec.get("num_tracked_landmarks")
            if st == "Tracking" and rec.get("pose_wc"):
                p = base_pose_in_slam(rec["pose_wc"], self.ex)
                self.raw.append((stamp, p.x, p.y, p.yaw, int(rec.get("epoch", 0))))
                self.raw = self.raw[-600:]
        if self.nav.blueprint is None:  # twin: the map frame does not exist until exploration made it
            return
        self.nav.feed_slam_frame(self.rid, rec, stamp=stamp, extrinsics=self.ex, slam_map_id=self.map_id)

    def start(self) -> None:
        self.run.start()

    def stop(self) -> None:
        self.run.stop()
        self.run.join(10)

    def mean_slam_xy(self, seconds: float, min_frames: int = 5) -> tuple[float, float, float, int, int] | None:
        """Mean tracked base pose (slam frame) over the next `seconds`; None if fewer than min_frames tracked."""
        t0 = time.time()
        time.sleep(seconds)
        with self.lock:
            pts = [p for p in self.raw if p[0] >= t0]
        if len(pts) < min_frames:
            return None
        epochs = {p[4] for p in pts}
        if len(epochs) != 1:
            return None
        yaw = math.atan2(sum(math.sin(p[3]) for p in pts), sum(math.cos(p[3]) for p in pts))
        return (statistics.fmean(p[1] for p in pts), statistics.fmean(p[2] for p in pts), yaw, len(pts),
                epochs.pop())

    def status(self) -> dict:
        e = self.nav.loc.get(self.rid)
        d = e.to_dict()
        with self.lock:
            d.update(slam_state=self.last_state, tracked_points=self.last_n, frames=self.frames)
        return d


def _nav(blueprint: str):
    from localization.nav.service import NavigationFoundation

    nav = NavigationFoundation()
    nav.build_occupancy_map(nav.load_blueprint(blueprint))
    return nav


def _points(text: str) -> list[tuple[str, float, float]]:
    out = []
    for g in text.split(";"):
        if g.strip():
            name, xy = g.split(":")
            x, y = (float(v) / 100 for v in xy.split(","))
            out.append((name.strip(), x, y))
    return out


def cmd_align(a) -> int:
    nav = _nav(a.blueprint)
    feed = SlamFeed(nav, a.robot_id, a.map_in, a.url, a.engine, a.cam_x_m, max_fps=a.slam_fps)
    pts = _points(a.points)
    feed.start()
    slam_xy, map_xy, rows, epoch = [], [], [], None
    try:
        print(f"waiting for SLAM tracking on {feed.map_id} (relocalisation) ...", flush=True)
        for name, mx, my in pts:
            while True:
                input(f"\n[{name}] put the robot body centre on ({mx * 100:.0f}, {my * 100:.0f}) cm, keep it still, "
                      f"press Enter (SLAM now: {feed.last_state}, points {feed.last_n}) ")
                m = feed.mean_slam_xy(a.seconds)
                if m is None:
                    print(f"  not enough tracked frames in {a.seconds:.0f} s (state {feed.last_state}); "
                          "move the robot a little so the camera sees texture, then retry")
                    continue
                if epoch is not None and m[4] != epoch:
                    print("  SLAM map was reset since the previous point: start over")
                    return 3
                epoch = m[4]
                print(f"  slam ({m[0]:.4f}, {m[1]:.4f}) yaw {math.degrees(m[2]):.1f} deg from {m[3]} frames")
                slam_xy.append((m[0], m[1]))
                map_xy.append((mx, my))
                rows.append({"name": name, "map_m": [mx, my], "slam": [m[0], m[1]], "slam_yaw_deg": math.degrees(m[2]),
                             "frames": m[3]})
                break
        fit = fit_points(slam_xy, map_xy)
        sim: Sim2 = fit["sim"]
        nav.loc.set_alignment(a.robot_id, sim, epoch or 0, feed.map_id)
        doc = nav.loc.export_alignment(a.robot_id)
        doc.update(points=rows, residual_cm=[round(r * 100, 1) for r in fit["residual_m"]],
                   leave_one_out_cm=[round(r * 100, 1) for r in fit["loo_m"]], camera_extrinsics=feed.ex.to_dict(),
                   blueprint=a.blueprint)
        out = Path(a.out) if a.out else maps_dir(feed.s) / (Path(a.map_in).stem + ".align.json")
        out.write_text(json.dumps(doc, indent=2, ensure_ascii=False, default=str), encoding="utf-8")
        print(json.dumps({"scale_m_per_unit": sim.scale, "theta_deg": math.degrees(sim.theta),
                          "rms_cm": round(sim.rms_residual_m * 100, 1),
                          "residual_cm": doc["residual_cm"], "leave_one_out_cm": doc["leave_one_out_cm"],
                          "saved": str(out)}, indent=2), flush=True)
        return 0
    finally:
        feed.stop()


def cmd_watch(a) -> int:
    nav = _nav(a.blueprint)
    feed = SlamFeed(nav, a.robot_id, a.map_in, a.url, a.engine, a.cam_x_m, max_fps=a.slam_fps)
    print(json.dumps(nav.loc.import_alignment(a.robot_id, json.loads(Path(a.align).read_text(encoding="utf-8")))))
    feed.start()
    t_end = time.time() + a.seconds
    try:
        while time.time() < t_end and feed.run.active:
            time.sleep(1.0)
            d = feed.status()
            xy = "-" if d.get("x_m") is None else f"({d['x_m'] * 100:.1f}, {d['y_m'] * 100:.1f}) cm " \
                                                  f"{math.degrees(d.get('heading_rad') or 0):.1f} deg"
            print(f"[{d.get('localization_status')}] slam {d['slam_state']} pts {d['tracked_points']} {xy} "
                  f"{d.get('reason') or ''}", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        feed.stop()
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m localization.nav.slam_pose")
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("align", "watch"):
        sp = sub.add_parser(name)
        sp.add_argument("blueprint")
        sp.add_argument("--map-in", required=True, help="prior map file in data/slam_maps")
        sp.add_argument("--robot-id", default="mechdog-01")
        sp.add_argument("--url", default=None, help="camera stream (default settings / LOC_CAMERA_URL)")
        sp.add_argument("--engine", default=None, help="host:port of the SLAM engine")
        sp.add_argument("--cam-x-m", type=float, default=0.0, help="camera ahead of the body centre [m]")
        sp.add_argument("--slam-fps", type=float, default=5.0, help="frames/s sent to the SLAM engine")
    sa = sub.choices["align"]
    sa.add_argument("--points", required=True, help="NAME:x_cm,y_cm;... floor reference points (at least 3)")
    sa.add_argument("--seconds", type=float, default=2.0, help="averaging time per point")
    sa.add_argument("--out", default=None)
    sw = sub.choices["watch"]
    sw.add_argument("--align", required=True)
    sw.add_argument("--seconds", type=float, default=600.0)
    a = ap.parse_args(argv)
    return cmd_align(a) if a.cmd == "align" else cmd_watch(a)


if __name__ == "__main__":
    raise SystemExit(main())

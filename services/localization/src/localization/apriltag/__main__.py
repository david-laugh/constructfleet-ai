"""python -m localization.apriltag <command>   (run from services/localization with PYTHONPATH=src)

    generate        tag36h11 PNGs + A4 print PDF (+ round-trip verification)       -> markers/
    verify          re-detect the generated PNGs / PDF patterns
    layout          show | validate | propose | set | remove   (markers/marker_layout.yaml)
    layout-serve    layout editor + map view in the browser (127.0.0.1:8099)
    calib-check     camera intrinsics + mount of a robot: usable for metric marker pose?
    detect          camera only (no SLAM, no motion): images / recording / live -> marker poses (M1)
    watch           live SLAM + markers, debug view (127.0.0.1:8098). No robot command
    simulate        sweep (synthetic accuracy map) | scenarios (Tests A-F)
    reestimate      session log -> corrected trajectory + rebuilt occupancy grid (before / after)

Nothing in this CLI sends a robot motion command.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from pathlib import Path

from localization.apriltag.rig import DEFAULT_LAYOUT_FILE, DEFAULT_ROBOTS_FILE, SERVICE_DIR

MARKERS_DIR = SERVICE_DIR / "markers"
OUT_DIR = SERVICE_DIR / "data" / "outputs" / "apriltag"


def _ids(text: str) -> list[int]:
    out = []
    for part in text.split(","):
        if "-" in part:
            a, b = part.split("-")
            out += list(range(int(a), int(b) + 1))
        elif part.strip():
            out.append(int(part))
    return out


def _print(d) -> None:
    print(json.dumps(d, indent=2, ensure_ascii=False, default=str))


# ------------------------------------------------------------------------------------------- generate / verify
def cmd_generate(a) -> int:
    from localization.apriltag.tags import generate

    rep = generate(Path(a.out), _ids(a.ids), a.size_m, a.module_px)
    (Path(a.out) / "generate_report.json").write_text(json.dumps(rep, indent=2), encoding="utf-8")
    for p in rep["png"]:
        print(f"{p['file']}: detected {p['detected_ids']} square {p.get('square')} pattern {p.get('pattern_ok')} "
              f"-> {'OK' if p['ok'] else 'FAIL'}")
    print(f"PDF {rep['pdf']['file']}: page {rep['pdf']['page_size_pt']} pt, tags "
          f"{[(c['id'], c['size_mm'], c['ok']) for c in rep['pdf']['checks']]}")
    print(f"unique patterns: {rep['unique_patterns']}  overall: {'OK' if rep['ok'] else 'FAIL'}")
    return 0 if rep["ok"] else 1


def cmd_verify(a) -> int:
    from localization.apriltag.tags import MM, pdf_tags, read_gray, verify_image

    d = Path(a.dir)
    ok = True
    for f in sorted(d.glob("tag36h11_id_*.png")):
        tid = int(f.stem.split("_")[-1])
        v = verify_image(read_gray(f), tid)
        ok &= v["ok"]
        print(f"{f.name}: {v['detected_ids']} pattern_ok={v.get('pattern_ok')} -> {'OK' if v['ok'] else 'FAIL'}")
    pdf = d / "apriltags_print.pdf"
    if pdf.is_file():
        import numpy as np

        for t in pdf_tags(pdf.read_bytes()):
            img = np.full((120, 120), 255, np.uint8)
            img[20:100, 20:100] = np.where(np.kron(t["bits"], np.ones((10, 10), np.uint8)) > 0, 0, 255)
            v = verify_image(img, t["id"])
            ok &= v["ok"]
            print(f"PDF tag {t['id']}: {t['size_pt'] / MM:.2f} mm -> {'OK' if v['ok'] else 'FAIL'}")
    return 0 if ok else 1


# ------------------------------------------------------------------------------------------- layout
def cmd_layout(a) -> int:
    from localization.apriltag.layout import MarkerLayout, propose

    path = Path(a.layout or DEFAULT_LAYOUT_FILE)
    if a.action == "propose":
        if path.is_file() and not a.force:
            old = MarkerLayout.load(path)
            if any(m.measured.get("x_m") is not None for m in old.markers):
                print(f"refused: {path} has measured markers (use --force to overwrite)")
                return 2
        lay = propose(a.width_m, a.height_m, a.site_id, a.size_m,
                      robot_start={"robot_id": "mechdog-01", "x_m": None, "y_m": None, "heading_deg": None,
                                   "note": "measure the start pose (existing scenario: bottom-right corner)"})
        lay.save(path)
        print(f"wrote {path} (proposal only: status planned, nothing measured)")
        return 0
    lay = MarkerLayout.load(path)
    if a.action == "show":
        _print(lay.summary())
        return 0
    if a.action == "validate":
        issues = lay.validate()
        for i in issues:
            print(f"{i['level']}: {i['msg']}")
        print(f"usable markers: {sorted(lay.usable_markers())}")
        return 1 if any(i["level"] == "error" for i in issues) else 0
    if a.action == "set":
        m = lay.get(a.id)
        d = {"id": a.id}
        meas = dict(m.measured) if m else {"x_m": None, "y_m": None, "z_m": None}
        for k, v in (("x_m", a.x_cm), ("y_m", a.y_cm), ("z_m", a.z_cm)):
            if v is not None:
                meas[k] = v / 100.0
        d["measured"] = meas
        if a.size_mm is not None:
            d["measured_size_m"] = a.size_mm / 1000.0
        for k in ("wall", "status", "note", "facing_deg", "roll_deg"):
            if getattr(a, k) is not None:
                d[k] = getattr(a, k)
        lay.upsert(d)
        lay.save(path)
        print(f"saved marker {a.id}: {lay.get(a.id).to_dict()}")
        for i in lay.validate():
            print(f"  {i['level']}: {i['msg']}")
        return 0
    if a.action == "remove":
        ok = lay.remove(a.id)
        lay.save(path)
        print("removed" if ok else "no such marker")
        return 0 if ok else 1
    return 2


def cmd_layout_serve(a) -> int:
    from localization.apriltag.layout import MarkerLayout
    from localization.apriltag.server import ViewState, serve

    lay = MarkerLayout.load(a.layout or DEFAULT_LAYOUT_FILE)
    srv = serve(ViewState(lay, editable=True, title="AprilTag 마커 배치 편집"), a.port)
    print(f"layout editor http://127.0.0.1:{a.port}  (Ctrl+C ends; every save is validated and written to "
          f"{lay.path})", flush=True)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        srv.shutdown()
    return 0


# ------------------------------------------------------------------------------------------- calibration
def cmd_calib_check(a) -> int:
    from localization.apriltag.rig import load_rig

    try:
        rig = load_rig(a.robot_id, a.robots)
    except (KeyError, FileNotFoundError, ValueError) as e:
        print(f"REFUSED: {e}")
        return 2
    _print(rig.summary())
    print("metric marker pose: allowed (intrinsics calibrated)" + (" - with warnings above" if rig.warnings else ""))
    return 0


# ------------------------------------------------------------------------------------------- detect (camera only)
def _pipeline(a, log_name: str):
    from localization.apriltag.layout import MarkerLayout
    from localization.apriltag.live import LivePipeline
    from localization.apriltag.rig import load_rig

    lay = MarkerLayout.load(a.layout or DEFAULT_LAYOUT_FILE)
    if not lay.usable_markers():
        raise SystemExit("refused: no usable (measured) marker in the layout - measure and enter them first "
                         "(markers/README.md)")
    rig = load_rig(a.robot_id, a.robots)
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    log = OUT_DIR / f"{time.strftime('%Y%m%dT%H%M%S')}_{log_name}_{a.robot_id}.jsonl"
    return LivePipeline(a.robot_id, lay, rig, log_path=log), lay


def cmd_detect(a) -> int:
    import numpy as np

    pipe, lay = _pipeline(a, "detect")
    rows = []

    def step(p):
        s = p.snapshot()
        f = s["pose"]
        rows.append({"frame": p.stats["frames"], "status": (s["last_solve"] or {}).get("status"),
                     "base": f["base"], "std": f["pos_std_m"], "ids": f["last_marker_ids"]})

    if a.image:
        from localization.apriltag.tags import read_gray

        for k, img in enumerate(a.image):
            fx = pipe.process_image(read_gray(Path(img)), k, time.time())
            step(pipe)
            print(f"{img}: {json.dumps(pipe.last_solve, ensure_ascii=False, default=str)[:600]}")
    elif a.recording:
        from localization.config import Settings
        from localization.slam.frames import iter_recording

        root = Path(Settings.from_env().data_dir) / "recordings" / a.recording
        pipe.run_frames(iter_recording(root), on_step=step)
    else:
        from localization.config import Settings
        from localization.slam.frames import LiveFeed

        s = Settings.from_env()
        feed = LiveFeed(s.camera_backend, a.robot_id, a.camera_url or s.camera_url, max_fps=a.fps)
        stop = threading.Event()
        threading.Timer(a.seconds, stop.set).start()
        feed.start()
        print(f"camera only for {a.seconds:.0f} s (robot does not move) ...", flush=True)
        try:
            pipe.run_frames(feed.frames(stop), stop, on_step=step)
        finally:
            feed.stop()
    fixes = [r for r in rows if r["status"] == "fix" and r["base"]]
    summ = {"frames": pipe.stats["frames"], "frames_with_marker": pipe.stats["detected_frames"],
            "fix_frames": len(fixes), "solve_status": pipe.stats["solve_status"],
            "detection_rate": round(pipe.stats["detected_frames"] / max(1, pipe.stats["frames"]), 3),
            "unregistered_ids_seen": pipe.stats["unregistered_ids"], "log": str(pipe.log.path)}
    if fixes:
        xs = np.array([r["base"] for r in fixes])
        yaw = math.atan2(np.sin(xs[:, 2]).mean(), np.cos(xs[:, 2]).mean())
        summ.update(mean_cm=[round(float(xs[:, 0].mean()) * 100, 2), round(float(xs[:, 1].mean()) * 100, 2)],
                    mean_yaw_deg=round(math.degrees(yaw), 2),
                    spread_cm=[round(float(xs[:, 0].std()) * 100, 2), round(float(xs[:, 1].std()) * 100, 2)],
                    reported_std_cm_median=round(float(np.median([r["std"] for r in fixes])) * 100, 2))
        if a.truth:
            tx, ty, tyaw = (float(v) for v in a.truth.split(","))
            summ["truth_source"] = "operator tape measurement (--truth)"
            summ["error_cm"] = round(math.hypot(xs[:, 0].mean() * 100 - tx, xs[:, 1].mean() * 100 - ty), 2)
            summ["heading_error_deg"] = round(abs((math.degrees(yaw) - tyaw + 180) % 360 - 180), 2)
    pipe.close()
    _print(summ)
    if a.out:
        Path(a.out).write_text(json.dumps({"summary": summ, "rows": rows}, indent=2, default=str), encoding="utf-8")
    return 0


# ------------------------------------------------------------------------------------------- watch (live SLAM)
def cmd_watch(a) -> int:
    from localization.apriltag.server import ViewState, serve
    from localization.nav.service import NavigationFoundation
    from localization.nav.slam_pose import SlamFeed

    pipe, lay = _pipeline(a, "watch")
    vs = ViewState(lay, editable=False, title="AprilTag + SLAM (no robot command)")
    vs.pipelines[a.robot_id] = pipe
    srv = serve(vs, a.port)
    nav = NavigationFoundation()
    feed = SlamFeed(nav, a.robot_id, a.map_in, a.camera_url, a.engine, cam_x_m=pipe.rig.mount.lever_xy[0],
                    mapping=a.map_in is None, max_fps=a.slam_fps)
    pipe.attach(feed.run, feed.map_id)
    link = None
    if a.sonar:
        from localization.robot.mqtt_link import MechDogMqttLink

        link = MechDogMqttLink(host=a.host)
        link.wait_telemetry(5.0)
        pipe.attach_link(link)  # telemetry only: no command is sent
    feed.start()
    print(f"debug view http://127.0.0.1:{a.port}  log {pipe.log.path}  (Ctrl+C ends)", flush=True)
    t_end = time.time() + a.seconds
    try:
        while time.time() < t_end and feed.run.active:
            time.sleep(1.0)
            p = pipe.loc.pose()
            b = "-" if p.base is None else f"({p.base[0] * 100:.1f}, {p.base[1] * 100:.1f}) cm " \
                                           f"{math.degrees(p.base[2]):.1f} deg +-{(p.pos_std_m or 0) * 100:.1f}"
            print(f"[{p.status}] slam {feed.last_state} markers {p.last_marker_ids} {b} {p.reason or ''}", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        feed.stop()
        if link is not None:
            link.close()
        pipe.close()
        srv.shutdown()
    _print(pipe.snapshot()["stats"])
    return 0


# ------------------------------------------------------------------------------------------- simulate
def cmd_simulate(a) -> int:
    out = Path(a.out or OUT_DIR / f"sim_{time.strftime('%Y%m%dT%H%M%S')}")
    out.mkdir(parents=True, exist_ok=True)
    if a.what == "sweep":
        rep = sweep(a.size_m, a.step_m, a.seed)
        (out / f"sweep_{int(a.size_m * 1000)}mm.json").write_text(json.dumps(rep, indent=2), encoding="utf-8")
        _print(rep)
        return 0
    from localization.apriltag import scenarios as S
    from localization.apriltag.reestimate import render_comparison
    from localization.apriltag.synth import synthetic_layout
    from localization.apriltag.tags import write_png

    lay = synthetic_layout()
    summary = {}
    for name in (a.only or "ABCDEF"):
        r = S.run(name, lay)
        rr = r.pop("_reestimate")
        r.pop("_session")
        rows = r.pop("_rows")
        if rr.before_grid is not None and rr.after_grid is not None:
            write_png(out / f"test_{name}_map_before_after.png", render_comparison(rr, 1.2, 1.8, lay))
        (out / f"test_{name}.json").write_text(json.dumps({**r, "timeline": rows[::5]}, indent=2, default=str),
                                               encoding="utf-8")
        summary[name] = {"criterion": r["criterion"], **r["verdict"],
                         "fused_err_mean_cm": r["pose_correction"]["fused_err_mean_cm"],
                         "fused_err_max_cm": r["pose_correction"]["fused_err_max_cm"],
                         "uncorrected_err_max_cm": r["pose_correction"]["uncorrected_err_max_cm"],
                         "map_wall_err_before_cm": r["map_correction"]["metrics"].get("before_wall_err_mean_cm"),
                         "map_wall_err_after_cm": r["map_correction"]["metrics"].get("after_wall_err_mean_cm"),
                         "map_traj_err_before_cm": r["map_correction"]["metrics"].get("before_traj_err_mean_cm"),
                         "map_traj_err_after_cm": r["map_correction"]["metrics"].get("after_traj_err_mean_cm"),
                         "scale": r["map_correction"]["metrics"].get("scale_m_per_unit")}
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    _print(summary)
    print(f"SYNTHETIC results in {out}")
    return 0 if all(v["pose_correction_pass"] and v["map_correction_pass"] for v in summary.values()) else 1


def sweep(size_m: float = 0.07, step_m: float = 0.15, seed: int = 1) -> dict:
    """SYNTHETIC accuracy map: rendered camera images over a grid of robot poses (12 headings each)."""
    import numpy as np

    from localization.apriltag.detector import TagDetector
    from localization.apriltag.pose import TagPoseEstimator
    from localization.apriltag.synth import Renderer, base_T, synthetic_layout, synthetic_rig

    lay = synthetic_layout(size_m=size_m)
    rig = synthetic_rig()
    r = Renderer(lay, rig, seed=seed)
    det, est = TagDetector(lay.usable_markers().keys()), TagPoseEstimator(lay, rig)
    n = seen = 0
    errs, yerrs, z, stat = [], [], [], {}
    W, H = lay.site.width_m, lay.site.height_m
    for x in np.arange(step_m, W - 0.1 + 1e-9, step_m):
        for y in np.arange(step_m, H - 0.1 + 1e-9, step_m):
            for yaw in np.radians(np.arange(0, 360, 30)):
                n += 1
                fd = det.detect(r.render(base_T(x, y, yaw)), "sim", n, 0.0)
                seen += bool(fd.detections)
                res = est.solve(fd)
                stat[res.status] = stat.get(res.status, 0) + 1
                if res.fix:
                    e = math.hypot(res.fix.base[0] - x, res.fix.base[1] - y)
                    errs.append(e)
                    yerrs.append(abs(math.degrees((res.fix.base[2] - yaw + math.pi) % (2 * math.pi) - math.pi)))
                    z.append(e / res.fix.pos_std_m)
    e = np.array(errs) * 100 if errs else np.zeros(1)
    return {"synthetic": True, "tag_size_m": size_m, "camera": "mechdog-01 calibration copy, 320x240, noise 1.5",
            "poses": n, "poses_marker_seen": seen, "fixes": len(errs), "status": stat,
            "fix_rate_of_seen": round(len(errs) / max(1, seen), 3),
            "pos_err_cm": {"median": round(float(np.median(e)), 2), "p95": round(float(np.percentile(e, 95)), 2),
                           "max": round(float(e.max()), 2)},
            "yaw_err_deg": {"median": round(float(np.median(yerrs)), 2) if yerrs else None,
                            "p95": round(float(np.percentile(yerrs, 95)), 2) if yerrs else None},
            "err_over_reported_std": {"median": round(float(np.median(z)), 2) if z else None,
                                      "frac_gt_3": round(float(np.mean(np.array(z) > 3)), 4) if z else None},
            "note": "ideal rendering (no motion blur, exact calibration): an upper bound, not a real measurement"}


# ------------------------------------------------------------------------------------------- reestimate
def cmd_reestimate(a) -> int:
    from localization.apriltag.layout import MarkerLayout
    from localization.apriltag.reestimate import MapReestimator, load_session, render_comparison
    from localization.apriltag.tags import write_png

    lay = MarkerLayout.load(a.layout or DEFAULT_LAYOUT_FILE)
    d = load_session(Path(a.session))
    res = MapReestimator(lay.site.width_m, lay.site.height_m).run(d)
    out = Path(a.out or OUT_DIR / f"reestimate_{Path(a.session).stem}")
    out.mkdir(parents=True, exist_ok=True)
    (out / "reestimate.json").write_text(json.dumps(res.to_dict(), indent=2, default=str), encoding="utf-8")
    if res.before_grid is not None:
        write_png(out / "map_before_after.png", render_comparison(res, lay.site.width_m, lay.site.height_m, lay))
    _print({"ok": res.ok, "reason": res.reason, "metrics": res.metrics, "fixes_rejected": res.fixes_rejected,
            "out": str(out)})
    return 0 if res.ok else 3


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m localization.apriltag")
    sub = ap.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("generate")
    g.add_argument("--out", default=str(MARKERS_DIR))
    g.add_argument("--ids", default="0-5")
    g.add_argument("--size-m", type=float, default=0.07, help="black square edge [m]")
    g.add_argument("--module-px", type=int, default=40)
    v = sub.add_parser("verify")
    v.add_argument("--dir", default=str(MARKERS_DIR))
    lp = sub.add_parser("layout")
    lp.add_argument("action", choices=["show", "validate", "propose", "set", "remove"])
    lp.add_argument("--layout", default=None)
    lp.add_argument("--width-m", type=float, default=1.2)
    lp.add_argument("--height-m", type=float, default=1.8)
    lp.add_argument("--site-id", default="foam-120x180")
    lp.add_argument("--size-m", type=float, default=0.07)
    lp.add_argument("--force", action="store_true")
    lp.add_argument("--id", type=int)
    lp.add_argument("--x-cm", type=float)
    lp.add_argument("--y-cm", type=float)
    lp.add_argument("--z-cm", type=float)
    lp.add_argument("--size-mm", type=float, help="ruler-measured black square edge [mm]")
    lp.add_argument("--wall", choices=["top", "bottom", "left", "right", "free"])
    lp.add_argument("--status", choices=["planned", "installed", "measured", "verified", "disabled"])
    lp.add_argument("--facing-deg", type=float)
    lp.add_argument("--roll-deg", type=float)
    lp.add_argument("--note")
    ls = sub.add_parser("layout-serve")
    ls.add_argument("--layout", default=None)
    ls.add_argument("--port", type=int, default=8099)
    for name in ("calib-check", "detect", "watch"):
        sp = sub.add_parser(name)
        sp.add_argument("--robot-id", default="mechdog-01")
        sp.add_argument("--robots", default=None, help=f"default {DEFAULT_ROBOTS_FILE}")
        sp.add_argument("--layout", default=None)
        sp.add_argument("--camera-url", default=None)
    d = sub.choices["detect"]
    src = d.add_mutually_exclusive_group()
    src.add_argument("--image", nargs="+")
    src.add_argument("--recording")
    src.add_argument("--live", action="store_true", help="(default) live camera, robot stays still")
    d.add_argument("--seconds", type=float, default=20.0)
    d.add_argument("--fps", type=float, default=5.0)
    d.add_argument("--truth", default=None, help="tape-measured pose 'x_cm,y_cm,yaw_deg' for M1")
    d.add_argument("--out", default=None)
    w = sub.choices["watch"]
    w.add_argument("--map-in", default=None, help="prior SLAM map (data/slam_maps); default: mapping")
    w.add_argument("--engine", default=None)
    w.add_argument("--slam-fps", type=float, default=5.0)
    w.add_argument("--port", type=int, default=8098)
    w.add_argument("--seconds", type=float, default=3600.0)
    w.add_argument("--sonar", action="store_true", help="also log front sonar telemetry (MQTT, read only)")
    w.add_argument("--host", default=None)
    sm = sub.add_parser("simulate")
    sm.add_argument("what", choices=["sweep", "scenarios"])
    sm.add_argument("--size-m", type=float, default=0.07)
    sm.add_argument("--step-m", type=float, default=0.15)
    sm.add_argument("--seed", type=int, default=1)
    sm.add_argument("--only", default=None, help="scenario letters, e.g. CF")
    sm.add_argument("--out", default=None)
    re_ = sub.add_parser("reestimate")
    re_.add_argument("session")
    re_.add_argument("--layout", default=None)
    re_.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    return {"generate": cmd_generate, "verify": cmd_verify, "layout": cmd_layout, "layout-serve": cmd_layout_serve,
            "calib-check": cmd_calib_check, "detect": cmd_detect, "watch": cmd_watch, "simulate": cmd_simulate,
            "reestimate": cmd_reestimate}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())

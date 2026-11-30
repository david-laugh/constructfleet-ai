"""Live AprilTag pipeline for one robot, on the EXISTING camera / SLAM streams (no second camera client).

    SlamRun.input_listeners  -> the JPEG the engine is about to process (seq, receive time) -> detect -> marker pose
    SlamRun.frame_listeners  -> the engine result for the same seq -> SLAM camera point (reference)
    both, paired by seq      -> TagLocalizer (fusion.py): the marker fix and the SLAM pose of the SAME image, so the
                                camera / SLAM time offset is zero by construction (the ESP32 camera has no capture
                                time; both use the PC receive time of that frame)
    MechDogMqttLink telemetry -> sonar ranges (map re-estimation input)
    everything               -> session log (reestimate.py SESSION_SCHEMA, JSON lines)

Camera-only mode (no SLAM engine; M1 static tests): frames from slam/frames.LiveFeed or a recording; fixes only.
Nothing here sends a robot command.
"""
from __future__ import annotations

import json
import math
import threading
import time
from collections import OrderedDict
from pathlib import Path

from localization.apriltag.detector import TagDetector
from localization.apriltag.fusion import FusionConfig, TagLocalizer
from localization.apriltag.layout import MarkerLayout
from localization.apriltag.pose import PoseConfig, TagPoseEstimator
from localization.apriltag.reestimate import SESSION_SCHEMA
from localization.apriltag.rig import RobotRig
from localization.common import mono_ns
from localization.nav.frames import base_pose_in_slam
from localization.spatial.frames import Extrinsics


class SessionLogger:
    def __init__(self, path: Path, header: dict):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.fh = self.path.open("w", encoding="utf-8")
        self.lock = threading.Lock()
        self.write({"type": "header", "schema": SESSION_SCHEMA, **header})

    def write(self, rec: dict) -> None:
        with self.lock:
            self.fh.write(json.dumps(rec, default=str) + "\n")
            self.fh.flush()

    def close(self) -> None:
        with self.lock:
            self.fh.close()


class LivePipeline:
    def __init__(self, robot_id: str, layout: MarkerLayout, rig: RobotRig, fusion: FusionConfig | None = None,
                 pose_cfg: PoseConfig | None = None, log_path: Path | None = None, detect_every: int = 1,
                 known_scale: float | None = None, initial_sim: dict | None = None, sonar_off_m: float = 0.10):
        self.rid, self.layout, self.rig = robot_id, layout, rig
        self.det = TagDetector(layout.usable_markers().keys())
        self.est = TagPoseEstimator(layout, rig, pose_cfg)
        cfg = fusion or FusionConfig()
        cfg.lever_xy = rig.mount.lever_xy
        if known_scale is not None:
            cfg.known_scale = known_scale
        self.loc = TagLocalizer(robot_id, cfg)
        # SLAM camera point: the existing projection with ZERO lever arm (mount pitch kept)
        self.ex_cam = Extrinsics(camera_pitch_deg=rig.mount.pitch_deg, note="camera point (lever 0) for apriltag")
        self.lock = threading.Lock()
        self.stamps: OrderedDict[int, float] = OrderedDict()
        self.fixes: OrderedDict[int, object] = OrderedDict()
        self.detect_every = max(1, detect_every)
        self.slam_map_id: str | None = None
        self.ref_source = "slam"               # "odom": an OdometryRef feeds the reference (nav/odometry_ref.py)
        self.sonar_off_m = sonar_off_m
        self.stats = {"frames": 0, "detected_frames": 0, "fixes": 0, "fix_results": {}, "detect_ms": None,
                      "unregistered_ids": [], "solve_status": {}}
        self.last_detection: dict | None = None
        self.last_solve: dict | None = None
        self.last_fix_result: dict | None = None
        # 11-28 (H-4): marker fixes only from still frames. None = a motion is running; else the time it ended
        self.still_only = False
        self.settle_s = 0.5
        self.still_since: float | None = 0.0
        self.recent: list = []                 # recent still TagFix objects (gate input), oldest first
        self.prior: tuple | None = None        # external pose prior (dead reckoning) for the ambiguity choice
        self.log = None
        if log_path is not None:
            self.log = SessionLogger(log_path, {"robot_id": robot_id, "track": "camera",
                                                "lever_xy": list(rig.mount.lever_xy), "known_scale": cfg.known_scale,
                                                "initial_sim": initial_sim,
                                                "meta": {"layout": str(layout.path), "rig": rig.summary(),
                                                         "started": time.strftime("%Y-%m-%dT%H:%M:%S")}})

    # ------------------------------------------------------------------ SLAM attachment
    def attach(self, run, slam_map_id: str | None = None) -> None:
        self.slam_map_id = slam_map_id
        run.input_listeners.append(self.on_input)
        run.frame_listeners.append(self.on_slam)

    def attach_link(self, link) -> None:
        """Front sonar from the robot telemetry (MechDogMqttLink.tel_listeners)."""
        link.tel_listeners.append(self.on_tel)

    def on_tel(self, _mono, d: dict) -> None:
        if self.log is None or not d.get("sonar_valid", 1) or d.get("sonar_cm") is None:
            return
        self.log.write({"type": "range", "t": time.time(), "range_m": float(d["sonar_cm"]) / 100.0,
                        "sensor": [self.sonar_off_m, 0.0, 0.0], "sigma_m": 0.03, "beam_half_deg": 12.5})

    # ------------------------------------------------------------------ frames
    def on_input(self, f, wall: float) -> None:
        """f = slam/frames.SlamFrame. Stamp = PC receive time of that image (wall clock)."""
        rm = getattr(f, "recv_mono_ns", None)
        stamp = wall - (mono_ns() - rm) / 1e9 if rm else wall
        with self.lock:
            self.stamps[f.seq] = stamp
            while len(self.stamps) > 500:
                self.stamps.popitem(last=False)
        self.stats["frames"] += 1
        if f.seq % self.detect_every:
            return
        self.process_image(f.image_bytes, f.seq, stamp, defer=True)

    def process_image(self, image, seq: int, stamp: float, defer: bool = False):
        fd = self.det.detect(image, self.rid, seq, stamp)
        self.stats["detect_ms"] = round(fd.detect_ms, 2)
        if fd.detections:
            self.stats["detected_frames"] += 1
        for u in fd.unregistered:
            if u.marker_id not in self.stats["unregistered_ids"]:
                self.stats["unregistered_ids"].append(u.marker_id)
        if self.still_only and (self.still_since is None or stamp < self.still_since + self.settle_s):
            self.stats["moving_frames_skipped"] = self.stats.get("moving_frames_skipped", 0) + 1
            if self.log is not None and fd.detections:
                self.log.write({"type": "detection", "t": stamp, "seq": seq, "ids": fd.ids, "unregistered": [],
                                "status": "skipped_moving", "reason": "frame during / right after a motion (H-4)"})
            return None
        cur = self.loc.pose()
        res = self.est.solve(fd, self.prior if self.prior is not None else cur.base)
        self.stats["solve_status"][res.status] = self.stats["solve_status"].get(res.status, 0) + 1
        if fd.detections or fd.unregistered:
            self.last_detection = fd.to_dict()
            self.last_solve = res.to_dict()
        if self.log is not None and (fd.detections or fd.unregistered):
            self.log.write({"type": "detection", "t": stamp, "seq": seq, "ids": fd.ids,
                            "unregistered": [u.marker_id for u in fd.unregistered], "status": res.status,
                            "reason": res.reason})
        if res.fix is None:
            return None
        self.stats["fixes"] += 1
        with self.lock:
            self.recent.append(res.fix)
            self.recent = self.recent[-60:]
        if defer:
            with self.lock:
                self.fixes[seq] = res.fix
                while len(self.fixes) > 100:
                    self.fixes.popitem(last=False)
            return res.fix
        self.apply_fix(res.fix)
        return res.fix

    def apply_fix(self, fix) -> dict:
        r = self.loc.on_fix(fix)
        self.last_fix_result = r
        self.stats["fix_results"][r["result"]] = self.stats["fix_results"].get(r["result"], 0) + 1
        if self.log is not None:
            self.log.write({"type": "fix", **fix.to_dict(), "fusion_result": r["result"]})
        return r

    def on_slam(self, rec: dict) -> None:
        seq = int(rec.get("seq", 0))
        with self.lock:
            stamp = self.stamps.get(seq, rec.get("pc_receive_wall") or time.time())
            fix = self.fixes.pop(seq, None)
        if rec.get("state") == "Tracking" and rec.get("pose_wc"):
            p = base_pose_in_slam(rec["pose_wc"], self.ex_cam)
            key = f"{self.slam_map_id or 'session'}#{int(rec.get('epoch', 0))}"
            if self.ref_source == "slam":
                self.loc.on_ref(stamp, (p.x, p.y, p.yaw), key)
            if self.log is not None:
                self.log.write({"type": "ref" if self.ref_source == "slam" else "slam_ref_unused", "t": stamp,
                                "x": p.x, "y": p.y, "yaw": p.yaw, "key": key})
        if fix is not None:
            self.apply_fix(fix)
        if self.log is not None and seq % 5 == 0:
            self.log.write({"type": "fused", "t": stamp, **self.loc.pose(stamp).to_dict()})

    # ------------------------------------------------------------------ camera only
    def run_frames(self, frames, stop: threading.Event | None = None, on_step=None) -> None:
        """Iterate SlamFrame-like objects (LiveFeed.frames / frames.iter_recording) without SLAM: fixes only."""
        for f in frames:
            if stop is not None and stop.is_set():
                break
            rm = getattr(f, "recv_mono_ns", None)
            stamp = time.time() - ((mono_ns() - rm) / 1e9 if rm else 0.0)
            self.stats["frames"] += 1
            self.process_image(f.image_bytes, f.seq, stamp, defer=False)
            if on_step:
                on_step(self)

    # ------------------------------------------------------------------ marker-only gate (11-28)
    def set_moving(self, moving: bool) -> None:
        """Called around every robot motion: frames while moving and settle_s after it give no fix (H-4)."""
        import time as _t
        self.still_since = None if moving else _t.time()

    def gated_pose(self, prior, after: float, wait_s: float, cfg=None):
        """Still fixes stamped after `after` through gate.gate_fixes, waiting up to wait_s for an accepted pose.
        Returns GateResult (pose None = keep dead reckoning). Logged as a "gate" record."""
        import time as _t

        from localization.apriltag.gate import gate_fixes
        t_end = _t.time() + wait_s
        while True:
            with self.lock:
                fixes = [f for f in self.recent if f.stamp > after]
            g = gate_fixes(prior, fixes, cfg)
            if g.pose is not None or _t.time() >= t_end:
                break
            _t.sleep(0.2)
        self.stats.setdefault("gate", {})[g.verdict] = self.stats.setdefault("gate", {}).get(g.verdict, 0) + 1
        self.last_gate = {"t": _t.time(), "prior": None if prior is None else [round(v, 4) for v in prior],
                          "n_fixes": len(fixes), **g.to_dict()}
        if self.log is not None:
            self.log.write({"type": "gate", **self.last_gate})
        return g

    # ------------------------------------------------------------------ output
    def snapshot(self) -> dict:
        p = self.loc.pose()
        return {"robot_id": self.rid, "pose": p.to_dict(), "stats": self.stats,
                "last_detection": self.last_detection, "last_solve": self.last_solve,
                "last_fix_result": self.last_fix_result, "last_gate": getattr(self, "last_gate", None),
                "suspect_markers": sorted(self.loc.suspect),
                "events": self.loc.events[-15:], "counts": dict(self.loc.counts)}

    def absolute_map(self, rows: list, epoch, wall_max_cm: float = 80.0) -> dict | None:
        """Twin integration: the exploration rows (camera point in slam, sonar) expressed in the ABSOLUTE mission
        map through the marker registration. None when the registration has no metric position for this epoch."""
        a = self.loc.align
        key = f"{self.slam_map_id or 'session'}#{epoch}"
        if a is None or not a.has_position or self.loc.key != key:
            return None
        sim, lx = a.sim, self.rig.mount.lever_xy
        walls, kf = [], []
        for r in rows:
            if not r.get("slam") or r.get("epoch") != epoch:
                continue
            x, y = sim.apply_xy(r["slam"][0], r["slam"][1])
            yaw = sim.apply_yaw(r["slam"][2])
            bx, by = x - math.cos(yaw) * lx[0] + math.sin(yaw) * lx[1], y - math.sin(yaw) * lx[0] - math.cos(yaw) * lx[1]
            kf.append([bx, by])
            if r.get("sonar_cm") is not None and r["sonar_cm"] <= wall_max_cm:
                d = r["sonar_cm"] / 100 + self.sonar_off_m
                walls.append([bx + d * math.cos(yaw), by + d * math.sin(yaw)])
        return {"sim": sim, "walls": walls, "kf": kf, "width_m": self.layout.site.width_m,
                "height_m": self.layout.site.height_m, "alignment": a.to_dict()}

    def close(self) -> None:
        if self.log is not None:
            self.log.close()


__all__ = ["LivePipeline", "SessionLogger"]

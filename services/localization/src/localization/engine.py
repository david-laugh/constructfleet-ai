"""Localization engine: frame sources -> rotation estimation / ArUco ranging -> scan state machine ->
panorama, plus recording, scan result persistence and dashboard snapshots.

Threads:
- source thread (LIVE / REPLAY) calls `_sink(frame)`
- one worker thread processes frames (latest-wins for LIVE, lossless for REPLAY)
"""

from __future__ import annotations

import json
import logging
import math
import queue
import re
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np

from localization import __version__, messages
from localization.calibration.model import CameraModel
from localization.camera.frame import Frame, RateMeter
from localization.camera.mjpeg import fetch_camera_status, make_live_source
from localization.camera.recorder import Recorder, list_recordings, new_recording_name
from localization.camera.replay import ReplaySource
from localization.common import mono_ns, read_json, utc_iso, wall_time, write_bytes, write_json
from localization.config import Settings
from localization.mapping.panorama import CylindricalPanorama, loop_scaled_camera
from localization.mapping.range_map import apply_true_rotation, build_range_map, enrich_range_map
from localization.orientation.diagnostics import MotionStats, StationaryDriftMonitor, classify_motion
from localization.orientation.features import FeatureExtractor
from localization.orientation.rotation import OrientationResult, RotationEstimator
from localization.orientation.stepwise import StepwiseRotationEstimator
from localization.ranging.aruco import ArucoRanger, LandmarkMap, MarkerObservation
from localization.scan.robot_control import UnavailableRotationController
from localization.scan.state import FINISHED, ScanError, ScanState, ScanStateMachine

log = logging.getLogger("localization.engine")

_SAFE_NAME = re.compile(r"^[A-Za-z0-9._-]+$")

CAPABILITIES = [
    ("camera_input_live", "implemented", "ESP32-S3 MJPEG stream (read-only), reconnect, receive FPS"),
    ("camera_input_replay", "implemented", "recording dir / video file through the same pipeline"),
    ("recording", "implemented", "original JPEG + PC receive timestamps"),
    ("feature_tracking", "implemented", "ORB + ratio test, keyframe matching"),
    ("rotation_estimation", "implemented", "rotation-only model (2-pt RANSAC + Kabsch), relative yaw"),
    ("panorama_360", "implemented", "orientation-based cylindrical panorama, coverage"),
    ("loop_closure_detection", "implemented", "start-view re-detection (generic >300 deg, robot scan >270 deg), geometric check"),
    ("loop_closure_correction", "implemented", "closure error distributed over the keyframe chain (raw yaw kept separately); panorama re-rendered"),
    ("keyframe_reobservation", "implemented", "existing keyframe re-used when the same direction is seen again (inliers + yaw agreement)"),
    ("stationary_drift_monitor", "implemented", "yaw change while the image is still (motion gate)"),
    ("ultrasonic_fusion", "implemented", "per-sample bearing/distance sigma, duplicates fused by beam + 3 sigma, conflicts kept"),
    ("aruco_bearing", "implemented", "marker bearing in scan frame"),
    ("aruco_distance", "conditional", "requires chessboard calibration + LOC_ARUCO_MARKER_SIZE_M"),
    ("ground_plane_ranging", "not_implemented", "needs measured camera height / pitch"),
    ("visual_odometry_translation", "not_implemented", "no translation estimate (in-place scan only)"),
    ("visual_slam", "poc", "stella_vslam engine via /slam/ (separate, non-metric). Public dataset OK; MechDog recordings fail to initialise (no translation)"),
    ("robot_rotation_command", "conditional", "host run + LOC_ROBOT_SERIAL_PORT + rotscan.py: open-loop steps, yaw measured by camera"),
    ("robot_pose_publish", "not_implemented", "RobotPose needs map frame alignment; results stay in scan files"),
]


class Engine:
    def __init__(self, settings: Settings):
        self.s = settings
        self.s.ensure_dirs()
        self.started_wall = wall_time()
        self.lock = threading.RLock()
        self.extractor = FeatureExtractor(nfeatures=settings.orb_features)
        self.camera: CameraModel | None = None
        self.camera_override: CameraModel | None = None  # synthetic intrinsics of a replay
        self.estimator: RotationEstimator | None = None
        self.stepwise = False  # commanded robot scan: estimate only on still frames between steps
        self.ranger: ArucoRanger | None = None
        self.panorama: CylindricalPanorama | None = None
        self.landmarks = LandmarkMap()
        self.drift = StationaryDriftMonitor()
        self.motion = MotionStats()
        self._still = False
        self._pano_rerender_key = None  # loop correction already applied to the panorama
        self.pano_skipped_translation = 0
        self.sm = ScanStateMachine(settings.robot_id)
        self.controller = UnavailableRotationController(settings.robot_id)
        if settings.robot_serial_port:
            from localization.scan.mechdog_serial import MechDogRotationController

            self.controller = MechDogRotationController(settings.robot_id, settings.robot_serial_port)
            threading.Thread(target=self.controller.probe, daemon=True).start()
        self.countdown_end_ns: int | None = None
        self.robot_plan: dict | None = None
        self.reference_at_ns: int | None = None  # commanded scan: when to capture the yaw reference
        self.scan_autorec = False  # recording was started by a commanded scan (stopped when it ends)
        self.scan_recording_name: str | None = None
        self.still_samples: list = []  # commanded scan: (recv_mono_ns, yaw_rad, center color) of still frames
        self.range_ctx: dict | None = None  # current commanded scan: command id + PC start time
        self.range_pending: dict | None = None  # waiting for the robot log (USB reconnect after the scan)
        self.range_map: dict | None = None
        self.range_status: str | None = None
        self.step_calibration: dict | None = None
        self.source = None
        self.source_mode: str | None = None
        self.auto_scan = False
        self.recorder: Recorder | None = None
        self.last_recording: dict | None = None
        self.camera_status: dict | None = None
        self._gen = 0
        self._q: queue.Queue = queue.Queue(maxsize=2)
        self.dropped_frames = 0
        self.proc_meter = RateMeter()
        self.history: deque = deque(maxlen=1200)
        self.scan_orientation_log: list[dict] = []
        self.scan_landmark_log: list[dict] = []
        self._pano_last_yaw: float | None = None
        self.last_frame_meta: dict | None = None
        self.last_result: OrientationResult | None = None
        self.last_markers: list[MarkerObservation] = []
        self.last_latency_ms: float | None = None
        self.last_frame_mono: int | None = None
        self._annot_jpeg: bytes | None = None
        self._annot_seq = 0
        self._pano_jpeg: bytes | None = None
        self._pano_dirty = True
        self.loaded_scan: dict | None = None
        self.last_saved_scan: str | None = None
        self.last_error: str | None = None
        self._stop = threading.Event()
        self._worker = threading.Thread(target=self._work, name="loc-worker", daemon=True)
        self._worker.start()
        threading.Thread(target=self._robot_status_loop, name="loc-robot-status", daemon=True).start()

    # ================================================================ sources
    def _sink_for(self, gen: int, lossless: bool):
        def sink(frame: Frame) -> None:
            if self.recorder is not None and self.recorder.active and frame.source_kind == "live_camera":
                try:
                    self.recorder.write(frame)
                except Exception as exc:  # disk errors must not kill the source
                    self.last_error = f"recording failed: {exc}"
            item = (gen, frame)
            if lossless:
                src = self.source
                while gen == self._gen and not self._stop.is_set():
                    try:
                        self._q.put(item, timeout=0.2)
                        return
                    except queue.Full:
                        if src is not None and src._stop.is_set():
                            return
            else:
                try:
                    self._q.put_nowait(item)
                except queue.Full:
                    try:
                        self._q.get_nowait()
                        self.dropped_frames += 1
                    except queue.Empty:
                        pass
                    try:
                        self._q.put_nowait(item)
                    except queue.Full:
                        self.dropped_frames += 1
        return sink

    def _reset_pipeline(self) -> None:
        self.camera = None
        self.estimator = None
        self.ranger = None
        self.panorama = None
        self.last_result = None
        self.last_markers = []
        self.last_frame_meta = None
        self.history.clear()
        self.drift.reset()
        self.motion.reset()
        self.dropped_frames = 0
        self.proc_meter.reset()
        self._annot_jpeg = None
        self._pano_dirty = True
        # a finished scan belongs to the previous input; do not mix its state with the new input
        if not self.sm.scanning:
            self.sm.reset(camera_ready=False)

    def stop_source(self) -> None:
        with self.lock:
            if self.sm.scanning:
                self.sm.safe_stop("source_stopped")
                self.controller.stop()
            self.stop_recording()
            self.scan_autorec = False
            self.robot_plan = None
            self.countdown_end_ns = None
            self.reference_at_ns = None
            self._gen += 1
            src, self.source = self.source, None
            self.source_mode = None
        if src is not None:
            src.stop()
        self._drain()
        self.sm.on_camera(False)

    def _drain(self) -> None:
        try:
            while True:
                self._q.get_nowait()
        except queue.Empty:
            pass

    def start_live(self, url: str | None = None, backend: str | None = None) -> dict:
        self.stop_source()
        with self.lock:
            self.camera_override = None
            self._reset_pipeline()
            url = url or self.s.camera_url
            self.s.camera_url = url
            self._gen += 1
            self.source = make_live_source(backend or self.s.camera_backend, self.s.robot_id,
                                           self._sink_for(self._gen, lossless=False), url)
            self.source_mode = "live"
            self.auto_scan = False
            self.source.start()
        threading.Thread(target=self._refresh_camera_status, daemon=True).start()
        return self.source.status()

    def _refresh_camera_status(self) -> None:
        self.camera_status = fetch_camera_status(self.s.camera_status_url)

    def recording_path(self, name: str) -> Path:
        if not _SAFE_NAME.match(name):
            raise ValueError("invalid recording name")
        p = self.s.recordings_dir / name
        if not p.exists():
            raise FileNotFoundError(f"recording not found: {name}")
        return p

    def start_replay(self, name: str, speed: float = 1.0, loop: bool = False, auto_scan: bool = False) -> dict:
        path = self.recording_path(name)
        self.stop_source()
        with self.lock:
            self._reset_pipeline()
            src = ReplaySource(self.s.robot_id, lambda f: None, path, speed=speed, loop=loop)
            self.camera_override = None
            cam = src.meta.get("camera_model") if src.is_recording_dir else None
            if cam and src.is_synthetic:
                self.camera_override = CameraModel.from_dict(cam)
            self._gen += 1
            src.sink = self._sink_for(self._gen, lossless=True)
            self.source = src
            self.source_mode = "replay"
            self.auto_scan = auto_scan
            src.start()
        return src.status()

    def pause_source(self) -> None:
        if self.source is not None:
            self.source.pause()

    def resume_source(self) -> None:
        if self.source is not None:
            self.source.resume()

    # ============================================================== recording
    def start_recording(self, prefix: str | None = None) -> dict:
        with self.lock:
            if self.source_mode != "live":
                raise RuntimeError("recording is only available for LIVE camera input")
            if self.recorder is not None and self.recorder.active:
                return self.recorder.summary()
            prefix = prefix if (prefix and _SAFE_NAME.match(prefix)) else self.s.robot_id
            self._refresh_camera_status()
            meta = {
                "robot_id": self.s.robot_id,
                "source_kind": "real_camera",
                "source_url": self.s.camera_url,
                "created_utc": utc_iso(wall_time()),
                "camera_status": self.camera_status,  # read-only /status snapshot (None if unreachable)
                "timestamps": {
                    "recv_wall_s": "PC wall clock at frame receive",
                    "recv_mono_ns": "PC monotonic clock at frame receive",
                    "board_timestamp_s": "raw X-Timestamp header (board uptime, 1 s resolution in stream)",
                    "capture_timestamp": "unavailable (camera does not report exposure time)",
                },
            }
            self.recorder = Recorder(self.s.recordings_dir, new_recording_name(prefix), meta)
            return self.recorder.summary()

    def stop_recording(self) -> dict | None:
        with self.lock:
            if self.recorder is None:
                return None
            summary = self.recorder.stop()
            self.last_recording = summary
            self.recorder = None
            return summary

    # =================================================================== scan
    def scan_start(self, robot_params: dict | None = None) -> dict:
        """robot_params=None -> external rotation (operator turns the robot).
        robot_params=dict -> commanded_stepwise: the robot runs rotscan.py after its countdown."""
        with self.lock:
            if self.source is None:
                raise ScanError("no camera input running")
            if self.last_result is None:
                raise ScanError("no processed frame yet")
            if robot_params is not None:
                if self.source_mode != "live":
                    raise ScanError("robot rotation needs the LIVE camera")
                caps = self.controller.capabilities()
                if not caps.get("available"):
                    raise ScanError(f"robot control unavailable: {caps.get('reason')}")
            kind = self.source.source_kind if hasattr(self.source, "source_kind") else "live_camera"
            mode = "commanded_stepwise" if robot_params is not None else "external_rotation"
            self.sm.start(mode, kind)
            self.countdown_end_ns = None
            self.robot_plan = None
            self.reference_at_ns = None
            self.scan_recording_name = None
            if robot_params is not None:
                try:
                    rec = self.controller.start_scan(robot_params)
                except Exception as exc:
                    self.sm.error(f"robot_start_failed: {exc}")
                    raise ScanError(f"robot start failed: {exc}")
                self.sm.session.commands.append(rec)
                self.range_ctx = {"scan_id": self.sm.session.scan_id, "command_id": rec["command_id"],
                                  "cmd_mono_ns": mono_ns(), "step_mm": rec["params"].get("step_mm")}
                self.still_samples = []
                self.range_map, self.range_pending, self.range_status = None, None, None
                p = rec["params"]
                now = mono_ns()
                self.countdown_end_ns = now + int(p["countdown_s"] * 1e9)
                run_ns = int(p["steps"] * (p["move_ms"] + p["settle_ms"] + 300) * 1e6)  # +sonar/battery reads
                self.robot_plan = {"command_id": rec["command_id"], "params": p,
                                   "expected_end_ns": self.countdown_end_ns + min(run_ns, int(p["max_total_s"] * 1e9))
                                   + int(3e9)}
                # Yaw reference (0 deg) = the LAST standstill view before the robot starts turning. During the
                # countdown the operator unplugs the cable and carries the robot (e.g. from the desk to the
                # floor); every still frame re-anchors the reference, so that handling is not counted as turn.
                self.reference_at_ns = now
                # always keep the raw frames of a robot scan for offline re-analysis
                if self.recorder is None or not self.recorder.active:
                    try:
                        self.start_recording(f"{self.s.robot_id}_rotscan")
                        self.scan_autorec = True
                    except Exception as exc:
                        self.last_error = f"auto recording failed: {exc}"
                if self.recorder is not None:
                    self.scan_recording_name = self.recorder.name
            stepwise = robot_params is not None
            if self.camera is not None and stepwise != self.stepwise:
                self.stepwise = stepwise
                self.estimator = self._new_estimator(self.camera)
            self.stepwise = stepwise
            if stepwise and (self.camera is None or not self.camera.is_metric):
                self.sm.session.sweep_completes = False
            # yaw reference := scan start direction (re-captured right before the robot moves)
            self._reset_scan_reference()
            self.loaded_scan = None
            return self.sm.snapshot()

    def _reset_scan_reference(self) -> None:
        if self.estimator is not None:
            self.estimator.reset()
        if self.panorama is not None:
            self.panorama.reset()
        self.landmarks.clear()
        self.scan_orientation_log = []
        self.scan_landmark_log = []
        self._pano_last_yaw = None
        self._pano_dirty = True
        self._pano_rerender_key = None
        self.pano_skipped_translation = 0
        self.drift.reset()
        self.motion.reset()

    def scan_pause(self) -> None:
        self.sm.pause()

    def scan_resume(self) -> None:
        self.sm.resume()

    def scan_abort(self) -> None:
        with self.lock:
            if not self.sm.scanning:
                raise ScanError("no scan running")
            stopped = self.controller.stop()
            reason = "operator_abort"
            if self.robot_plan is not None and stopped is False:
                reason += " (robot stop NOT delivered: USB unplugged? use the robot power switch)"
            self.sm.safe_stop(reason)
            self.robot_plan = None

    def robot_rotate(self, yaw_change_rad: float):
        return self.controller.rotate_relative(yaw_change_rad)  # raises RobotControlUnavailable

    def robot_probe(self) -> dict:
        if hasattr(self.controller, "probe"):
            return self.controller.probe()
        return self.controller.capabilities()

    def robot_stop(self) -> bool | None:
        return self.controller.stop()

    def _robot_status_loop(self) -> None:
        """While a commanded scan runs, poll the robot status over USB (fails silently once unplugged).
        After the scan, wait for the USB cable to fetch the robot log with the ultrasonic samples."""
        while not self._stop.is_set():
            if self.robot_plan is not None and hasattr(self.controller, "refresh_status"):
                self.controller.refresh_status()
            elif self.range_pending is not None:
                self.fetch_range_log()
            self._stop.wait(2.0)

    def fetch_range_log(self) -> dict:
        """Pair the robot's ultrasonic log with the camera yaw of the finished commanded scan."""
        pend = self.range_pending
        if not hasattr(self.controller, "fetch_log"):
            return {"status": "robot control unavailable"}
        if pend is None:
            return self.rebuild_range_from_saved()
        st = self.controller.fetch_log()
        if st is None:
            self.range_status = "waiting: connect the USB cable to read the robot log"
            return {"status": self.range_status}
        if st.get("tag") != pend["command_id"]:
            self.range_status = f"robot log belongs to another run ({st.get('tag')})"
            self.range_pending = None
            return {"status": self.range_status}
        if st.get("phase") in ("countdown", "rotating"):
            self.range_status = "robot still running"
            return {"status": self.range_status}
        rm = build_range_map(st.get("log", []), pend["cmd_mono_ns"], pend["samples"], pend["scale"],
                             planned_steps=pend.get("planned_steps"), step_mm=pend.get("step_mm"))
        rm.update(scan_id=pend["scan_id"], command_id=pend["command_id"], robot_phase=st.get("phase"),
                  robot_reason=st.get("reason"), rotscan_version=st.get("version"))
        if pend.get("true_total_deg"):
            apply_true_rotation(rm, pend["true_total_deg"])
        with self.lock:
            self.range_map = rm
            self.range_pending = None
            self.range_status = f"range map: {rm['n_valid']} valid / {rm['n_samples']} samples"
            self._save_range_map(rm)
        return {"status": self.range_status, "range_map": rm}

    def rebuild_range_from_saved(self) -> dict:
        """No live pairing (e.g. server restarted): find the saved scan of the robot's last run by its tag and
        rebuild the range map from that scan's recording."""
        st = self.controller.fetch_log()
        if st is None:
            return {"status": "connect the USB cable to read the robot log"}
        tag = st.get("tag")
        if not tag:
            return {"status": "robot log has no run tag (rotscan < 0.3.0 or no run since boot)"}
        scan_dir = None
        if self.s.scans_dir.is_dir():
            for d in sorted(self.s.scans_dir.iterdir(), reverse=True):
                f = d / "scan_result.json"
                if f.is_file():
                    cmds = read_json(f).get("commanded_rotations") or []
                    if cmds and cmds[0].get("command_id") == tag:
                        scan_dir = d
                        break
        if scan_dir is None:
            return {"status": f"no saved scan for robot run {tag}"}
        from localization.mapping.range_rebuild import rebuild_range_map

        cam = self.camera or CameraModel.assumed(320, 240, self.s.assumed_hfov_deg)
        rm = rebuild_range_map(scan_dir, self.s.recordings_dir, st, cam)
        old = read_json(scan_dir / "scan_result.json").get("range_map") or {}
        if old.get("true_total_deg"):
            apply_true_rotation(rm, old["true_total_deg"], old.get("true_total_source", "operator visual estimate"))
        with self.lock:
            self.range_map = rm
            self.range_status = f"range map (rebuilt from recording): {rm['n_valid']} valid / {rm['n_samples']} samples"
            self._save_range_map(rm)
        return {"status": self.range_status, "range_map": rm}

    def _save_range_map(self, rm: dict) -> None:
        d = self.s.scans_dir / rm["scan_id"]
        if (d / "scan_result.json").is_file():
            r = read_json(d / "scan_result.json")
            r["range_map"] = rm
            write_json(d / "scan_result.json", r)
            (d / "ranges.jsonl").write_text("".join(json.dumps(pt) + "\n" for pt in rm["points"]), encoding="utf-8")

    def set_true_rotation(self, total_deg: float) -> dict:
        """Operator-provided true total rotation of the last robot scan -> step-based range-map bearings."""
        if not (30.0 <= total_deg <= 1440.0):
            raise ValueError("total rotation must be 30..1440 deg")
        with self.lock:
            if self.range_map is not None:
                apply_true_rotation(self.range_map, total_deg)
                self._save_range_map(self.range_map)
                return {"status": "applied", "range_map": self.range_map}
            if self.range_pending is not None:
                self.range_pending["true_total_deg"] = total_deg
                return {"status": "stored; applied when the robot log is read"}
        raise ScanError("no robot range scan in this session")

    def _check_robot_plan(self) -> None:
        """Commanded scan: end the scan when the robot's planned steps must be over."""
        plan = self.robot_plan
        if plan is None or not self.sm.scanning or self.sm.state == ScanState.PAUSED:
            return
        if mono_ns() >= plan["expected_end_ns"]:
            s = self.sm.session
            p = plan["params"]
            measured = (s.last_yaw or 0.0) if s else 0.0
            if isinstance(self.estimator, StepwiseRotationEstimator) and self.estimator.last_yaw is not None:
                measured = self.estimator.last_yaw  # raw (measured) yaw; the loop scale is applied below
            per_step = math.degrees(measured) / p["steps"]
            note = "total yaw / planned steps (assumes all planned steps executed)"
            steps_info = None
            if isinstance(self.estimator, StepwiseRotationEstimator):
                steps_info = self.estimator.step_summary()
                if steps_info["median_deg_per_step"] is not None:
                    per_step = steps_info["median_deg_per_step"]
                    note = "median of still-to-still yaw changes (>=5 deg); robust to a jolt when unplugging"
                    scale = steps_info.get("loop_scale_measured_over_true")
                    if scale:
                        per_step /= scale
                        measured /= scale
                        note += f"; corrected by loop-closure scale {scale:.3f} (start view seen again)"
                    elif not self.camera.is_metric:
                        note += "; NOT corrected: assumed HFOV, no loop closure -> magnitude may be off by the focal-length error"
            self.step_calibration = {
                "command_id": plan["command_id"],
                "step_mm": p["step_mm"], "angle_param_deg": p["angle_deg"], "steps": p["steps"],
                "measured_total_yaw_deg": math.degrees(measured),
                "measured_deg_per_step": per_step,
                "steps_detail": steps_info,
                "note": "measured by camera yaw (rotation-only model, assumed intrinsics unless calibrated); " + note,
            }
            self.sm.finish("commanded_steps_finished")
            self._queue_range_map()
            self.robot_plan = None
            self._finish_scan()

    def _queue_range_map(self) -> None:
        if self.range_ctx is None:
            return
        lc = (self.sm.session.loop_closure or {}) if self.sm.session else {}
        scale = lc.get("scale_measured_over_true") if (self.camera is not None and not self.camera.is_metric) else None
        self.range_pending = {**self.range_ctx, "samples": list(self.still_samples), "scale": scale,
                              "planned_steps": (self.robot_plan or {}).get("params", {}).get("steps")}
        self.range_ctx = None
        self.range_status = "waiting: connect the USB cable to read the robot log"

    def set_ground_truth(self, marker_id: int, distance_m: float | None) -> None:
        self.landmarks.set_ground_truth(marker_id, distance_m)

    # ============================================================ processing
    def _ensure_models(self, frame: Frame) -> None:
        w, h = frame.width, frame.height
        if self.camera is not None and tuple(self.camera.image_size) == (w, h):
            return
        if self.camera_override is not None:
            cam = self.camera_override.scaled_to(w, h)
        else:
            calib = self.s.resolved_calibration_file()
            cam = CameraModel.load(calib).scaled_to(w, h) if calib else CameraModel.assumed(w, h, self.s.assumed_hfov_deg)
        self.camera = cam
        self.estimator = self._new_estimator(cam)
        self.ranger = ArucoRanger(cam, self.s.aruco_dict, self.s.aruco_marker_size_m)
        self.panorama = CylindricalPanorama(cam)
        self._pano_dirty = True

    def _new_estimator(self, cam: CameraModel) -> RotationEstimator:
        if self.stepwise:
            return StepwiseRotationEstimator(cam, extractor=self.extractor)
        return RotationEstimator(cam, extractor=self.extractor)

    def process_frame(self, frame: Frame) -> None:
        t0 = mono_ns()
        self._ensure_models(frame)
        if frame.discontinuity:
            if self.sm.scanning or (self.estimator.keyframes and self.source_mode == "live"):
                self.estimator.mark_gap()
            else:
                self.estimator.reset()
        still, _ = self.drift.is_still(frame.image)
        res = self.estimator.process(frame.image, frame.seq, frame.gt_yaw_rad)
        if (self.reference_at_ns is not None and self.sm.state == ScanState.SCAN_READY
                and mono_ns() >= self.reference_at_ns and res.motion == "still"):
            self._reset_scan_reference()  # re-anchor 0 deg on the latest standstill view (motion gate kept)
            res = self.estimator.process(frame.image, frame.seq, frame.gt_yaw_rad)
        markers = self.ranger.detect(frame.image, res.yaw_rad)
        latency_ms = (mono_ns() - frame.emit_mono_ns) / 1e6
        self.sm.on_camera(True)
        if self.auto_scan and self.sm.state == ScanState.CAMERA_READY and res.yaw_rad is not None:
            self.auto_scan = False
            self.last_result = res
            self.scan_start()
            res = self.estimator.process(frame.image, frame.seq, frame.gt_yaw_rad)
        if self.sm.state == ScanState.SCAN_READY and (self.countdown_end_ns is None or mono_ns() >= self.countdown_end_ns):
            self.reference_at_ns = None
            self.sm.begin_rotation()
        self.drift.update(still, frame.recv_wall_s, res.yaw_rad, res.rel_yaw_rad)
        mclass = classify_motion(still, res)
        self.motion.add(mclass)
        self._still = still
        integrate = self.sm.on_frame(res.yaw_rad, res.tracking_status, frame.recv_mono_ns,
                                     self.panorama.coverage_percent, res.loop_closure,
                                     moving=res.motion == "moving")
        if integrate:
            self._integrate(frame, res, markers, latency_ms, mclass)
            if self.sm.after_integration(self.panorama.coverage_percent):
                if self.robot_plan is not None:  # vision says 360 done: stop the robot if still reachable
                    threading.Thread(target=self.controller.stop, daemon=True).start()
                    self.robot_plan = None
                self._finish_scan()
        self._check_robot_plan()
        if self.range_ctx is not None and res.motion == "still" and self.sm.scanning:
            h, w = frame.image.shape[:2]
            col = frame.image[h // 4: 3 * h // 4, w // 2 - 12: w // 2 + 12].reshape(-1, 3).mean(axis=0)
            # raw (measured) yaw: build_range_map applies the loop scale itself
            yaw = res.yaw_raw_rad if (res.yaw_raw_rad is not None and res.tracking_status != "lost") else None
            self.still_samples.append((frame.recv_mono_ns, yaw, tuple(int(c) for c in col)))
        self.last_result, self.last_markers = res, markers
        self.last_latency_ms = latency_ms
        self.last_frame_mono = mono_ns()
        self.last_frame_meta = messages.camera_frame(frame)
        self._record_history(frame, res, markers, latency_ms, (mono_ns() - t0) / 1e6, mclass)
        self._annotate(frame, res, markers)
        self.proc_meter.tick()

    def _integrate(self, frame: Frame, res: OrientationResult, markers, latency_ms, mclass: str = "") -> None:
        y = res.yaw_rad
        if (self._pano_last_yaw is None or res.keyframe_created
                or abs(y - self._pano_last_yaw) >= math.radians(3.0)) and res.tracking_status != "degraded":
            if mclass == "translation_suspected":
                # parallax: the rotation-only placement is not valid for this view -> do not paint it
                self.pano_skipped_translation += 1
            else:
                feats, bear = self.estimator.last_feats, self.estimator.last_bearings
                strong = None
                if len(feats):
                    idx = np.argsort(-feats.responses)[:40]
                    strong = bear[idx]
                self.panorama.add(frame.image, y, bearings=strong, kf_id=res.keyframe_id, rel_rad=res.ref_rel_rad,
                                  seq=frame.seq)
                self._pano_last_yaw = y
                self._pano_dirty = True
        self._maybe_rerender_panorama()
        self.landmarks.add(markers, frame.seq)
        intr = self.camera.source
        self.scan_orientation_log.append(messages.orientation_estimate(frame, res, intr, latency_ms))
        for m in markers:
            self.scan_landmark_log.append(messages.landmark_observation(frame, m))

    def _maybe_rerender_panorama(self, final: bool = False) -> None:
        """After a loop-closure CORRECTION, rebuild the panorama with the corrected yaws (once when the
        correction is applied; again at the end of a robot scan whose loop scale was refined)."""
        est = self.estimator
        lc = getattr(est, "loop_correction", None) if est is not None else None
        if not lc or self.panorama is None or not self.panorama.entries:
            return
        key = (lc.get("frame_seq"), lc.get("scale_measured_over_true"), lc.get("pairs"))
        if key == self._pano_rerender_key or (not final and self._pano_rerender_key is not None):
            return

        def yaw_of(e):
            if e.get("kf_id") is None or e.get("rel") is None:
                return None
            return est.yaw_for_ref(e["kf_id"], e["rel"])

        scale = lc.get("scale_measured_over_true")
        if (isinstance(est, StepwiseRotationEstimator) and scale and self.camera is not None
                and not self.camera.is_metric):
            # yaw divided by the loop scale must be drawn with the yaw-consistent focal length fx * scale,
            # otherwise warp and placement disagree (real run: 9.4 deg alignment error instead of 0.2 deg)
            self.panorama = self.panorama.with_camera(loop_scaled_camera(self.camera, scale))
            self.panorama.rerender(yaw_of, f"loop_closure_correction (scale {scale:.3f}, f x scale, not calibrated)")
        else:
            self.panorama.rerender(yaw_of, "loop_closure_correction")
        self._pano_rerender_key = key
        self._pano_dirty = True

    def _finish_scan(self) -> None:
        self._maybe_rerender_panorama(final=True)
        self._pano_dirty = True
        try:
            self.save_scan()
        finally:
            self.sm.visualization_ready()

    def _record_history(self, frame, res: OrientationResult, markers, latency_ms, proc_ms, mclass=None) -> None:
        gt = res.gt_yaw_rad
        err = None
        if gt is not None and res.yaw_rad is not None:
            # synthetic GT yaw is absolute; compare relative to the first GT value of the scan/session
            base = getattr(self, "_gt_base", None)
            if res.keyframe_id == 0 and res.keyframe_created:
                self._gt_base = base = gt
            if base is not None:
                err = math.degrees(res.yaw_rad - (gt - base))
        self.history.append({
            "seq": frame.seq,
            "t": frame.recv_wall_s,
            "yaw_deg": math.degrees(res.yaw_rad) if res.yaw_rad is not None else None,
            "yaw_raw_deg": math.degrees(res.yaw_raw_rad) if res.yaw_raw_rad is not None else None,
            "motion_class": mclass,
            "still": self._still,
            "rel_yaw_deg": math.degrees(res.rel_yaw_rad) if res.rel_yaw_rad is not None else None,
            "keypoints": res.n_keypoints,
            "matches": res.n_matches,
            "inliers": res.n_inliers,
            "inlier_ratio": res.inlier_ratio,
            "status": res.tracking_status,
            "confidence": res.confidence,
            "residual_px": res.residual_px,
            "off_axis_deg": res.off_axis_deg,
            "proc_ms": proc_ms,
            "latency_ms": latency_ms,
            "markers": len(markers),
            "yaw_error_deg_synthetic": err,
        })

    # ============================================================ rendering
    def _annotate(self, frame: Frame, res: OrientationResult, markers) -> None:
        s = 2
        img = cv2.resize(frame.image, (frame.width * s, frame.height * s), interpolation=cv2.INTER_LINEAR)
        feats = self.estimator.last_feats
        for x, y in feats.pts[:800]:
            cv2.circle(img, (int(x * s), int(y * s)), 2, (0, 220, 0), -1)
        if res.flow is not None:
            a, b = res.flow
            for (x0, y0), (x1, y1) in zip(a[:300], b[:300]):
                cv2.line(img, (int(x0 * s), int(y0 * s)), (int(x1 * s), int(y1 * s)), (0, 220, 255), 1, cv2.LINE_AA)
        for m in markers:
            pts = (m.corners_px * s).astype(np.int32)
            cv2.polylines(img, [pts], True, (255, 80, 255), 2)
            txt = f"id{m.marker_id} "
            txt += f"{m.distance_m:.2f}m" if m.distance_m is not None else "bearing-only"
            cv2.putText(img, txt, tuple(pts[0]), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 80, 255), 1, cv2.LINE_AA)
        color = {"tracking": (0, 200, 0), "degraded": (0, 200, 255), "lost": (0, 0, 255)}.get(res.tracking_status,
                                                                                             (200, 200, 200))
        yaw_txt = f"{math.degrees(res.yaw_rad):+.1f} deg" if res.yaw_rad is not None else "n/a"
        cv2.rectangle(img, (0, 0), (img.shape[1], 22), (0, 0, 0), -1)
        cv2.putText(img, f"#{frame.seq} {res.tracking_status} yaw {yaw_txt} inl {res.n_inliers}/{res.n_matches}",
                    (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
        if frame.is_synthetic:
            cv2.putText(img, "SYNTHETIC (simulation)", (6, img.shape[0] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (0, 0, 255), 2, cv2.LINE_AA)
        ok, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            self._annot_jpeg = enc.tobytes()
            self._annot_seq = frame.seq

    def annotated_jpeg(self) -> tuple[int, bytes | None]:
        return self._annot_seq, self._annot_jpeg

    def panorama_jpeg(self) -> bytes | None:
        if self.loaded_scan is not None:
            return self.loaded_scan.get("panorama_jpeg")
        if self.panorama is None or self.panorama.frames_added == 0:
            return None
        if self._pano_dirty or self._pano_jpeg is None:
            yaw = self.last_result.yaw_rad if self.last_result else None
            img = self.panorama.render(current_yaw=yaw if self.sm.scanning else None)
            ok, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])
            self._pano_jpeg = enc.tobytes() if ok else None
            self._pano_dirty = False
        return self._pano_jpeg

    # ================================================================ worker
    def _work(self) -> None:
        while not self._stop.is_set():
            try:
                gen, frame = self._q.get(timeout=0.5)
            except queue.Empty:
                self._watchdog()
                continue
            if gen != self._gen:
                continue
            try:
                with self.lock:
                    self.process_frame(frame)
            except Exception as exc:  # keep the service alive, surface the error
                log.exception("frame processing failed")
                self.last_error = f"{type(exc).__name__}: {exc}"
                if self.sm.scanning:
                    self.sm.error(f"processing_exception: {exc}")
            self._watchdog()

    def _watchdog(self) -> None:
        with self.lock:
            self._check_robot_plan()
            if self.scan_autorec and not self.sm.scanning:
                self.scan_autorec = False
                self.stop_recording()
        src = self.source
        if src is None:
            return
        stale = self.last_frame_mono is None or (mono_ns() - self.last_frame_mono) > 3e9
        if self.source_mode == "live" and (src.state != "connected" and stale):
            self.sm.on_camera(False)
        if self.source_mode == "replay" and src.state in ("ended", "error") and self._q.empty():
            if self.sm.scanning:
                self.sm.safe_stop("replay_ended_before_360")

    def shutdown(self) -> None:
        self.stop_source()
        self._stop.set()

    def wait_replay_done(self, timeout_s: float = 600.0) -> None:
        t_end = time.time() + timeout_s
        while time.time() < t_end:
            src = self.source
            if src is None or (src.state in ("ended", "error", "stopped") and self._q.empty()):
                time.sleep(0.3)  # let the worker finish the last frame
                return
            time.sleep(0.1)
        raise TimeoutError("replay did not finish")

    # ============================================================ persistence
    def _tracking_quality(self) -> dict:
        logs = self.scan_orientation_log
        if not logs:
            return {"frames": 0}
        ratios = [r["inlier_ratio"] for r in logs if r["inlier_ratio"] is not None]
        inl = [r["inliers"] for r in logs]
        res = [r["rotation_residual_px"] for r in logs if r["rotation_residual_px"] is not None]
        off = [r["off_axis_rotation_deg"] for r in logs if r["off_axis_rotation_deg"] is not None]
        proc = [r["processing_ms"] for r in logs if r["processing_ms"] is not None]
        st = {}
        for r in logs:
            st[r["tracking_status"]] = st.get(r["tracking_status"], 0) + 1
        q = {
            "frames": len(logs),
            "status_counts": st,
            "mean_inlier_ratio": float(np.mean(ratios)) if ratios else None,
            "median_inliers": float(np.median(inl)) if inl else None,
            "median_residual_px": float(np.median(res)) if res else None,
            "p95_off_axis_deg": float(np.percentile(off, 95)) if off else None,
            "median_processing_ms": float(np.median(proc)) if proc else None,
        }
        gt = [(r["cumulative_yaw_rad"], r["ground_truth_yaw_rad"]) for r in logs
              if r["ground_truth_yaw_rad"] is not None and r["cumulative_yaw_rad"] is not None]
        if gt:
            g0 = gt[0][1] - gt[0][0]
            errs = np.degrees([y - (g - g0) for y, g in gt])
            q["synthetic_ground_truth"] = {
                "note": "simulation data - not a MechDog measurement",
                "yaw_error_rms_deg": float(np.sqrt(np.mean(errs ** 2))),
                "yaw_error_max_abs_deg": float(np.max(np.abs(errs))),
                "final_yaw_error_deg": float(errs[-1]),
            }
        return q

    def save_scan(self) -> dict:
        with self.lock:
            sm = self.sm.snapshot()
            if sm["scan_id"] is None:
                raise ScanError("no scan to save")
            if self.sm.scanning:
                raise ScanError("scan still running - pause/abort or wait for completion")
            out = self.s.scans_dir / sm["scan_id"]
            out.mkdir(parents=True, exist_ok=True)
            pano_rel = None
            if self.panorama is not None and self.panorama.frames_added:
                ok, enc = cv2.imencode(".jpg", self.panorama.render(draw_features=False), [cv2.IMWRITE_JPEG_QUALITY, 92])
                write_bytes(out / "panorama_raw.jpg", enc.tobytes())
                ok, enc = cv2.imencode(".jpg", self.panorama.render(), [cv2.IMWRITE_JPEG_QUALITY, 92])
                write_bytes(out / "panorama.jpg", enc.tobytes())
                pano_rel = "panorama.jpg"
            with (out / "orientation.jsonl").open("w", encoding="utf-8") as fh:
                for r in self.scan_orientation_log:
                    fh.write(json.dumps(r) + "\n")
            with (out / "landmark_observations.jsonl").open("w", encoding="utf-8") as fh:
                for r in self.scan_landmark_log:
                    fh.write(json.dumps(r) + "\n")
            landmarks = self.landmarks.summaries()
            src_status = self.source.status() if self.source is not None else {}
            result = {
                "schema_version": messages.SCAN_V,
                "robot_id": self.s.robot_id,
                "scan_id": sm["scan_id"],
                "mode": sm["mode"],
                "image_source": sm["source_kind"],
                "synthetic": bool(sm["source_kind"] and sm["source_kind"].endswith("synthetic")),
                "input": {"mode": self.source_mode, "path": src_status.get("path"), "url": src_status.get("url")},
                "start_timestamp": sm["start_utc"],
                "end_timestamp": sm["end_utc"],
                "final_state": sm["state"],
                "stop_reason": sm["stop_reason"],
                "swept_deg": sm["swept_deg"],
                "coverage_percent": self.panorama.coverage_percent if self.panorama else 0.0,
                "coverage_segments_deg": self.panorama.coverage_segments() if self.panorama else [],
                "panorama_path": pano_rel,
                "panorama_frames": self.panorama.frames_added if self.panorama else 0,
                "landmark_count": len(landmarks),
                "landmarks": landmarks,
                "loop_closure": sm["loop_closure"],
                "tracking_quality": self._tracking_quality(),
                "intrinsics": self.camera.summary() if self.camera else None,
                "commanded_rotations": sm["commands"],
                "commanded_vs_measured": (self.step_calibration if sm["mode"] == "commanded_stepwise" else None),
                "recording": self.scan_recording_name,
                "diagnostics": self.diagnostics(),
                "yaw_reference": "scan_start_direction (not a shared-map heading)",
                "limitations": [
                    "rotation-only model: translation is not estimated",
                    "yaw is relative to the scan start direction",
                    "capture timestamps unavailable; receive time is used",
                    "distances only for ArUco markers with calibrated intrinsics and known marker size",
                ],
                "events": self.sm.events[-50:],
            }
            # keep the robot range map attached to this scan (it arrives after the scan, when the USB cable is
            # reconnected); a later save must not drop it
            rm = self.range_map if (self.range_map or {}).get("scan_id") == sm["scan_id"] else None
            if rm is None and (out / "scan_result.json").is_file():
                try:
                    rm = read_json(out / "scan_result.json").get("range_map")
                except Exception:
                    rm = None
            if rm is not None:
                result["range_map"] = rm
            write_json(out / "scan_result.json", result)
            self.last_saved_scan = sm["scan_id"]
            return {"scan_id": sm["scan_id"], "path": str(out)}

    def list_scans(self) -> list[dict]:
        out = []
        d = self.s.scans_dir
        if not d.is_dir():
            return out
        for p in sorted(d.iterdir(), reverse=True):
            f = p / "scan_result.json"
            if f.is_file():
                try:
                    r = read_json(f)
                except Exception:
                    continue
                out.append({k: r.get(k) for k in ("scan_id", "start_timestamp", "final_state", "swept_deg",
                                                  "coverage_percent", "landmark_count", "synthetic", "image_source")})
        return out

    def load_scan(self, scan_id: str) -> dict:
        if not _SAFE_NAME.match(scan_id):
            raise ValueError("invalid scan id")
        d = self.s.scans_dir / scan_id
        r = read_json(d / "scan_result.json")
        rm = r.get("range_map")
        if rm and rm.get("points") and "obstacles" not in rm:
            # scans saved before the observation model existed: enrich in memory only (file unchanged)
            cmds = r.get("commanded_rotations") or []
            step_mm = (cmds[0].get("params") or {}).get("step_mm") if cmds else None
            enrich_range_map(rm, step_mm=step_mm, scan_mode=r.get("mode"))
            rm["enriched_on_load"] = True
        pano = (d / "panorama.jpg").read_bytes() if (d / "panorama.jpg").is_file() else None
        self.loaded_scan = {"result": r, "panorama_jpeg": pano}
        return r

    def unload_scan(self) -> None:
        self.loaded_scan = None
        self._pano_dirty = True

    # =============================================================== snapshot
    def snapshot(self) -> dict:
        res = self.last_result
        src = self.source.status() if self.source is not None else None
        fm = self.last_frame_meta or {}
        orient = None
        if res is not None:
            orient = {
                "yaw_deg": math.degrees(res.yaw_wrapped_rad) if res.yaw_wrapped_rad is not None else None,
                "cumulative_yaw_deg": math.degrees(res.yaw_rad) if res.yaw_rad is not None else None,
                "rel_yaw_deg": math.degrees(res.rel_yaw_rad) if res.rel_yaw_rad is not None else None,
                "tracking_status": res.tracking_status,
                "confidence": res.confidence,
                "keypoints": res.n_keypoints,
                "matches": res.n_matches,
                "inliers": res.n_inliers,
                "inlier_ratio": res.inlier_ratio,
                "residual_px": res.residual_px,
                "off_axis_deg": res.off_axis_deg,
                "keyframes": len(self.estimator.keyframes) if self.estimator else 0,
                "relocalized": res.relocalized,
                "timings_ms": res.timings_ms,
                "loop_closure": res.loop_closure,
                "yaw_reference": "scan start direction" if self.sm.session else "first frame of input",
            }
            last = self.history[-1] if self.history else None
            if last and last.get("yaw_error_deg_synthetic") is not None:
                orient["yaw_error_deg_synthetic"] = last["yaw_error_deg_synthetic"]
        scan = self.sm.snapshot()
        if self.panorama is not None:
            scan.update(coverage_percent=self.panorama.coverage_percent,
                        coverage_segments_deg=self.panorama.coverage_segments(),
                        panorama_frames=self.panorama.frames_added)
        else:
            scan.update(coverage_percent=0.0, coverage_segments_deg=[], panorama_frames=0)
        live_markers = [{
            "marker_id": m.marker_id, "bearing_deg": math.degrees(m.bearing_rad) if m.bearing_rad is not None else None,
            "camera_bearing_deg": math.degrees(m.camera_bearing_rad), "distance_m": m.distance_m,
            "distance_source": m.distance_source, "reason": m.distance_unavailable_reason,
            "confidence": m.confidence, "reprojection_error_px": m.reprojection_error_px,
        } for m in self.last_markers]
        return {
            "service": {"version": __version__, "robot_id": self.s.robot_id,
                        "uptime_s": wall_time() - self.started_wall, "last_error": self.last_error},
            "source": {"mode": self.source_mode, **(src or {}), "synthetic": bool(src and src.get("synthetic"))},
            "camera": {
                "frame_id": fm.get("frame_id"),
                "width": fm.get("frame_width"),
                "height": fm.get("frame_height"),
                "receive_timestamp": fm.get("receive_timestamp"),
                "capture_timestamp": None,
                "board_timestamp_s": fm.get("board_timestamp_s"),
                "receive_fps": src.get("receive_fps") if src else None,
                "processing_fps": self.proc_meter.rate(),
                "latency_ms": self.last_latency_ms,
                "dropped_frames": self.dropped_frames,
                "connection": src.get("state") if src else "stopped",
                "camera_status": self.camera_status,
            },
            "intrinsics": self.camera.summary() if self.camera else None,
            "orientation": orient,
            "scan": scan,
            "landmarks": self.landmarks.summaries(),
            "live_markers": live_markers,
            "ranging": {
                "aruco_dict": self.s.aruco_dict,
                "marker_size_m": self.s.aruco_marker_size_m,
                "metric_enabled": bool(self.ranger and self.ranger.metric_enabled),
                "reason": self.ranger.unavailable_reason() if self.ranger else None,
            },
            "recording": self.recorder.summary() if self.recorder else None,
            "last_recording": self.last_recording,
            "range_map": self.range_map,
            "range_status": self.range_status,
            "robot_control": {
                **self.controller.capabilities(),
                "countdown_remaining_s": (max(0.0, (self.countdown_end_ns - mono_ns()) / 1e9)
                                          if (self.countdown_end_ns and self.sm.state == ScanState.SCAN_READY) else None),
                "plan": ({k: v for k, v in self.robot_plan.items() if k != "expected_end_ns"}
                         | {"remaining_s": max(0.0, (self.robot_plan["expected_end_ns"] - mono_ns()) / 1e9)})
                if self.robot_plan else None,
                "step_calibration": self.step_calibration,
            },
            "capabilities": [{"feature": f, "status": st, "note": n} for f, st, n in CAPABILITIES],
            "diagnostics": self.diagnostics(),
            "loaded_scan": self.loaded_scan["result"] if self.loaded_scan else None,
            "last_saved_scan": self.last_saved_scan,
            "scan_finished": self.sm.state in FINISHED,
        }

    def diagnostics(self) -> dict:
        """Localization diagnostics for the dashboard / scan result. Values that are not measured are None."""
        est, res = self.estimator, self.last_result
        st = est.stats() if est is not None else None
        deg = (lambda r: math.degrees(r) if r is not None else None)
        lc = res.loop_closure if res is not None else None
        corr = st["loop_correction"] if st else None
        threshold = None
        if est is not None:
            threshold = (est.sp.loop_check_after_deg if isinstance(est, StepwiseRotationEstimator)
                         else est.p.loop_check_after_deg)
        raw = res.yaw_raw_rad if res is not None else None
        max_raw = None
        if self.sm.session is not None:
            max_raw = max(abs(math.degrees(self.sm.session.yaw_max)), abs(math.degrees(self.sm.session.yaw_min)))
        if lc:
            detection = "detected"
        elif est is None or not est.keyframes:
            detection = None
        elif max_raw is not None and threshold is not None and max_raw >= threshold:
            detection = "searching (no verified match yet)"
        else:
            detection = f"not checked yet (rotation < {threshold:.0f} deg)" if threshold else None
        if corr:
            correction = "applied"
        elif lc:
            correction = "not applied (detection only)"
        else:
            correction = None
        cam = self.camera
        lm = self.landmarks.summaries()
        rm = self.loaded_scan["result"].get("range_map") if self.loaded_scan else self.range_map
        pano = self.panorama.alignment_summary() if self.panorama is not None else None
        return {
            "yaw_raw_deg": deg(raw),
            "yaw_corrected_deg": deg(res.yaw_rad) if (res is not None and corr) else None,
            "yaw_correction_deg": (deg(res.yaw_rad - raw) if (res is not None and corr and raw is not None
                                                               and res.yaw_rad is not None) else None),
            "stationary": self.drift.summary(),
            "keyframes": st["keyframes"] if st else None,
            "keyframes_created": st["keyframes_created"] if st else None,
            "reobserved_keyframes": st["reobserved_keyframes"] if st else None,
            "reobservations": st["reobservations"] if st else None,
            "reobserve_rejected": st["reobserve_rejected_yaw_disagree"] if st else None,
            "landmarks": len(lm),
            "reobserved_landmarks": sum(1 for l in lm if (l.get("visits") or 0) >= 2),
            "loop": {
                "detection": detection,
                "correction": correction,
                "closure_error_deg": (lc or {}).get("closure_error_deg"),
                "scale_measured_over_true": ((corr or {}).get("scale_measured_over_true")
                                             or (lc or {}).get("scale_measured_over_true")),
                "implied_hfov_deg": (lc or {}).get("implied_hfov_deg"),
                "method": (corr or {}).get("method"),
            },
            "panorama": pano,
            "panorama_skipped_translation": self.pano_skipped_translation,
            "motion": self.motion.summary(),
            "ultrasonic": (rm or {}).get("quality"),
            "intrinsics": {
                "source": cam.source if cam else None,
                "hfov_deg": math.degrees(cam.hfov_rad) if cam else None,
                "panorama_projection": (self.panorama.camera.source if self.panorama is not None else None),
                "yaw_scale": (None if cam is None
                              else "synthetic (exact by construction)" if cam.source == "synthetic"
                              else "calibrated" if cam.is_metric
                              else "UNVERIFIED (assumed HFOV - yaw magnitude scales with the focal-length error)"),
            },
        }

    def history_since(self, seq: int = 0, limit: int = 600) -> list[dict]:
        items = [h for h in list(self.history) if h["seq"] > seq]
        return items[-limit:]

    def recordings(self) -> list[dict]:
        return list_recordings(self.s.recordings_dir)

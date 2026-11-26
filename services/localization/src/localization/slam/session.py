"""One SLAM run: frame source -> stella_vslam engine -> state for the viewer + files under data/outputs/slam/<run_id>/.

Only values reported by the engine are stored. The verdict (`outcome`) is derived from engine-reported tracking
states with fixed rules (see `_outcome`) so a failed run is never presented as a success.
"""

from __future__ import annotations

import base64
import json
import threading
import time
import traceback
from collections import Counter, deque
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from localization.common import utc_iso, wall_time, write_json
from localization.slam import configs, frames
from localization.slam.client import EngineError, SlamEngineClient
from localization.slam.evaluation import ate, poses_to_tum_rows, read_tum_trajectory, write_tum

ENGINE_NAME = "stella_vslam"
SCALE_NOTE = ("Monocular SLAM: map units are arbitrary (scale is set at initialisation and may drift). "
              "Positions are NOT metres.")


@dataclass
class RunOptions:
    source: str  # tum:<dir> | recording:<name> | live
    speed: float = 1.0  # replay speed (<= 0: as fast as the engine accepts). Ignored for live
    max_frames: int | None = None
    snapshot_every: int = 15
    annotated_every: int = 1
    loop_detector: bool = True
    hfov_deg: float | None = None  # override of the assumed HFOV (MechDog, when not calibrated)
    config_overrides: dict | None = None  # {"Section.key": value} for stella_vslam (experiments)
    calibration_file: str | None = None  # explicit CameraCalibration file (MechDog); default: settings' file
    label: str | None = None  # free experiment label stored in run.json (e.g. "B/calibrated/default")
    map_in: str | None = None  # file name in data/slam_maps (engine: /maps/<name>) to load -> relocalisation mode
    map_out: str | None = None  # file name in data/slam_maps to save the final map to
    mapping: bool = True  # False: localisation only (the loaded map is not extended)
    max_fps: float | None = None  # live: cap the engine input rate (newest frame once per period)
    triggered: bool = False  # live: one frame per LiveFeed.trigger() (robot sonar telemetry), overrides max_fps
    start_frame: int = 1  # recordings: skip frames before this seq (frame numbers and timestamps are kept)


class Rate:
    def __init__(self, window_s: float = 3.0):
        self.window = window_s
        self.t: deque[float] = deque()

    def tick(self) -> None:
        now = time.monotonic()
        self.t.append(now)
        while self.t and now - self.t[0] > self.window:
            self.t.popleft()

    def rate(self) -> float | None:
        if len(self.t) < 2:
            return None
        span = self.t[-1] - self.t[0]
        return (len(self.t) - 1) / span if span > 0 else None


BASELINE_RATIO_MIN = 0.05


def map_geometry(snapshot: dict | None) -> dict | None:
    """Sanity check derived from the engine's own map (no new data is created):
    baseline_ratio = spread of keyframe centres (norm of the per-axis range) / median distance of map points from
    the first keyframe. Monocular initialisation needs real camera translation; a static or purely rotating camera
    can still yield a "Tracking" state from noise, with keyframes that are almost on top of each other."""
    if not snapshot or len(snapshot.get("keyframes") or []) < 2 or not (snapshot.get("landmarks") or {}).get("count"):
        return None
    kfs = sorted(snapshot["keyframes"], key=lambda k: k["id"])
    C = np.array([[k["pose_wc"][3], k["pose_wc"][7], k["pose_wc"][11]] for k in kfs])
    X = np.array(snapshot["landmarks"]["xyz"], dtype=float).reshape(-1, 3)
    depth = float(np.median(np.linalg.norm(X - C[0], axis=1)))
    spread = float(np.linalg.norm(np.ptp(C, axis=0)))
    return {"keyframe_spread": spread, "median_point_depth": depth,
            "baseline_ratio": spread / depth if depth > 0 else None, "baseline_ratio_min": BASELINE_RATIO_MIN}


def _outcome(counts: Counter, frames_after_init: int, tracked_after_init: int, map_resets: int,
             final_kf: int, final_lm: int, geometry: dict | None = None) -> dict:
    """Fixed rules, from engine-reported states only.
    tracking_ratio_after_init = Tracking frames / frames since the first successful initialisation
    tracked_fraction_total    = Tracking frames / all frames
    OK      : ratio_after_init >= 0.9, tracked_fraction_total >= 0.8, no map reset, non-empty map,
              baseline_ratio >= BASELINE_RATIO_MIN
    SUSPECT : the engine tracks, but keyframes barely moved relative to scene depth (likely degenerate init:
              static / rotation-only input). The map geometry is not trustworthy.
    PARTIAL : initialised and non-empty map, but tracking criteria not met
    FAILED  : never initialised, or the map at the end is empty"""
    total = sum(counts.values())
    tracked = counts.get("Tracking", 0)
    if tracked == 0:
        return {"label": "FAILED", "reason": "SLAM never initialised (no frame in Tracking state)",
                "tracked_fraction_total": 0.0}
    ratio = tracked_after_init / frames_after_init if frames_after_init else 0.0
    frac = tracked / total if total else 0.0
    m = {"tracking_ratio_after_init": ratio, "tracked_fraction_total": frac}
    if final_kf == 0 or final_lm == 0:
        return {"label": "FAILED", "reason": f"final map is empty (map reset/discarded; tracked {frac:.0%} of frames)", **m}
    br = (geometry or {}).get("baseline_ratio")
    if br is not None:
        m["baseline_ratio"] = br
    if br is not None and br < BASELINE_RATIO_MIN:
        return {"label": "SUSPECT", "reason": f"keyframe baseline is only {br:.1%} of the median scene depth: likely degenerate "
                f"initialisation (little or no camera translation). Tracked {frac:.0%} of frames, but geometry is not trustworthy", **m}
    if ratio >= 0.9 and frac >= 0.8 and map_resets == 0:
        return {"label": "OK", "reason": f"tracked {frac:.0%} of all frames ({ratio:.0%} after initialisation), no map reset", **m}
    return {"label": "PARTIAL",
            "reason": f"tracked {frac:.0%} of all frames ({ratio:.0%} after initialisation), {map_resets} map reset(s)", **m}


class SlamRun:
    def __init__(self, settings, engine_address: str, opts: RunOptions):
        self.settings = settings
        self.engine_address = engine_address
        self.opts = opts
        self.run_id = "slam-" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()) + "-" + _safe(opts.source)[:72]
        self.out_dir = Path(settings.outputs_dir) / "slam" / self.run_id
        # reserve the directory atomically: several processes may start runs of the same source in the same second
        # (parallel experiment batches). A check-then-create race made two runs share one directory (README §16).
        self.out_dir.parent.mkdir(parents=True, exist_ok=True)
        n = 2
        while True:
            try:
                self.out_dir.mkdir()
                break
            except FileExistsError:
                self.out_dir = Path(settings.outputs_dir) / "slam" / f"{self.run_id}-{n}"
                n += 1
        self.run_id = self.out_dir.name
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.status = "created"  # created|connecting|running|finishing|finished|stopped|failed
        self.error: str | None = None
        self.source_info: frames.SourceInfo | None = None
        self.intrinsics: configs.Intrinsics | None = None
        self.engine_ready: dict | None = None
        self.started_wall = wall_time()
        self.ended_wall: float | None = None
        self.last_frame: dict | None = None
        self.state_counts: Counter = Counter()
        self.frames_sent = 0
        self.first_init_seq: int | None = None
        self.frames_after_init = 0
        self.tracked_after_init = 0
        self.map_epoch = 0
        self.trajectory: list[tuple[int, int, float, list[float]]] = []  # (epoch, seq, ts, pose_wc16)
        self.events: list[dict] = []
        self.map_snapshot: dict | None = None
        self.map_version = 0
        self.annotated_jpeg: bytes | None = None
        self.annotated_seq = 0
        self.input_rate = Rate()
        self.proc_rate = Rate()
        self.live: frames.LiveFeed | None = None
        self.timestamp_fixups = 0
        self.engine_ms: deque[float] = deque(maxlen=300)
        self.done_msg: dict | None = None
        self.evaluation: dict | None = None
        self.geometry: dict | None = None
        self.summary: dict | None = None
        self._frames_fh = None
        self._events_fh = None
        self._maphist_fh = None
        self.loaded_map_meta: dict | None = None  # sidecar of a loaded map (who built it, was it a valid map)
        # Optional consumers of every engine frame (e.g. nav: NavigationFoundation.feed_slam_frame). Called on the
        # reader thread with a copy of the frame + "epoch" and "pc_receive_wall"; must return quickly. Exceptions
        # are counted, never propagated into the SLAM session.
        self.frame_listeners: list = []
        self.frame_listener_errors = 0
        # Optional consumers of every INPUT frame (frames.SlamFrame: seq, timestamp_s, JPEG bytes) right before it is
        # sent to the engine, called with (frame, pc_receive_wall). The engine's frame message carries the same seq, so
        # a consumer can pair its own result for this image with the SLAM pose of the same image (apriltag/live.py).
        # Must return quickly; exceptions are counted, never propagated.
        self.input_listeners: list = []
        self.input_listener_errors = 0

    # ------------------------------------------------------------------ engine messages (reader thread)
    def _on_message(self, msg: dict) -> None:
        t = msg.get("type")
        with self._lock:
            if t == "frame":
                self._on_frame(msg)
            elif t == "event":
                ev = dict(msg)
                ev["wall_utc"] = utc_iso(wall_time())
                if ev.get("kind") == "map_reset":
                    self.map_epoch += 1
                self.events.append(ev)
                if self._events_fh:
                    self._events_fh.write(json.dumps(ev) + "\n")
            elif t == "map":
                if self._maphist_fh:
                    g = map_geometry(msg)
                    self._maphist_fh.write(json.dumps({
                        "seq": msg.get("seq"), "epoch": self.map_epoch, "final": bool(msg.get("final")),
                        "n_kf": len(msg.get("keyframes") or []), "n_lm": (msg.get("landmarks") or {}).get("count", 0),
                        "geometry": g}) + "\n")
                self.map_snapshot = msg
                self.map_version += 1
                self.geometry = map_geometry(msg)
            elif t == "annotated":
                try:
                    self.annotated_jpeg = base64.b64decode(msg.get("jpeg_b64", ""))
                    self.annotated_seq = int(msg.get("seq", 0))
                except ValueError:
                    pass

    def _on_frame(self, msg: dict) -> None:
        self.proc_rate.tick()
        self.last_frame = msg
        st = msg.get("state", "Unknown")
        if msg.get("decode_error"):
            st = "DecodeError"
        self.state_counts[st] += 1
        if st == "Tracking" and self.first_init_seq is None:
            self.first_init_seq = int(msg["seq"])
        if self.first_init_seq is not None:
            self.frames_after_init += 1
            if st == "Tracking":
                self.tracked_after_init += 1
        if msg.get("engine_ms") is not None:
            self.engine_ms.append(float(msg["engine_ms"]))
        if msg.get("pose_wc"):
            self.trajectory.append((self.map_epoch, int(msg["seq"]), float(msg["ts"]), msg["pose_wc"]))
        if self._frames_fh:
            self._frames_fh.write(json.dumps(msg) + "\n")
        for cb in self.frame_listeners:
            try:
                cb(dict(msg, epoch=self.map_epoch, pc_receive_wall=wall_time()))
            except Exception:  # noqa: BLE001 - a consumer bug must not stop SLAM
                self.frame_listener_errors += 1

    # ------------------------------------------------------------------ control
    def start(self) -> None:
        self._thread = threading.Thread(target=self._run_safe, name="slam-run", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def join(self, timeout: float | None = None) -> None:
        if self._thread:
            self._thread.join(timeout)

    @property
    def active(self) -> bool:
        return self.status in ("created", "connecting", "running", "finishing")

    # ------------------------------------------------------------------ run
    def _prepare_source(self):
        spec = self.opts.source
        d = Path(self.settings.data_dir)
        if spec.startswith(frames.TUM_PREFIX):
            root = d / "datasets" / spec[len(frames.TUM_PREFIX):]
            info = frames.tum_source_info(root)
            derived = root / "derived.json"
            cam_name = json.loads(derived.read_text(encoding="utf-8"))["source"] if derived.is_file() else root.name
            intr = configs.tum_intrinsics(cam_name, info.nominal_fps or 30.0, width=info.image_size[0])
            it = frames.iter_tum(root)
        elif spec.startswith(frames.RECORDING_PREFIX):
            root = d / "recordings" / spec[len(frames.RECORDING_PREFIX):]
            info = frames.recording_source_info(root)
            intr = self._mechdog_intrinsics(info.image_size or (320, 240), info.nominal_fps or 8.0)
            it = frames.iter_recording(root)
            if self.opts.start_frame > 1:
                it = (f for f in it if f.seq >= self.opts.start_frame)
        elif spec == frames.LIVE:
            info = frames.SourceInfo(spec=spec, kind="mechdog_live", path=self.settings.camera_url,
                                     timestamp_source="PC receive time (monotonic) of this process",
                                     nominal_fps=None, total_frames=None, image_size=(320, 240),
                                     notes=["read-only MJPEG; newest frame only, older frames dropped when busy"])
            intr = self._mechdog_intrinsics((320, 240), 8.0)
            self.live = frames.LiveFeed(self.settings.camera_backend, self.settings.robot_id, self.settings.camera_url,
                                        max_fps=self.opts.max_fps, triggered=self.opts.triggered)
            it = None
        else:
            raise ValueError(f"unknown source {spec!r}")
        if spec.startswith((frames.TUM_PREFIX, frames.RECORDING_PREFIX)) and not root.is_dir():
            raise FileNotFoundError(str(root))
        return info, intr, it

    def _mechdog_intrinsics(self, size: tuple[int, int], fps: float) -> configs.Intrinsics:
        from localization.calibration.model import CameraModel

        calib = Path(self.opts.calibration_file) if self.opts.calibration_file else self.settings.resolved_calibration_file()
        if self.opts.calibration_file and self.opts.hfov_deg is not None:
            raise ValueError("calibration_file and hfov_deg are mutually exclusive")
        if calib is not None and not Path(calib).is_file():
            raise FileNotFoundError(f"calibration file not found: {calib}")
        if calib is not None and self.opts.hfov_deg is None:
            model = CameraModel.load(calib).scaled_to(*size)
        else:
            model = CameraModel.assumed(size[0], size[1], self.opts.hfov_deg or self.settings.assumed_hfov_deg)
        return configs.from_camera_model(model, fps)

    def _run_safe(self) -> None:
        try:
            self._run()
        except Exception as exc:  # reported, never hidden
            with self._lock:
                self.status = "failed"
                self.error = f"{type(exc).__name__}: {exc}"
            traceback.print_exc()
        finally:
            self.ended_wall = wall_time()
            try:
                self._save()
            except Exception:
                traceback.print_exc()
            for fh in (self._frames_fh, self._events_fh, self._maphist_fh):
                if fh:
                    fh.close()

    def _run(self) -> None:
        self.status = "connecting"
        info, intr, it = self._prepare_source()
        self.source_info, self.intrinsics = info, intr
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self._frames_fh = (self.out_dir / "frames.jsonl").open("w", encoding="utf-8")
        self._events_fh = (self.out_dir / "events.jsonl").open("w", encoding="utf-8")
        self._maphist_fh = (self.out_dir / "map_history.jsonl").open("w", encoding="utf-8")
        if self.opts.map_in:
            from localization.slam.validity import read_map_sidecar

            self.loaded_map_meta = read_map_sidecar(Path(self.settings.data_dir) / "slam_maps" / self.opts.map_in)
        cfg_yaml = configs.build_config_yaml(intr, self.opts.config_overrides)
        (self.out_dir / "engine_config.yaml").write_text(cfg_yaml, encoding="utf-8")

        client = SlamEngineClient(self.engine_address, self._on_message)
        try:
            self.engine_ready = client.hello(cfg_yaml, self.run_id, snapshot_every=self.opts.snapshot_every,
                                             annotated_every=self.opts.annotated_every,
                                             loop_detector=self.opts.loop_detector,
                                             map_in=_engine_map_path(self.opts.map_in),
                                             map_out=_engine_map_path(self.opts.map_out), mapping=self.opts.mapping)
            self.status = "running"
            if self.live is not None:
                self.live.start()
                source_iter = self.live.frames(self._stop)
            else:
                source_iter = frames.paced(it, self.opts.speed, self._stop)
            for f in source_iter:
                if self._stop.is_set():
                    break
                self.input_rate.tick()
                for cb in self.input_listeners:
                    try:
                        cb(f, wall_time())
                    except Exception:  # noqa: BLE001 - a consumer bug must not stop SLAM
                        self.input_listener_errors += 1
                client.process(f.timestamp_s, f.seq, f.image_bytes)
                self.frames_sent += 1
                if self.opts.max_frames and self.frames_sent >= self.opts.max_frames:
                    break
            if self.live is not None:
                self.live.stop()
                self.timestamp_fixups = self.live.fix.fixups
            self.status = "finishing"
            self.done_msg = client.finish()
            self.status = "stopped" if self._stop.is_set() else "finished"
        except EngineError as exc:
            self.status = "failed"
            self.error = str(exc)
        finally:
            if self.live is not None:
                self.live.stop()
            client.close()

    # ------------------------------------------------------------------ views
    def status_dict(self) -> dict:
        with self._lock:
            lf = self.last_frame or {}
            eng = list(self.engine_ms)
            counters = lf.get("counters") or {}
            d = {
                "run_id": self.run_id,
                "engine": ENGINE_NAME,
                "engine_address": self.engine_address,
                "status": self.status,
                "error": self.error,
                "source": self.source_info.to_dict() if self.source_info else {"spec": self.opts.source},
                "intrinsics": self.intrinsics.to_dict() if self.intrinsics else None,
                "scale_note": SCALE_NOTE,
                "tracking_state": lf.get("state", "NotStarted") if not lf.get("decode_error") else "DecodeError",
                "last_seq": lf.get("seq"),
                "current_pose_wc": lf.get("pose_wc"),
                # pose of the most recent frame the engine tracked (shown dashed while Lost; never extrapolated)
                "last_tracked_pose_wc": self.trajectory[-1][3] if self.trajectory and self.trajectory[-1][0] == self.map_epoch else None,
                "last_tracked_seq": self.trajectory[-1][1] if self.trajectory else None,
                "num_keypoints": lf.get("num_keypoints"),
                "num_tracked_landmarks": lf.get("num_tracked_landmarks"),
                "num_keyframes": lf.get("num_keyframes"),
                "num_landmarks": lf.get("num_landmarks"),
                "loop_ba_running": lf.get("loop_ba_running"),
                "map_resets": counters.get("map_resets", 0),
                "relocalizations": counters.get("relocalizations", 0),
                "loop_closures": counters.get("loop_closures", 0),
                "loop_detector_enabled": (self.engine_ready or {}).get("loop_detector"),
                "frames_sent": self.frames_sent,
                "state_counts": dict(self.state_counts),
                "first_init_seq": self.first_init_seq,
                "input_fps": self.input_rate.rate(),
                "processing_fps": self.proc_rate.rate(),
                "camera_receive_fps": self.live.receive_fps() if self.live else None,
                "live_dropped_frames": self.live.dropped if self.live else None,
                "live_received_frames": self.live.received if self.live else None,
                "live_max_fps": self.opts.max_fps,
                "live_triggered": self.opts.triggered,
                "live_missed_triggers": self.live.missed_triggers if self.live else None,
                "engine_ms_median": float(np.median(eng)) if eng else None,
                "map_version": self.map_version,
                "map_epoch": self.map_epoch,
                "annotated_seq": self.annotated_seq,
                "events_tail": self.events[-12:],
                "outcome": _outcome(self.state_counts, self.frames_after_init, self.tracked_after_init,
                                    counters.get("map_resets", 0), lf.get("num_keyframes") or 0,
                                    lf.get("num_landmarks") or 0, self.geometry) if lf else None,
                "map_geometry": self.geometry,
                "map_validity": _validity_now(lf, self.geometry, self.loaded_map_meta, self.map_epoch),
                "out_dir": str(self.out_dir),
            }
        return d

    def map_dict(self) -> dict:
        with self._lock:
            traj = [[seq, ts, p[3], p[7], p[11]] for (ep, seq, ts, p) in self.trajectory if ep == self.map_epoch]
            return {"run_id": self.run_id, "map_version": self.map_version, "map_epoch": self.map_epoch,
                    "scale_note": SCALE_NOTE, "snapshot": self.map_snapshot, "trajectory": traj,
                    "current_pose_wc": (self.last_frame or {}).get("pose_wc")}

    # ------------------------------------------------------------------ outputs
    def _save(self) -> None:
        if not self.out_dir.exists():
            return
        final_map = self.map_snapshot if (self.map_snapshot or {}).get("final") else None
        if self.map_snapshot:
            write_json(self.out_dir / "map_final.json" if final_map else self.out_dir / "map_last.json", self.map_snapshot)
        epoch_traj = [(ts, p) for (ep, _, ts, p) in self.trajectory if ep == self.map_epoch]
        if epoch_traj:
            write_tum(self.out_dir / "frame_trajectory_online.txt", poses_to_tum_rows(epoch_traj))
        kf_rows = None
        if final_map and final_map.get("keyframes"):
            kfs = sorted(final_map["keyframes"], key=lambda k: k["ts"])
            kf_rows = poses_to_tum_rows([(k["ts"], k["pose_wc"]) for k in kfs])
            write_tum(self.out_dir / "keyframe_trajectory_final.txt", kf_rows)
        if self.source_info and self.source_info.ground_truth:
            gt = read_tum_trajectory(Path(self.source_info.ground_truth))
            self.evaluation = {"ground_truth": self.source_info.ground_truth}
            if kf_rows is not None:
                self.evaluation["keyframes_final"] = ate(kf_rows, gt)
            if epoch_traj:
                self.evaluation["frames_online"] = ate(poses_to_tum_rows(epoch_traj), gt)
        st = self.status_dict()
        st.pop("events_tail", None)
        self.summary = {
            **st,
            "format": "dogistics-slam-run.v1",
            "label": self.opts.label,
            "start_frame": self.opts.start_frame,
            "map_reuse": {"map_in": self.opts.map_in, "map_out": self.opts.map_out, "mapping": self.opts.mapping,
                          "engine_ready": self.engine_ready} if (self.opts.map_in or self.opts.map_out) else None,
            "config_overrides": self.opts.config_overrides,
            "started_utc": utc_iso(self.started_wall),
            "ended_utc": utc_iso(self.ended_wall),
            "final_map": {"keyframes": len(final_map["keyframes"]), "landmarks": final_map["landmarks"]["count"]}
            if final_map else None,
            "done": self.done_msg,
            "events": Counter(e.get("kind") for e in self.events),
            "evaluation": self.evaluation,
            "frame_trajectory_note": "frame poses are the online tracking estimates (before later BA / loop correction); "
                                     "keyframe_trajectory_final.txt holds the optimised keyframe poses of the final map",
        }
        write_json(self.out_dir / "run.json", self.summary)
        if self.opts.map_out and (self.done_msg or {}).get("map_saved"):
            from localization.slam.validity import write_map_sidecar

            write_map_sidecar(Path(self.settings.data_dir) / "slam_maps" / self.opts.map_out, self.summary)


def _validity_now(last_frame: dict | None, geometry: dict | None, loaded: dict | None, epoch: int) -> dict:
    """Own map validity, separate from the engine's tracking state (README §18)."""
    from localization.slam.validity import frame_validity

    st = (last_frame or {}).get("state")
    v, why = frame_validity(st, geometry, (last_frame or {}).get("num_keyframes"), loaded_valid=(loaded or {}).get("valid") if epoch == 0 else None)
    return {"state": v, "reason": why, "engine_state": st}


def _engine_map_path(name: str | None) -> str | None:
    """Map files live in data/slam_maps on the host, mounted at /maps in the engine container."""
    if not name:
        return None
    if "/" in name or "\\" in name or ".." in name:
        raise ValueError("map name must be a plain file name in data/slam_maps")
    return f"/maps/{name}"


def _safe(s: str) -> str:
    return "".join(c if c.isalnum() or c in "-_" else "_" for c in s)

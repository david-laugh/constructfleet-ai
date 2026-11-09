"""360-degree in-place scan state machine.

    IDLE -> CAMERA_READY -> SCAN_READY -> ROTATING -> FRAME_CAPTURE -> ORIENTATION_UPDATE
                                              ^                                 |
                                              +---------- (not complete) -------+
                                                                                 v
                                                             SCAN_COMPLETE -> VISUALIZATION
    any scanning state --(abort / camera lost / tracking lost timeout / source ended)--> SAFE_STOP
    unexpected exception --> ERROR
    ROTATING <-> PAUSED (operator)

Scan mode `external_rotation` (the only one enabled now): the robot is rotated by the operator or the
input is a replayed recording. ROTATING means "waiting for rotation"; FRAME_CAPTURE / ORIENTATION_UPDATE
are per-frame phases. In a future `commanded_stepwise` mode ROTATING = turn command executing, then the
robot stands still for FRAME_CAPTURE before the next step.

Completion: swept yaw >= 360 deg, or loop closure with the start view detected and coverage 100 %.
"""

from __future__ import annotations

import math
import threading
import uuid
from dataclasses import dataclass, field
from enum import Enum

from localization.common import utc_iso, wall_time


class ScanState(str, Enum):
    IDLE = "IDLE"
    CAMERA_READY = "CAMERA_READY"
    SCAN_READY = "SCAN_READY"
    ROTATING = "ROTATING"
    FRAME_CAPTURE = "FRAME_CAPTURE"
    ORIENTATION_UPDATE = "ORIENTATION_UPDATE"
    PAUSED = "PAUSED"
    SCAN_COMPLETE = "SCAN_COMPLETE"
    VISUALIZATION = "VISUALIZATION"
    SAFE_STOP = "SAFE_STOP"
    ERROR = "ERROR"


SCANNING = {ScanState.SCAN_READY, ScanState.ROTATING, ScanState.FRAME_CAPTURE,
            ScanState.ORIENTATION_UPDATE, ScanState.PAUSED}
FINISHED = {ScanState.SCAN_COMPLETE, ScanState.VISUALIZATION, ScanState.SAFE_STOP, ScanState.ERROR}


class ScanError(RuntimeError):
    pass


@dataclass
class ScanSession:
    scan_id: str
    robot_id: str
    mode: str
    source_kind: str
    start_wall_s: float
    end_wall_s: float | None = None
    yaw_min: float = 0.0
    yaw_max: float = 0.0
    last_yaw: float | None = None
    frames: int = 0
    tracked_frames: int = 0
    lost_frames: int = 0
    moving_frames: int = 0  # stepwise mode: frames taken while the robot stepped (not estimated)
    lost_since_ns: int | None = None
    stop_reason: str | None = None
    loop_closure: dict | None = None
    commands: list = field(default_factory=list)
    # False when yaw magnitude is not trustworthy (assumed intrinsics in a commanded robot scan):
    # then only re-seeing the start view (loop closure) completes the scan, not "measured >= 360 deg".
    sweep_completes: bool = True  # RotationCommandRecord dicts (none in external mode)

    @property
    def swept_deg(self) -> float:
        return math.degrees(self.yaw_max - self.yaw_min)


class ScanStateMachine:
    def __init__(self, robot_id: str, lost_timeout_s: float = 10.0, target_deg: float = 360.0):
        self.robot_id = robot_id
        self.lost_timeout_ns = int(lost_timeout_s * 1e9)
        self.target_deg = target_deg
        self.state = ScanState.IDLE
        self.phase: str | None = None
        self.session: ScanSession | None = None
        self.events: list[dict] = []
        self.lock = threading.RLock()

    # ------------------------------------------------------------------ util
    def _go(self, new: ScanState, reason: str | None = None) -> None:
        if new != self.state:
            self.events.append({"t": utc_iso(wall_time()), "from": self.state.value, "to": new.value,
                                "reason": reason})
            self.events = self.events[-200:]
            self.state = new
            self.phase = None

    @property
    def scanning(self) -> bool:
        return self.state in SCANNING

    # ---------------------------------------------------------------- inputs
    def on_camera(self, ready: bool) -> None:
        with self.lock:
            if ready and self.state == ScanState.IDLE:
                self._go(ScanState.CAMERA_READY, "camera frames received")
            elif not ready:
                if self.scanning:
                    self.safe_stop("camera_disconnected")
                elif self.state == ScanState.CAMERA_READY:
                    self._go(ScanState.IDLE, "camera not delivering frames")

    def start(self, mode: str, source_kind: str) -> ScanSession:
        with self.lock:
            if self.state != ScanState.CAMERA_READY and self.state not in FINISHED:
                raise ScanError(f"cannot start scan in state {self.state.value} (camera must be ready)")
            if self.state in FINISHED:
                self._go(ScanState.CAMERA_READY, "reset after previous scan")
            sid = f"scan-{utc_iso(wall_time()).replace(':', '').replace('-', '').replace('.', '')}-{uuid.uuid4().hex[:4]}"
            self.session = ScanSession(sid, self.robot_id, mode, source_kind, wall_time())
            self._go(ScanState.SCAN_READY, f"scan {sid} started ({mode})")
            return self.session

    def begin_rotation(self) -> None:
        with self.lock:
            if self.state == ScanState.SCAN_READY:
                self._go(ScanState.ROTATING, "waiting for rotation" if self.session.mode == "external_rotation"
                         else "rotation command issued")

    def pause(self) -> None:
        with self.lock:
            if self.state in (ScanState.ROTATING, ScanState.FRAME_CAPTURE, ScanState.ORIENTATION_UPDATE):
                self._go(ScanState.PAUSED, "operator pause")
            else:
                raise ScanError(f"cannot pause in state {self.state.value}")

    def resume(self) -> None:
        with self.lock:
            if self.state != ScanState.PAUSED:
                raise ScanError(f"cannot resume in state {self.state.value}")
            self._go(ScanState.ROTATING, "operator resume")

    def safe_stop(self, reason: str) -> None:
        with self.lock:
            if self.scanning:
                if self.session:
                    self.session.stop_reason = reason
                    self.session.end_wall_s = wall_time()
                self._go(ScanState.SAFE_STOP, reason)

    def error(self, reason: str) -> None:
        with self.lock:
            if self.session and self.session.end_wall_s is None:
                self.session.end_wall_s = wall_time()
                self.session.stop_reason = reason
            self._go(ScanState.ERROR, reason)

    def reset(self, camera_ready: bool) -> None:
        with self.lock:
            if self.scanning:
                raise ScanError("abort the running scan first")
            self.session = None
            self._go(ScanState.CAMERA_READY if camera_ready else ScanState.IDLE, "reset")

    def on_frame(self, yaw: float | None, status: str, t_ns: int, coverage_percent: float,
                 loop_closure: dict | None, moving: bool = False) -> bool:
        """Advance the per-frame phases. Returns True if the frame should be integrated into the scan."""
        with self.lock:
            if self.state != ScanState.ROTATING:
                return False
            s = self.session
            self._go_phase(ScanState.FRAME_CAPTURE)
            s.frames += 1
            if moving:
                s.moving_frames += 1
                self._go_phase(ScanState.ROTATING)
                return False
            if yaw is None or status == "lost":
                s.lost_frames += 1
                if s.lost_since_ns is None:
                    s.lost_since_ns = t_ns
                # commanded_stepwise: the robot runs open-loop and cannot be stopped once unplugged, so a
                # tracking loss does not end the scan; it ends with the robot plan (lost frames are counted).
                if s.mode != "commanded_stepwise" and t_ns - s.lost_since_ns > self.lost_timeout_ns:
                    self.safe_stop("tracking_lost_timeout")
                    return False
                self._go_phase(ScanState.ROTATING)
                return False
            s.lost_since_ns = None
            s.tracked_frames += 1
            self._go_phase(ScanState.ORIENTATION_UPDATE)
            s.last_yaw = yaw
            s.yaw_min = min(s.yaw_min, yaw)
            s.yaw_max = max(s.yaw_max, yaw)
            if loop_closure:
                s.loop_closure = loop_closure  # updated while overshoot pairs accumulate
            return True

    def after_integration(self, coverage_percent: float) -> bool:
        """Call after the frame was integrated. Returns True when the scan just completed."""
        with self.lock:
            if self.state != ScanState.ORIENTATION_UPDATE:
                return False
            s = self.session
            done_sweep = s.sweep_completes and s.swept_deg >= self.target_deg
            # uncalibrated robot scan: keep going after the start view is seen again (overshoot pairs refine
            # the scale); it ends with the robot plan (commanded_steps_finished)
            done_loop = s.sweep_completes and bool(s.loop_closure) and coverage_percent >= 99.9
            if done_sweep or done_loop:
                s.end_wall_s = wall_time()
                s.stop_reason = "swept_360" if done_sweep else "loop_closure_full_coverage"
                self.phase = None
                self._go(ScanState.SCAN_COMPLETE, s.stop_reason)
                return True
            self._go_phase(ScanState.ROTATING)
            return False

    def finish(self, reason: str) -> None:
        """End a scan that did not reach 360 deg but ended as planned (e.g. commanded steps finished)."""
        with self.lock:
            if self.scanning:
                s = self.session
                s.end_wall_s = wall_time()
                s.stop_reason = reason
                self._go(ScanState.SCAN_COMPLETE, reason)

    def visualization_ready(self) -> None:
        with self.lock:
            if self.state == ScanState.SCAN_COMPLETE:
                self._go(ScanState.VISUALIZATION, "panorama and results rendered")

    def _go_phase(self, st: ScanState) -> None:
        # per-frame phases change every frame; they are not written into the event log
        self.phase = st.value
        self.state = st

    def progress(self) -> float:
        s = self.session
        return min(1.0, s.swept_deg / self.target_deg) if s else 0.0

    def snapshot(self) -> dict:
        with self.lock:
            s = self.session
            return {
                "state": self.state.value,
                "phase": self.phase,
                "scan_id": s.scan_id if s else None,
                "mode": s.mode if s else None,
                "source_kind": s.source_kind if s else None,
                "start_utc": utc_iso(s.start_wall_s) if s else None,
                "end_utc": utc_iso(s.end_wall_s) if s else None,
                "swept_deg": s.swept_deg if s else None,
                "progress": self.progress(),
                "frames": s.frames if s else 0,
                "tracked_frames": s.tracked_frames if s else 0,
                "lost_frames": s.lost_frames if s else 0,
                "moving_frames": s.moving_frames if s else 0,
                "stop_reason": s.stop_reason if s else None,
                "loop_closure": s.loop_closure if s else None,
                "commands": s.commands if s else [],
                "events": self.events[-15:],
            }

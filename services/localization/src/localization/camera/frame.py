"""Frame container and common frame-source utilities."""

from __future__ import annotations

import threading
from collections import deque
from dataclasses import dataclass
from typing import Callable

import numpy as np

from localization.common import mono_ns


@dataclass
class Frame:
    seq: int
    image: np.ndarray  # BGR uint8
    robot_id: str
    source_kind: str  # live_camera | replay:real_camera | replay:synthetic | replay:video_file
    recv_wall_s: float  # PC receive time (epoch s). For replay: the original receive time of the recording
    recv_mono_ns: int  # monotonic receive time (ns). For replay: the original value of the recording
    emit_mono_ns: int  # monotonic time at which the source handed the frame to the pipeline (this process)
    jpeg: bytes | None = None  # original JPEG bytes, if the source delivered JPEG
    # The ESP32 camera does not expose a sensor exposure timestamp. capture_timestamp is therefore
    # always None for MechDog frames; it is never synthesised from the receive time.
    capture_timestamp_s: float | None = None
    # Raw `X-Timestamp` multipart header (board uptime). In the MJPEG stream it has 1 s resolution.
    board_timestamp_s: float | None = None
    # Ground truth yaw, only for synthetic (simulation) recordings.
    gt_yaw_rad: float | None = None
    # True for the first frame after a (re)connect / replay restart: trackers must not match across it.
    discontinuity: bool = False

    @property
    def frame_id(self) -> str:
        return f"{self.robot_id}-frame-{self.seq:06d}"

    @property
    def width(self) -> int:
        return int(self.image.shape[1])

    @property
    def height(self) -> int:
        return int(self.image.shape[0])

    @property
    def is_synthetic(self) -> bool:
        return self.source_kind.endswith("synthetic")


FrameSink = Callable[[Frame], None]


class RateMeter:
    """Frames-per-second over a sliding time window, based on the monotonic clock."""

    def __init__(self, window_s: float = 3.0):
        self.window_ns = int(window_s * 1e9)
        self._t: deque[int] = deque()
        self._lock = threading.Lock()

    def tick(self, t_ns: int | None = None) -> None:
        t = mono_ns() if t_ns is None else t_ns
        with self._lock:
            self._t.append(t)
            while self._t and t - self._t[0] > self.window_ns:
                self._t.popleft()

    def rate(self) -> float | None:
        with self._lock:
            if len(self._t) < 2:
                return None
            # stale window -> no current rate
            if mono_ns() - self._t[-1] > self.window_ns:
                return 0.0
            span = (self._t[-1] - self._t[0]) / 1e9
            return (len(self._t) - 1) / span if span > 0 else None

    def reset(self) -> None:
        with self._lock:
            self._t.clear()


class FrameSource:
    """Base class. Subclasses run a background thread and call `sink(frame)` per frame."""

    kind = "base"

    def __init__(self, robot_id: str, sink: FrameSink):
        self.robot_id = robot_id
        self.sink = sink
        self.meter = RateMeter()
        self.state = "stopped"
        self.last_error: str | None = None
        self.frames_received = 0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name=f"{self.kind}-source", daemon=True)
        self._thread.start()

    def stop(self, timeout: float = 3.0) -> None:
        self._stop.set()
        self._interrupt()
        if self._thread:
            self._thread.join(timeout)
        self.state = "stopped"

    def pause(self) -> None:  # optional
        pass

    def resume(self) -> None:  # optional
        pass

    def _interrupt(self) -> None:  # unblock IO in subclasses
        pass

    def _run(self) -> None:  # pragma: no cover - abstract
        raise NotImplementedError

    def status(self) -> dict:
        return {
            "kind": self.kind,
            "state": self.state,
            "last_error": self.last_error,
            "frames_received": self.frames_received,
            "receive_fps": self.meter.rate(),
        }

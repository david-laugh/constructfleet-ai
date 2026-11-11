"""REPLAY input: plays a recording directory (see recorder.py) or a plain video file
through exactly the same pipeline as LIVE frames."""

from __future__ import annotations

import json
import threading
from pathlib import Path

import cv2
import numpy as np

from localization.camera.frame import Frame, FrameSink, FrameSource
from localization.camera.recorder import RECORDING_FORMAT
from localization.common import mono_ns, read_json, wall_time


class ReplaySource(FrameSource):
    kind = "replay"

    def __init__(self, robot_id: str, sink: FrameSink, path: Path, speed: float = 1.0, loop: bool = False):
        super().__init__(robot_id, sink)
        self.path = Path(path)
        self.speed = speed  # <= 0 : as fast as the pipeline accepts (no pacing)
        self.loop = loop
        self.position = 0
        self.loops_completed = 0
        self._resume = threading.Event()
        self._resume.set()
        self.meta: dict = {}
        self.index: list[dict] = []
        self.is_recording_dir = self.path.is_dir()
        if self.is_recording_dir:
            self.meta = read_json(self.path / "meta.json")
            if self.meta.get("format") != RECORDING_FORMAT:
                raise ValueError(f"unknown recording format: {self.meta.get('format')}")
            with (self.path / "frames.jsonl").open(encoding="utf-8") as fh:
                self.index = [json.loads(line) for line in fh if line.strip()]
            self.source_kind = "replay:" + self.meta.get("source_kind", "real_camera")
            self.total = len(self.index)
        elif self.path.is_file():
            cap = cv2.VideoCapture(str(self.path))
            if not cap.isOpened():
                raise ValueError(f"cannot open video file: {self.path}")
            self.total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) or None
            self.video_fps = cap.get(cv2.CAP_PROP_FPS) or 8.0
            cap.release()
            self.source_kind = "replay:video_file"
        else:
            raise FileNotFoundError(str(self.path))

    @property
    def is_synthetic(self) -> bool:
        return self.source_kind.endswith("synthetic")

    def pause(self) -> None:
        self._resume.clear()
        if self.state == "playing":
            self.state = "paused"

    def resume(self) -> None:
        self._resume.set()
        if self.state == "paused":
            self.state = "playing"

    def _interrupt(self) -> None:
        self._resume.set()

    def _wait_until(self, target_ns: int) -> None:
        while not self._stop.is_set():
            remaining = target_ns - mono_ns()
            if remaining <= 0:
                return
            self._stop.wait(min(remaining / 1e9, 0.05))

    def _iter_frames(self):
        """Yields (image, jpeg, rec) with rec = index record (or a minimal dict for video files)."""
        if self.is_recording_dir:
            for rec in self.index:
                data = (self.path / rec["file"]).read_bytes()
                img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                yield img, data, rec
        else:
            cap = cv2.VideoCapture(str(self.path))
            i = 0
            period_ns = int(1e9 / self.video_fps)
            try:
                while True:
                    ok, img = cap.read()
                    if not ok:
                        break
                    i += 1
                    yield img, None, {"seq": i, "recv_wall_s": None, "recv_mono_ns": i * period_ns}
            finally:
                cap.release()

    def _run(self) -> None:
        self.state = "playing"
        seq = 0
        try:
            while not self._stop.is_set():
                t0_play = None
                t0_rec = None
                self.position = 0
                first = True
                for img, data, rec in self._iter_frames():
                    if self._stop.is_set():
                        break
                    if not self._resume.is_set():
                        paused_at = mono_ns()
                        self._resume.wait()
                        if t0_play is not None:
                            t0_play += mono_ns() - paused_at
                    if img is None:
                        continue
                    rec_ns = int(rec.get("recv_mono_ns") or 0)
                    if self.speed > 0:
                        if t0_play is None:
                            t0_play, t0_rec = mono_ns(), rec_ns
                        else:
                            self._wait_until(t0_play + int((rec_ns - t0_rec) / self.speed))
                    seq += 1
                    self.position += 1
                    self.frames_received += 1
                    now = mono_ns()
                    self.meter.tick(now)
                    frame = Frame(
                        seq=seq, image=img, robot_id=self.robot_id, source_kind=self.source_kind,
                        recv_wall_s=rec.get("recv_wall_s") or wall_time(), recv_mono_ns=rec_ns or now,
                        emit_mono_ns=now, jpeg=data, board_timestamp_s=rec.get("board_timestamp_s"),
                        gt_yaw_rad=rec.get("gt_yaw_rad"), discontinuity=first,
                    )
                    first = False
                    self.sink(frame)
                if self._stop.is_set():
                    break
                self.loops_completed += 1
                if not self.loop:
                    self.state = "ended"
                    return
        except Exception as exc:
            self.last_error = f"{type(exc).__name__}: {exc}"
            self.state = "error"
            return
        self.state = "stopped"

    def status(self) -> dict:
        d = super().status()
        d.update(path=self.path.name, source_kind=self.source_kind, position=self.position, total=self.total,
                 speed=self.speed, loop=self.loop, loops_completed=self.loops_completed,
                 synthetic=self.is_synthetic)
        return d

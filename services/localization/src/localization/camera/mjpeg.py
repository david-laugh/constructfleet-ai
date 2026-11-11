"""LIVE camera input: ESP32 CameraWebServer MJPEG stream (`http://<cam>:81/stream`).

Two backends:
- `LiveMjpegSource`  : requests + own multipart parser (default). Keeps the original JPEG bytes,
                        exposes per-part headers (X-Timestamp) and has explicit network timeouts.
- `LiveOpenCVSource` : cv2.VideoCapture(url, CAP_FFMPEG). Verified to work, kept as fallback.

Both are strictly read-only: they never call the camera `/control` endpoint.
"""

from __future__ import annotations

import os
import re

import cv2
import numpy as np
import requests

from localization.camera.frame import Frame, FrameSink, FrameSource
from localization.common import mono_ns, wall_time

_BOUNDARY_RE = re.compile(r"boundary=\"?([^\";]+)\"?", re.I)


class MjpegParser:
    """Incremental multipart/x-mixed-replace parser. feed() returns completed (headers, jpeg) parts."""

    MAX_BUFFER = 4 * 1024 * 1024

    def __init__(self, boundary: str):
        self.boundary = ("--" + boundary.lstrip("-")).encode()
        self.buf = b""

    def feed(self, data: bytes) -> list[tuple[dict[str, str], bytes]]:
        self.buf += data
        out: list[tuple[dict[str, str], bytes]] = []
        while True:
            start = self.buf.find(self.boundary)
            if start < 0:
                self._trim()
                break
            hdr_end = self.buf.find(b"\r\n\r\n", start)
            if hdr_end < 0:
                break
            header_block = self.buf[start + len(self.boundary):hdr_end].decode("latin-1")
            headers: dict[str, str] = {}
            for line in header_block.split("\r\n"):
                k, sep, v = line.partition(":")
                if sep:
                    headers[k.strip().lower()] = v.strip()
            body_start = hdr_end + 4
            if "content-length" in headers:
                n = int(headers["content-length"])
                if len(self.buf) < body_start + n:
                    break
                body = self.buf[body_start:body_start + n]
                self.buf = self.buf[body_start + n:]
            else:  # fall back to next boundary
                nxt = self.buf.find(self.boundary, body_start)
                if nxt < 0:
                    break
                body = self.buf[body_start:nxt].rstrip(b"\r\n")
                self.buf = self.buf[nxt:]
            out.append((headers, body))
        return out

    def _trim(self) -> None:
        if len(self.buf) > self.MAX_BUFFER:
            self.buf = self.buf[-len(self.boundary):]


def _parse_board_ts(headers: dict[str, str]) -> float | None:
    v = headers.get("x-timestamp")
    try:
        return float(v) if v else None
    except ValueError:
        return None


class _LiveBase(FrameSource):
    def __init__(self, robot_id: str, sink: FrameSink, url: str):
        super().__init__(robot_id, sink)
        self.url = url
        self.reconnects = 0
        self.decode_failures = 0
        self._seq = 0
        self._need_discontinuity = True

    def _emit(self, img: np.ndarray, jpeg: bytes | None, board_ts: float | None) -> None:
        t_mono = mono_ns()
        self._seq += 1
        self.frames_received += 1
        self.meter.tick(t_mono)
        f = Frame(
            seq=self._seq, image=img, robot_id=self.robot_id, source_kind="live_camera",
            recv_wall_s=wall_time(), recv_mono_ns=t_mono, emit_mono_ns=t_mono, jpeg=jpeg,
            board_timestamp_s=board_ts, discontinuity=self._need_discontinuity,
        )
        self._need_discontinuity = False
        self.sink(f)

    def _backoff(self, attempt: int) -> None:
        self._stop.wait(min(5.0, 0.5 * (2 ** min(attempt, 4))))

    def status(self) -> dict:
        d = super().status()
        d.update(url=self.url, reconnects=self.reconnects, decode_failures=self.decode_failures)
        return d


class LiveMjpegSource(_LiveBase):
    kind = "live-mjpeg"

    def __init__(self, robot_id: str, sink: FrameSink, url: str,
                 connect_timeout_s: float = 3.0, read_timeout_s: float = 5.0):
        super().__init__(robot_id, sink, url)
        self.timeouts = (connect_timeout_s, read_timeout_s)
        self._resp: requests.Response | None = None
        self.content_type: str | None = None

    def _interrupt(self) -> None:
        r = self._resp
        if r is not None:
            try:
                r.close()
            except Exception:
                pass

    def _run(self) -> None:
        attempt = 0
        while not self._stop.is_set():
            self.state = "connecting"
            try:
                with requests.get(self.url, stream=True, timeout=self.timeouts) as r:
                    self._resp = r
                    r.raise_for_status()
                    self.content_type = r.headers.get("Content-Type", "")
                    m = _BOUNDARY_RE.search(self.content_type)
                    if "multipart" not in self.content_type or not m:
                        raise RuntimeError(f"not an MJPEG multipart stream (Content-Type={self.content_type!r})")
                    parser = MjpegParser(m.group(1))
                    self.state = "connected"
                    self.last_error = None
                    attempt = 0
                    self._need_discontinuity = True
                    for chunk in r.iter_content(chunk_size=8192):
                        if self._stop.is_set():
                            break
                        for headers, body in parser.feed(chunk):
                            img = cv2.imdecode(np.frombuffer(body, np.uint8), cv2.IMREAD_COLOR)
                            if img is None:
                                self.decode_failures += 1
                                continue
                            self._emit(img, body, _parse_board_ts(headers))
                    if not self._stop.is_set():
                        raise RuntimeError("stream ended by camera")
            except Exception as exc:  # network errors, timeouts, HTTP errors
                if self._stop.is_set():
                    break
                self.last_error = f"{type(exc).__name__}: {exc}"
                self.state = "disconnected"
                self.reconnects += 1
                attempt += 1
                self.meter.reset()
                self._backoff(attempt)
            finally:
                self._resp = None
        self.state = "stopped"


class LiveOpenCVSource(_LiveBase):
    kind = "live-opencv"

    def _run(self) -> None:
        # rw_timeout in microseconds: avoid blocking forever when the AP drops
        os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "rw_timeout;5000000")
        attempt = 0
        while not self._stop.is_set():
            self.state = "connecting"
            cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG)
            if not cap.isOpened():
                self.last_error = "cv2.VideoCapture could not open stream"
                self.state = "disconnected"
                self.reconnects += 1
                attempt += 1
                self._backoff(attempt)
                continue
            self.state = "connected"
            self.last_error = None
            self._need_discontinuity = True
            attempt = 0
            fails = 0
            while not self._stop.is_set():
                ok, img = cap.read()
                if not ok:
                    fails += 1
                    if fails > 10:
                        self.last_error = "cv2.VideoCapture.read failed repeatedly"
                        break
                    continue
                fails = 0
                self._emit(img, None, None)
            cap.release()
            if not self._stop.is_set():
                self.state = "disconnected"
                self.reconnects += 1
                self.meter.reset()
                self._backoff(1)
        self.state = "stopped"


def make_live_source(backend: str, robot_id: str, sink: FrameSink, url: str) -> _LiveBase:
    if backend == "opencv":
        return LiveOpenCVSource(robot_id, sink, url)
    return LiveMjpegSource(robot_id, sink, url)


def fetch_camera_status(status_url: str | None, timeout: float = 2.0) -> dict | None:
    """Read-only GET of the ESP32 CameraWebServer `/status` JSON. Returns None if unreachable."""
    if not status_url:
        return None
    try:
        r = requests.get(status_url, timeout=timeout)
        r.raise_for_status()
        return r.json()
    except Exception:
        return None

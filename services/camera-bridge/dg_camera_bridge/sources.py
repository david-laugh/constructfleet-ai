"""Frame sources. Each `read()` returns one fresh JPEG or raises CameraLost.

    picamera2                 CSI Raspberry Pi camera (libcamera); JPEG-encoded on the Pi
    v4l2:/dev/videoN          UVC / V4L2 capture device via OpenCV (CAP_V4L2); re-encoded to JPEG
    mjpeg-http:<url>          multipart MJPEG over HTTP (e.g. ESP32-S3 AP http://192.168.5.1:81/stream); passed through
    synthetic                 generated test pattern, ALWAYS labelled source="synthetic" (never counts as a real camera)

Heavy imports (cv2, picamera2) happen only inside the source that needs them.
"""

from __future__ import annotations

import io
import time
import urllib.request
from dataclasses import dataclass

from dg_camera_bridge.jpeg import jpeg_size, split_mjpeg


class CameraLost(RuntimeError):
    pass


@dataclass
class Captured:
    jpeg: bytes
    width: int
    height: int
    capture_ts_ns: int
    capture_mono_ns: int


def _stamp() -> tuple[int, int]:
    return time.time_ns(), time.monotonic_ns()


class SyntheticSource:
    """Moving bar + counter. For transport tests only; the label travels in every packet header."""

    def __init__(self, width: int = 320, height: int = 240, quality: int = 80, max_fps: float = 30.0):
        import cv2  # noqa: F401  (fail early if missing)
        import numpy  # noqa: F401
        self.name, self.w, self.h, self.q = "synthetic", width, height, quality
        self.period, self.t_last, self.n = 1.0 / max_fps, 0.0, 0

    def read(self) -> Captured:
        import cv2
        import numpy as np
        dt = self.period - (time.monotonic() - self.t_last)
        if dt > 0:
            time.sleep(dt)
        self.t_last = time.monotonic()
        img = np.full((self.h, self.w, 3), 40, np.uint8)
        x = (self.n * 7) % self.w
        img[:, max(0, x - 10):x + 10] = (0, 200, 255)
        cv2.putText(img, f"SYNTHETIC {self.n}", (8, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        self.n += 1
        ts, mono = _stamp()
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.q])
        if not ok:
            raise CameraLost("synthetic encode failed")
        return Captured(buf.tobytes(), self.w, self.h, ts, mono)

    def close(self) -> None:
        pass


class Picamera2Source:
    def __init__(self, width: int = 320, height: int = 240, quality: int = 80):
        from picamera2 import Picamera2  # apt: python3-picamera2
        self.name, self.q = "picamera2", quality
        self.cam = Picamera2()
        cfg = self.cam.create_video_configuration(main={"size": (width, height), "format": "RGB888"})
        self.cam.configure(cfg)
        self.cam.start()
        try:
            import cv2
            self._cv2 = cv2
        except ImportError:
            self._cv2 = None

    def read(self) -> Captured:
        try:
            arr = self.cam.capture_array("main")      # RGB888 in Picamera2 = BGR byte order, as OpenCV expects
        except Exception as e:  # noqa: BLE001
            raise CameraLost(f"picamera2 capture failed: {e}") from e
        ts, mono = _stamp()
        h, w = arr.shape[:2]
        if self._cv2 is not None:
            ok, buf = self._cv2.imencode(".jpg", arr, [self._cv2.IMWRITE_JPEG_QUALITY, self.q])
            if not ok:
                raise CameraLost("jpeg encode failed")
            jpg = buf.tobytes()
        else:
            from PIL import Image
            bio = io.BytesIO()
            Image.fromarray(arr[:, :, ::-1]).save(bio, format="JPEG", quality=self.q)
            jpg = bio.getvalue()
        return Captured(jpg, w, h, ts, mono)

    def close(self) -> None:
        try:
            self.cam.stop()
            self.cam.close()
        except Exception:  # noqa: BLE001
            pass


class V4L2Source:
    def __init__(self, device: str, width: int = 320, height: int = 240, quality: int = 80):
        import cv2
        self.cv2, self.q, self.name = cv2, quality, f"v4l2:{device}"
        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise CameraLost(f"cannot open {device}")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    def read(self) -> Captured:
        ok, img = self.cap.read()
        if not ok or img is None:
            raise CameraLost(f"{self.name}: read failed")
        ts, mono = _stamp()
        ok, buf = self.cv2.imencode(".jpg", img, [self.cv2.IMWRITE_JPEG_QUALITY, self.q])
        if not ok:
            raise CameraLost("jpeg encode failed")
        return Captured(buf.tobytes(), img.shape[1], img.shape[0], ts, mono)

    def close(self) -> None:
        self.cap.release()


class MjpegHttpSource:
    """Pass-through of an HTTP multipart MJPEG stream (no decode, no re-encode)."""

    def __init__(self, url: str, timeout_s: float = 5.0):
        self.name, self.url = f"mjpeg-http:{url}", url
        try:
            self.resp = urllib.request.urlopen(url, timeout=timeout_s)  # noqa: S310 (LAN camera URL from CLI)
        except Exception as e:  # noqa: BLE001
            raise CameraLost(f"cannot open {url}: {e}") from e
        self.buf = bytearray()
        self.pending: list[bytes] = []

    def read(self) -> Captured:
        while not self.pending:
            try:
                chunk = self.resp.read(8192)
            except Exception as e:  # noqa: BLE001
                raise CameraLost(f"stream read failed: {e}") from e
            if not chunk:
                raise CameraLost("stream ended")
            self.buf += chunk
            if len(self.buf) > 4 * 1024 * 1024:          # no EOI for 4 MB: corrupt stream, do not grow forever
                raise CameraLost("stream buffer overflow (no JPEG boundary)")
            self.pending = split_mjpeg(self.buf)
        jpg = self.pending.pop()          # newest complete image; older ones in the same chunk are stale
        self.pending.clear()
        ts, mono = _stamp()
        size = jpeg_size(jpg)
        if size is None:
            raise CameraLost("stream produced a non-JPEG part")
        return Captured(jpg, size[0], size[1], ts, mono)

    def close(self) -> None:
        try:
            self.resp.close()
        except Exception:  # noqa: BLE001
            pass


def open_source(spec: str, width: int = 320, height: int = 240, quality: int = 80):
    if spec == "synthetic":
        return SyntheticSource(width, height, quality)
    if spec == "picamera2":
        return Picamera2Source(width, height, quality)
    if spec.startswith("v4l2:"):
        return V4L2Source(spec[5:], width, height, quality)
    if spec.startswith("mjpeg-http:"):
        return MjpegHttpSource(spec[len("mjpeg-http:"):])
    raise ValueError(f"unknown source {spec!r} (picamera2 | v4l2:/dev/videoN | mjpeg-http:<url> | synthetic)")

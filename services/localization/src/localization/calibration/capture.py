"""Guided chessboard capture from the LIVE MJPEG stream (read-only, camera settings are never changed).

Every received frame is written to a normal recording (`<recordings>/calib_<utc>/`), so the calibration can be
recomputed offline (`calibrate --source calib_...`). While recording, each frame is checked for the full chessboard
and progress is printed:

    views    frames with the FULL board detected that differ from the previous accepted view
    cover    fraction of a 4x3 grid of image cells touched by detected corners (want >= 0.75: corners near the
             image border are what constrains distortion)
    scale    spread of board size in the image (small/large = far/near)
    tilt     number of distinct board orientations (the board must be tilted, not only shifted)

The camera is fixed on the robot; the OPERATOR moves the board. The robot is never commanded.
"""

from __future__ import annotations

import math
import threading
import time

import cv2
import numpy as np

GRID = (4, 3)
CANDIDATE_PATTERNS = [(9, 6), (8, 6), (8, 5), (7, 6), (7, 5), (6, 5), (6, 4), (5, 4), (5, 3), (4, 3)]


def find_board(gray: np.ndarray, pattern: tuple[int, int], fast: bool = True):
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | (cv2.CALIB_CB_FAST_CHECK if fast else 0)
    ok, c = cv2.findChessboardCorners(gray, pattern, flags)
    return np.asarray(c, np.float32).reshape(-1, 2) if ok else None


def largest_visible_pattern(gray: np.ndarray, candidates=CANDIDATE_PATTERNS) -> tuple[int, int] | None:
    """Largest inner-corner grid found (for operator feedback when the full board is not visible)."""
    for p in sorted(candidates, key=lambda p: -p[0] * p[1]):
        for pp in (p, (p[1], p[0])):
            if find_board(gray, pp) is not None:
                return pp
    return None


class CoverageTracker:
    def __init__(self, image_size: tuple[int, int], pattern: tuple[int, int], min_motion_px: float = 12.0):
        self.w, self.h = image_size
        self.pattern = pattern
        self.min_motion_px = min_motion_px
        self.cells = np.zeros(GRID[::-1], bool)  # rows x cols
        self.views: list[np.ndarray] = []
        self.sizes: list[float] = []
        self.tilts: set[tuple[int, int]] = set()

    def add(self, corners: np.ndarray) -> bool:
        if self.views and float(np.mean(np.linalg.norm(self.views[-1] - corners, axis=1))) < self.min_motion_px:
            return False
        self.views.append(corners)
        cx = np.clip((corners[:, 0] / self.w * GRID[0]).astype(int), 0, GRID[0] - 1)
        cy = np.clip((corners[:, 1] / self.h * GRID[1]).astype(int), 0, GRID[1] - 1)
        self.cells[cy, cx] = True
        hull = cv2.convexHull(corners.astype(np.float32))
        self.sizes.append(math.sqrt(cv2.contourArea(hull)) / math.sqrt(self.w * self.h))
        # orientation proxy: ratio of opposite edge lengths of the board outline (perspective foreshortening)
        c = corners.reshape(self.pattern[1], self.pattern[0], 2)
        top, bot = np.linalg.norm(c[0, -1] - c[0, 0]), np.linalg.norm(c[-1, -1] - c[-1, 0])
        left, right = np.linalg.norm(c[-1, 0] - c[0, 0]), np.linalg.norm(c[-1, -1] - c[0, -1])
        q = lambda r: int(np.clip(round(math.log(r) / 0.08), -2, 2))  # ~8 % foreshortening per bin
        self.tilts.add((q(top / max(bot, 1e-6)), q(left / max(right, 1e-6))))
        return True

    def status(self) -> dict:
        return {"views": len(self.views), "coverage": float(self.cells.mean()),
                "scale_min": min(self.sizes) if self.sizes else None,
                "scale_max": max(self.sizes) if self.sizes else None,
                "tilt_bins": len(self.tilts),
                "missing_cells": [f"r{r}c{c}" for r, c in zip(*np.where(~self.cells))]}

    def ready(self, min_views: int = 20) -> bool:
        s = self.status()
        return (s["views"] >= min_views and s["coverage"] >= 0.75 and s["tilt_bins"] >= 4
                and s["scale_max"] is not None and s["scale_max"] - s["scale_min"] >= 0.15)


class LiveCalibCapture:
    """Frame sink: records every frame (via the given recorder) and updates coverage from a worker thread so the
    network reader is never blocked by detection."""

    def __init__(self, recorder, pattern: tuple[int, int], on_view=None):
        self.recorder = recorder
        self.on_view = on_view
        self.pattern = pattern
        self.cov: CoverageTracker | None = None
        self.frames = 0
        self.detected = 0
        self.partial: tuple[int, int] | None = None
        self._latest = None
        self.armed = False  # before arming: preview only (nothing recorded, no views counted)
        self.preview_jpeg: bytes | None = None
        self.last_view_wall = 0.0
        self._cv = threading.Condition()
        self._stop = False
        self._t = threading.Thread(target=self._worker, daemon=True)
        self._t.start()

    def __call__(self, frame) -> None:
        if self.armed:
            self.recorder.write(frame)
        with self._cv:
            if self.armed:
                self.frames += 1
            self._latest = frame
            self._cv.notify()

    def _worker(self):
        n = 0
        while True:
            with self._cv:
                while self._latest is None and not self._stop:
                    self._cv.wait(0.5)
                if self._stop:
                    return
                f, self._latest = self._latest, None
            gray = cv2.cvtColor(f.image, cv2.COLOR_BGR2GRAY)
            if self.cov is None:
                self.cov = CoverageTracker((gray.shape[1], gray.shape[0]), self.pattern)
            c = find_board(gray, self.pattern)
            if c is not None:
                self.partial = None
                if self.armed:
                    self.detected += 1
                    if self.cov.add(c):
                        self.last_view_wall = time.time()
                        if self.on_view:
                            self.on_view()
            else:
                n += 1
                if n % 4 == 0:
                    self.partial = largest_visible_pattern(gray)
            try:
                self.preview_jpeg = self._render(f.image, c)
            except Exception:  # the preview must never break the capture
                pass

    def _render(self, img, corners) -> bytes:
        """2x preview: coverage grid (green = already covered), detected corners, status line."""
        h, w = img.shape[:2]
        S = 2
        v = cv2.resize(img, (w * S, h * S), interpolation=cv2.INTER_NEAREST)
        if self.cov is not None:
            over = v.copy()
            cw, ch = w * S / GRID[0], h * S / GRID[1]
            for r in range(GRID[1]):
                for col in range(GRID[0]):
                    p0 = (int(col * cw), int(r * ch))
                    p1 = (int((col + 1) * cw) - 1, int((r + 1) * ch) - 1)
                    if self.cov.cells[r, col]:
                        cv2.rectangle(over, p0, p1, (0, 160, 0), -1)
                    cv2.rectangle(v, p0, p1, (200, 200, 200), 1)
            v = cv2.addWeighted(over, 0.25, v, 0.75, 0)
        if corners is not None:
            cv2.drawChessboardCorners(v, self.pattern, (corners * S).reshape(-1, 1, 2).astype(np.float32), True)
        if time.time() - self.last_view_wall < 0.6:
            cv2.rectangle(v, (0, 0), (w * S - 1, h * S - 1), (0, 255, 0), 10)  # flash = view saved
        s = self.cov.status() if self.cov else {"views": 0, "coverage": 0.0, "tilt_bins": 0}
        if not self.armed:
            msg, col = "PREVIEW - not recording yet", (0, 200, 255)
        elif corners is None:
            msg, col = "board NOT fully visible", (0, 0, 255)
        else:
            msg, col = "board OK", (0, 255, 0)
        txt = f"{msg} | views {s['views']} cover {s['coverage']:.2f} tilt {s['tilt_bins']}"
        cv2.rectangle(v, (0, h * S - 30), (w * S, h * S), (0, 0, 0), -1)
        cv2.putText(v, txt, (8, h * S - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
        return cv2.imencode(".jpg", v, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()

    def stop(self):
        with self._cv:
            self._stop = True
            self._cv.notify()
        self._t.join(2)

    def line(self) -> str:
        s = self.cov.status() if self.cov else {"views": 0, "coverage": 0.0, "tilt_bins": 0, "scale_min": None,
                                                 "scale_max": None, "missing_cells": []}
        sc = f"{s['scale_min']:.2f}-{s['scale_max']:.2f}" if s["scale_min"] is not None else "-"
        hint = ""
        if self.partial:
            hint = f"  (only a {self.partial[0]}x{self.partial[1]} part visible: move the board farther / fully into view)"
        return (f"frames {self.frames:4d}  full-board {self.detected:4d}  views {s['views']:3d}  cover {s['coverage']:.2f}"
                f"  scale {sc}  tilt-bins {s['tilt_bins']}  missing {','.join(s['missing_cells']) or '-'}{hint}")


PREVIEW_HTML = """<!doctype html><html><head><meta charset="utf-8"><title>Calibration preview</title>
<style>body{margin:0;background:#111;color:#eee;font:16px sans-serif;text-align:center}
img{width:min(96vw,128vh);image-rendering:pixelated;margin-top:8px}</style></head><body>
<div>Chessboard calibration preview - PC copy of the frames this capture receives (the robot stream is not opened twice)</div>
<img id="v"><script>
const v = document.getElementById("v");
function next() {
  const i = new Image();
  i.onload = () => { v.src = i.src; setTimeout(next, 80); };
  i.onerror = () => setTimeout(next, 500);
  i.src = "/frame.jpg?t=" + Date.now();
}
next();
</script></body></html>""".encode("utf-8")


def start_preview_server(cap, port: int):
    """Tiny HTTP server on 127.0.0.1 that shows the capture's own frames, so the operator can watch the board while
    the single-client ESP32 stream is held by the capture."""
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path.startswith("/frame.jpg"):
                data = cap.preview_jpeg
                if not data:
                    self.send_response(503)
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            else:
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.end_headers()
                self.wfile.write(PREVIEW_HTML)

        def log_message(self, *a):
            pass

    srv = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def run_live_capture(settings, seconds: float, pattern: tuple[int, int], prefix: str = "calib",
                     print_every: float = 2.0, on_view=None, preview_port: int = 0, preview_s: float = 0.0,
                     before_start=None, auto_stop: bool = False) -> dict:
    from localization.camera.mjpeg import fetch_camera_status, make_live_source
    from localization.camera.recorder import Recorder, new_recording_name

    status = fetch_camera_status(getattr(settings, "camera_status_url", None))
    name = new_recording_name(f"{settings.robot_id}_{prefix}")
    rec = Recorder(settings.recordings_dir, name, {
        "robot_id": settings.robot_id, "source_kind": "real_camera", "source_url": settings.camera_url,
        "camera_status": status, "purpose": "chessboard_calibration",
        "chessboard_inner_corners": list(pattern),
    })
    cap = LiveCalibCapture(rec, pattern, on_view)
    srv = start_preview_server(cap, preview_port) if preview_port else None
    if srv:
        print(f"preview: http://127.0.0.1:{preview_port}/  (open this, NOT the robot stream)", flush=True)
    src = make_live_source(settings.camera_backend, settings.robot_id, cap, settings.camera_url)
    src.start()
    if preview_s > 0:
        print(f"preview only for {preview_s:.0f}s (nothing recorded) ...", flush=True)
        time.sleep(preview_s)
    if before_start:
        before_start()
    cap.armed = True
    t_end = time.time() + seconds
    last = 0.0
    try:
        while time.time() < t_end:
            time.sleep(0.2)
            if time.time() - last >= print_every:
                last = time.time()
                print(cap.line(), flush=True)
                if auto_stop and cap.cov is not None and cap.cov.ready():
                    print("coverage target reached", flush=True)
                    break
    finally:
        src.stop()
        cap.stop()
        if srv:
            srv.shutdown()
        summary = rec.stop()
    return {"recording": summary, "progress": cap.cov.status() if cap.cov else None,
            "ready": bool(cap.cov and cap.cov.ready()), "frames_with_full_board": cap.detected}

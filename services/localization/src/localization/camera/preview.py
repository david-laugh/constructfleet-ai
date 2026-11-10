"""Operator preview of the LIVE camera for SLAM recordings (read-only stream, no camera setting is changed).

The ESP32 camera serves one stream client at a time, so the operator cannot open the camera page while a tool is
recording. This module receives the stream once, optionally records every frame, and serves a local preview page
(http://127.0.0.1:<port>/) with what matters for monocular SLAM:
    * FAST corners (threshold 7 = feature profile qvga_v2) drawn on the image and counted
    * texture verdict: GOOD >= 400 corners, FAIR >= 150, POOR below (a blank wall gives almost none)
    * sharpness (variance of the Laplacian), REC indicator and elapsed recording time
The thresholds are display hints from the recordings so far (B ~1500 corners at FAST 12, blank wall B2 ~0), not a
SLAM verdict.
"""

from __future__ import annotations

import threading
import time

import cv2
import numpy as np

GOOD_CORNERS = 400
FAIR_CORNERS = 150


class ReferenceMatcher:
    """Does the live view show the place of a reference recording (e.g. the map pass)? Same test as slam/overlap.py
    (ORB ratio test + fundamental-matrix RANSAC, >= 40 inliers). Evaluated about once per second in its own thread."""

    def __init__(self, rec_dir, every: int = 4, until: int | None = None):
        from localization.slam import overlap as ov

        self.ov = ov
        self.refs = [r for r in ov._features(rec_dir, 2 if until else every) if until is None or r[0] <= until]
        self.n_frames = sum(1 for x in (rec_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines() if x.strip())
        self.name = rec_dir.name
        self.orb = cv2.ORB_create(1000, 1.2, 6, fastThreshold=12)
        self.bf = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.result = None  # (ref_seq, inliers)

    def check(self, gray) -> tuple:
        k, d = self.orb.detectAndCompute(gray, None)
        if d is None or len(k) < 30:
            self.result = (None, 0)
        else:
            self.result = self.ov.best_match((0, np.float32([p.pt for p in k]), d), self.refs, self.bf)
        return self.result


class LivePreview:
    """Frame sink: optional recorder + preview rendering in a worker thread (never blocks the network reader)."""

    def __init__(self, recorder=None, render_every_s: float = 0.15, reference=None):
        self.recorder = recorder
        self.recording = False
        self.rec_started = None
        self.frames_recorded = 0
        self.frames_seen = 0
        self.preview_jpeg: bytes | None = None
        self.last_stats: dict = {}
        self._latest = None
        self._cv = threading.Condition()
        self._stop = False
        self._every = render_every_s
        self._fast = cv2.FastFeatureDetector_create(threshold=7, nonmaxSuppression=True)
        self.reference = reference
        self._ref_gray = None
        self._t = threading.Thread(target=self._worker, daemon=True)
        self._t.start()
        if reference is not None:
            threading.Thread(target=self._ref_worker, daemon=True).start()

    def _ref_worker(self):
        while not self._stop:
            g = self._ref_gray
            if g is not None:
                try:
                    self.reference.check(g)
                except Exception:
                    pass
            time.sleep(0.8)

    def start_recording(self):
        self.rec_started = time.time()
        self.recording = True

    def __call__(self, frame) -> None:
        if self.recording and self.recorder is not None:
            self.recorder.write(frame)
            self.frames_recorded += 1
        with self._cv:
            self.frames_seen += 1
            self._latest = frame
            self._cv.notify()

    def _worker(self):
        last = 0.0
        while True:
            with self._cv:
                while self._latest is None and not self._stop:
                    self._cv.wait(0.5)
                if self._stop:
                    return
                f, self._latest = self._latest, None
            if time.time() - last < self._every:
                continue
            last = time.time()
            try:
                self.preview_jpeg = self._render(f.image)
            except Exception:  # the preview must never break the recording
                pass

    def _render(self, img) -> bytes:
        g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        self._ref_gray = g
        kps = self._fast.detect(g, None)
        sharp = float(cv2.Laplacian(g, cv2.CV_64F).var())
        n = len(kps)
        verdict, col = ("GOOD texture", (0, 220, 0)) if n >= GOOD_CORNERS else (("FAIR texture", (0, 200, 255)) if n >= FAIR_CORNERS
                                                                              else ("POOR texture - aim at textured objects", (0, 0, 255)))
        self.last_stats = {"corners": n, "sharpness": sharp, "verdict": verdict}
        S = 2
        v = cv2.resize(img, (img.shape[1] * S, img.shape[0] * S), interpolation=cv2.INTER_NEAREST)
        for k in kps[:1500]:
            cv2.circle(v, (int(k.pt[0] * S), int(k.pt[1] * S)), 2, (0, 255, 0), -1)
        h, w = v.shape[:2]
        cv2.rectangle(v, (0, h - 34), (w, h), (0, 0, 0), -1)
        cv2.putText(v, f"{verdict} | corners {n} | sharpness {sharp:.0f}", (8, h - 11), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
        if self.recording:
            el = time.time() - (self.rec_started or time.time())
            cv2.circle(v, (22, 22), 9, (0, 0, 255), -1)
            cv2.putText(v, f"REC {el:4.1f}s  frames {self.frames_recorded}", (38, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 255), 2)
        else:
            cv2.putText(v, "PREVIEW (not recording)", (10, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 200, 255), 2)
        if self.reference is not None:
            rs, inl = self.reference.result or (None, 0)
            ok = inl >= self.reference.ov.MIN_INLIERS
            txt = (f"MAP SCENE MATCH: {inl} inliers ~ map frame {rs}/{self.reference.n_frames}" if ok
                   else f"NO MATCH with map recording ({inl} inliers, need {self.reference.ov.MIN_INLIERS})")
            cv2.rectangle(v, (0, 40), (w, 70), (0, 0, 0), -1)
            cv2.putText(v, txt, (8, 62), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 220, 0) if ok else (0, 0, 255), 2)
            self.last_stats["reference_match"] = {"ref_seq": rs, "inliers": inl, "match": ok}
        return cv2.imencode(".jpg", v, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()

    def stop(self):
        with self._cv:
            self._stop = True
            self._cv.notify()
        self._t.join(2)


def run_live(settings, preview_port: int = 8091, preview_s: float = 0.0, record_s: float = 0.0, prefix: str | None = None,
             before_start=None, tick=None, meta_extra: dict | None = None, reference: str | None = None,
             reference_until: int | None = None) -> dict:
    """preview only (record_s == 0) or preview + recording. Returns the recording summary (or None)."""
    from localization.calibration.capture import start_preview_server
    from localization.camera.mjpeg import fetch_camera_status, make_live_source
    from localization.camera.recorder import Recorder, new_recording_name
    from localization.common import utc_iso, wall_time

    rec = None
    if record_s > 0:
        meta = {"robot_id": settings.robot_id, "source_kind": "real_camera", "source_url": settings.camera_url,
                "created_utc": utc_iso(wall_time()), "camera_status": fetch_camera_status(settings.camera_status_url),
                "timestamps": {"recv_wall_s": "PC wall clock at frame receive", "recv_mono_ns": "PC monotonic clock at frame receive",
                               "board_timestamp_s": "raw X-Timestamp header (board uptime, 1 s resolution in stream)",
                               "capture_timestamp": "unavailable (camera does not report exposure time)"},
                **(meta_extra or {})}
        rec = Recorder(settings.recordings_dir, new_recording_name(prefix or settings.robot_id), meta)
    ref = ReferenceMatcher(settings.recordings_dir / reference, until=reference_until) if reference else None
    pv = LivePreview(rec, reference=ref)
    srv = start_preview_server(pv, preview_port) if preview_port else None
    if srv:
        print(f"preview: http://127.0.0.1:{preview_port}/  (open this, NOT the robot camera page)", flush=True)
    src = make_live_source(settings.camera_backend, settings.robot_id, pv, settings.camera_url)
    src.start()
    summary = None
    try:
        if preview_s > 0:
            t_end = time.time() + preview_s
            while time.time() < t_end:
                time.sleep(0.5)
        if rec is not None:
            if before_start:
                before_start()
            pv.start_recording()
            print(f"recording {rec.name} for {record_s:.0f}s ...", flush=True)
            t_end = time.time() + record_s
            nxt = time.time() + 5
            while time.time() < t_end:
                time.sleep(0.1)
                if tick and time.time() >= nxt:
                    nxt += 5
                    tick()
    finally:
        src.stop()
        pv.stop()
        if srv:
            srv.shutdown()
        if rec is not None:
            summary = rec.stop()
    return {"recording": summary, "frames_seen": pv.frames_seen, "last_preview": pv.last_stats}

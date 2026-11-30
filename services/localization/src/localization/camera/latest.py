"""Keep one MJPEG connection open per camera and hold only the newest frame (2026-11-30, hopper spotter).

Why: the spotter used to open a new HTTP stream for every measurement (`grab_frames`). Over the PC hotspot the
mechdog-02 camera then delivered ~0.3-1 frame/s with repeated read timeouts, so the worker stood still for seconds
per step. This reuses `LiveMjpegSource` (persistent connection + reconnect backoff, already used by the SLAM path)
and adds a 1-slot "latest frame" holder: frames are never queued, a consumer asks for frames received *after* a
given moment (e.g. after the worker stopped), so stale pre-motion frames cannot be used.

Metrics kept per camera: frames, reconnects, arrival interval P50/P95, age of the newest frame, wait time per request.

CLI (no robot motion, cameras only):
    python -m localization.camera.latest --robot mechdog-01 --robot mechdog-02 --seconds 30 [--compare-per-request]
"""
from __future__ import annotations

import argparse
import json
import threading
import time
from collections import deque

import numpy as np

from localization.camera.frame import Frame
from localization.camera.mjpeg import LiveMjpegSource
from localization.common import mono_ns


def _pct(v: list[float], q: float) -> float | None:
    return round(float(np.percentile(v, q)), 3) if v else None


class LatestFrames:
    """Persistent MJPEG reader that keeps only the newest frame and arrival statistics."""

    def __init__(self, robot_id: str, url: str, read_timeout_s: float = 5.0, keep_intervals: int = 500):
        self.robot_id = robot_id
        self._cv = threading.Condition()
        self._latest: Frame | None = None
        self._intervals: deque[float] = deque(maxlen=keep_intervals)
        self._last_ns: int | None = None
        self.waits: deque[float] = deque(maxlen=keep_intervals)
        self.wait_timeouts = 0
        self.duplicates = 0            # consecutive frames with identical JPEG bytes (camera re-sending a stale frame)
        self._last_crc: int | None = None
        self.board_ts: deque[float] = deque(maxlen=keep_intervals)   # camera X-Timestamp (uptime, 1 s resolution)
        self.src = LiveMjpegSource(robot_id, self._sink, url, read_timeout_s=read_timeout_s)

    # -- lifecycle
    def start(self) -> "LatestFrames":
        self.src.start()
        return self

    def stop(self) -> None:
        self.src.stop()

    @property
    def url(self) -> str:
        return self.src.url

    def set_url(self, url: str) -> None:
        """Camera IP changed (hotspot DHCP): restart on the new URL."""
        if url == self.src.url:
            return
        self.src.stop()
        self.src = LiveMjpegSource(self.robot_id, self._sink, url, read_timeout_s=self.src.timeouts[1])
        self.src.start()

    # -- producer
    def _sink(self, f: Frame) -> None:
        import zlib
        crc = zlib.crc32(f.jpeg) if f.jpeg else None
        with self._cv:
            if crc is not None and crc == self._last_crc:
                self.duplicates += 1
            self._last_crc = crc
            if f.board_timestamp_s is not None:
                self.board_ts.append(f.board_timestamp_s)
            if self._last_ns is not None and not f.discontinuity:
                self._intervals.append((f.recv_mono_ns - self._last_ns) / 1e9)
            self._last_ns = f.recv_mono_ns
            self._latest = f
            self._cv.notify_all()

    # -- consumer
    def latest(self) -> Frame | None:
        with self._cv:
            return self._latest

    def frames_after(self, after_ns: int, n: int, timeout_s: float) -> list[Frame]:
        """Up to n distinct frames received after `after_ns` (monotonic ns). Fewer if the timeout runs out."""
        t0 = time.monotonic()
        out: list[Frame] = []
        last_seq = -1
        with self._cv:
            while len(out) < n:
                f = self._latest
                if f is not None and f.recv_mono_ns > after_ns and f.seq != last_seq:
                    out.append(f)
                    last_seq = f.seq
                    continue
                left = timeout_s - (time.monotonic() - t0)
                if left <= 0:
                    break
                self._cv.wait(left)
        self.waits.append(time.monotonic() - t0)
        if len(out) < n:
            self.wait_timeouts += 1
        return out

    def stats(self) -> dict:
        with self._cv:
            iv = list(self._intervals)
            f = self._latest
            bt = list(self.board_ts)
        bi = [b - a for a, b in zip(bt, bt[1:]) if b > a]
        st = self.src.status()
        return {
            "robot_id": self.robot_id, "url": self.src.url, "state": st.get("state"),
            "frames": st.get("frames_received"), "reconnects": self.src.reconnects,
            "fps": round(1.0 / float(np.median(iv)), 2) if iv else None,
            "interval_p05_s": _pct(iv, 5), "interval_p50_s": _pct(iv, 50), "interval_p95_s": _pct(iv, 95),
            "interval_max_s": _pct(iv, 100),
            # camera-side capture spacing from X-Timestamp (firmware pacing check, independent of the Wi-Fi delay)
            "board_interval_p50_s": _pct(bi, 50), "board_interval_p05_s": _pct(bi, 5),
            "newest_age_s": round((mono_ns() - f.recv_mono_ns) / 1e9, 3) if f else None,
            "wait_p50_s": _pct(list(self.waits), 50), "wait_p95_s": _pct(list(self.waits), 95),
            "wait_timeouts": self.wait_timeouts, "duplicates": self.duplicates,
            "connect_errors": self.src.reconnects, "last_error": getattr(self.src, "last_error", None),
        }


def _per_request(url: str, seconds: float) -> dict:
    """Old way: open a new stream for every frame (what hopper_spotter.grab_frames did)."""
    from localization.robot.hopper_spotter import grab_frames
    t_end, times, fails = time.time() + seconds, [], 0
    while time.time() < t_end:
        t0 = time.time()
        try:
            grab_frames(url, 1, skip=2, every=1)
            times.append(time.time() - t0)
        except Exception:  # noqa: BLE001
            fails += 1
    return {"mode": "per_request", "frames": len(times), "fails": fails,
            "per_frame_p50_s": _pct(times, 50), "per_frame_p95_s": _pct(times, 95)}


def main(argv=None) -> int:
    from localization.robot.hopper_spotter import resolve_camera
    ap = argparse.ArgumentParser(prog="camera-latest")
    ap.add_argument("--robot", action="append", required=True)
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--request-every", type=float, default=1.0, help="simulate a consumer asking for 1 new frame [s]")
    ap.add_argument("--compare-per-request", action="store_true")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    res = {"created": time.strftime("%Y%m%dT%H%M%S"), "seconds": a.seconds, "robots": {}}
    readers = {}
    for rid in a.robot:
        url, inst, _ = resolve_camera(rid)
        res["robots"][rid] = {"url": url, "camera": inst}
        if url:
            readers[rid] = LatestFrames(rid, url).start()
    t_end = time.time() + a.seconds
    while time.time() < t_end:
        for r in readers.values():
            r.frames_after(mono_ns(), 1, timeout_s=3.0)
        time.sleep(a.request_every)
    for rid, r in readers.items():
        res["robots"][rid]["persistent"] = r.stats()
        r.stop()
    if a.compare_per_request:
        for rid in readers:
            res["robots"][rid]["per_request"] = _per_request(res["robots"][rid]["url"], a.seconds)
    print(json.dumps(res, ensure_ascii=False, indent=1))
    if a.out:
        from pathlib import Path
        Path(a.out).write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

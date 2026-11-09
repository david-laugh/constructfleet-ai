"""Orientation diagnostics: stationary yaw drift and per-frame motion classification.

Stationary drift is measured separately from rotation error: while the image does not change (motion gate
on 80x60 thumbnails, same rule as the stepwise tracker) the true yaw is constant, so every change of the
estimated yaw during such a still run is estimator drift/noise. Rotation (accumulated) error can only be
judged against a reference (loop closure, operator/sonar total) and is reported elsewhere.

Motion classes (per processed frame):
- stationary            image still -> yaw must not change (drift is measured here)
- rotating_in_place     tracked, rotation-only model fits (residual near the stationary noise floor)
- translation_suspected tracked, but the rotation-only residual is clearly above the noise floor:
                        parallax from translation (walking) -> map updates from this frame are not trusted
- moving_unestimated    the tracker skipped the frame (stepwise: robot stepping, blurred) or tracking lost
"""

from __future__ import annotations

import math
from collections import Counter

import cv2
import numpy as np

STILL_DIFF = 3.0  # mean abs diff of consecutive 80x60 thumbnails (noise floor ~1.1-1.6 on the real camera)
STILL_FRAMES = 2
STILL_MAX_REL_DEG = 0.3  # a tracked still frame must not rotate more than this (slow hand rotation guard)
RESIDUAL_TRANSLATION_PX = 2.0  # stationary real camera: rotation-model residual median 0.92 px


class StationaryDriftMonitor:
    """Tracks still runs and the yaw change inside them."""

    def __init__(self, min_run_s: float = 0.75):  # robot standstills between steps last ~1 s
        self.min_run_s = min_run_s
        self.reset()

    def reset(self) -> None:
        self._prev_small: np.ndarray | None = None
        self._still_count = 0
        self._run: list[tuple[float, float]] = []  # (t_s, yaw_deg) of the current still run
        self.runs: list[dict] = []  # finished runs >= min_run_s

    def is_still(self, image: np.ndarray) -> tuple[bool, float | None]:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        small = cv2.resize(gray, (80, 60), interpolation=cv2.INTER_AREA).astype(np.float32)
        diff = None if self._prev_small is None else float(np.mean(np.abs(small - self._prev_small)))
        self._prev_small = small
        self._still_count = self._still_count + 1 if (diff is not None and diff < STILL_DIFF) else 0
        return self._still_count >= STILL_FRAMES, diff

    def update(self, still: bool, t_s: float, yaw_rad: float | None, rel_yaw_rad: float | None) -> None:
        moving = rel_yaw_rad is not None and abs(math.degrees(rel_yaw_rad)) > STILL_MAX_REL_DEG
        if still and yaw_rad is not None and not moving:
            self._run.append((t_s, math.degrees(yaw_rad)))
            return
        self._close_run()

    def _close_run(self) -> None:
        # the motion gate sees the onset of motion one frame late: the last "still" frame of a run already
        # moved (real robot: last frame 0.1-0.27 deg off while the run was flat to 0.02 deg) -> drop it
        r = self._summ(self._run[:-1])
        if r is not None and r["duration_s"] >= self.min_run_s:
            self.runs.append(r)
            self.runs = self.runs[-200:]
        self._run = []

    @staticmethod
    def _summ(run: list[tuple[float, float]]) -> dict | None:
        if len(run) < 3:
            return None
        t = np.array([x[0] for x in run])
        y = np.array([x[1] for x in run])
        dur = float(t[-1] - t[0])
        slope = float(np.polyfit(t - t[0], y, 1)[0]) * 60.0 if dur > 0 else None
        return {"duration_s": dur, "frames": len(run), "drift_deg": float(y[-1] - y[0]),
                "std_deg": float(np.std(y)), "range_deg": float(y.max() - y.min()),
                "rate_deg_per_min": slope}

    def current(self) -> dict | None:
        return self._summ(self._run)

    def summary(self) -> dict:
        runs = list(self.runs)
        cur = self.current()
        if cur is not None and cur["duration_s"] >= self.min_run_s:
            runs.append(cur)
        if not runs:
            return {"runs": 0, "still_time_s": 0.0, "current": cur}
        tot = sum(r["duration_s"] for r in runs)
        return {
            "runs": len(runs),
            "still_time_s": tot,
            # |drift| per still minute over all runs (each run starts from its own yaw): upper bound, includes
            # frame noise; the signed rate cancels noise and keeps a systematic drift
            "abs_drift_deg_per_min": sum(abs(r["drift_deg"]) for r in runs) / tot * 60.0 if tot > 0 else None,
            "signed_drift_deg_per_min": sum(r["drift_deg"] for r in runs) / tot * 60.0 if tot > 0 else None,
            "median_std_deg": float(np.median([r["std_deg"] for r in runs])),
            "max_range_deg": max(r["range_deg"] for r in runs),
            "current": cur,
        }


def classify_motion(still: bool, res) -> str:
    """res: OrientationResult."""
    if res.motion == "moving" or res.yaw_rad is None or res.tracking_status in ("lost", "initializing"):
        return "stationary" if (still and res.yaw_rad is not None) else "moving_unestimated"
    if still and (res.rel_yaw_rad is None or abs(math.degrees(res.rel_yaw_rad)) <= STILL_MAX_REL_DEG):
        return "stationary"
    if res.residual_px is not None and res.residual_px > RESIDUAL_TRANSLATION_PX:
        return "translation_suspected"
    return "rotating_in_place"


class MotionStats:
    def __init__(self):
        self.reset()

    def reset(self) -> None:
        self.counts: Counter = Counter()
        self.last: str | None = None

    def add(self, cls: str) -> None:
        self.counts[cls] += 1
        self.last = cls

    def summary(self) -> dict:
        return {"current": self.last, "counts": dict(self.counts)}

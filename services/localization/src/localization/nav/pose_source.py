"""Pose sources for the real-robot path follower (nav/executor.py).

The follower needs the robot's REAL pose in the map frame (nav/frames.py MAP_FRAME_DEF: origin bottom-left, x right,
y up, metres, yaw CCW from +x in radians) after every motion. What exists today (2026-11-23):

    ManualPoseSource        operator-measured ground truth typed in after each step (tape / floor grid / marker).
                            This is "manual ground truth", NOT localization and NOT SLAM.
    LocManagerPoseSource    whatever nav/localization.LocalizationManager reports (SLAM replay, external marker
                            observations fed by other code). Only LOCALIZED poses are accepted by default.
    (missing)               a live camera / marker / SLAM pose producer: not implemented - the follower then has
                            no pose and refuses to move.

Dead reckoning (commanded distance, IMU yaw integration) is deliberately NOT a pose source here: the follower must
never declare progress from what it commanded.
"""
from __future__ import annotations

import math
import time
from dataclasses import asdict, dataclass
from typing import Callable, Protocol


@dataclass(frozen=True)
class PoseSample:
    robot_id: str
    x_m: float
    y_m: float
    yaw_rad: float           # map frame, CCW from +x
    stamp: float             # time.time() of the measurement (capture time, not receive time, when known)
    source: str              # "operator_measured" | "localization:<status>" | "sim" ...
    valid: bool = True
    position_std_m: float | None = None
    heading_std_rad: float | None = None

    def to_dict(self) -> dict:
        d = asdict(self)
        d["yaw_deg"] = round(math.degrees(self.yaw_rad), 2)
        return d


class PoseSource(Protocol):
    def latest(self, robot_id: str) -> PoseSample | None: ...

    def invalidate(self, robot_id: str) -> None:
        """Called right before a motion is commanded: a pose measured before the motion is no longer the pose."""

    def request(self, robot_id: str, reason: str) -> PoseSample | None:
        """Ask for a fresh pose (blocks for an operator / waits for the next observation); None = not available."""


def check_pose(sample: PoseSample | None, now: float, max_age_s: float, after: float | None = None) -> str | None:
    """Reason why `sample` must not be used for a decision, or None. `after`: the pose must be newer than this
    (the end of the last motion)."""
    if sample is None:
        return "no_pose"
    if not sample.valid:
        return "pose_invalid"
    if not all(math.isfinite(v) for v in (sample.x_m, sample.y_m, sample.yaw_rad)):
        return "pose_not_finite"
    if after is not None and sample.stamp <= after:
        return "pose_older_than_last_motion"
    if now - sample.stamp > max_age_s:
        return "pose_stale"
    return None


class ManualPoseSource:
    """Operator ground truth. `ask(prompt) -> str` returns "x_cm y_cm yaw_deg" (map frame) or "" / "q" to give up.
    A typed pose is valid until the next motion (invalidate) - there is no age limit while the robot stands still,
    because nothing moves it. The CLI passes input(); tests pass a script."""

    source = "operator_measured"
    hold_until_motion = True  # the follower applies no age limit; invalidate() before every motion is the rule

    def __init__(self, ask: Callable[[str], str], clock: Callable[[], float] = time.time,
                 position_std_m: float = 0.01, heading_std_rad: float = math.radians(2.0)):
        self.ask = ask
        self.clock = clock
        self.std = (position_std_m, heading_std_rad)
        self._last: dict[str, PoseSample] = {}

    def latest(self, robot_id: str) -> PoseSample | None:
        return self._last.get(robot_id)

    def invalidate(self, robot_id: str) -> None:
        self._last.pop(robot_id, None)

    @staticmethod
    def parse(text: str) -> tuple[float, float, float] | None:
        parts = text.replace(",", " ").split()
        if len(parts) != 3:
            return None
        try:
            x, y, yaw = (float(p) for p in parts)
        except ValueError:
            return None
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            return None
        return x / 100.0, y / 100.0, math.radians(yaw)

    def request(self, robot_id: str, reason: str) -> PoseSample | None:
        if robot_id in self._last:  # nothing moved the robot since it was measured
            return self._last[robot_id]
        for _ in range(3):
            text = self.ask(f"[{robot_id}] {reason}: measured pose 'x_cm y_cm yaw_deg' (map frame; empty = abort)> ")
            if not text.strip() or text.strip().lower() in ("q", "quit", "abort"):
                return None
            p = self.parse(text)
            if p is not None:
                s = PoseSample(robot_id, p[0], p[1], p[2], self.clock(), self.source, True, *self.std)
                self._last[robot_id] = s
                return s
        return None


class LocManagerPoseSource:
    """Wraps nav/localization.LocalizationManager. Accepts LOCALIZED (and DEGRADED only if allow_degraded)."""

    def __init__(self, manager, allow_degraded: bool = False, wait_s: float = 2.0, poll_s: float = 0.05,
                 clock: Callable[[], float] = time.time, sleep: Callable[[float], None] = time.sleep):
        self.m = manager
        self.allow = {"localized", "degraded"} if allow_degraded else {"localized"}
        self.wait_s, self.poll_s, self.clock, self.sleep = wait_s, poll_s, clock, sleep
        self._floor: dict[str, float] = {}

    def latest(self, robot_id: str) -> PoseSample | None:
        e = self.m.get(robot_id)
        if e is None or e.x is None or e.y is None or e.yaw is None or e.stamp is None:
            return None
        status = getattr(e.status, "value", str(e.status))
        if e.stamp <= self._floor.get(robot_id, -math.inf):
            return None
        return PoseSample(robot_id, e.x, e.y, e.yaw, e.stamp, f"localization:{status}", status in self.allow,
                          getattr(e, "position_std_m", None), getattr(e, "heading_std_rad", None))

    def invalidate(self, robot_id: str) -> None:
        self._floor[robot_id] = self.clock()

    def request(self, robot_id: str, reason: str) -> PoseSample | None:
        t_end = self.clock() + self.wait_s
        while True:
            s = self.latest(robot_id)
            if s is not None and s.valid:
                return s
            if self.clock() >= t_end:
                return None
            self.sleep(self.poll_s)


__all__ = ["PoseSample", "PoseSource", "ManualPoseSource", "LocManagerPoseSource", "check_pose"]

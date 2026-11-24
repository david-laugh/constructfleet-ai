"""SIMULATED robot + pose source for testing nav/executor.PathFollower without hardware.

SimRobot answers like MechDogMqttLink (robot.bridge.MotionResult) and moves a TRUE pose with configurable
(not measured) gains / drift; SimPoseSource reports that true pose (optionally noisy) as if it were measured.
Results from these are logic tests only - never a statement about the real MechDog.
"""
from __future__ import annotations

import math
import random

from localization.nav.pose_source import PoseSample
from localization.robot.bridge import MotionResult


class SimRobot:
    def __init__(self, x: float, y: float, yaw: float, fwd_gain: float = 0.9, turn_gain: float = 0.95,
                 drift_deg_per_m: float = 0.0, seed: int = 0, script: list | None = None):
        self.x, self.y, self.yaw = x, y, yaw
        self.fwd_gain, self.turn_gain, self.drift = fwd_gain, turn_gain, drift_deg_per_m
        self.rng = random.Random(seed)
        self.script = list(script or [])  # forced results: (status, reason, moves: bool)
        self.log: list[tuple] = []
        self.stops = 0
        self.t = 0.0

    def _result(self, kind, status="completed", reason="done", yaw=0.0) -> MotionResult:
        return MotionResult(len(self.log), kind, status, reason, 0, yaw, None, None, {"sim": True})

    def _forced(self, kind):
        if self.script:
            status, reason, moves = self.script.pop(0)
            return status, reason, moves
        return None

    def move_forward(self, step_mm: int, ms: int) -> MotionResult:
        self.log.append(("forward", step_mm, ms))
        f = self._forced("forward")
        if f and not f[2]:
            return self._result("forward", f[0], f[1])
        d = self.fwd_gain * step_mm / 50.0 * 0.10 * ms / 1100.0  # nominal 10 cm per (50 mm, 1100 ms) * gain
        self.x += d * math.cos(self.yaw)
        self.y += d * math.sin(self.yaw)
        self.yaw += math.radians(self.drift * d)
        return self._result("forward", *(f[:2] if f else ("completed", "done")))

    def _turn(self, deg: float) -> MotionResult:
        self.log.append(("turn", deg))
        f = self._forced("turn")
        if f and not f[2]:
            return self._result("turn", f[0], f[1])
        a = self.turn_gain * deg
        self.yaw = (self.yaw + math.radians(a) + math.pi) % (2 * math.pi) - math.pi
        return self._result("turn", *(f[:2] if f else ("completed", "target")), yaw=a)

    def turn_left(self, deg: float) -> MotionResult:
        return self._turn(abs(deg))

    def turn_right(self, deg: float) -> MotionResult:
        return self._turn(-abs(deg))

    def stop(self) -> bool:
        self.stops += 1
        return True

    def get_status(self) -> dict:
        return {"state": "idle", "estop": False}


class SimPoseSource:
    """'Measures' the SimRobot's true pose. noise_m / noise_deg: Gaussian measurement noise."""

    source = "sim"

    def __init__(self, robot: SimRobot, clock, noise_m: float = 0.0, noise_deg: float = 0.0, seed: int = 1,
                 fail_after: int | None = None):
        self.r, self.clock = robot, clock
        self.noise_m, self.noise_deg = noise_m, noise_deg
        self.rng = random.Random(seed)
        self.n = 0
        self.fail_after = fail_after
        self._last = None

    def latest(self, robot_id):
        return self._last

    def invalidate(self, robot_id):
        self._last = None

    def request(self, robot_id, reason):
        if self._last is not None:
            return self._last
        self.n += 1
        if self.fail_after is not None and self.n > self.fail_after:
            return None
        g = self.rng.gauss
        self._last = PoseSample(robot_id, self.r.x + g(0, self.noise_m) if self.noise_m else self.r.x,
                                self.r.y + g(0, self.noise_m) if self.noise_m else self.r.y,
                                self.r.yaw + math.radians(g(0, self.noise_deg)) if self.noise_deg else self.r.yaw,
                                self.clock(), self.source)
        return self._last


__all__ = ["SimRobot", "SimPoseSource"]

"""Shared simulated robot pieces for the live fleet tests (motion and pose are SIMULATED)."""
from __future__ import annotations

import math
import time

from localization.nav.sim_robot import SimPoseSource, SimRobot


class TrailSim(SimRobot):
    """SimRobot that records its true position along each forward (sampled every 2 cm)."""

    def move_forward(self, step_mm, ms):
        x0, y0 = self.x, self.y
        r = super().move_forward(step_mm, ms)
        n = max(1, int(math.hypot(self.x - x0, self.y - y0) / 0.02))
        self.trail = getattr(self, "trail", []) + [(x0 + (self.x - x0) * k / n, y0 + (self.y - y0) * k / n)
                                                   for k in range(1, n + 1)]
        return r


class SimPose(SimPoseSource):
    """Like open_loop.DeadReckoningPose: stamp strictly after the motion end (Windows clock ~15 ms)."""

    def request(self, robot_id, reason):
        if self._last is None:
            time.sleep(0.02)
        return super().request(robot_id, reason)

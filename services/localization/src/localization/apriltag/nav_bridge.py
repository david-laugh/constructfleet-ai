"""AprilTag fused pose -> existing navigation interfaces (no change to the A* / follower algorithms).

    TagPoseSource     nav/pose_source.PoseSource for nav/executor.PathFollower: the CORRECTED map pose, valid only
                      while TagLocalizer says motion_allowed; after every motion a pose newer than the motion end is
                      required (invalidate / request). An unsafe or unknown pose = no pose = the follower stops.
                      Large corrections move the pose off the planned path -> the follower's existing deviation
                      check (deviation_replan_m) re-plans; nothing else is needed in the follower.
    publish_fused     NavigationFoundation.update_robot_pose(MapPoseObservation(source="apriltag_fused")) so the
                      existing RobotPose publication (dogistics/robots/{id}/pose) carries the corrected pose.
"""
from __future__ import annotations

import math
import time
from typing import Callable

from localization.nav.pose_source import PoseSample


class TagPoseSource:
    hold_until_motion = False

    def __init__(self, localizer, wait_s: float = 3.0, poll_s: float = 0.05, clock: Callable[[], float] = time.time,
                 sleep: Callable[[float], None] = time.sleep):
        self.loc, self.wait_s, self.poll_s, self.clock, self.sleep = localizer, wait_s, poll_s, clock, sleep
        self._floor: dict[str, float] = {}
        self.last_reason: str | None = None

    def latest(self, robot_id: str) -> PoseSample | None:
        if robot_id != self.loc.rid:
            return None
        p = self.loc.pose(self.clock())
        self.last_reason = p.reason
        if p.base is None or p.stamp is None:
            return None
        if p.stamp <= self._floor.get(robot_id, -math.inf):
            return None
        return PoseSample(robot_id, p.base[0], p.base[1], p.base[2], p.stamp, f"apriltag_fused:{p.status}",
                          p.motion_allowed, p.pos_std_m, p.yaw_std_rad)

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


def publish_fused(nav, localizer) -> dict | None:
    """Feed the corrected pose into NavigationFoundation (LocalizationManager) when it may be used."""
    from localization.nav.frames import Pose2D
    from localization.nav.localization import MapPoseObservation

    p = localizer.pose()
    if p.base is None or not p.motion_allowed or nav.loc.map_id is None:
        return None
    obs = MapPoseObservation(localizer.rid, p.stamp, Pose2D(*p.base), nav.loc.map_id, nav.loc.map_version,
                             source="apriltag_fused", position_std_m=p.pos_std_m, heading_std_rad=p.yaw_std_rad,
                             timestamp_basis="pc_receive")
    return nav.update_robot_pose(obs)


__all__ = ["TagPoseSource", "publish_fused"]

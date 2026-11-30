"""Real-motion plumbing shared by every live mission: one command owner per robot, pose validity for motion, a
recorder for every command. Observe mode and motion mode use the SAME pose contract (apriltag/nav_bridge.
TagPoseSource on the robot's own TagLocalizer = SLAM <-> map registration + direct marker fixes); motion mode adds:

    ControlLease      exactly one owner per robot ("nav" = LivePolicy / PathFollower, "hopper" = hopper_run, ...).
                      Commands from a non-owner are refused (never reach MQTT). Hand-over only when the robot is
                      stopped and the previous owner's job is finished.
    LeasedActuator    the owner's view of the robot link: refuses when not owner, marks the AprilTag pipeline as
                      moving (fixes only from still frames, H-4), records every command + result
    MotionPoseGate    a pose for MOTION must be valid (TagLocalizer motion_allowed), fresh, with position std below
                      a limit, and must not jump (> reachable distance since the last accepted sample + 3 sigma)
STOP is never refused (any owner, or no owner, may stop a robot). Firmware sonar stop and E-STOP stay in firmware.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass


# upper bounds of one command's motion (for the pose uncertainty after it, not for control):
#   forward / backward: RobotSpec 0.091 / 0.068 m/s x 1.5 (12-01 T1: 2 x ~9-10 cm per 1.1 s step, marker-measured)
#   turn drift: 12-01 rotation survey, 13 x 30 deg in place moved the body ~0.3 m (~2.3 cm per 30 deg) -> 3 cm
MOTION_BOUND = {"forward_mps": 0.091 * 1.5, "backward_mps": 0.068 * 1.5, "turn_drift_m_per_30deg": 0.03}


class ControlLease:
    def __init__(self, robot_id: str, owner: str | None = "nav", recorder=None):
        self.robot_id, self.owner = robot_id, owner
        self.lock = threading.Lock()
        self.rec = recorder
        self.history: list[dict] = []

    def transfer(self, frm: str | None, to: str | None, why: str, checks: dict | None = None) -> bool:
        with self.lock:
            ok = self.owner == frm and all((checks or {}).values())
            self.history.append({"t": time.time(), "from": frm, "to": to, "ok": ok, "why": why,
                                 "checks": checks or {}, "owner_before": self.owner})
            if ok:
                self.owner = to
        if self.rec:
            self.rec.event("control", self.robot_id, owner_from=frm, owner_to=to, ok=ok, why=why, checks=checks or {})
        return ok


class LeasedActuator:
    """Owner-bound view of a MechDogMqttLink (or a simulated robot with the same methods)."""

    def __init__(self, link, lease: ControlLease, owner: str, pipe=None, recorder=None, odo=None):
        self.link, self.lease, self.owner, self.pipe, self.rec = link, lease, owner, pipe, recorder
        self.odo = odo                       # nav/odometry_ref.OdometryRef (dead-reckoning reference) or None
        self.refused = 0
        self.last: dict | None = None         # last command + result (dashboard robot panel)

    def _refuse(self, kind, why):
        from localization.robot.bridge import MotionResult
        self.refused += 1
        self.last = {"t": time.time(), "cmd": kind, "status": "rejected", "reason": why}
        if self.rec:
            self.rec.event("command_refused", self.lease.robot_id, cmd=kind, owner=self.owner, why=why)
        return MotionResult(0, kind, "rejected", why, 0, None, None, None, {})

    def _do(self, kind, fn, *args):
        if self.lease.owner != self.owner:
            return self._refuse(kind, f"control lease held by {self.lease.owner!r}, not {self.owner!r}")
        if self.pipe is not None:
            self.pipe.set_moving(True)
        t0 = time.time()
        try:
            r = fn(*args)
        finally:
            if self.pipe is not None:
                self.pipe.set_moving(False)
        if self.odo is not None:
            self.odo.on_command(kind, args, r)
        self._note_motion(kind, args, r)
        self.last = {"t": time.time(), "cmd": kind, "args": list(args), "status": getattr(r, "status", None),
                     "reason": getattr(r, "reason", None)}
        if self.rec:
            self.rec.event("command", self.lease.robot_id, owner=self.owner, cmd=kind, args=list(args),
                           status=getattr(r, "status", None), reason=getattr(r, "reason", None),
                           sonar=[getattr(r, "sonar_cm_before", None), getattr(r, "sonar_cm_after", None)],
                           yaw=getattr(r, "yaw_deg", None), dt=round(time.time() - t0, 2))
        return r

    def _note_motion(self, kind, args, r):
        """Tell the robot's TagLocalizer how far this command may have moved it (upper bound), so a stale
        prediction is not trusted after the motion (fusion.note_motion). Turns include the measured in-place drift."""
        loc = getattr(self.pipe, "loc", None)
        if loc is None or not hasattr(loc, "note_motion"):
            return
        if kind in ("FORWARD", "BACKWARD"):
            v = MOTION_BOUND["forward_mps"] if kind == "FORWARD" else MOTION_BOUND["backward_mps"]
            dist, rot = v * float(args[1]) / 1000.0, math.radians(5.0)
        else:
            deg = abs(float(getattr(r, "yaw_deg", None) or args[0]))
            dist, rot = MOTION_BOUND["turn_drift_m_per_30deg"] * deg / 30.0, math.radians(deg) * 0.2 + math.radians(3)
        try:
            loc.note_motion(dist, rot, f"{kind} {list(args)}")
        except Exception:  # noqa: BLE001
            pass

    def move_forward(self, step_mm, ms):
        return self._do("FORWARD", self.link.move_forward, step_mm, ms)

    def move_backward(self, step_mm, ms):
        return self._do("BACKWARD", self.link.move_backward, step_mm, ms)

    def turn_left(self, deg):
        return self._do("TURN_LEFT", self.link.turn_left, deg)

    def turn_right(self, deg):
        return self._do("TURN_RIGHT", self.link.turn_right, deg)

    def stop(self):                      # never refused
        if self.rec:
            self.rec.event("command", self.lease.robot_id, owner=self.owner, cmd="STOP")
        return self.link.stop()

    def __getattr__(self, name):         # telemetry / posture / gait: read-through (posture changes are owner-checked)
        if name in ("set_posture", "gait_on", "calibrate_gyro"):
            fn = getattr(self.link, name)

            def guarded(*a, **k):
                if self.lease.owner != self.owner:
                    return {"status": "rejected", "reason": f"lease held by {self.lease.owner!r}"}
                if self.rec:
                    self.rec.event("command", self.lease.robot_id, owner=self.owner, cmd=name.upper(), args=list(a))
                return fn(*a, **k)
            return guarded
        return getattr(self.link, name)


@dataclass
class PoseGateConfig:
    max_std_m: float = 0.15         # fused position std above this: no motion
    max_age_s: float = 2.0
    speed_mps: float = 0.091 * 1.2  # measured forward speed x margin
    jump_sigma: float = 3.0
    jump_floor_m: float = 0.10


class MotionPoseGate:
    """Wraps a PoseSource (TagPoseSource): samples for motion are marked invalid when uncertain / stale / jumping."""

    def __init__(self, inner, cfg: PoseGateConfig | None = None, recorder=None, robot_id: str | None = None,
                 clock=time.time):
        self.inner, self.cfg, self.rec, self.rid, self.clock = inner, cfg or PoseGateConfig(), recorder, robot_id, clock
        self.last = None
        self.rejects: dict[str, int] = {}
        self.source = getattr(inner, "source", "apriltag")

    def _check(self, s):
        if s is None:
            return None
        why = None
        c = self.cfg
        if not getattr(s, "valid", True):
            why = "not motion_allowed"
        elif s.position_std_m is not None and s.position_std_m > c.max_std_m:
            why = f"position std {s.position_std_m:.2f} m > {c.max_std_m}"
        elif self.clock() - s.stamp > c.max_age_s:
            why = f"pose {self.clock() - s.stamp:.1f} s old"
        elif self.last is not None:
            dt = max(0.0, s.stamp - self.last.stamp)
            reach = c.speed_mps * dt + c.jump_sigma * (s.position_std_m or 0.04) + c.jump_floor_m
            d = math.hypot(s.x_m - self.last.x_m, s.y_m - self.last.y_m)
            if d > reach:
                why = f"pose jump {d:.2f} m > reachable {reach:.2f} m"
                # a real re-localisation (e.g. first marker after SLAM drift) shows up as the SAME new place
                # several times in a row: accept it after 3 agreeing samples (recorded), never from one sample
                self._pending = [q for q in getattr(self, "_pending", [])
                                 if math.hypot(q.x_m - s.x_m, q.y_m - s.y_m) < 0.05] + [s]
                if len(self._pending) >= 3:
                    if self.rec:
                        self.rec.event("pose_reset", self.rid or s.robot_id, jump_m=round(d, 3),
                                       pose=[s.x_m, s.y_m, s.yaw_rad], samples=3)
                    self._pending = []
                    self.last = s
                    return s
        if why:
            self.rejects[why.split(" ")[0]] = self.rejects.get(why.split(" ")[0], 0) + 1
            key = why.split(" ")[0]
            now = self.clock()
            if self.rec and (key != getattr(self, "_last_key", None) or now - getattr(self, "_last_ev", 0.0) > 5.0):
                self._last_key, self._last_ev = key, now          # throttled: same reason at most every 5 s
                self.rec.event("pose_rejected", self.rid or s.robot_id, why=why, pose=[s.x_m, s.y_m, s.yaw_rad],
                               std=s.position_std_m, source=s.source)
            from dataclasses import replace
            return replace(s, valid=False)
        self.last = s
        return s

    def latest(self, robot_id):
        return self._check(self.inner.latest(robot_id))

    def request(self, robot_id, reason):
        return self._check(self.inner.request(robot_id, reason))

    def invalidate(self, robot_id):
        return self.inner.invalidate(robot_id)


__all__ = ["ControlLease", "LeasedActuator", "PoseGateConfig", "MotionPoseGate"]

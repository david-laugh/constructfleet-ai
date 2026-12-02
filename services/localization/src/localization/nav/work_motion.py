"""Straight work motions (12-02): the coordinator's formation moves (blade push, back-off, carry segment, short
alignment) executed as a line segment with path-return steering, NOT as a global plan.

Why separate from the A*/MAPPO planner: in a formation the teammates stand 0.3 m apart on purpose and the pushed
material lies ON the path; the planner (teammate clearance, materials as obstacles) would refuse exactly the motion
the process needs. The coordinator FSM owns the formation geometry; this module only drives one robot along its
segment and keeps it ON the segment:

    segment       start pose (measured when the request arrives) -> goal
    path return   pure pursuit: steer to the point `lookahead_m` ahead of the projection on the segment, so a lateral
                  drift (measured 0.12-0.20 m per m to the left) is pulled back to the line instead of accumulating
    forward       TURN_*_15/30DEG to face the pursuit point when the heading error exceeds `turn_deadband_deg`,
                  then FORWARD_10CM / FORWARD_20CM (20 only while more than 0.25 m remain)
    backward      the robot keeps facing AWAY from the goal (blade formations must not turn in place); heading is
                  corrected with small turns only when the error exceeds `back_turn_deg`, then BACKWARD_10CM
    arrival       along-track remaining <= tol (the 10 cm step granularity of the gait: tol >= 0.05 m)
Every command goes through the robot's own actuator (Bridge gate path for --remote-exec robots). A refused / lost
command is retried with a fresh pose (max `max_refusals`), then the move fails with the reason. The result reports
the largest cross-track error seen (path-deviation metric for the run report).
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

from localization.nav.live_policy import STEP_MS


@dataclass
class WorkMotionConfig:
    tol_m: float = 0.06
    lookahead_m: float = 0.20          # 12-02 run 4: 0.25 m / 12 deg let the measured left drift reach 0.11 m cross-track
    turn_deadband_deg: float = 8.0     # (lanes 0.30 m apart -> body contact 0.21 m); 0.20 m / 8 deg keeps it smaller
    back_turn_deg: float = 20.0
    max_steps: int = 60
    max_refusals: int = 4
    pose_wait_s: float = 2.0


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _pose(robot):
    rid = robot.robot_id
    s = robot.poses.request(rid, "work_motion")
    if s is None or not getattr(s, "valid", True):
        return None
    return s


def straight_move(robot, goal: tuple[float, float], backward: bool = False, should_abort=lambda: False,
                  cfg: WorkMotionConfig | None = None) -> dict:
    cfg = cfg or WorkMotionConfig()
    s = _pose(robot)
    if s is None:
        return {"status": "failed", "reason": "pose unknown: refusing to move", "steps": 0, "max_xte_m": None}
    sx, sy = s.x_m, s.y_m
    gx, gy = goal
    L = math.hypot(gx - sx, gy - sy)
    if L <= cfg.tol_m:
        return {"status": "arrived", "reason": f"already within {cfg.tol_m} m", "steps": 0, "max_xte_m": 0.0}
    ux, uy = (gx - sx) / L, (gy - sy) / L
    steps, refusals, max_xte = 0, 0, 0.0
    log: list[dict] = []
    a = robot.actuator
    while steps < cfg.max_steps:
        if should_abort():
            return {"status": "failed", "reason": "preempted / stopped", "steps": steps, "max_xte_m": round(max_xte, 3),
                    "log": log}
        s = _pose(robot)
        if s is None:
            return {"status": "failed", "reason": "pose lost during the work motion", "steps": steps,
                    "max_xte_m": round(max_xte, 3), "log": log}
        px, py, yaw = s.x_m, s.y_m, s.yaw_rad
        along = (px - sx) * ux + (py - sy) * uy                 # progress along the segment
        xte = -(px - sx) * uy + (py - sy) * ux                  # + = left of the segment
        max_xte = max(max_xte, abs(xte))
        remain = L - along
        if remain <= cfg.tol_m:
            return {"status": "arrived", "reason": f"segment end (remaining {remain:+.3f} m, cross-track "
                                                   f"{xte:+.3f} m)", "steps": steps, "max_xte_m": round(max_xte, 3),
                    "final_xte_m": round(xte, 3), "log": log}
        la = min(L, max(along, 0.0) + cfg.lookahead_m)
        tx, ty = sx + ux * la, sy + uy * la                     # pursuit point ON the segment
        want = math.atan2(ty - py, tx - px)
        if backward:
            want = _wrap(want + math.pi)                        # face away from the pursuit point
        err = _wrap(want - yaw)
        dead = cfg.back_turn_deg if backward else cfg.turn_deadband_deg
        if abs(math.degrees(err)) > dead:
            deg = 30.0 if abs(math.degrees(err)) >= 37.5 else 15.0
            act = "TURN_LEFT" if err > 0 else "TURN_RIGHT"
            r = a.turn_left(deg) if err > 0 else a.turn_right(deg)
            act = f"{act}_{int(deg)}DEG"
        elif backward:
            act = "BACKWARD_10CM"
            r = a.move_backward(50, STEP_MS[act]) if hasattr(a, "move_backward") else None
            if r is None:
                return {"status": "failed", "reason": "actuator has no BACKWARD", "steps": steps,
                        "max_xte_m": round(max_xte, 3), "log": log}
        else:
            act = "FORWARD_20CM" if remain > 0.25 else "FORWARD_10CM"
            r = a.move_forward(50, STEP_MS[act])
        steps += 1
        st = getattr(r, "status", "completed") if r is not None and r is not True else "completed"
        log.append({"t": time.time(), "action": act, "status": st, "reason": getattr(r, "reason", None),
                    "pose": [round(px, 3), round(py, 3), round(math.degrees(yaw), 1)], "xte_m": round(xte, 3),
                    "remain_m": round(remain, 3)})
        if st not in ("completed", "stopped"):
            refusals += 1
            if refusals > cfg.max_refusals:
                return {"status": "failed", "reason": f"{act} {st}: {getattr(r, 'reason', None)} "
                                                      f"({refusals} refusals)", "steps": steps,
                        "max_xte_m": round(max_xte, 3), "log": log}
            time.sleep(0.4)
            continue
        if st == "stopped" and getattr(r, "reason", None) in ("sonar_stop", "near_lock") and not backward:
            return {"status": "blocked", "reason": f"sonar stop at {remain:.2f} m before the segment end",
                    "steps": steps, "max_xte_m": round(max_xte, 3), "log": log}
    return {"status": "failed", "reason": f"step limit {cfg.max_steps}", "steps": steps,
            "max_xte_m": round(max_xte, 3), "log": log}


__all__ = ["WorkMotionConfig", "straight_move"]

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
    12-02 (real robots): the return angle grows with the deviation (look-ahead shrinks with |cross-track|), the
    per-robot lateral drift is estimated step by step and aimed against (feed-forward), only 10 cm steps while
    off the line, stale poses are not used, and a deviation beyond max_xte_m stops the move (blocked -> re-plan)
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
    turn_deadband_deg: float = 10.0    # 12-02: 10 deg with the 15/30 deg turn steps + drift feed-forward (bench: max 0.057 m, mean 0.044 m vs 0.066 / 0.053 m at 8 deg without)
    back_turn_deg: float = 20.0
    max_steps: int = 60
    max_refusals: int = 4
    pose_wait_s: float = 2.0
    # 12-02 실물 준비: 이탈한 만큼 각도를 조절 (회전은 Bridge 게이트 규칙상 15° / 30° 만)
    lookahead_min_m: float = 0.10      # 옆 오차가 클수록 앞을 보는 거리를 줄여 복귀 각을 키움: L = max(min, L0 - k |xte|)
    lookahead_gain: float = 0.8
    short_step_xte_m: float = 0.06     # 옆 오차가 이보다 크면 10 cm 걸음만 (자주 바로잡음)
    max_xte_m: float = 0.25            # 이보다 벗어나면 멈추고 'blocked' (경로 계획이 다시 계획) - 벽·팀원과 닿기 전에
    drift_ff: bool = True              # 걸음마다 옆 밀림(m/m)을 추정해 반대쪽으로 미리 겨눔 (실측 왼쪽 0.12~0.20 m/m)
    drift_alpha: float = 0.5           # 밀림 추정 지수평균 가중치
    drift_max: float = 0.30
    max_pose_age_s: float = 1.0        # 이보다 오래된 위치로는 걷지 않음 (실물 SLAM/마커는 느림) - pose_wait_s 까지 기다림


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _pose(robot, cfg: "WorkMotionConfig | None" = None):
    """유효한 위치. cfg 가 있으면 측정 시각(stamp)이 max_pose_age_s 안인 위치만 (pose_wait_s 까지 다시 요청)."""
    rid = robot.robot_id
    end = time.time() + (cfg.pose_wait_s if cfg else 0.0)
    while True:
        s = robot.poses.request(rid, "work_motion")
        if s is not None and getattr(s, "valid", True):
            st = getattr(s, "stamp", None)
            if cfg is None or st is None or time.time() - float(st) <= cfg.max_pose_age_s:
                return s
        if time.time() >= end:
            return None
        time.sleep(0.1)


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
    drift = 0.0                     # 추정 옆 밀림 [m/m], + = 왼쪽
    prev = None                     # (along, xte, 직전 동작이 직진이었는지)
    while steps < cfg.max_steps:
        if should_abort():
            return {"status": "failed", "reason": "preempted / stopped", "steps": steps, "max_xte_m": round(max_xte, 3),
                    "log": log}
        s = _pose(robot, cfg)
        if s is None:
            return {"status": "failed", "reason": "pose lost / stale during the work motion", "steps": steps,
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
        if abs(xte) > cfg.max_xte_m:
            return {"status": "blocked", "reason": f"path deviation {xte:+.2f} m > {cfg.max_xte_m:.2f} m (stopped, re-plan)",
                    "steps": steps, "max_xte_m": round(max_xte, 3), "log": log}
        if prev is not None and prev[2] and not backward:      # 직진 한 걸음 동안의 옆 변화 → 밀림 추정
            d_al = along - prev[0]
            if d_al > 0.04:
                rate = max(-cfg.drift_max, min(cfg.drift_max, (xte - prev[1]) / d_al))
                drift = rate if steps <= 1 else (1 - cfg.drift_alpha) * drift + cfg.drift_alpha * rate
        look = max(cfg.lookahead_min_m, cfg.lookahead_m - cfg.lookahead_gain * abs(xte))
        la = min(L, max(along, 0.0) + look)
        tx, ty = sx + ux * la, sy + uy * la                     # pursuit point ON the segment
        want = math.atan2(ty - py, tx - px)
        if cfg.drift_ff and not backward:
            want -= math.atan(drift)                             # 밀리는 쪽 반대로 미리 겨눔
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
            act = "FORWARD_20CM" if remain > 0.25 and abs(xte) <= cfg.short_step_xte_m else "FORWARD_10CM"
            r = a.move_forward(50, STEP_MS[act])
        steps += 1
        st = getattr(r, "status", "completed") if r is not None and r is not True else "completed"
        log.append({"t": time.time(), "action": act, "status": st, "reason": getattr(r, "reason", None),
                    "pose": [round(px, 3), round(py, 3), round(math.degrees(yaw), 1)], "xte_m": round(xte, 3),
                    "remain_m": round(remain, 3), "look_m": round(look, 3), "drift": round(drift, 3)})
        prev = (along, xte, act.startswith("FORWARD"))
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

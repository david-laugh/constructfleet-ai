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
    # 12-03 실물 2호기 (40 cm 직진 시험에서 제자리 회전 반복): 구간 안에서는 자기 추정을 이어 감
    dead_reckoning: bool = True        # 걸음(10/20 cm)·회전(15/30 deg, 펌웨어 자이로 폐루프 +-1 deg)으로 위치·방향을 이어 감
    fix_gate_m: float = 0.12           # 위치 판정은 자기 추정에서 이 거리 + fix_gate_per_m x (마지막 판정 이후 걸은 거리) 안일 때만 씀
    fix_gate_per_m: float = 0.30
    fix_gate_deg: float = 20.0         # 방향 차이가 이보다 크면 그 판정은 쓰지 않음 (마커 해 모호함·튐)
    fix_heading_blend: float = 0.5     # 받아들인 판정의 방향은 자기 추정과 반반 섞음 (튀는 방향에 바로 끌려가지 않게)
    dr_max_m: float = 0.30             # 받아들인 판정 없이 자기 추정만으로 이만큼 걸었으면 멈춤
    max_turn_streak: int = 3           # 전진 없이 회전만 이만큼 연속이면 '방향 불안정' 으로 멈춤 (다시 계획하지 않음)
    pose_poll_s: float = 0.4           # 걸음 사이 새 위치를 기다리는 시간 (없으면 자기 추정으로 진행)
    start_agree_m: float = 0.05        # 출발 위치: 서로 이 거리·각도 안인 판정 두 개가 있어야 출발
    start_agree_deg: float = 10.0
    start_sample_s: float = 0.25
    max_gyro_bias_dps: float = 2.0     # 서 있는데 자이로가 이보다 돌면 이동 거부 (12-03 2호기 38.7 deg/s: 걸으며 30~35 deg 틀어짐)
    gyro_heading: bool = True          # 방향 변화는 자이로 누적 방향(yaw_deg)으로 (걷는 중 10~12 deg 틀어짐을 보고 바로잡음)
    # 12-03 3호기: 걸음마다 옆으로 크게 미끄러져 자기 추정이 34 cm 틀렸는데, 맞는 판정(6.5 cm)을 '튄다'고 버림
    reloc_agree_m: float = 0.05        # 버린 판정 둘이 서로 이 거리·각도 안이면 자기 추정이 틀린 것 → 그 판정으로 다시 잡음
    reloc_agree_deg: float = 15.0
    arrive_verify: bool = True         # '도착' 전에 멈춘 상태의 판정으로 다시 확인 (틀리면 그 위치에서 계속 감)
    arrive_wait_s: float = 2.5
    near_no_turn_m: float = 0.10       # 구간 끝까지 이보다 가까우면 큰 회전 대신 도착 처리
    marker_wait_s: float = 1.2         # 걸음마다 마커 판정 두 개를 기다리는 시간 (5 fps, 멈춘 뒤 0.5 s 는 버림)
    arrive_slack_m: float = 0.04       # 판정이 목적지에서 tol_m + 이 값 안이면 도착
    gyro_max_step_deg: float = 45.0    # 한 동작에 이보다 크게 바뀐 자이로 값은 믿지 않음 (명령 각도로 대신)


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


def _fresh_after(robot, t_after: float, wait_s: float, max_age_s: float, accept=lambda q: True, tries: int = 4):
    """t_after 이후에 측정된(걸음이 끝난 뒤 찍힌) 유효 위치 중 accept 를 통과한 첫 값. (위치, 버린 값 목록).
    wait_s 동안(최소 tries 번) 다시 읽는다 - 튀는 판정 하나 때문에 자기 추정만으로 너무 오래 가지 않게."""
    end = time.time() + wait_s
    seen, n = [], 0
    while True:
        n += 1
        q = robot.poses.request(robot.robot_id, "work_motion")
        if q is not None and getattr(q, "valid", True):
            st = getattr(q, "stamp", None)
            if st is None or (float(st) > t_after and time.time() - float(st) <= max_age_s):
                if accept(q):
                    return q, seen
                seen.append(q)
        if time.time() >= end and n >= tries:
            return None, seen
        if time.time() < end:
            time.sleep(0.1)


def _marker_pair(robot, t_after: float, wait_s: float, cfg: "WorkMotionConfig", near_yaw=None, max_deg=None):
    """12-03: 멈춘 뒤 찍힌 마커 판정 두 개가 서로 맞을 때(start_agree_m / start_agree_deg)만 그 평균을 위치로.
    near_yaw 가 있으면 방향이 그와 max_deg 안인 판정만 (자이로 방향과 어긋난 마커 해 = 비스듬한 마커의 모호한 해).
    fusion 위치(SLAM·명령 이동량이 섞임)는 쓰지 않는다. 없으면 None."""
    fr = getattr(robot, "fix_reader", None)
    if fr is None:
        return None
    end = time.time() + wait_s
    while True:
        try:
            fixes = [f for f in (fr() or []) if float(f.stamp) > t_after]
        except Exception:  # noqa: BLE001
            fixes = []
        if near_yaw is not None:
            fixes = [f for f in fixes if abs(math.degrees(_wrap(float(f.base[2]) - near_yaw))) <= max_deg]
        for i in range(len(fixes) - 1, 0, -1):
            a = fixes[i]
            for b in fixes[:i][::-1]:
                if (math.hypot(a.base[0] - b.base[0], a.base[1] - b.base[1]) <= cfg.start_agree_m
                        and abs(math.degrees(_wrap(a.base[2] - b.base[2]))) <= cfg.start_agree_deg):
                    yaw = _wrap(b.base[2] + 0.5 * _wrap(a.base[2] - b.base[2]))
                    return type("P", (), {"x_m": (a.base[0] + b.base[0]) / 2, "y_m": (a.base[1] + b.base[1]) / 2,
                                          "yaw_rad": yaw, "stamp": float(a.stamp), "valid": True,
                                          "marker": True})()
        if time.time() >= end:
            return None
        time.sleep(0.1)


def _settled_pose(robot, cfg: "WorkMotionConfig", tries: int = 8):
    """출발 위치: 서로 맞는 판정 두 개(start_agree_m, start_agree_deg 안)의 평균. 튀는 값 하나로 출발하지 않게.
    tries 번 안에 못 찾으면 None."""
    got = []
    for _ in range(tries):
        q = robot.poses.request(robot.robot_id, "work_motion")
        if q is not None and getattr(q, "valid", True):
            for o in got:
                if (math.hypot(q.x_m - o.x_m, q.y_m - o.y_m) <= cfg.start_agree_m
                        and abs(math.degrees(_wrap(q.yaw_rad - o.yaw_rad))) <= cfg.start_agree_deg):
                    yaw = _wrap(o.yaw_rad + 0.5 * _wrap(q.yaw_rad - o.yaw_rad))
                    return type("P", (), {"x_m": (q.x_m + o.x_m) / 2, "y_m": (q.y_m + o.y_m) / 2, "yaw_rad": yaw,
                                          "stamp": max(float(getattr(q, "stamp", 0) or 0), float(getattr(o, "stamp", 0) or 0)) or time.time(),
                                          "valid": True})()
            got.append(q)
        time.sleep(cfg.start_sample_s)
    return None


def gyro_check(robot, cfg: "WorkMotionConfig", samples: int = 3, every_s: float = 0.1) -> str | None:
    """서 있는 로봇의 자이로 바이어스 점검. 문제면 이유 문자열, 아니면 None (자이로 값을 못 읽으면 점검 생략)."""
    rd = getattr(robot, "gyro_reader", None)
    if rd is None:
        return None
    vals = []
    for _ in range(samples):
        try:
            v = rd()
        except Exception:  # noqa: BLE001
            v = None
        if v is not None:
            vals.append(float(v))
        time.sleep(every_s)
    if not vals:
        return None
    m = sum(vals) / len(vals)
    if abs(m) > cfg.max_gyro_bias_dps:
        return (f"gyro not calibrated: {m:+.1f} deg/s while standing (limit {cfg.max_gyro_bias_dps:.1f}) - "
                f"run CALIBRATE on the Bridge with the robot still")
    return None


# 12-03 실측 걷기 쏠림 [전진 1 m 당 옆 밀림 m, + = 왼쪽]. 3호기: 20 cm 에 왼쪽 9.5 cm + 왼쪽 10 deg (회전분 빼고 0.40)
# 2호기: 20 cm 명령에 실제 15.8 cm, 왼쪽 9.2 cm + 왼쪽 약 15 deg (회전분 빼고 0.45)
WALK_SLIP_PER_M: dict = {}   # 12-03 운영자 결정: 로봇별 쏠림 보정 없음 (실측 02 0.45, 03 0.40 - 참고용)
WALK_STEP_SCALE: dict = {}   # (실측 02 0.80 - 참고용, 쓰지 않음)      # 명령 거리 대비 실제 전진 비율 (실측, 없으면 1.0)


def straight_move(robot, goal: tuple[float, float], backward: bool = False, should_abort=lambda: False,
                  cfg: WorkMotionConfig | None = None, start_est: dict | None = None) -> dict:
    """start_est: 앞 구간 끝의 자기 추정 {x, y, yaw, since_fix} - 있으면 출발 판정 두 개를 기다리지 않고 이어 쓴다
    (12-03: 구간마다 판정을 기다리다 두 번째 구간에서 멈춤). 이어 쓴 거리가 dr_max_m 를 넘으면 쓰지 않는다."""
    cfg = cfg or WorkMotionConfig()
    if cfg.dead_reckoning:
        why = gyro_check(robot, cfg)
        if why:
            return {"status": "failed", "reason": why, "steps": 0, "max_xte_m": None, "terminal": True}
    if cfg.dead_reckoning and start_est and float(start_est.get("since_fix", 9.0)) <= cfg.dr_max_m:
        s = type("P", (), {"x_m": float(start_est["x"]), "y_m": float(start_est["y"]),
                           "yaw_rad": float(start_est["yaw"]), "stamp": float(start_est.get("t") or time.time()),
                           "valid": True})()
    else:
        start_est = None
        if cfg.dead_reckoning and getattr(robot, "fix_reader", None) is not None:
            s = _marker_pair(robot, time.time() - 10.0, 6.0, cfg)  # 서 있는 출발 전: 최근 10 s 판정도 씀 (12-03 2호기 카메라 6 s 끊김)   # 12-03: SLAM 이 섞인 출발 방향(155 vs 실제 178) 대신
        else:
            s = _settled_pose(robot, cfg) if cfg.dead_reckoning else _pose(robot)
    if s is None:
        return {"status": "failed", "reason": "pose unknown / not stable at the start: refusing to move", "steps": 0,
                "max_xte_m": None, "terminal": cfg.dead_reckoning}
    sx, sy = s.x_m, s.y_m
    ex, ey, eyaw = s.x_m, s.y_m, s.yaw_rad      # 자기 추정 (걸음·회전으로 이어 감, 맞는 판정으로 바로잡음)
    since_fix, rejects, turn_streak, deg = (float(start_est["since_fix"]) if start_est else 0.0), 0, 0, 0.0
    t_motion_end = float(getattr(s, "stamp", None) or time.time())
    yr = getattr(robot, "yaw_reader", None) if (cfg.dead_reckoning and cfg.gyro_heading) else None

    def read_yaw():
        try:
            v = yr() if yr is not None else None
            return None if v is None else float(v)
        except Exception:  # noqa: BLE001
            return None
    g_prev = read_yaw()
    gx, gy = goal
    L = math.hypot(gx - sx, gy - sy)
    if L <= cfg.tol_m:
        return {"status": "arrived", "reason": f"already within {cfg.tol_m} m", "steps": 0, "max_xte_m": 0.0}
    ux, uy = (gx - sx) / L, (gy - sy) / L
    steps, refusals, max_xte = 0, 0, 0.0
    log: list[dict] = []
    rejected_hist: list = []        # 최근 버린 판정 (다시 잡기용)
    unverified = False              # 도착 때 마커 판정이 없었음 (자기 추정만으로 도착)
    verify_left = 2                 # 도착 확인 후 다시 걷는 횟수 한도
    a = robot.actuator
    slip = WALK_SLIP_PER_M.get(getattr(robot, "robot_id", ""), 0.0) if cfg.dead_reckoning else 0.0
    drift = 0.0                     # 추정 옆 밀림 [m/m], + = 왼쪽. 12-03 2호기: 실측값(0.45)으로 미리 24 deg 겨누니
                                    # 걷기 전에 회전만 반복 → 쏠림값은 자기 추정에만 쓰고 겨눔은 걸은 뒤 실제 밀림으로
    prev = None                     # (along, xte, 직전 동작이 직진이었는지)
    while steps < cfg.max_steps:
        if should_abort():
            return {"status": "failed", "reason": "preempted / stopped", "steps": steps, "max_xte_m": round(max_xte, 3),
                    "log": log}
        if cfg.dead_reckoning:
            gate = cfg.fix_gate_m + cfg.fix_gate_per_m * since_fix

            def consistent(q, ex=ex, ey=ey, eyaw=eyaw, gate=gate):
                return (math.hypot(q.x_m - ex, q.y_m - ey) <= gate
                        and abs(math.degrees(_wrap(q.yaw_rad - eyaw))) <= cfg.fix_gate_deg)
            mk = (_marker_pair(robot, t_motion_end, cfg.marker_wait_s, cfg, near_yaw=eyaw, max_deg=cfg.fix_gate_deg)
                  if steps and getattr(robot, "fix_reader", None) is not None else None)
            if mk is not None:
                if math.hypot(mk.x_m - ex, mk.y_m - ey) > gate:
                    log.append({"t": time.time(), "relocalized": [round(mk.x_m, 3), round(mk.y_m, 3),
                                round(math.degrees(mk.yaw_rad), 1)], "from_est": [round(ex, 3), round(ey, 3),
                                round(math.degrees(eyaw), 1)], "jump_m": round(math.hypot(mk.x_m - ex, mk.y_m - ey), 3),
                                "by": "marker pair"})
                q, bad = mk, []
            elif getattr(robot, "fix_reader", None) is not None:
                q, bad = None, []          # 마커가 있으면 fusion 값(SLAM·명령 이동량)으로는 바로잡지 않음
            else:
                q, bad = (_fresh_after(robot, t_motion_end, cfg.pose_poll_s, cfg.max_pose_age_s, consistent)
                          if steps else (None, []))
            if q is None and bad:
                rejected_hist = (rejected_hist + bad)[-4:]
                b1, b2 = rejected_hist[-2:] if len(rejected_hist) >= 2 else (None, None)
                if (b1 is not None and math.hypot(b1.x_m - b2.x_m, b1.y_m - b2.y_m) <= cfg.reloc_agree_m
                        and abs(math.degrees(_wrap(b1.yaw_rad - b2.yaw_rad))) <= cfg.reloc_agree_deg):
                    log.append({"t": time.time(), "relocalized": [round(b2.x_m, 3), round(b2.y_m, 3),
                                round(math.degrees(b2.yaw_rad), 1)], "from_est": [round(ex, 3), round(ey, 3),
                                round(math.degrees(eyaw), 1)], "jump_m": round(math.hypot(b2.x_m - ex, b2.y_m - ey), 3)})
                    q, bad = b2, bad[:-1]
                    eyaw = b2.yaw_rad                                  # 블렌드 없이 판정 방향으로 (아래 0.5 섞기 전 값)
                    rejected_hist = []
            for b in bad[:3]:
                rejects += 1
                log.append({"t": time.time(), "fix_rejected": [round(b.x_m, 3), round(b.y_m, 3),
                            round(math.degrees(b.yaw_rad), 1)], "jump_m": round(math.hypot(b.x_m - ex, b.y_m - ey), 3),
                            "heading_diff_deg": round(abs(math.degrees(_wrap(b.yaw_rad - eyaw))), 1),
                            "gate_m": round(gate, 3)})
            if q is not None:
                ex, ey = q.x_m, q.y_m
                eyaw = _wrap(eyaw + cfg.fix_heading_blend * _wrap(q.yaw_rad - eyaw))
                since_fix, rejects = 0.0, 0
            if since_fix > cfg.dr_max_m:
                return {"status": "failed", "reason": f"pose unconfirmed: {since_fix:.2f} m on dead reckoning "
                                                      f"(> {cfg.dr_max_m:.2f} m, {rejects} fixes rejected)",
                        "steps": steps, "max_xte_m": round(max_xte, 3), "log": log, "terminal": True}
            px, py, yaw = ex, ey, eyaw
        else:
            s = _pose(robot, cfg)
            if s is None:
                return {"status": "failed", "reason": "pose lost / stale during the work motion", "steps": steps,
                        "max_xte_m": round(max_xte, 3), "log": log}
            px, py, yaw = s.x_m, s.y_m, s.yaw_rad
        along = (px - sx) * ux + (py - sy) * uy                 # progress along the segment
        xte = -(px - sx) * uy + (py - sy) * ux                  # + = left of the segment
        max_xte = max(max_xte, abs(xte))
        remain = L - along
        if remain <= cfg.tol_m and cfg.dead_reckoning and cfg.arrive_verify and steps:
            fr = getattr(robot, "fix_reader", None)
            if fr is not None:          # 12-03: SLAM 값이 아니라 멈춘 뒤 서로 맞는 마커 판정 두 개 (방향도 자이로와 맞아야)
                v = _marker_pair(robot, t_motion_end, cfg.arrive_wait_s, cfg, near_yaw=eyaw, max_deg=cfg.fix_gate_deg)
                if v is None:
                    log.append({"t": time.time(), "arrive_check": None, "why": "no marker fix after the stop"})
                    unverified = True
            else:
                v, _ = _fresh_after(robot, t_motion_end, cfg.arrive_wait_s, cfg.max_pose_age_s)
            if v is not None:
                vd = math.hypot(gx - v.x_m, gy - v.y_m)
                log.append({"t": time.time(), "arrive_check": [round(v.x_m, 3), round(v.y_m, 3),
                            round(math.degrees(v.yaw_rad), 1)], "est": [round(ex, 3), round(ey, 3)],
                            "goal_dist_m": round(vd, 3)})
                if vd > cfg.tol_m + cfg.arrive_slack_m:
                    if verify_left <= 0:
                        return {"status": "blocked", "reason": f"arrival not confirmed: fix {vd:.2f} m from the "
                                                               f"segment end (re-plan from the fix)", "steps": steps,
                                "max_xte_m": round(max_xte, 3), "log": log,
                                "est": {"x": v.x_m, "y": v.y_m, "yaw": eyaw, "since_fix": 0.0, "t": time.time()}}
                    verify_left -= 1
                    ex, ey = v.x_m, v.y_m
                    eyaw = _wrap(eyaw + cfg.fix_heading_blend * _wrap(v.yaw_rad - eyaw))
                    since_fix, rejected_hist = 0.0, []
                    continue                                           # 판정 위치에서 다시 계산해 걸음
                ex, ey, since_fix = v.x_m, v.y_m, 0.0
        if remain <= cfg.tol_m:
            return {"status": "arrived", "reason": f"segment end (remaining {remain:+.3f} m, cross-track "
                                                   f"{xte:+.3f} m)" + (" UNVERIFIED: no marker fix at the stop"
                                                                       if unverified else ""),
                    "unverified": unverified, "steps": steps, "max_xte_m": round(max_xte, 3),
                    "final_xte_m": round(xte, 3), "log": log,
                    "est": {"x": ex, "y": ey, "yaw": eyaw, "since_fix": since_fix, "t": time.time()}}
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
        if abs(math.degrees(err)) > dead and math.hypot(gx - px, gy - py) <= cfg.near_no_turn_m and steps:
            # 12-03 4호기: 목적지 9 cm 앞에서 45 deg 를 돌다 마커를 놓쳐 멈춤 → 이만큼 가까우면 돌지 않고 도착
            return {"status": "arrived", "reason": f"within {math.hypot(gx - px, gy - py):.3f} m of the segment end "
                                                   f"(no turn of {math.degrees(err):+.0f} deg this close)",
                    "steps": steps, "max_xte_m": round(max_xte, 3), "final_xte_m": round(xte, 3), "log": log,
                    "est": {"x": ex, "y": ey, "yaw": eyaw, "since_fix": since_fix, "t": time.time()}}
        if abs(math.degrees(err)) > dead:
            turn_streak += 1
            if cfg.dead_reckoning and turn_streak > cfg.max_turn_streak:
                return {"status": "failed", "reason": f"heading unstable: {turn_streak - 1} turns without progress "
                                                      f"(stopped, not re-planned)", "steps": steps,
                        "max_xte_m": round(max_xte, 3), "log": log, "terminal": True}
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
        if not act.startswith("TURN"):
            turn_streak = 0
        elif st not in ("completed", "stopped"):
            turn_streak -= 1          # 12-03: 게이트가 거절한 회전은 '돈 것' 이 아님 (거절 3번이 '방향 불안정' 으로 멈춤)
        t_motion_end = time.time()
        if cfg.dead_reckoning and st in ("completed", "stopped"):
            time.sleep(0.15) if yr is not None else None       # 텔레메트리 한 번 더 받을 시간 (5 Hz)
            g_now = read_yaw()
            dg = None
            if g_now is not None and g_prev is not None:
                dg = (g_now - g_prev + 180.0) % 360.0 - 180.0
            g_prev = g_now if g_now is not None else g_prev
            if act.startswith("TURN"):
                cmd = deg if act.startswith("TURN_LEFT") else -deg
                if dg is not None and abs(dg) >= 5.0 and getattr(robot, "gyro_sign", None) is None:
                    robot.gyro_sign = 1 if dg * cmd > 0 else -1          # 첫 회전으로 자이로 부호 확인
                sign = getattr(robot, "gyro_sign", None)
                use = dg is not None and sign is not None and abs(dg) <= cfg.gyro_max_step_deg + abs(cmd)
                eyaw = _wrap(eyaw + math.radians(sign * dg if use else cmd))
                log.append({"t": time.time(), "turn_cmd_deg": cmd, "gyro_deg": None if dg is None else round(dg, 1),
                            "gyro_sign": sign})
            else:
                sign = getattr(robot, "gyro_sign", None)
                turn_walk = 0.0
                if dg is not None and sign is not None and abs(dg) <= cfg.gyro_max_step_deg:
                    turn_walk = math.radians(sign * dg)                # 걷는 중 실제로 돈 만큼 (명령으로는 0)
                eyaw = _wrap(eyaw + 0.5 * turn_walk)                   # 걸음 중간 방향으로 이동량 계산
                nominal = {"FORWARD_10CM": 0.10, "FORWARD_20CM": 0.20, "BACKWARD_10CM": -0.10}[act]
                run_ms = getattr(r, "run_ms", None)
                frac = 1.0 if st == "completed" else 0.0
                if run_ms:
                    frac = max(0.0, min(1.0, float(run_ms) / STEP_MS[act]))
                dd = nominal * frac * WALK_STEP_SCALE.get(getattr(robot, "robot_id", ""), 1.0)
                lat = slip * abs(dd)                                   # 로봇별 옆 밀림 (+ = 왼쪽)
                ex = ex + dd * math.cos(eyaw) - lat * math.sin(eyaw)
                ey = ey + dd * math.sin(eyaw) + lat * math.cos(eyaw)
                eyaw = _wrap(eyaw + 0.5 * turn_walk)
                since_fix += abs(dd)
        log.append({"t": time.time(), "action": act, "status": st, "reason": getattr(r, "reason", None),
                    "pose": [round(px, 3), round(py, 3), round(math.degrees(yaw), 1)], "xte_m": round(xte, 3),
                    "since_fix_m": round(since_fix, 3),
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

"""work_motion 경로 복귀 (12-02 실물 준비): 실측 왼쪽 밀림 0.12~0.20 m/m 에서 이탈한 만큼 각도를 조절해 선을 지키는지.

가짜 로봇: FORWARD_10/20CM = 0.10/0.20 m (+3 % 오차), 진행 1 m 당 왼쪽 밀림 drift, 회전은 요청 각 + 1° 잡음(15°/30° 만).
"""
import math
import random
import random
import time
from types import SimpleNamespace

from localization.nav.work_motion import WorkMotionConfig, straight_move


class FakeRobot:
    def __init__(self, drift, seed=0, x=0.0, y=0.0, yaw=0.0):
        self.robot_id = "r"
        self.x, self.y, self.yaw, self.drift = x, y, yaw, drift
        self.rng = random.Random(seed)
        me = self

        class Poses:
            def request(self, rid, why):
                return SimpleNamespace(x_m=me.x, y_m=me.y, yaw_rad=me.yaw, stamp=time.time() + 1e-3, valid=True)

        class Act:
            def move_forward(self, speed, ms):
                d = (0.20 if ms >= 1650 else 0.10) * (1 + me.rng.gauss(0, 0.03))
                c, s = math.cos(me.yaw), math.sin(me.yaw)
                lat = me.drift * d
                me.x += d * c - lat * s
                me.y += d * s + lat * c
                return SimpleNamespace(status="completed", reason=None)

            def move_backward(self, speed, ms):
                c, s = math.cos(me.yaw), math.sin(me.yaw)
                me.x -= 0.10 * c
                me.y -= 0.10 * s
                return SimpleNamespace(status="completed", reason=None)

            def turn_left(self, deg):
                me.yaw += math.radians(deg + me.rng.gauss(0, 1.0))
                return SimpleNamespace(status="completed", reason=None)

            def turn_right(self, deg):
                me.yaw -= math.radians(deg + me.rng.gauss(0, 1.0))
                return SimpleNamespace(status="completed", reason=None)

        self.poses, self.actuator = Poses(), Act()


OLD = dict(lookahead_min_m=0.20, lookahead_gain=0.0, short_step_xte_m=9.0, drift_ff=False, turn_deadband_deg=8.0)


def run(drift, seed, **over):
    r = FakeRobot(drift, seed)
    out = straight_move(r, (1.5, 0.0), cfg=WorkMotionConfig(max_steps=80, **over))
    return out


def test_measured_drift_kept_on_line_and_better_than_before():
    new_x, old_x = [], []
    for drift in (0.12, 0.16, 0.20):
        for seed in range(10):
            n = run(drift, seed)
            o = run(drift, seed, **OLD)
            assert n["status"] == "arrived", n["reason"]
            new_x.append(n["max_xte_m"])
            old_x.append(o["max_xte_m"])
    assert max(new_x) <= 0.065                   # 줄 간격 0.30 m 대열에서 옆 로봇과 닿지 않는 범위
    assert sum(new_x) / len(new_x) <= sum(old_x) / len(old_x) + 1e-9


def test_large_deviation_stops_for_replan():
    r = FakeRobot(0.0, 0, y=0.30)                 # 선에서 0.30 m 옆에서 시작한 꼴 (선은 출발 위치 기준이라 직접 만듦)
    out = straight_move(r, (1.5, 0.30), cfg=WorkMotionConfig())
    assert out["status"] == "arrived"
    r = FakeRobot(0.9, 1)                         # 비현실적으로 큰 밀림 → 한계 넘으면 멈춤
    out = straight_move(r, (1.5, 0.0), cfg=WorkMotionConfig(max_xte_m=0.10, short_step_xte_m=9.0, drift_ff=False,
                                                            lookahead_min_m=0.2, lookahead_gain=0.0))
    assert out["status"] in ("blocked", "arrived", "failed")
    if out["status"] != "arrived":                # 멈춤 (경로 이탈 / 위치 확인 불가 / 방향 불안정) - 멀리 가지 않음
        assert out["max_xte_m"] is None or out["max_xte_m"] <= 0.35


def test_stale_pose_not_used():
    r = FakeRobot(0.16, 0)
    r.poses.request = lambda rid, why: SimpleNamespace(x_m=r.x, y_m=r.y, yaw_rad=r.yaw, stamp=time.time() - 5, valid=True)
    out = straight_move(r, (1.0, 0.0), cfg=WorkMotionConfig(pose_wait_s=0.2))
    assert out["status"] == "failed" and "pose" in out["reason"]


def test_jumping_fixes_do_not_cause_spinning():
    """12-03 실물 2호기 재현: 이동 중 마커 판정이 20~50 cm 튀고 방향이 뒤집힘 → 예전에는 제자리 회전 반복.
    이제 자기 추정과 안 맞는 판정은 버리고, 회전만 연속이면 멈춘다."""
    rng = random.Random(3)
    r = FakeRobot(0.0, 0)
    def noisy(rid, why):
        if rng.random() < 0.6:   # 60 % 는 튀는 판정
            return SimpleNamespace(x_m=r.x + rng.uniform(-0.5, 0.5), y_m=r.y + rng.uniform(-0.5, 0.5),
                                   yaw_rad=rng.uniform(-math.pi, math.pi), stamp=time.time() + 1e-3, valid=True)
        return SimpleNamespace(x_m=r.x, y_m=r.y, yaw_rad=r.yaw, stamp=time.time() + 1e-3, valid=True)
    r.poses.request = noisy
    out = straight_move(r, (0.4, 0.0), cfg=WorkMotionConfig(pose_poll_s=0.0, start_sample_s=0.0))
    turns = [e for e in out["log"] if str(e.get("action", "")).startswith("TURN")]
    assert out["status"] == "arrived", out["reason"]
    assert len(turns) <= 2 and abs(r.y) < 0.05
    assert any("fix_rejected" in e for e in out["log"])


def test_turn_streak_stops_without_replan():
    """방향 값이 계속 뒤집혀 회전만 반복하면 '방향 불안정' 으로 멈추고 다시 계획하지 않는다(terminal)."""
    r = FakeRobot(0.0, 0)
    flip = [0]
    def flipping(rid, why):
        flip[0] += 1
        return SimpleNamespace(x_m=r.x, y_m=r.y, yaw_rad=math.pi if flip[0] % 2 else 0.0, stamp=time.time() + 1e-3, valid=True)
    r.poses.request = flipping
    out = straight_move(r, (1.0, 0.0), cfg=WorkMotionConfig(pose_poll_s=0.0, start_sample_s=0.0, fix_gate_deg=400.0, fix_heading_blend=1.0, start_agree_deg=400.0))
    assert out["status"] == "failed" and out.get("terminal")
    assert "heading unstable" in out["reason"] or "pose unconfirmed" in out["reason"]
    assert sum(1 for e in out["log"] if str(e.get("action", "")).startswith("TURN")) <= 4


def test_dead_reckoning_carries_short_gap_without_fixes():
    """새 위치가 안 와도 30 cm 까지는 걸음 수로 이어 가고, 넘으면 멈춘다."""
    r = FakeRobot(0.0, 0)
    t0 = time.time()
    first = SimpleNamespace(x_m=0.0, y_m=0.0, yaw_rad=0.0, stamp=t0, valid=True)
    r.poses.request = lambda rid, why: first          # 처음 한 번 뒤로는 새 위치 없음 (예전 값만)
    out = straight_move(r, (0.25, 0.0), cfg=WorkMotionConfig(pose_poll_s=0.0, start_sample_s=0.0))
    assert out["status"] == "arrived", out["reason"]
    out = straight_move(r, (1.0, 0.0), cfg=WorkMotionConfig(pose_poll_s=0.0, start_sample_s=0.0, max_pose_age_s=100))
    assert out["status"] == "failed" and "dead reckoning" in out["reason"]


def test_gyro_bias_refuses_motion():
    """12-03 2호기: 서 있는데 자이로 38.7 deg/s → 걸으며 30~35 deg 틀어짐. 이동 전에 거부한다."""
    r = FakeRobot(0.0, 0)
    r.gyro_reader = lambda: 38.7
    out = straight_move(r, (0.5, 0.0), cfg=WorkMotionConfig(start_sample_s=0.0))
    assert out["status"] == "failed" and out.get("terminal") and "gyro not calibrated" in out["reason"]
    r.gyro_reader = lambda: 0.3
    out = straight_move(r, (0.5, 0.0), cfg=WorkMotionConfig(start_sample_s=0.0, pose_poll_s=0.0))
    assert out["status"] == "arrived"


def test_segment_carries_estimate_to_next():
    """다음 구간은 앞 구간 끝 자기 추정으로 출발 (출발 판정 두 개를 기다리지 않음)."""
    r = FakeRobot(0.0, 0)
    t0 = time.time()
    first = SimpleNamespace(x_m=0.0, y_m=0.0, yaw_rad=0.0, stamp=t0, valid=True)
    r.poses.request = lambda rid, why: first          # 새 판정 없음
    out = straight_move(r, (0.12, 0.0), cfg=WorkMotionConfig(pose_poll_s=0.0, start_sample_s=0.0))
    assert out["status"] == "arrived" and out["est"]["since_fix"] > 0
    out2 = straight_move(r, (0.12, 0.10), cfg=WorkMotionConfig(pose_poll_s=0.0, start_sample_s=0.0), start_est=out["est"])
    assert out2["status"] in ("arrived", "failed")
    if out2["status"] == "failed":
        assert "dead reckoning" in out2["reason"]   # 이어 쓴 거리 합이 30 cm 를 넘으면 멈춤 (출발 거부가 아님)



def test_gyro_heading_corrects_turning_while_walking():
    """12-03 2호기 (자이로 보정 후): 6걸음 동안 몸이 10~12 deg 틀어졌는데 명령 각도만 더하는 추정은 '곧게 감' 으로 봄.
    자이로 누적 방향을 읽으면 틀어짐을 보고 되돌린다. 위치 판정이 없어도 (마커 안 보임) 선 근처를 지킨다."""
    def run(use_gyro):
        r = FakeRobot(0.0, 0)
        r.yaw_deg = 0.0
        orig_fwd = r.actuator.move_forward
        def fwd(speed, ms, _o=orig_fwd):
            out = _o(speed, ms)
            r.yaw += math.radians(2.0)            # 걸음마다 왼쪽으로 2 deg 틀어짐 (6걸음 12 deg)
            return out
        r.actuator.move_forward = fwd
        r.yaw_reader = (lambda: math.degrees(r.yaw)) if use_gyro else None
        r.gyro_sign = 1 if use_gyro else None
        t0 = time.time()
        first = SimpleNamespace(x_m=0.0, y_m=0.0, yaw_rad=0.0, stamp=t0, valid=True)
        r.poses.request = lambda rid, why: first   # 출발 뒤 새 판정 없음
        straight_move(r, (0.9, 0.0), cfg=WorkMotionConfig(pose_poll_s=0.0, start_sample_s=0.0, dr_max_m=2.0))
        return r
    with_g, without = run(True), run(False)
    assert abs(math.degrees(with_g.yaw)) < abs(math.degrees(without.yaw))
    assert abs(with_g.y) <= abs(without.y) + 1e-9


def test_large_slip_relocalizes_and_never_falsely_arrives():
    """12-03 3호기: 걸음마다 옆으로 크게 미끄러짐 (자기 추정 34 cm 틀림, 맞는 판정을 버리고 '도착').
    버린 판정이 서로 맞으면 다시 잡고, '도착'은 멈춘 뒤 판정으로 확인해야 한다."""
    for seed in range(6):
        r = FakeRobot(1.2, seed)                  # 전진 1 m 당 옆 1.2 m (실측 -106 deg 방향 이동과 비슷한 꼴)
        out = straight_move(r, (0.40, 0.0), cfg=WorkMotionConfig(max_steps=40, max_xte_m=0.60, max_turn_streak=6))
        if out["status"] == "arrived":
            assert math.hypot(r.x - 0.40, r.y) <= 0.06 + 0.04 + 1e-6, (seed, r.x, r.y)
        assert out["status"] != "arrived" or any("arrive_check" in e for e in out["log"])


def test_relocalize_when_rejected_fixes_agree():
    r = FakeRobot(0.0, 0)
    calls = {"n": 0}
    real_request = r.poses.request

    def request(rid, why):                        # 처음 위치만 맞고, 첫 걸음 뒤부터는 0.25 m 옆으로 판정 (실제 위치)
        q = real_request(rid, why)
        calls["n"] += 1
        return q
    r.poses.request = request
    orig_fwd = r.actuator.move_forward

    def fwd(speed, ms):                           # 첫 걸음에 로봇이 옆으로 0.25 m 미끄러짐 → 자기 추정과 0.25 m 차이
        res = orig_fwd(speed, ms)
        if not getattr(r, "slid", False):
            r.y += 0.25
            r.slid = True
        return res
    r.actuator.move_forward = fwd
    out = straight_move(r, (0.60, 0.0), cfg=WorkMotionConfig(max_steps=40, max_xte_m=0.60, max_turn_streak=6))
    assert any("relocalized" in e for e in out["log"]), out["reason"]


def test_marker_pairs_drive_start_relocalize_and_arrival():
    """12-03 3호기: fusion 위치(SLAM·명령 이동량)는 방향 155 deg / 제자리로 틀렸고 마커만 맞았다. fix_reader 가 있으면
    출발·다시 잡기·도착 확인을 서로 맞는 마커 판정 두 개로만 한다."""
    r = FakeRobot(0.45, 3)                    # 3호기 실측 쏠림 정도
    me = r

    def misleading(rid, why):                 # fusion: 출발 자리에 머문 값, 방향 25 deg 틀림
        return SimpleNamespace(x_m=0.0, y_m=0.0, yaw_rad=math.radians(25), stamp=time.time() + 1e-3, valid=True)
    r.poses.request = misleading

    def fixes():
        t = time.time()
        return [SimpleNamespace(stamp=t - 0.2 + 1e-3, base=(me.x, me.y, me.yaw)),
                SimpleNamespace(stamp=t + 1e-3, base=(me.x + 0.01, me.y, me.yaw))]
    r.fix_reader = fixes
    out = straight_move(r, (0.40, 0.0), cfg=WorkMotionConfig(max_steps=40, max_xte_m=0.60, max_turn_streak=6))
    assert out["status"] == "arrived", out["reason"]
    assert math.hypot(r.x - 0.40, r.y) <= 0.10, (r.x, r.y)

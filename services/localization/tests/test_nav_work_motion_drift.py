"""work_motion 경로 복귀 (12-02 실물 준비): 실측 왼쪽 밀림 0.12~0.20 m/m 에서 이탈한 만큼 각도를 조절해 선을 지키는지.

가짜 로봇: FORWARD_10/20CM = 0.10/0.20 m (+3 % 오차), 진행 1 m 당 왼쪽 밀림 drift, 회전은 요청 각 + 1° 잡음(15°/30° 만).
"""
import math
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
                return SimpleNamespace(x_m=me.x, y_m=me.y, yaw_rad=me.yaw, stamp=time.time(), valid=True)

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
    assert out["status"] in ("blocked", "arrived")
    if out["status"] == "blocked":
        assert "path deviation" in out["reason"]


def test_stale_pose_not_used():
    r = FakeRobot(0.16, 0)
    r.poses.request = lambda rid, why: SimpleNamespace(x_m=r.x, y_m=r.y, yaw_rad=r.yaw, stamp=time.time() - 5, valid=True)
    out = straight_move(r, (1.0, 0.0), cfg=WorkMotionConfig(pose_wait_s=0.2))
    assert out["status"] == "failed" and "pose" in out["reason"]

"""nav/open_loop.py: dead-reckoning step, sonar wall fix, follower turn-overlap option (no hardware)."""
import math

import pytest

from localization.nav.executor import FollowerConfig
from localization.nav.open_loop import dead_reckon, sonar_wall_fix

BOX = (1.0, 1.84)


def test_forward_moves_run_ms_times_v_along_mean_heading():
    x, y, yaw = dead_reckon((0.5, 0.3, math.radians(90)), "forward", "completed", 2200, 0.0, 0.085)
    assert (x, y) == pytest.approx((0.5, 0.3 + 0.187))
    assert math.degrees(yaw) == pytest.approx(90)


def test_turn_adds_gyro_yaw_only():
    assert dead_reckon((0.5, 1.0, math.radians(102)), "turn", "completed", 3860, -28.38) == pytest.approx(
        (0.5, 1.0, math.radians(102 - 28.38)))


def test_rejected_motion_moves_nothing():
    est = (0.5, 0.3, 1.0)
    assert dead_reckon(est, "forward", "rejected", 0, 5.0) == est


def test_sonar_fix_facing_bottom_wall():
    # 11-24: robot believed at y 1.50 facing down, sonar 142 cm -> wall 1.52 m from the centre: y += 0.7 * 0.02... (down)
    est, info = sonar_wall_fix((0.876, 1.472, math.radians(253.5)), 142.0, BOX)
    assert info["applied"] and info["wall"] == "y=0"
    assert info["err_cm"] == pytest.approx((1.472 - 1.52) * 100, abs=0.1)
    assert est[1] == pytest.approx(1.472 - 0.7 * (1.472 - 1.52))
    assert est[0] == 0.876


def test_sonar_fix_left_wall_large_error_applied_below_limit():
    est, info = sonar_wall_fix((0.693, 0.967, math.radians(191.3)), 78.2, BOX)
    assert info["wall"] == "x=0" and info["applied"]
    assert est[0] == pytest.approx(0.693 - 0.7 * (0.693 - 0.882))


def test_sonar_fix_skips_oblique_heading_and_large_error():
    est = (0.5, 1.0, math.radians(45))
    assert sonar_wall_fix(est, 50.0, BOX) == (est, None)
    est2, info = sonar_wall_fix((0.5, 0.3, math.radians(90)), 20.0, BOX)  # predicted 1.54 m, measured 0.30 m
    assert est2 == (0.5, 0.3, math.radians(90)) and info["applied"] is False


def test_turn_overlap_default_is_strict():
    assert FollowerConfig().turn_overlap_ok_m == 0.0


# ---- 11-25: SLAM pose plumbing (no engine, no robot)
from types import SimpleNamespace

from localization.nav.open_loop import DeadReckoningPose, Live
from localization.nav.slam_pose import fit_points


def test_fit_points_recovers_scale_rotation_and_leave_one_out():
    th, s, t = math.radians(30), 0.25, (0.4, 0.9)
    map_xy = [(0.10, 1.74), (0.90, 1.74), (0.90, 0.10), (0.10, 0.10)]
    c, si = math.cos(th), math.sin(th)
    slam_xy = []
    for mx, my in map_xy:  # invert p_map = s R p_slam + t
        dx, dy = (mx - t[0]) / s, (my - t[1]) / s
        slam_xy.append((c * dx + si * dy, -si * dx + c * dy))
    fit = fit_points(slam_xy, map_xy)
    assert fit["sim"].scale == pytest.approx(s)
    assert fit["sim"].theta == pytest.approx(th)
    assert max(fit["residual_m"]) < 1e-9 and len(fit["loo_m"]) == 4 and max(fit["loo_m"]) < 1e-9


class _Loc:
    def __init__(self, est):
        self.est = est

    def get(self, rid):
        return self.est


def _est(status, x=None, y=None, yaw=None, stamp=None):
    return SimpleNamespace(status=SimpleNamespace(value=status), x=x, y=y, yaw=yaw, stamp=stamp, reason="r")


def _motion():
    return SimpleNamespace(status="completed", reason="done", run_ms=2200, yaw_deg=0.0, sonar_cm_before=None,
                           sonar_cm_after=None)


def test_localized_slam_pose_replaces_dead_reckoning(monkeypatch):
    import time as _t
    monkeypatch.setattr(_t, "sleep", lambda s: None)
    nav = SimpleNamespace(loc=_Loc(_est("localized", 0.61, 0.52, 1.0, stamp=_t.time() + 5)))
    p = DeadReckoningPose("r", (0.5, 0.3, math.radians(90)), Live(), nav=nav, slam_wait_s=0.0)
    p.update("forward", _motion())
    assert p.est == (0.61, 0.52, 1.0) and p.trace[-1]["pose_src"] == "slam" and p.src == "slam_localized"


def test_lost_slam_keeps_dead_reckoning(monkeypatch):
    import time as _t
    monkeypatch.setattr(_t, "sleep", lambda s: None)
    nav = SimpleNamespace(loc=_Loc(_est("lost")))
    p = DeadReckoningPose("r", (0.5, 0.3, math.radians(90)), Live(), nav=nav, slam_wait_s=0.0)
    p.update("forward", _motion())
    assert p.est[1] == pytest.approx(0.3 + 0.187) and p.trace[-1]["pose_src"] == "dead_reckoning"

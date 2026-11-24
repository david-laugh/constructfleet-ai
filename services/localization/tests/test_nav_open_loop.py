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

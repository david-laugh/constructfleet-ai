"""nav/twin.py pure steps: exploration rule, scale from a straight step, twin frame (no hardware)."""
import math

import pytest

from localization.nav.twin import (blueprint, dr_in_twin, scale_from_step, sonar_check, to_twin0, twin_box,
                                   wall_from, want_forward)

KW = dict(reach_cm=80, clear_cm=40, step_m=0.187, used=0, budget=6, dist_m=0.0, max_radius_m=1.0)


def test_scale_prefers_consistent_sonar_change():
    sc, how = scale_from_step((0, 0), (0.8, 0), 100.0, 82.0, nominal_m=0.187)
    assert how == "sonar" and sc == pytest.approx(0.18 / 0.8)


def test_scale_falls_back_to_time_x_speed():
    sc, how = scale_from_step((0, 0), (0.8, 0), 100.0, 60.0, nominal_m=0.187)  # 40 cm change: not this step
    assert how == "time_x_speed" and sc == pytest.approx(0.187 / 0.8)
    assert scale_from_step((0, 0), (0, 0), None, None, 0.187)[0] is None


def test_want_forward_far_view_or_weak_features_with_room():
    assert want_forward(120, True, **KW) == (True, "far view")
    assert want_forward(70, False, **KW) == (True, "weak features")
    assert want_forward(70, True, **KW) == (False, "seen")
    assert want_forward(55, False, **KW) == (False, "no room")  # 40 cm must stay free after an 18.7 cm step
    assert want_forward(None, False, **KW)[0] is False
    assert want_forward(120, True, **{**KW, "used": 6}) == (False, "forward budget used")
    assert want_forward(120, True, **{**KW, "dist_m": 0.9}) == (False, "far from start")


GATE = dict(max_valid_cm=216.3, agree_cm=10.0)


def test_sonar_beyond_site_diagonal_is_not_free_space():
    # 11-27 run 2: 299 cm right in front of a wall, then 5 cm after the step
    assert want_forward(299.3, False, **KW, confirm_cm=299.3, **GATE)[0] is False
    assert "diagonal" in sonar_check(299.3, 299.3, **GATE)[1]
    assert "diagonal" in sonar_check(150.0, 299.3, **GATE)[1]


def test_sonar_needs_two_agreeing_readings():
    assert want_forward(150.0, True, **KW, confirm_cm=145.0, **GATE) == (True, "far view")
    assert want_forward(150.0, True, **KW, confirm_cm=120.0, **GATE)[1].startswith("sonar not repeatable")
    assert want_forward(150.0, True, **KW, confirm_cm=None, **GATE) == (False, "no second sonar reading")
    assert sonar_check(216.0, 214.0, **GATE) == (True, "ok")


def test_to_twin0_start_heading_faces_up():
    theta = math.pi / 2 - math.radians(30)
    x, y = to_twin0(theta, 0.5, (math.cos(math.radians(30)), math.sin(math.radians(30))))
    assert (x, y) == pytest.approx((0.0, 0.5))


def test_dr_in_twin_anchored_at_start():
    dr0 = (0.2, 0.1, math.radians(45))
    x, y, yaw = dr_in_twin(dr0, dr0, (1.0, 2.0))
    assert (x, y, yaw) == pytest.approx((1.0, 2.0, math.pi / 2))
    ahead = (0.2 + 0.3 * math.cos(dr0[2]), 0.1 + 0.3 * math.sin(dr0[2]), dr0[2])
    assert dr_in_twin(ahead, dr0, (1.0, 2.0))[:2] == pytest.approx((1.0, 2.3))


def test_wall_from_adds_sonar_offset_along_heading():
    assert wall_from((1.0, 1.0, math.pi / 2), 0.5) == pytest.approx((1.0, 1.0 + 0.5 + 0.10))


def test_twin_box_keeps_robot_poses_off_the_border():
    tx, ty, w, h = twin_box([(0.0, 0.6)], [(0.0, 0.0, 0.0), (0.0, 0.2, 0.0)], clear_m=0.22)
    assert w == pytest.approx(0.6) and h == pytest.approx(0.82)
    sx, sy = 0.0 + tx, 0.0 + ty
    assert sy == pytest.approx(0.22) and 0.22 <= sx <= w - 0.22
    assert 0.6 + ty == pytest.approx(h)  # the farthest wall point is the border


def test_blueprint_is_accepted_by_the_nav_foundation():
    from localization.nav.service import NavigationFoundation
    nav = NavigationFoundation()
    grid = nav.build_occupancy_map(nav.load_blueprint(blueprint(0.9, 1.2, (0.45, 0.3))))
    assert grid is not None and nav.blueprint.width_m == pytest.approx(0.9)

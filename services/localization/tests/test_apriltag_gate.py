"""Marker-only gate (apriltag/gate.py, 11-27 report H-2 / H-3) and wall contact (executor wall_contact_ok, H-5).
LOGIC tests: values from the 11-27 run 6 log, no robot or camera."""

import math
from types import SimpleNamespace

from localization.apriltag.gate import GateConfig, gate_fixes
from localization.nav.executor import FollowerConfig, PathFollower
from localization.nav.service import NavigationFoundation
from localization.nav.sim_robot import SimPoseSource, SimRobot
from localization.nav.twin import blueprint


def fix(x_cm, y_cm, yaw_deg, ids=(4,), t=0.0):
    return SimpleNamespace(base=(x_cm / 100, y_cm / 100, math.radians(yaw_deg)), marker_ids=list(ids), stamp=t)


DR_1153 = (0.487, 0.601, math.radians(68.0))  # 11-27 11:53:57 dead reckoning after the 15 deg turn + 20 cm


def test_run6_marker4_jump_is_rejected_by_heading():
    # the steady wrong fixes of marker 4 (11:53:57-54:11): +59 cm, +25 deg; agreeing with each other
    fixes = [fix(114.3, 76.4, 93.2, t=i) for i in range(10)]
    g = gate_fixes(DR_1153, fixes)
    assert g.pose is None and g.verdict == "rejected" and g.rejected_yaw == 10
    assert "heading" in g.reason


def test_run6_marker4_before_the_jump_is_near():
    g = gate_fixes(DR_1153, [fix(55, 68, 65, t=1), fix(52, 65, 63, t=2)])
    assert g.verdict == "near" and g.pose is not None
    assert math.hypot(g.pose[0] - 0.535, g.pose[1] - 0.665) < 0.01


def test_jump_needs_two_agreeing_fixes_or_two_markers():
    far = fix(90, 60, 70, t=1)  # 41 cm from dead reckoning, heading fine
    assert gate_fixes(DR_1153, [far]).verdict == "rejected"
    g = gate_fixes(DR_1153, [far, fix(91, 61, 71, t=2)])
    assert g.verdict == "confirmed" and g.pose is not None
    g = gate_fixes(DR_1153, [fix(90, 60, 70, ids=(2, 4), t=1)])
    assert g.verdict == "multi_marker"
    # two disagreeing far fixes (a flip): no pose
    assert gate_fixes(DR_1153, [far, fix(70, 90, 72, t=2)]).pose is None


def test_near_fix_wins_over_a_far_flip():
    g = gate_fixes(DR_1153, [fix(100, 90, 70, t=1), fix(50, 62, 69, t=2)])
    assert g.verdict == "near" and abs(g.pose[0] - 0.50) < 1e-9


def test_no_prior_start_needs_confirmation():
    assert gate_fixes(None, [fix(60, 91, 90)]).pose is None
    g = gate_fixes(None, [fix(60, 91, 90, t=1), fix(61, 91, 91, t=2)])
    assert g.verdict == "confirmed"
    assert gate_fixes(None, []).verdict == "no_fix"


def test_gate_config_limits():
    cfg = GateConfig(yaw_gate_deg=30.0)
    g = gate_fixes(DR_1153, [fix(55, 65, 93)], cfg)  # 25 deg off but within a 30 deg gate, position near
    assert g.verdict == "near"


# ------------------------------------------------------------------ H-5 wall contact
def _field_grid(x, y):
    nav = NavigationFoundation()
    return nav.build_occupancy_map(nav.load_blueprint(blueprint(1.2, 1.8, (x, y))))


def _follow(cfg, start, goal):
    robot = SimRobot(*start)
    clock = iter(range(10 ** 6))
    clk = lambda: 1000.0 + next(clock)  # noqa: E731
    f = PathFollower(_field_grid(0.6, 0.9), robot, SimPoseSource(robot, clk), cfg=cfg, clock=clk)
    return f.follow(goal), robot


def test_run5_start_next_to_the_right_wall():
    # 11-27 run 5: (109, 91) cm, 11 cm from the right wall -> A (30, 40) failed turn_in_place_unsafe_here / NO_PATH
    start, goal = (1.09, 0.91, math.radians(150.0)), (0.30, 0.40)
    res, _ = _follow(FollowerConfig(max_steps=25), start, goal)
    assert res.status != "arrived"
    res, robot = _follow(FollowerConfig(max_steps=25, wall_contact_ok=True), start, goal)
    assert res.status == "arrived", res.reason
    assert res.plans[0]["reason"].startswith("straight line")


def test_wall_contact_still_refuses_a_pose_outside_the_field():
    res, robot = _follow(FollowerConfig(max_steps=5, wall_contact_ok=True), (1.25, 0.9, 0.0), (0.3, 0.4))
    assert res.status == "failed" and res.reason == "pose_outside_field" and robot.log == []


# ------------------------------------------------------------------ 11-28 heading-only / no-abort
def test_heading_only_takes_any_fix_with_the_right_heading():
    cfg = GateConfig(heading_only=True)
    g = gate_fixes(DR_1153, [fix(100, 120, 70, t=1)], cfg)  # 76 cm away, heading 2 deg off
    assert g.verdict == "heading_ok" and g.pose is not None
    assert gate_fixes(DR_1153, [fix(55, 65, 93)], cfg).pose is None  # 25 deg off: still rejected
    assert gate_fixes(None, [fix(60, 91, 90)], cfg).verdict == "first_fix"


def test_no_abort_keeps_going_when_the_robot_does_not_move():
    r = SimRobot(0.6, 0.3, math.pi / 2, fwd_gain=0.0)
    clock = iter(range(10 ** 6))
    clk = lambda: 1000.0 + next(clock)  # noqa: E731
    cfg = FollowerConfig(max_steps=6, wall_contact_ok=True, no_abort=True)
    res = PathFollower(_field_grid(0.6, 0.9), r, SimPoseSource(r, clk), cfg=cfg, clock=clk).follow((0.6, 1.2))
    assert res.reason == "max_steps 6"  # not no_progress


def test_no_abort_clamps_a_pose_outside_the_field():
    res, robot = _follow(FollowerConfig(max_steps=25, wall_contact_ok=True, no_abort=True), (1.25, 0.9, math.pi),
                         (0.3, 0.9))
    assert robot.log and res.reason != "pose_outside_field"

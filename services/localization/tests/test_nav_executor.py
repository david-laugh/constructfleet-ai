"""PathFollower (nav/executor.py) + pose sources: LOGIC tests with a simulated robot and simulated pose source.
None of these is a statement about the real MechDog (no hardware, no broker)."""

import itertools
import math

import pytest

from localization.nav.executor import FollowerConfig, PathFollower, cross_track_m
from localization.nav.pose_source import LocManagerPoseSource, ManualPoseSource, PoseSample, check_pose
from localization.nav.service import NavigationFoundation
from localization.nav.sim_robot import SimPoseSource, SimRobot


def _bp(obstacles=()):
    return {"schema_version": "site-blueprint.v1", "blueprint_id": "bp-test", "map_id": "field-120x180",
            "map_version": 1, "timestamp": "2026-11-23T00:00:00.000Z",
            "coordinate_frame": {"frame_id": "map", "origin": "bottom_left", "x_axis": "right", "y_axis": "up",
                                 "units": "m"},
            "width_m": 1.2, "height_m": 1.8, "zones": [], "materials": [],
            "obstacles": [{"obstacle_id": f"box-{i}", "kind": "static", "shape": s} for i, s in enumerate(obstacles)],
            "robot_starts": [{"robot_id": "mechdog-01", "x_m": 0.6, "y_m": 0.3, "heading_rad": 1.5708}]}


@pytest.fixture(scope="module")
def open_grid():
    nav = NavigationFoundation()
    return nav.build_occupancy_map(nav.load_blueprint(_bp()))


@pytest.fixture(scope="module")
def box_grid():
    nav = NavigationFoundation()
    box = {"type": "rect", "cx_m": 0.6, "cy_m": 0.9, "width_m": 0.30, "height_m": 0.20}
    return nav.build_occupancy_map(nav.load_blueprint(_bp([box])))


def _clock():
    c = itertools.count()
    return lambda: 1000.0 + next(c)


def _run(grid, robot, goal, cfg=None, pose_kw=None, events=None):
    clock = _clock()
    poses = SimPoseSource(robot, clock, **(pose_kw or {}))
    f = PathFollower(grid, robot, poses, cfg=cfg, clock=clock, on_event=(events.append if events is not None else None))
    return f.follow(goal), poses


def test_arrives_straight_ahead_with_imperfect_motion(open_grid):
    r = SimRobot(0.6, 0.3, math.pi / 2, fwd_gain=0.8, turn_gain=0.9, drift_deg_per_m=6)
    res, _ = _run(open_grid, r, (0.6, 1.2), pose_kw={"noise_m": 0.004, "noise_deg": 1.0})
    assert res.status == "arrived", res.reason
    assert math.dist((r.x, r.y), (0.6, 1.2)) <= 0.12 + 0.02  # true pose (sim) near the goal
    assert all(s.command["kind"] in ("turn", "forward") for s in res.steps)
    assert all(abs(s.command.get("deg", 0)) <= 30 for s in res.steps)  # one turn command never above 30 deg


def test_turns_first_when_goal_is_behind(open_grid):
    r = SimRobot(0.6, 0.6, math.pi / 2)
    res, _ = _run(open_grid, r, (0.6, 0.25))
    assert res.status == "arrived", res.reason
    assert res.steps[0].command["kind"] == "turn"


def test_goes_around_a_box(box_grid):
    r = SimRobot(0.6, 0.35, math.pi / 2, fwd_gain=0.9, turn_gain=0.95)
    res, _ = _run(box_grid, r, (0.6, 1.5))
    assert res.status == "arrived", res.reason
    assert res.plans and res.plans[0]["ok"] and len(res.plans[0]["waypoints"]) > 2  # not straight through the box


def test_no_pose_means_no_motion(open_grid):
    r = SimRobot(0.6, 0.3, math.pi / 2)
    res, _ = _run(open_grid, r, (0.6, 1.2), pose_kw={"fail_after": 0})
    assert res.status == "failed" and res.reason.startswith("pose: no_pose")
    assert r.log == [] and r.stops == 1  # nothing commanded, STOP sent on the way out


def test_pose_lost_mid_way_stops(open_grid):
    r = SimRobot(0.6, 0.3, math.pi / 2)
    res, _ = _run(open_grid, r, (0.6, 1.5), pose_kw={"fail_after": 2})
    assert res.status == "failed" and "no_pose" in res.reason and len(r.log) == 2 and r.stops == 1


def test_robot_completed_is_not_arrival(open_grid):
    r = SimRobot(0.6, 0.3, math.pi / 2, fwd_gain=0.0)  # robot says "completed" but does not move
    res, _ = _run(open_grid, r, (0.6, 1.2))
    assert res.status == "blocked" and res.reason.startswith("no_progress")
    assert len([s for s in res.steps if s.command["kind"] == "forward"]) == 3


def test_overshoot_is_a_failure(open_grid):
    r = SimRobot(0.6, 0.3, math.pi / 2, fwd_gain=4.0)  # 40 cm for a nominal 10/20 cm step
    res, _ = _run(open_grid, r, (0.6, 1.6))
    assert res.status == "failed" and res.reason.startswith("motion_mismatch")


@pytest.mark.parametrize("reason,status", [("estop_latched", "failed"), ("not_calibrated", "failed"),
                                           ("session", "failed"), ("sonar_invalid", "blocked")])
def test_robot_rejections(open_grid, reason, status):
    r = SimRobot(0.6, 0.3, math.pi / 2, script=[("rejected", reason, False)])
    res, _ = _run(open_grid, r, (0.6, 1.2))
    assert res.status == status and reason in res.reason and r.stops == 1


def test_link_lost_fails_and_stops(open_grid):
    r = SimRobot(0.6, 0.3, math.pi / 2, script=[("lost", "no_ack", False)])
    res, _ = _run(open_grid, r, (0.6, 1.2))
    assert res.status == "failed" and "robot_link_lost" in res.reason and r.stops == 1


def test_budget_stop_replans_and_continues(open_grid):
    r = SimRobot(0.6, 0.3, math.pi / 2, script=[("stopped", "budget", True)])
    res, _ = _run(open_grid, r, (0.6, 1.2))
    assert res.status == "arrived" and res.replans >= 1


def test_pose_outside_field_fails(open_grid):
    r = SimRobot(1.5, 0.3, math.pi / 2)
    res, _ = _run(open_grid, r, (0.6, 1.2))
    assert res.status == "failed" and res.reason == "pose_outside_field" and r.log == []


def test_events_planned_moving_arrived(open_grid):
    ev = []
    r = SimRobot(0.6, 0.3, math.pi / 2)
    res, _ = _run(open_grid, r, (0.6, 0.9), events=ev)
    st = [e["status"] for e in ev]
    assert st[0] == "planned" and "moving" in st and st[-1] == "arrived" and ev[-1]["execution"] == "done"
    assert {"planned", "moving", "arrived"} >= set(st)


def test_max_steps(open_grid):
    r = SimRobot(0.6, 0.3, math.pi / 2, fwd_gain=0.3)
    res, _ = _run(open_grid, r, (0.6, 1.6), cfg=FollowerConfig(max_steps=3, max_no_progress=99))
    assert res.status == "failed" and res.reason.startswith("max_steps") and len(r.log) == 3


# ------------------------------------------------------------------ pose sources
def test_manual_pose_source_parses_and_invalidates():
    answers = iter(["oops", "60 30 90", "61 50 88"])
    asked = []
    src = ManualPoseSource(lambda p: asked.append(p) or next(answers), clock=lambda: 5.0)
    s = src.request("mechdog-01", "start")
    assert (round(s.x_m, 3), round(s.y_m, 3), round(math.degrees(s.yaw_rad))) == (0.6, 0.3, 90)
    assert s.source == "operator_measured" and len(asked) == 2
    assert src.request("mechdog-01", "again") is s and len(asked) == 2  # no motion -> no new question
    src.invalidate("mechdog-01")
    assert src.latest("mechdog-01") is None
    assert src.request("mechdog-01", "after motion").y_m == pytest.approx(0.5) and len(asked) == 3
    assert ManualPoseSource(lambda p: "", clock=lambda: 1.0).request("mechdog-01", "x") is None  # empty = abort


def test_check_pose_rules():
    s = PoseSample("r", 0.5, 0.5, 0.0, 10.0, "sim")
    assert check_pose(None, 10.0, 1.0) == "no_pose"
    assert check_pose(s, 12.0, 1.0) == "pose_stale"
    assert check_pose(s, 10.5, 1.0, after=10.0) == "pose_older_than_last_motion"
    assert check_pose(PoseSample("r", 0.5, 0.5, 0.0, 10.0, "sim", valid=False), 10.0, 1.0) == "pose_invalid"
    assert check_pose(s, 10.5, 1.0, after=9.0) is None


def test_loc_manager_source_only_localized():
    class E:
        def __init__(self, status, stamp):
            self.status, self.x, self.y, self.yaw, self.stamp = status, 0.4, 0.5, 0.1, stamp

    class M:
        e = E("degraded", 3.0)

        def get(self, rid):
            return self.e

    src = LocManagerPoseSource(M(), clock=lambda: 4.0, wait_s=0.0)
    assert src.latest("r").valid is False and src.request("r", "x") is None
    M.e = E("localized", 3.5)
    assert src.request("r", "x").valid
    src.invalidate("r")  # floor = 4.0: the 3.5 estimate predates the motion
    assert src.latest("r") is None


def test_cross_track():
    assert cross_track_m([(0, 0), (1, 0)], 0.5, 0.2) == pytest.approx(0.2)
    assert cross_track_m([(0, 0), (1, 0)], 1.5, 0.0) == pytest.approx(0.5)

"""Live fleet node (nav/live_fleet.py) — INTEGRATION level with simulated motion only.

Real components: SharedWorldModel + WorldModelNode, LiveRobot (VirtualRobot bus logic), A* planning_view, PathFollower,
navigation-status / robot-pose / local-observation messages, task topic. Simulated: robot motion and pose
(nav/sim_robot.SimRobot / SimPoseSource) and the broker (LoopbackBroker). Nothing here is a statement about the real
MechDog's accuracy.
"""
from __future__ import annotations

import json
import math
import time

import pytest

from localization.nav import messages as M
from localization.nav.blueprint import parse_blueprint
from localization.nav.grid import NavGrid
from localization.nav.live_fleet import T_TASK, T_TASK_STATUS, LiveFleet, SonarModel, sonar_cells
from localization.nav.mqtt_node import LoopbackBroker
from localization.nav.observation import FREE, OCCUPIED
from localization.nav.sim_robot import SimPoseSource, SimRobot  # noqa: F401
from tests_support_live import SimPose, TrailSim


def bp(**kw):
    d = {"schema_version": "site-blueprint.v1", "blueprint_id": "bp-live", "map_id": "live-map", "map_version": 1,
         "timestamp": "2026-11-30T00:00:00.000Z", "width_m": 2.4, "height_m": 2.0, "zones": [], "obstacles": []}
    d.update(kw)
    return d


class DRPose(SimPose):
    source = "dead_reckoning"


def make_fleet(starts: dict, pose_cls=SimPose, sonar=None, task_handlers=None, blueprint=None):
    br = LoopbackBroker()
    sims = {rid: TrailSim(*p, fwd_gain=1.0, turn_gain=1.0) for rid, p in starts.items()}
    parts = {rid: {"actuator": sims[rid], "poses": pose_cls(sims[rid], time.time),
                   "sonar_reader": sonar, "task_handlers": task_handlers or {}} for rid in starts}
    fleet = LiveFleet.build(lambda cid: br.client(), parts)
    ops = br.client()
    ops.publish(M.T_BLUEPRINT, json.dumps(blueprint or bp()), 1, True)
    for r in fleet.robots.values():
        r.publish_pose()
    return br, fleet, sims, ops


def wait_job(robot, timeout=30):
    t0 = time.time()
    while robot.job is not None and robot.job.is_alive() and time.time() - t0 < timeout:
        time.sleep(0.02)
    assert not (robot.job and robot.job.is_alive()), "job did not finish"


def nav_statuses(br, rid):
    return [m["status"] for m in br.messages(M.T_NAV_STATUS.format(robot_id=rid))]


def test_nav_request_drives_to_goal_and_shares_observations():
    br, fleet, sims, ops = make_fleet({"mechdog-01": (0.4, 0.4, 0.0), "mechdog-02": (2.0, 1.6, math.pi)},
                                      sonar=lambda: None)
    r1 = fleet.robots["mechdog-01"]
    ops.publish(M.T_NAV_REQUEST.format(robot_id="mechdog-01"),
                json.dumps({"request_id": "rq-1", "goal": {"x_m": 1.6, "y_m": 1.2}}))
    wait_job(r1)
    st = nav_statuses(br, "mechdog-01")
    assert st[0] == "moving" and st[-1] == "arrived", st
    s = sims["mechdog-01"]
    assert math.hypot(s.x - 1.6, s.y - 1.2) <= 0.15
    # real pose and sonar observations reached the shared world model
    rs = fleet.world.robots["mechdog-01"]
    assert rs.localization_status == "localized"
    assert rs.observations_accepted > 0, rs
    obs = br.messages(M.T_OBSERVATION.format(robot_id="mechdog-01"))
    assert obs and obs[-1]["source"] == "real_sonar" and obs[-1]["sensor"]["kind"] == "ultrasonic"
    # mechdog-02 did not move
    assert (sims["mechdog-02"].x, sims["mechdog-02"].y) == (2.0, 1.6)


def test_other_robot_is_an_obstacle():
    br, fleet, sims, ops = make_fleet({"mechdog-01": (0.3, 1.0, 0.0), "mechdog-02": (1.2, 1.0, 0.0)})
    ops.publish(M.T_BLUEPRINT, json.dumps(bp()), 1, True)          # world snapshot with both poses
    fleet.robots["mechdog-02"].publish_pose()
    fleet.world.publish_world()
    r1 = fleet.robots["mechdog-01"]
    assert "mechdog-02" in r1.others
    st = r1.knowledge_state()
    c = r1.base.world_to_cell(1.2, 1.0)
    assert st[c] == OCCUPIED
    ops.publish(M.T_NAV_REQUEST.format(robot_id="mechdog-01"),
                json.dumps({"request_id": "rq-2", "goal": {"x_m": 2.1, "y_m": 1.0}}))
    wait_job(r1)
    assert nav_statuses(br, "mechdog-01")[-1] == "arrived"
    # the straight line went through mechdog-02; the executed path never came within its radius
    path = sims["mechdog-01"].trail
    assert path
    for x, y in path:
        assert math.hypot(x - 1.2, y - 1.0) > 0.10


def test_dead_reckoning_only_pose_stops_motion():
    br, fleet, sims, ops = make_fleet({"mechdog-01": (0.3, 0.3, 0.0)}, pose_cls=DRPose)
    r1 = fleet.robots["mechdog-01"]
    r1.poses.max_dr = 2
    ops.publish(M.T_NAV_REQUEST.format(robot_id="mechdog-01"),
                json.dumps({"request_id": "rq-3", "goal": {"x_m": 2.1, "y_m": 1.7}}))
    wait_job(r1)
    assert nav_statuses(br, "mechdog-01")[-1] in ("failed", "blocked")
    assert r1.poses.refused >= 1
    assert len([c for c in sims["mechdog-01"].log if c[0] == "forward"]) <= 3


def test_task_topic_runs_handler_and_reports():
    seen = []

    def fake_hopper(robot, task, progress, abort):
        progress(phase="STAGING_APPROACH")
        seen.append(task["spotter_id"])
        return {"status": "done", "actuation": "unverified", "simulated": True}

    br, fleet, sims, ops = make_fleet({"mechdog-01": (0.3, 0.3, 0.0)}, task_handlers={"hopper": fake_hopper})
    r1 = fleet.robots["mechdog-01"]
    ops.publish(T_TASK.format(robot_id="mechdog-01"), json.dumps({"task_id": "t1", "kind": "hopper",
                                                                  "spotter_id": "mechdog-02"}))
    wait_job(r1)
    st = [m["status"] for m in br.messages(T_TASK_STATUS.format(robot_id="mechdog-01"))]
    assert st == ["accepted", "running", "done"] and seen == ["mechdog-02"]
    ops.publish(T_TASK.format(robot_id="mechdog-01"), json.dumps({"task_id": "t2", "kind": "cargo"}))
    wait_job(r1)
    assert br.messages(T_TASK_STATUS.format(robot_id="mechdog-01"))[-1]["status"] == "rejected"


def test_sonar_cells():
    g = NavGrid(parse_blueprint(bp()))
    s = SonarModel()
    cells = sonar_cells(g, (0.5, 1.0, 0.0), 0.40, s)
    hit = g.world_to_cell(0.5 + s.mount_x_m + 0.40, 1.0)
    assert cells.get(hit) == OCCUPIED
    assert sum(v == FREE for v in cells.values()) >= 5
    far = sonar_cells(g, (0.5, 1.0, 0.0), None, s)          # no echo: free only, no obstacle invented
    assert far and OCCUPIED not in far.values()


@pytest.mark.parametrize("n", [3, 4])
def test_three_and_four_robot_fleet_same_code(n):
    starts = {f"mechdog-0{i + 1}": (0.3 + 0.5 * i, 0.3, math.pi / 2) for i in range(n)}
    br, fleet, sims, ops = make_fleet(starts)
    for i, rid in enumerate(starts):
        ops.publish(M.T_NAV_REQUEST.format(robot_id=rid),
                    json.dumps({"request_id": f"rq-{rid}", "goal": {"x_m": 0.3 + 0.5 * i, "y_m": 1.6}}))
    for r in fleet.robots.values():
        wait_job(r, 60)
    assert all(nav_statuses(br, rid)[-1] == "arrived" for rid in starts), {r: nav_statuses(br, r) for r in starts}
    assert len(fleet.world.robots) == n


def test_standing_robot_sonar_obstacle_reaches_shared_map_and_other_robots_plan():
    """mechdog-02 stands still, its sonar sees an echo 0.40 m ahead: the shared map gets the obstacle and
    mechdog-01's planning view contains it (observation pipeline as on the robot, pose simulated)."""
    br, fleet, sims, ops = make_fleet({"mechdog-01": (0.3, 1.0, 0.0), "mechdog-02": (1.0, 0.4, math.pi / 2)},
                                      sonar=lambda: 0.40)
    r1, r2 = fleet.robots["mechdog-01"], fleet.robots["mechdog-02"]
    for _ in range(3):
        r2.observe_now()
        time.sleep(0.05)
    hit = r2.base.world_to_cell(1.0, 0.4 + r2.sensor.mount_x_m + 0.40)
    assert fleet.world.state[hit] == OCCUPIED
    fleet.world.publish_world()
    assert r1.knowledge_state()[hit] == OCCUPIED
    obs = br.messages(M.T_OBSERVATION.format(robot_id="mechdog-02"))
    assert obs and all(o["observer_pose"]["localization_status"] == "localized" for o in obs)


def test_robot_without_pose_publishes_no_observation():
    class NoPose(SimPose):
        def request(self, robot_id, reason):
            return None

    br, fleet, sims, ops = make_fleet({"mechdog-01": (0.3, 1.0, 0.0)}, pose_cls=NoPose, sonar=lambda: 0.40)
    fleet.robots["mechdog-01"].observe_now()
    assert br.messages(M.T_OBSERVATION.format(robot_id="mechdog-01")) == []
    assert fleet.world.robots.get("mechdog-01") is None or fleet.world.robots["mechdog-01"].observations_accepted == 0

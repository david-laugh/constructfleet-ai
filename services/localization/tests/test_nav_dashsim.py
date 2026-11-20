"""Part B A* dashboard simulation (nav/dashsim): scenarios, goal check, safety, 2 robots, dashboard API. SIMULATION."""

import copy
import json
import math

import numpy as np
import pytest

from localization.nav.dashsim.adapter import blueprint_to_view_doc, dashboard_doc_to_blueprint
from localization.nav.dashsim.scenarios import (R1, R2, check_expectation, field_blueprint, random_mission_config,
                                                scenarios)
from localization.nav.dashsim.session import SessionConfig, SimSession
from localization.nav.blueprint import parse_blueprint
from localization.nav.observation import OCCUPIED, UNKNOWN

SC = scenarios()


def run(sid, **over):
    cfg = SC[sid]["build"]()
    for k, v in over.items():
        setattr(cfg, k, v)
    s = SimSession(cfg)
    return s, s.run(), cfg


def rob(res, rid=R1):
    return next(r for r in res["robots"] if r["robot_id"] == rid)


# ------------------------------------------------------------------ every preset scenario meets its expectation
@pytest.mark.parametrize("sid", list(SC))
def test_scenario_expectation(sid):
    s, res, cfg = run(sid)
    ex = check_expectation(cfg, res)
    assert ex["met"], [c for c in ex["checks"] if not c["ok"]]
    assert res["label"].startswith("SIMULATION")


# ------------------------------------------------------------------ reproducibility
def test_same_seed_same_mission_and_same_result():
    a, b = random_mission_config(2, 4), random_mission_config(2, 4)
    assert json.dumps(a.blueprint, default=str) == json.dumps(b.blueprint, default=str)
    assert a.robots == b.robots and a.hidden == b.hidden
    ra, rb = SimSession(a).run(), SimSession(b).run()
    for x, y in zip(ra["robots"], rb["robots"]):
        assert x["final_pose"] == y["final_pose"] and x["final_status"] == y["final_status"]
    assert random_mission_config(2, 5).blueprint != a.blueprint


# ------------------------------------------------------------------ motion / final pose / goal check
def test_virtual_motion_matches_final_pose_and_goal_check():
    s, res, _ = run("S1_open")
    r, env_r = rob(res), s.env.robots[R1]
    assert r["final_status"] == "arrived" and r["goal_reached"]
    assert r["goal_position_error_m"] <= r["goal_tolerance_m"]
    last = env_r.trajectory[-1]
    assert r["final_pose"]["x_m"] == pytest.approx(last[1], abs=1e-3)
    assert r["final_pose"]["y_m"] == pytest.approx(last[2], abs=1e-3)
    seg = sum(math.dist(env_r.trajectory[i][1:3], env_r.trajectory[i + 1][1:3]) for i in range(len(env_r.trajectory) - 1))
    assert r["actual_travel_m"] == pytest.approx(seg, abs=2e-3)
    assert r["actual_travel_m"] >= r["planned_path_length_m"] * 0.9  # it really drove, not a planned-only result
    # continuous poses (not grid cells): positions are not snapped to 0.05 m cell centres
    xs = [q[1] for q in env_r.trajectory]
    assert any(abs((x / 0.05) - round(x / 0.05)) > 0.05 for x in xs)


def test_planned_is_not_arrived():
    cfg = SC["S1_open"]["build"]()
    s = SimSession(cfg)
    s.plan()
    st = s.snapshot()
    assert st["robots"][0]["status"] == "PLANNING" and st["robots"][0]["nav_status"] == "planned"
    assert not s.env.robots[R1].arrived and R1 not in s.final


@pytest.mark.parametrize("goal,code", [((3.5, 1.0), "OUT_OF_MAP"), ((1.5, 1.5), "GOAL_BLOCKED")])
def test_invalid_goal_rejected(goal, code):
    cfg = SessionConfig(blueprint=SC["S2_detour"]["build"]().blueprint,
                        robots=[{"robot_id": R1, "start": [0.45, 1.5, 0.0], "goal": list(goal)}])
    res = SimSession(cfg).run()
    assert rob(res)["final_status"] == "rejected" and code in rob(res)["failure_reason"]


def test_collision_detected_and_reported():
    res = SimSession(random_mission_config(1, 3)).run()  # hidden obstacle beside the path, outside the camera FOV
    r = rob(res)
    assert r["final_status"] == "failed" and r["failure_reason"].startswith("COLLISION")
    assert r["collision_count"] >= 3


# ------------------------------------------------------------------ replanning
def test_dynamic_obstacle_replans_without_collision():
    s, res, _ = run("S5_dynamic")
    r = rob(res)
    assert r["final_status"] == "arrived" and r["collision_count"] == 0 and r["replanning_count"] >= 1
    assert "dyn-1" in res["world"]["first_observed_by"]  # it was OBSERVED, not given
    assert any("shared map" in e["msg"] for e in res["replans"][R1])


def test_goal_change_and_map_version_change():
    s, res, _ = run("S4_map_change")
    r = rob(res)
    assert r["final_status"] == "arrived" and [r["goal_pose"]["x_m"], r["goal_pose"]["y_m"]] == [1.5, 2.6]
    assert res["map_version"] == 2
    msgs = [e["msg"] for e in res["replans"][R1]]
    assert any("goal changed" in m for m in msgs) and any("shared map" in m for m in msgs)


# ------------------------------------------------------------------ localization / pose safety
def test_localization_lost_stops_and_does_not_invent_a_pose():
    s, res, _ = run("S6_loc_lost")
    r = rob(res)
    assert r["final_status"] == "localization_lost"
    assert r["nonstop_actions_while_lost"] == 0  # no new motion command while lost
    assert r["moved_while_lost_m"] <= 0.21  # only the action already running when it was lost
    lost_from = next(e["tick"] for e in s.log if e["kind"] == "event")
    tr = s.env.robots[R1].trajectory
    assert math.dist(tr[lost_from + 6][1:3], tr[-1][1:3]) < 1e-9  # standing still afterwards


def test_stale_pose_gate():
    s, res, _ = run("D1_pose_delay")
    for rid in (R1, R2):
        r = rob(res, rid)
        assert r["final_status"] == "failed" and r["failure_reason"].startswith("POSE_STALE")
        assert r["actual_travel_m"] < 0.25


def test_wrong_map_version_rejected_and_stale_observations_dropped():
    s, res, _ = run("D3_map_version")
    assert rob(res, R2)["final_status"] == "rejected" and "MAP_MISMATCH" in rob(res, R2)["failure_reason"]
    assert rob(res, R1)["final_status"] == "arrived"
    assert res["world"]["observations_rejected"] > 0 and res["map_version"] == 3


# ------------------------------------------------------------------ two robots
def test_two_robots_crossing_no_collision():
    s, res, _ = run("B_crossing")
    assert res["all_arrived"]
    assert all(r["collision_count"] == 0 for r in res["robots"])
    assert sum(r["safety_intervention_count"] for r in res["robots"]) >= 1  # the checker had to act


def test_two_robots_deadlock_detected_and_recorded():
    s, res, _ = run("B2_corridor_headon")
    for r in res["robots"]:
        assert r["final_status"] == "blocked" and r["failure_reason"].startswith("DEADLOCK")
        assert r["collision_count"] == 0
    assert any(e["kind"] == "deadlock" for e in s.log)


def test_shared_world_no_truth_leak_and_replan_from_teammate_observation():
    cfg = SC["C_shared_world"]["build"]()
    s = SimSession(cfg)
    s.plan()
    wall = s.env.truth.base.shape_mask(s.env.truth.extra["wall"])
    v2 = s.env.agent_view(R2)
    assert not (v2.known[wall] == OCCUPIED).any()  # hidden obstacle is NOT in robot 2's view at the start
    assert (v2.known[wall] == UNKNOWN).any()
    assert not hasattr(v2, "truth") and "truth" not in vars(v2)
    res = s.run()
    assert min(res["world"]["first_observed_by"]["wall"], key=res["world"]["first_observed_by"]["wall"].get) == R1
    ex = check_expectation(cfg, res)
    assert all(c["ok"] for c in ex["checks"] if "re-planned" in c["check"])


def test_base_follower_corner_loop_is_reproducible():
    """Finding of this test: the unmodified follower loops next to an obstacle corner (kept reproducible)."""
    _, res, _ = run("S2_detour", corner_recovery=False)
    r = rob(res)
    assert r["final_status"] == "blocked" and r["safety_intervention_count"] > 20
    _, res2, _ = run("S2_detour", corner_recovery=True)
    assert rob(res2)["final_status"] == "arrived" and rob(res2)["corner_recoveries"] >= 1


# ------------------------------------------------------------------ dashboard map adapter (read-only conversion)
DASH_DOC = {"name": "현장 A", "width_m": 3.0, "height_m": 2.0, "items": [
    {"id": "w1", "kind": "work", "name": "작업", "shape": "rect", "x": 0.2, "y": 0.2, "w": 0.6, "h": 0.5},
    {"id": "t1", "kind": "target", "name": "목표", "shape": "circle", "cx": 2.4, "cy": 1.5, "r": 0.2},
    {"id": "o1", "kind": "obstacle", "name": "기둥", "shape": "polygon", "points": [[1.4, 0.9], [1.6, 0.9], [1.5, 1.1]]},
    {"id": "wall1", "kind": "wall", "name": "벽", "shape": "polyline", "points": [[0.1, 1.9], [1.0, 1.9]], "thickness": 0.03},
    {"id": "b1", "kind": "bucket", "name": "버켓", "shape": "pose", "x": 2.5, "y": 0.4, "heading_deg": 90, "width_m": 0.3},
    {"id": "s1", "kind": "robot_start", "name": "출발", "shape": "pose", "x": 0.5, "y": 1.0, "heading_deg": 0,
     "robot_id": "mechdog-01"}]}


def test_dashboard_doc_converts_to_part_b_blueprint():
    bp = dashboard_doc_to_blueprint(DASH_DOC, map_id="site-a", map_version=3)
    p = parse_blueprint(bp)
    assert (p.map_id, p.map_version, p.width_m, p.height_m) == ("site-a", 3, 3.0, 2.0)
    assert {z.kind for z in p.zones} == {"work_zone", "material_target"}
    assert {o.item_id for o in p.obstacles} == {"o1", "wall1-seg1", "b1"}
    assert p.robot_starts[0].robot_id == "mechdog-01"
    view = blueprint_to_view_doc(bp)
    assert {i["kind"] for i in view["items"]} == {"work", "target", "obstacle"}
    # a session runs on the converted map
    cfg = SessionConfig(blueprint=bp, robots=[{"robot_id": R1, "start": [0.5, 1.0, 0.0], "goal": [2.0, 1.4]}])
    assert rob(SimSession(cfg).run())["final_status"] == "arrived"


def test_dashboard_message_variant_converts():
    """dashboard.maps.to_message() form (zones with polygon lists, `version`) is accepted too."""
    msg = {"schema_version": "site-blueprint.v1", "map_id": "site-a", "version": 2, "name": "현장 A", "width_m": 3.0,
           "height_m": 2.0, "zones": [{"zone_id": "w1", "kind": "work", "name": "작업", "shape": "rect",
                                       "polygon": [[0.2, 0.2], [0.8, 0.2], [0.8, 0.7], [0.2, 0.7]]}],
           "materials": [], "obstacles": [{"obstacle_id": "o1", "name": "기둥", "shape": "circle",
                                            "polygon": [[1.5 + 0.1 * math.cos(a), 1.0 + 0.1 * math.sin(a)]
                                                        for a in np.linspace(0, 2 * math.pi, 12, endpoint=False)]}],
           "walls": [], "bucket": None, "robot_starts": [{"robot_id": "mechdog-02", "x_m": 0.5, "y_m": 1.5,
                                                           "heading_rad": 0.0}]}
    p = parse_blueprint(dashboard_doc_to_blueprint(msg))
    assert p.map_version == 2 and p.obstacles[0].shape.type == "polygon" and p.robot_starts[0].robot_id == R2


# ------------------------------------------------------------------ dashboard server: events and state stay in sync
@pytest.fixture()
def client(tmp_path):
    from fastapi.testclient import TestClient

    from localization.nav.dashsim.server import create_app

    app = create_app(tmp_path, robots=1)
    with TestClient(app) as c:
        yield c, app.state.runner
    app.state.runner.close()


def test_dashboard_api_state_matches_simulator(client):
    c, runner = client
    st = c.post("/api/scenario/S5_dynamic").json()
    assert st["label"].startswith("SIMULATION") and st["run_state"] == "ready"
    st = c.post("/api/plan").json()
    assert st["robots"][0]["status"] == "PLANNING" and len(st["robots"][0]["path"]) >= 2
    st = c.post("/api/step", json={"n": 5}).json()
    assert st["tick"] == 5 == runner.session.env.tick
    p = runner.session.env.robots[R1].pose
    assert st["robots"][0]["pose"]["x_m"] == pytest.approx(p[0], abs=1e-3)
    seq0 = st["seq"]
    st = c.post("/api/event", json={"kind": "loc_lost", "robot_id": R1, "duration_s": 3}).json()
    assert st["robots"][0]["loc_status"] == "lost" and st["seq"] > seq0
    assert st["events"][-1]["kind"] == "event" and "LOST" in st["events"][-1]["msg"]
    st = c.post("/api/step", json={"n": 1}).json()
    assert st["robots"][0]["status"] == "BLOCKED"
    st = c.post("/api/stop").json()
    assert st["run_state"] == "finished" and st["result"]["robots"][0]["final_status"] == "stopped"
    assert st["runner"]["saved_to"] and (runner.out_dir / st["runner"]["saved_to"].split("\\")[-1].split("/")[-1]
                                         / "result.json").is_file()


def test_dashboard_api_custom_session_and_errors(client):
    c, runner = client
    bp = field_blueprint("sim-open")
    body = {"blueprint": bp, "robots": [{"robot_id": R1, "start": [0.5, 0.5, 0.0], "goal": [2.5, 0.5]},
                                        {"robot_id": R2, "start": [0.5, 2.5, 0.0], "goal": [2.5, 2.5]}], "seed": 1}
    st = c.post("/api/session", json=body).json()
    assert len(st["robots"]) == 2 and st["map"]["map_id"] == "sim-open"
    bad = copy.deepcopy(body)
    bad["robots"][0]["robot_id"] = "mechdog-07"
    assert c.post("/api/session", json=bad).status_code == 400
    assert c.post("/api/event", json={"kind": "nonsense"}).status_code == 400
    info = c.get("/api/info").json()
    assert info["navigation_mode"].startswith("astar") and any(m["ref"] == "config:site-demo.v1" for m in info["maps"])
    st = c.post("/api/step", json={"n": 400}).json()
    assert st["run_state"] == "finished" and st["result"]["all_arrived"]

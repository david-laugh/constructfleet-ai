"""Part B 2026-11-18: grid A*, virtual 4-robot observation, Shared World Model, shared-map re-planning.

Task test ids: T1 single-agent A* · T2 obstacle avoidance · T3 random placement · T4 local observation ·
T5 observation sharing over the bus · T6 fusion · T7 duplicate / stale · T8 conflict · T9 shared-map re-planning ·
T10 map / pose consistency. A* cases (task 4.3) are test_astar_case_*.
Everything is SIMULATED (poses, sensor, ground truth). Passing says the planner / fusion logic behaves as specified;
it says nothing about a real MechDog following a path.
"""

from __future__ import annotations

import copy
import json
import math

import numpy as np
import pytest

from localization.common import repo_root, utc_iso
from localization.nav import messages as M
from localization.nav.astar import AStarConfig, astar_cells, path_blocked, plan_on_grid
from localization.nav.blueprint import parse_blueprint
from localization.nav.grid import FREE as CLS_FREE
from localization.nav.grid import DynamicObstacle, NavGrid, parse_blueprint_shape
from localization.nav.multisim import MultiRobotSim, place_robots, validate_placement
from localization.nav.observation import (CONFLICT, FREE, OCCUPIED, UNKNOWN, GroundTruth, SensorModel,
                                          cells_from_message, observe)
from localization.nav.world_model import FusionPolicy, SharedWorldModel, state_from_world_message
from localization.nav import scenarios as S

T0 = 1_800_000_000.0


class Clock:
    def __init__(self, t=T0):
        self.t = t

    def __call__(self):
        return self.t


def bp_dict(**kw):
    d = {"schema_version": "site-blueprint.v1", "blueprint_id": "bp-t", "map_id": "t-map", "map_version": 1,
         "timestamp": "2026-11-18T00:00:00.000Z", "width_m": 2.0, "height_m": 2.0, "zones": [], "obstacles": []}
    d.update(kw)
    return d


def grid(**kw) -> NavGrid:
    return NavGrid(parse_blueprint(bp_dict(**kw)))


def wall(x0, y0, x1, y1, oid="w"):
    return {"obstacle_id": oid, "kind": "static", "shape": {"type": "rect", "cx_m": (x0 + x1) / 2, "cy_m": (y0 + y1) / 2,
                                                             "width_m": x1 - x0, "height_m": y1 - y0}}


def assert_valid(g: NavGrid, res):
    """Path validity: every raw cell and every straight waypoint segment stays on traversable cells, consecutive
    cells are neighbours, no diagonal corner cut."""
    assert res.ok, res.reason
    trav = g.traversable()
    for a, b in zip(res.cells, res.cells[1:]):
        dy, dx = b[0] - a[0], b[1] - a[1]
        assert max(abs(dy), abs(dx)) == 1
        if dy and dx:
            assert trav[a[0] + dy, a[1]] and trav[a[0], a[1] + dx], "corner cut"
    assert not path_blocked(g, res.cells)
    for i in range(len(res.waypoints) - 1):
        assert g._los(res.waypoints[i], res.waypoints[i + 1], trav)


def dijkstra_cost(passable, s, g):
    """Reference: A* with the zero heuristic is Dijkstra -> A* (octile) must find the same optimal cost."""
    return astar_cells(passable, s, g, None, AStarConfig(heuristic="zero"))[1]


# ============================================================================================ A* (task 4.3)
def test_astar_case_t1_empty_map_straight_and_optimal():
    g = grid()
    r = g.plan((0.3, 0.3), (1.7, 1.7))
    assert_valid(g, r)
    assert r.planner == "astar-8" and r.map_version["map_id"] == "t-map"
    assert len(r.waypoints) == 2 and r.length_m == pytest.approx(math.dist((0.3, 0.3), (1.7, 1.7)))
    s, gc = g.world_to_cell(0.3, 0.3), g.world_to_cell(1.7, 1.7)
    assert r.cost == pytest.approx(dijkstra_cost(g.traversable(), s, gc))


def test_astar_case_t2_t3_obstacle_detour_and_cost_optimal():
    g = grid(obstacles=[wall(0.9, 0.0, 1.1, 1.5)])  # wall from the bottom, gap at the top
    r = g.plan((0.4, 0.4), (1.6, 0.4))
    assert_valid(g, r)
    assert max(y for _, y in r.waypoints) > 1.5  # had to go round the top of the wall
    assert r.length_m > 2 * math.hypot(0.6, 1.5 + 0.08 - 0.4)  # up over the inflated wall end and back down
    pen = np.where(g.classes == 1, 0.5, 0.0)
    ref = astar_cells(g.traversable(), g.world_to_cell(0.4, 0.4), g.world_to_cell(1.6, 0.4), pen,
                      AStarConfig(heuristic="zero"))
    assert r.cost == pytest.approx(ref[1])
    assert r.expanded < ref[2]  # the heuristic actually prunes


def test_astar_case_t4_unreachable_goal():
    g = grid(obstacles=[wall(0.9, 0.0, 1.1, 2.0)])
    r = g.plan((0.4, 1.0), (1.6, 1.0))
    assert not r.ok and r.error_code == "NO_PATH" and r.map_version is not None


def test_astar_case_t5_start_or_goal_inside_obstacle():
    g = grid(obstacles=[wall(0.9, 0.9, 1.1, 1.1)])
    assert g.plan((1.0, 1.0), (0.3, 0.3)).error_code == "START_BLOCKED"
    r = g.plan((0.3, 0.3), (1.0, 1.0))
    assert r.error_code == "GOAL_BLOCKED" and "occupied" in r.reason
    assert g.plan((0.3, 0.3), (1.0, 0.85)).error_code == "GOAL_BLOCKED"  # inflated margin is blocked too


def test_astar_case_t6_outside_map_and_bad_input():
    g = grid()
    assert g.plan((-0.1, 0.5), (1.0, 1.0)).error_code == "OUT_OF_MAP"
    assert g.plan((0.5, 0.5), (2.0, 1.0)).error_code == "OUT_OF_MAP"
    assert g.plan((0.5, 0.5), (float("nan"), 1.0)).error_code == "BAD_REQUEST"


def test_astar_case_t7_obstacle_moved_changes_path():
    g = grid()
    r0 = g.plan((0.3, 1.0), (1.7, 1.0))
    assert len(r0.waypoints) == 2
    g.update_obstacles([DynamicObstacle("box", parse_blueprint_shape(
        {"type": "rect", "cx_m": 1.0, "cy_m": 1.0, "width_m": 0.2, "height_m": 0.6}), "t", T0, None)], "t")
    assert path_blocked(g, r0.cells)
    r1 = g.plan((0.3, 1.0), (1.7, 1.0))
    assert_valid(g, r1)
    assert r1.length_m > r0.length_m and r1.map_version["dynamic_revision"] == 1
    g.clear_obstacles()
    assert g.plan((0.3, 1.0), (1.7, 1.0)).length_m == pytest.approx(r0.length_m)


def test_astar_no_corner_cutting_and_4_connectivity():
    g = grid()
    passable = np.ones((5, 5), bool)
    passable[1, 2] = passable[2, 1] = False  # diagonal (1,1)->(2,2) squeezes between two blocked cells
    cells, _, _, _ = astar_cells(passable, (1, 1), (2, 2), None, AStarConfig())
    assert cells and all(not (abs(a[0] - b[0]) == 1 and abs(a[1] - b[1]) == 1 and a == (1, 1)) for a, b in
                         zip(cells, cells[1:]))
    r4 = plan_on_grid(g, (0.3, 0.3), (1.7, 1.7), AStarConfig(connectivity=4, simplify=False))
    assert r4.ok and all(abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1 for a, b in zip(r4.cells, r4.cells[1:]))
    with pytest.raises(ValueError):
        AStarConfig(connectivity=8, heuristic="manhattan").resolved_heuristic()


def test_astar_turn_checks_and_turn_restricted_preference():
    g = grid(obstacles=[wall(0.9, 0.0, 1.1, 1.5)])
    r = g.plan((0.4, 0.4), (1.6, 0.4), start_yaw=-math.pi / 2)
    assert r.turns and r.turns[0]["waypoint_index"] == 0  # facing down, must turn first
    assert all("cell_class" in t for t in r.turns)
    assert any("grid path only" in w for w in r.warnings)


# ============================================================================================ T1 / T2 on the demo site
def test_t1_t2_demo_single_robot_astar_avoids_obstacles():
    a = S.scenario_a()
    g = a["grid"]
    assert_valid(g, a["plan_with_box"])
    assert a["with_box_hits_blocked"] == 0
    assert a["plain_hits_box_now"] > 0  # the obstacle-free plan would have crossed the box


# ============================================================================================ T3 placement
def test_t3_random_placement_valid_and_reproducible():
    sim = MultiRobotSim(S.demo_blueprint(), {"box-1": parse_blueprint_shape(S.BOX)})
    a = place_robots(sim.truth, seed=11)
    assert a == place_robots(sim.truth, seed=11)
    assert a != place_robots(sim.truth, seed=12)
    assert validate_placement(sim.truth, a) == []
    tg = sim.truth.planning_grid()
    for x, y, yaw in a.values():
        assert tg.class_at(x, y) == CLS_FREE and -math.pi <= yaw <= math.pi
    for seed in range(20):
        assert validate_placement(sim.truth, place_robots(sim.truth, seed=seed)) == []
    bad = dict(a, **{"mechdog-02": (1.5, 1.4, 0.0)})  # inside the box
    bad["mechdog-03"] = (a["mechdog-01"][0] + 0.05, a["mechdog-01"][1], 0.0)
    probs = validate_placement(sim.truth, bad)
    assert any("mechdog-02" in p and "not free" in p for p in probs) and any("apart" in p for p in probs)


# ============================================================================================ T4 local observation
def test_t4_observation_limited_by_range_fov_and_occlusion():
    g = grid(obstacles=[wall(1.0, 0.8, 1.1, 1.2)])
    truth = GroundTruth(g)
    sensor = SensorModel()
    pose = (0.4, 1.0, 0.0)
    seen = observe(truth, pose, sensor)
    assert seen and any(s == OCCUPIED for s in seen.values())
    h = math.radians(sensor.hfov_deg) / 2
    for (iy, ix), st in seen.items():
        x, y = g.cell_to_world(iy, ix)
        d = math.dist((x, y), pose[:2])
        assert d <= sensor.range_m + g.cfg.resolution_m
        assert abs(math.atan2(y - pose[1], x - pose[0])) <= h + math.atan2(g.cfg.resolution_m, max(d, 1e-6)) + 1e-6
    behind = [c for c, s in seen.items() if g.cell_to_world(*c)[0] > 1.15 and abs(g.cell_to_world(*c)[1] - 1.0) < 0.1]
    assert behind == []  # occluded by the wall
    assert observe(truth, (0.4, 1.0, math.pi), sensor).get(g.world_to_cell(1.05, 1.0)) is None  # facing away


def test_t4_robots_only_know_their_own_wedge():
    b = S.scenario_b(seed=7)
    sim = b["sim"]
    for rid, r in sim.robots.items():
        assert not hasattr(r, "truth") and not any(isinstance(v, GroundTruth) for v in vars(r).values())
        assert not any(isinstance(v, SharedWorldModel) for v in vars(r).values())
        known = r.local.state != UNKNOWN
        assert 0 < known.sum() < 0.2 * known.size  # a wedge, not the map
        assert b["per_robot"][rid]["cells_known_only_via_shared"] > 0
        o = sim.observations[rid][-1]
        assert o["observer_pose"]["source"] == "simulated"


# ============================================================================================ T5 / T6 sharing + fusion
def test_t5_t6_observations_travel_as_messages_and_fuse():
    b = S.scenario_b(seed=7)
    sim = b["sim"]
    msgs = sim.br.messages("dogistics/robots/+/nav/observation")
    assert len(msgs) == 4 and {m["robot_id"] for m in msgs} == set(sim.robots)
    w = sim.world
    union = np.zeros_like(w.state, bool)
    for r in sim.robots.values():
        union |= r.local.state != UNKNOWN
    shared_known = (w.state != UNKNOWN) | w.base.static
    assert np.array_equal(union & ~w.base.static, shared_known & ~w.base.static)  # fused = union of the 4 views
    assert w.counters["accepted"] == 4 and w.counters["rejected"] == 0
    world_msgs = sim.br.messages(M.T_WORLD)
    assert world_msgs[-1]["shared_map_version"] == w.shared_map_version
    assert {r["robot_id"] for r in world_msgs[-1]["robots"]} == set(sim.robots)


def test_t6_world_model_never_reads_robot_internals():
    """Same messages replayed into a fresh model without any robot objects -> identical shared map."""
    b = S.scenario_b(seed=3)
    sim = b["sim"]
    clk = Clock(sim.clock.t)
    w2 = SharedWorldModel(clock=clk)
    w2.handle_blueprint_message(S.demo_blueprint())
    for m in sim.br.messages("dogistics/robots/+/nav/observation"):
        assert w2.handle_observation(copy.deepcopy(m))["accepted"]
    assert np.array_equal(w2.state, sim.world.state)


# ============================================================================================ T7 duplicate / stale
def _world(policy=None):
    clk = Clock()
    w = SharedWorldModel(policy, clk)
    w.set_blueprint(parse_blueprint(bp_dict()))
    return w, clk


def _obs(w, rid, t, free=(), occ=(), oid=None, **over):
    m = {"schema_version": "local-observation.v1", "observation_id": oid or f"o-{rid}-{t}", "robot_id": rid,
         "timestamp": utc_iso(t), "timestamp_basis": "simulated", "map_id": "t-map", "map_version": 1,
         "frame_id": "map", "resolution_m": w.base.cfg.resolution_m, "grid_size": [w.base.ny, w.base.nx],
         "observer_pose": {"x_m": 0.5, "y_m": 0.5, "heading_rad": 0.0, "localization_status": "localized",
                           "source": "simulated"},
         "cells": {"free": [list(c) for c in free], "occupied": [list(c) for c in occ]}, "confidence": 0.9,
         "source": "simulated"}
    m.update(over)
    return m


C1 = (20, 20)


def test_t7_duplicate_message_ignored():
    w, clk = _world()
    m = _obs(w, "mechdog-01", T0, occ=[C1])
    assert w.handle_observation(m)["accepted"]
    v = w.shared_map_version
    r = w.handle_observation(copy.deepcopy(m))
    assert not r["accepted"] and r["error_code"] == "DUPLICATE" and w.shared_map_version == v
    assert w.counters["duplicates"] == 1


def test_t7_older_observation_does_not_overwrite_newer():
    w, clk = _world()
    clk.t = T0 + 3
    assert w.handle_observation(_obs(w, "mechdog-01", T0 + 3, free=[C1]))["accepted"]
    r = w.handle_observation(_obs(w, "mechdog-01", T0, occ=[C1]))  # arrives late, same robot (no conflict)
    assert r["accepted"] and r["older_ignored"] == 1 and w.state[C1] == FREE
    assert w.handle_observation(_obs(w, "mechdog-02", T0 + 0.5, free=[(21, 21)], occ=[]))["applied"] == 1


def test_t7_stale_and_future_messages_rejected():
    w, clk = _world()
    clk.t = T0 + 100
    assert w.handle_observation(_obs(w, "mechdog-01", T0, occ=[C1]))["error_code"] == "STALE"
    assert w.handle_observation(_obs(w, "mechdog-01", T0 + 110, occ=[C1]))["error_code"] == "FUTURE"
    assert w.state[C1] == UNKNOWN


def test_t7_obstacle_needs_confirmations_to_clear_and_expires_to_unknown():
    w, clk = _world(FusionPolicy(clear_confirmations=2, dynamic_stale_after_s=5, dynamic_expire_after_s=20,
                                 free_expire_after_s=10))
    w.handle_observation(_obs(w, "mechdog-01", T0, occ=[C1]))
    clk.t = T0 + 3
    r = w.handle_observation(_obs(w, "mechdog-01", T0 + 3, free=[C1]))
    assert r["pending_clear"] == 1 and w.state[C1] == OCCUPIED  # one "it's gone" is not enough
    clk.t = T0 + 4
    assert w.handle_observation(_obs(w, "mechdog-01", T0 + 4, free=[C1]))["cleared"] == 1 and w.state[C1] == FREE
    w.handle_observation(_obs(w, "mechdog-02", T0 + 4, occ=[(30, 30)]))
    clk.t = T0 + 10
    assert w.needs_reobservation()[30, 30] and w.state[30, 30] == OCCUPIED  # stale but still blocking
    clk.t = T0 + 25
    e = w.expire()
    assert w.state[30, 30] == UNKNOWN and w.state[C1] == UNKNOWN  # never straight to FREE
    assert e["occupied_to_unknown"] == 1 and e["free_to_unknown"] >= 1


def test_t7_low_confidence_and_unlocalized_observer_do_not_change_map():
    w, clk = _world()
    assert w.handle_observation(_obs(w, "mechdog-01", T0, occ=[C1], confidence=0.2))["error_code"] == "LOW_CONFIDENCE"
    m = _obs(w, "mechdog-01", T0, occ=[C1], oid="o-unloc")
    m["observer_pose"]["localization_status"] = "lost"
    assert w.handle_observation(m)["error_code"] == "UNLOCALIZED_OBSERVER"
    assert w.state[C1] == UNKNOWN and len(w.history) == 2


def test_t7_static_blueprint_obstacles_never_cleared():
    clk = Clock()
    w = SharedWorldModel(clock=clk)
    w.set_blueprint(parse_blueprint(bp_dict(obstacles=[wall(0.9, 0.9, 1.1, 1.1)])))
    c = w.base.world_to_cell(1.0, 1.0)
    for i in range(3):
        w.handle_observation(_obs(w, "mechdog-01", T0 + i, free=[c], oid=f"s{i}"))
        clk.t += 1
    g, _ = w.planning_view()
    assert not g.traversable()[c] and w.static_contradictions == 3


# ============================================================================================ T8 conflict
def test_t8_conflict_detected_recorded_blocking_and_resolved():
    d = S.scenario_d()
    assert d["placement_problems"] == []
    assert d["conflict_cells"] > 0 and d["blocked_in_planning"]
    c = d["conflicts"][0]
    robots = {x["robot_id"] for x in c["claims"]}
    states = {x["state"] for x in c["claims"]}
    assert robots == {"mechdog-03", "mechdog-04"} and states == {"free", "occupied"}
    assert all(x["timestamp"] and x["observation_id"] for x in c["claims"]) and c["status"] == "needs_reobservation"
    assert d["conflicts_after_one_reobs"] == d["conflict_cells"]  # one free re-observation is not enough
    assert d["conflicts_after_two_reobs"] == 0
    ev = [m["event"] for m in d["sim"].br.messages(M.T_WORLD_EVENTS)]
    assert "conflict_detected" in ev


def test_t8_conflict_policy_window():
    w, clk = _world(FusionPolicy(conflict_window_s=1.0))
    w.handle_observation(_obs(w, "mechdog-01", T0, free=[C1]))
    clk.t = T0 + 5
    w.handle_observation(_obs(w, "mechdog-02", T0 + 5, occ=[C1]))
    assert w.state[C1] == OCCUPIED  # outside the window: newer obstacle report simply wins
    clk.t = T0 + 5.5
    w.handle_observation(_obs(w, "mechdog-03", T0 + 5.5, free=[C1]))
    assert w.state[C1] == CONFLICT
    clk.t = T0 + 7
    w.handle_observation(_obs(w, "mechdog-02", T0 + 7, occ=[C1]))
    assert w.state[C1] == OCCUPIED  # a newer occupied claim resolves to the safe side


# ============================================================================================ T9 re-planning
def test_t9_shared_obstacle_makes_dog2_replan():
    c = S.scenario_c()
    assert c["placement_problems"] == []
    assert not c["dog2_saw_box_itself"] and c["dog2_local_box_cells_unknown"] == c["box_cells"]
    before, after, rec = c["before"], c["after"], c["replan"]
    assert before.ok and after.ok and rec is not None
    assert not c["before_truth"]["collision_free_in_truth"]  # old plan would hit the real box
    assert c["after_truth"]["collision_free_in_truth"]
    assert rec.trigger.startswith("shared map v") and rec.blocked_cells > 0
    assert after.length_m > before.length_m
    assert after.map_version["shared_map_version"] == c["shared_version_after"] > c["shared_version_before"]
    assert after.cells != before.cells
    assert c["central_plan"].ok and c["central_plan"].length_m == pytest.approx(after.length_m, abs=0.05)
    nav = c["sim"].br.messages("dogistics/robots/mechdog-02/nav/status")
    assert nav[-1]["status"] == "planned" and nav[-1]["reason"].startswith("replanned")
    assert nav[-1]["execution"] == "not_implemented"


def test_t9_no_replan_when_shared_update_does_not_touch_path():
    c = S.scenario_c()
    sim = c["sim"]
    d2 = sim.robots["mechdog-02"]
    n = len(d2.replans)
    sim.advance(0.5)
    sim.observe(["mechdog-03"])  # far from dog2's new path
    assert len(d2.replans) == n


# ============================================================================================ T10 consistency
def test_t10_map_frame_grid_mismatch_rejected():
    w, clk = _world()
    assert w.handle_observation(_obs(w, "mechdog-01", T0, occ=[C1], map_version=2))["error_code"] == "MAP_MISMATCH"
    assert w.handle_observation(_obs(w, "mechdog-01", T0, occ=[C1], map_id="other"))["error_code"] == "MAP_MISMATCH"
    assert w.handle_observation(_obs(w, "mechdog-01", T0, occ=[C1], frame_id="slam"))["error_code"] == "FRAME_MISMATCH"
    assert w.handle_observation(_obs(w, "mechdog-01", T0, occ=[C1], resolution_m=0.1))["error_code"] == "GRID_MISMATCH"
    assert w.state[C1] == UNKNOWN and w.robot("mechdog-01").observations_rejected == 4


def test_t10_pose_map_mismatch_and_shared_snapshot_version_check():
    w, clk = _world()
    pose = {"schema_version": "robot-pose.v1", "robot_id": "mechdog-01", "map_id": "t-map", "map_version": 1,
            "timestamp": utc_iso(T0), "x_m": 0.5, "y_m": 0.5, "heading_rad": 0.0, "uncertainty": {},
            "tracking_status": "tracking", "localization_status": "localized", "source": "simulated"}
    assert w.handle_pose(pose)["map_consistent"]
    assert not w.handle_pose({**pose, "map_version": 2})["map_consistent"]
    assert w.robot("mechdog-01").pose is None
    assert not w.handle_pose({**pose, "map_id": "x"})["map_consistent"]
    assert not w.handle_pose({**pose, "x_m": 5.0})["map_consistent"]
    snap = w.world_message()
    other = NavGrid(parse_blueprint(bp_dict(map_version=2)))
    with pytest.raises(ValueError):
        state_from_world_message(snap, other)
    assert state_from_world_message(snap, w.base).shape == (w.base.ny, w.base.nx)


def test_t10_robot_ignores_shared_map_of_other_version():
    c = S.scenario_c()
    sim = c["sim"]
    d2 = sim.robots["mechdog-02"]
    v = d2.shared_map_version
    snap = sim.world.world_message()
    snap["map_version"] = 99
    sim.ops.publish(M.T_WORLD, json.dumps(snap), 1, False)
    assert d2.shared_map_version == v and d2.shared_rejections


# ============================================================================================ MAPF hook + contracts
def test_mapf_snapshot_has_everything_a_future_planner_needs():
    c = S.scenario_c()
    snap = c["sim"].world.mapf_snapshot()
    rs = {r.robot_id: r for r in snap["robots"]}
    assert set(rs) == set(c["sim"].robots)
    assert all(r.plannable for r in rs.values())  # simulated poses are 'localized' with source simulated
    assert rs["mechdog-02"].goal[:2] == pytest.approx(S.C_GOAL)
    assert snap["map_version"]["shared_map_version"] == c["sim"].world.shared_map_version
    assert snap["grid"].observed.any() and snap["robot_radius_m"] > 0


def _validator(name):
    js = pytest.importorskip("jsonschema")
    p = repo_root() / "contracts" / "schemas" / f"{name}.schema.json"
    if not p.is_file():
        pytest.skip("contracts/ not in this build context")
    return js.Draft202012Validator(json.loads(p.read_text(encoding="utf-8")))


def test_contracts_every_bus_message_validates():
    v = {n: _validator(n) for n in ("local-observation.v1", "shared-world.v1", "shared-world-event.v1",
                                    "robot-pose.v1", "navigation-status.v1")}
    sims = [S.scenario_c()["sim"], S.scenario_d()["sim"]]
    checked = 0
    for sim in sims:
        for topic, m in sim.br.log:
            name = m.get("schema_version")
            if name in v:
                errs = list(v[name].iter_errors(m))
                assert not errs, (topic, errs[0].message)
                checked += 1
    assert checked > 20
    for name in ("local-observation.v1", "shared-world.v1", "shared-world-event.v1"):
        ex = repo_root() / "contracts" / "examples" / f"{name}.example.json"
        assert not list(v[name].iter_errors(json.loads(ex.read_text(encoding="utf-8"))))


def test_observation_cells_roundtrip():
    c = S.scenario_c()
    m = c["sim"].observations["mechdog-01"][-1]
    cells = cells_from_message(m)
    assert sum(1 for s in cells.values() if s == OCCUPIED) == len(m["cells"]["occupied"]) > 0

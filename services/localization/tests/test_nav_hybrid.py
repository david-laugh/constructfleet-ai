"""Hybrid navigation (MAPPO drives, A* reference supervises): supervisor logic, controller contract, scenarios,
and the shared-world-model question (an obstacle seen by robot 1 changes robot 2's reference AND its policy input).
PC simulation only."""

import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from localization.nav.path_supervisor import HybridConfig, PathSupervisor, ReferencePath

SVC = Path(__file__).resolve().parents[1]
CK = SVC / "data" / "outputs" / "nav" / "marl" / "mappo-train.v2_mappo_seed1" / "final.pt"
need_ck = pytest.mark.skipif(not CK.is_file(), reason="MAPPO checkpoint not present")


def view(t, x, y, yaw=0.0, loc="localized", mates=None, arrived=False):
    return SimpleNamespace(robot_id="r1", t=t, pose=(x, y, yaw), loc_status=loc, arrived=arrived,
                           teammates=mates or {}, goal=(1.0, 0.0))


def ref():
    return ReferencePath("r1", (1.0, 0.0), [(0.0, 0.0), (0.5, 0.0), (0.5, 0.5)], 1, 0.0)


# ------------------------------------------------------------------------------------------- reference path
def test_reference_projection_uses_segments_not_waypoints():
    r = ref()
    e, s = r.project((0.25, 0.1))          # halfway along the first segment, 10 cm off
    assert e == pytest.approx(0.1) and s == pytest.approx(0.25)
    e, s = r.project((0.6, 0.25))          # beside the second segment
    assert e == pytest.approx(0.1) and s == pytest.approx(0.75)
    assert r.length_m == pytest.approx(1.0)
    assert r.point_at(0.75) == pytest.approx((0.5, 0.25))


# ------------------------------------------------------------------------------------------- supervisor
def test_guided_on_xte_with_hysteresis():
    c = HybridConfig(min_mode_hold_s=2.0, stall_window_s=2.0)
    sup = PathSupervisor(c)
    r = ref()
    assert sup.update(view(0.0, 0.1, 0.0), r)["mode"] == "NORMAL"
    assert sup.update(view(0.5, 0.2, 0.12), r)["mode"] == "GUIDED"          # xte 0.12 >= 0.10
    # back under the ENTRY threshold but above the EXIT threshold -> stays GUIDED (no flapping)
    assert sup.update(view(1.0, 0.25, 0.08), r)["mode"] == "GUIDED"
    # under the exit threshold, progressing, after the hold time -> NORMAL
    for k, x in enumerate((0.32, 0.40, 0.48)):
        out = sup.update(view(2.0 + 0.6 * k, x, 0.02), r)
    assert out["mode"] == "NORMAL"


def test_stall_causes_are_classified_and_yield_is_not_escalated():
    c = HybridConfig(stall_window_s=2.0, guided_max_s=1.0, min_mode_hold_s=0.5)
    sup = PathSupervisor(c)
    r = ref()
    mate = {"r2": {"pose": (0.25, 0.2, 0.0), "arrived": False}}
    for k in range(10):
        out = sup.update(view(0.5 * k, 0.1, 0.0, mates=mate), r)
    assert out["stall"] == "yield" and out["mode"] == "NORMAL"              # waiting for a teammate: not a failure
    sup2 = PathSupervisor(c)
    for k in range(14):
        out = sup2.update(view(0.5 * k, 0.1, 0.0), r)
    assert out["stall"] == "policy_stall" and out["mode"] in ("GUIDED", "RECOVERY")


def test_pose_loss_stops_and_recovers():
    sup = PathSupervisor(HybridConfig(pose_lost_stop_s=1.0))
    r = ref()
    sup.update(view(0.0, 0.1, 0.0), r)
    assert sup.update(view(0.5, 0.1, 0.0, loc="lost"), r)["mode"] == "SAFETY_STOP"   # never moves without a pose
    sup.update(view(2.0, 0.1, 0.0, loc="lost"), r)
    assert sup.update(view(2.5, 0.12, 0.0), r)["mode"] == "NORMAL"


def test_recovery_limit_is_terminal():
    c = HybridConfig(max_recoveries=1, recovery_max_s=1.0, min_mode_hold_s=0.1, stall_window_s=1.0)
    sup = PathSupervisor(c)
    r = ref()
    out = None
    for k in range(40):
        out = sup.update(view(0.5 * k, 0.1, 0.3), r)                        # 30 cm off the path, never moving
    assert out["mode"] == "SAFETY_STOP"
    assert sup.summary("r1")["terminal"] in ("recovery limit", "recovery failed")


def test_config_file_loads_and_rejects_unknown_keys(tmp_path):
    c = HybridConfig.load()
    assert c.guided_exit_xte_m < c.guided_xte_m < c.recovery_xte_m
    bad = tmp_path / "h.json"
    bad.write_text('{"guided_xte_m": 0.1, "nope": 1}', encoding="utf-8")
    with pytest.raises(ValueError):
        HybridConfig.load(bad)


# ------------------------------------------------------------------------------------------- controller / scenarios
@need_ck
def test_hybrid_one_decision_per_robot_and_detour_regression():
    from localization.nav.controllers import make_controller
    from localization.nav.hybrid_eval import SCENARIOS, run_detailed
    from localization.nav.marl.env import EnvConfig, MultiRobotNavEnv

    build, over = SCENARIOS["detour_behind"]
    env = MultiRobotNavEnv(EnvConfig(max_ticks=400, **over))
    ctl = make_controller("hybrid", checkpoint=str(CK), env_spec=env.spec(), algorithm="mappo")
    seen = []
    orig = ctl.decide

    def spy(views):
        d = orig(views)
        seen.append((set(views), set(d)))
        return d
    ctl.decide = spy
    ok = 0
    for i in range(4):
        e = run_detailed(env, ctl, build(i), seed=i)
        ok += e["metrics"]["success"]
        for rid, r in e["robots"].items():       # arrival read from the env's own record, failures named
            assert r["goal_success"] == e["metrics"]["robots_detail"][rid]["arrived"]
            assert r["goal_success"] or r["failure_reason"]
    assert all(a == b for a, b in seen)          # exactly one decision for each robot that had to decide
    assert ok >= 3


@need_ck
def test_shared_map_observation_of_robot1_changes_robot2_reference_and_policy_input():
    """Q2: an obstacle NOT in the blueprint, partly observed by robot 1, enters the shared world model.
    Counterfactual on robot 2's own view: removing ONLY the cells robot 1 contributed (robot 2 never saw them)
    changes robot 2's A* reference path, and changes robot 2's MAPPO observation vector."""
    import dataclasses

    from localization.nav.controllers import AStarNavigationController, make_controller
    from localization.nav.grid import parse_blueprint_shape
    from localization.nav.hybrid_eval import SCENARIOS
    from localization.nav.marl.env import EnvConfig, MultiRobotNavEnv
    from localization.nav.observation import OCCUPIED, UNKNOWN

    build, over = SCENARIOS["hidden_on_path"]
    env = MultiRobotNavEnv(EnvConfig(max_ticks=400, **over))
    ctl = make_controller("hybrid", checkpoint=str(CK), env_spec=env.spec(), algorithm="mappo")
    m = build(0)
    obs, info = env.reset(seed=0, options={"mission": m})
    ctl.reset(env)
    hidden = env.base.shape_mask(parse_blueprint_shape(m.hidden["hidden-1"]))
    r1 = env.world._ridx("mechdog-01")
    hits, n_checked, input_changed, replanned = [], 0, False, False
    for _ in range(400):
        need = [r for r in env.possible_agents if info[r]["needs_decision"]]
        views = {r: env.agent_view(r) for r in need}
        v2 = views.get("mechdog-02")
        if v2 is not None:
            own = env.robots["mechdog-02"].local.state
            box = (v2.known == OCCUPIED) & hidden & (env.world.src_occ == r1) & (own != OCCUPIED)
            if box.sum() >= 3:
                n_checked += 1
                clean = v2.known.copy()
                clean[box] = UNKNOWN
                cross, wps = {}, {}
                for name, vv in (("shared", v2), ("without_r1", dataclasses.replace(v2, known=clean))):
                    a = AStarNavigationController()
                    a.reset(env)
                    pl = a._plan("mechdog-02", vv, "initial")
                    cross[name] = sum(bool(hidden[c]) for c in (pl.cells or []))
                    wps[name] = [tuple(round(c, 2) for c in w) for w in pl.waypoints]
                if wps["shared"] != wps["without_r1"] and cross["shared"] <= cross["without_r1"]:
                    hits.append({"t": v2.t, "cells_from_r1": int(box.sum()), "cross": cross, "paths": wps})
                enc = ctl.policy_ctl.encoder
                input_changed |= not np.allclose(enc.encode(v2), enc.encode(dataclasses.replace(v2, known=clean)))
        dec = ctl.decide(views) if need else {}
        obs, rew, term, trunc, info = env.step({r: d.action for r, d in dec.items()})
        ctl.feedback(env.last_decisions)
        replanned |= str((ctl.astar.r.get("mechdog-02") or {}).get("reason", "")).startswith("shared map v")
        if any(term.values()) or any(trunc.values()):
            break
    checked = {"views_with_r1_cells": n_checked, "hits": hits[:3], "input_changed": input_changed,
               "replanned_on_map_version": replanned}
    assert checked["views_with_r1_cells"] > 0, checked
    assert checked["hits"], checked            # robot 1's cells alone changed robot 2's A* reference (never towards
                                               # more box cells)
    assert checked["input_changed"], checked


# ------------------------------------------------------------------------------------------- live pipeline hook
@need_ck
def test_live_fleet_nav_request_with_hybrid_policy_drives_through_the_single_actuator():
    """LiveRobot + LivePolicy (same controller / checkpoint as the simulator) on simulated motion: the nav request
    is executed by MAPPO + A* supervisor through the robot's one actuator, and the robot arrives."""
    import json
    import time

    from localization.nav import messages as M
    from localization.nav.live_fleet import attach_policy
    from test_nav_live_fleet import make_fleet, nav_statuses, wait_job

    # forward steps need a valid sonar reading (same rule as the firmware stop): free space ahead = 1.5 m
    br, fleet, sims, ops = make_fleet({"mechdog-01": (0.4, 0.4, 0.0), "mechdog-02": (2.0, 1.6, math.pi)},
                                      sonar=lambda: 1.5)
    attach_policy(fleet, "hybrid", str(CK))
    r1 = fleet.robots["mechdog-01"]
    ops.publish(M.T_NAV_REQUEST.format(robot_id="mechdog-01"),
                json.dumps({"request_id": "rq-h", "goal": {"x_m": 1.4, "y_m": 1.0}}))
    wait_job(r1, timeout=60)
    st = nav_statuses(br, "mechdog-01")
    assert st[0] == "moving" and st[-1] == "arrived", st
    s = sims["mechdog-01"]
    assert math.hypot(s.x - 1.4, s.y - 1.0) <= 0.15
    assert (sims["mechdog-02"].x, sims["mechdog-02"].y) == (2.0, 1.6)      # only the requested robot moved
    assert all(isinstance(x, dict) for x in r1.last_result["steps"])


def test_live_policy_refuses_without_checkpoint():
    from localization.nav.live_fleet import attach_policy
    with pytest.raises(SystemExit):
        attach_policy(SimpleNamespace(robots={}), "hybrid", None)

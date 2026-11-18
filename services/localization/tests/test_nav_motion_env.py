"""Part B 2026-11-19 (P0): macro-action motion, collision checking, Dec-POMDP env, A* baseline, mode selection.

All SIMULATED. Tests check the simulator / interfaces behave as specified, not that a real MechDog drives this way.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from localization.nav.blueprint import parse_blueprint
from localization.nav.collision import (CollisionValidator, ExecutionSafetyChecker, Footprint, ObstacleField,
                                        simulate_sonar)
from localization.nav.controllers import AStarNavigationController, make_controller
from localization.nav.episode import run_episode
from localization.nav.grid import NavGrid
from localization.nav.marl.env import AgentView, EnvConfig, MultiRobotNavEnv, ObservationEncoder
from localization.nav.mission import (EVAL_SEEDS, Mission, MissionConfig, clearance_map, demo_mission,
                                      generate_mission)
from localization.nav.motion import ActionSpec, MotionConfig, MotionModel, MotionNoise
from localization.nav.observation import GroundTruth, UNKNOWN

RES = 0.05


def bp(w=2.0, h=2.0, obstacles=()):
    return {"schema_version": "site-blueprint.v1", "blueprint_id": "t", "map_id": "t", "map_version": 1,
            "timestamp": "2026-11-19T00:00:00.000Z",
            "coordinate_frame": {"frame_id": "map", "origin": "bottom_left", "x_axis": "right", "y_axis": "up",
                                 "units": "m"},
            "width_m": w, "height_m": h, "zones": [], "obstacles": list(obstacles)}


def rect(oid, cx, cy, w, h):
    return {"obstacle_id": oid, "kind": "static", "shape": {"type": "rect", "cx_m": cx, "cy_m": cy, "width_m": w,
                                                             "height_m": h}}


def mission(starts, goals, obstacles=(), hidden=None, w=2.0):
    b = bp(w, w, obstacles)
    return Mission("t", 0, b, hidden or {}, starts,
                   {r: {"x_m": g[0], "y_m": g[1], "kind": "test", "zone_id": None} for r, g in goals.items()})


# ============================================================================================ motion
def test_motion_forward_turn_backward_pose_and_duration():
    cfg = MotionConfig()
    mm = MotionModel(cfg)
    ex = mm.start(cfg.index("FORWARD_20CM"), (1.0, 1.0, math.pi / 2), 0.0)
    assert ex.end == pytest.approx((1.0, 1.2, math.pi / 2))
    assert ex.duration_s == pytest.approx(0.2 / 0.091 + 0.6)
    mid = ex.pose_at(ex.motion_s / 2)
    assert mid[:2] == pytest.approx((1.0, 1.1))
    assert ex.pose_at(ex.motion_s + 0.3) == pytest.approx(ex.end)  # settling: no motion
    t = mm.start(cfg.index("TURN_LEFT_30DEG"), (1.0, 1.0, 0.0), 0.0)
    assert t.end == pytest.approx((1.0, 1.0, math.radians(30)))
    assert t.duration_s == pytest.approx(30 / 11.0 + 0.6)
    tr = mm.start(cfg.index("TURN_RIGHT_15DEG"), (1.0, 1.0, 0.0), 0.0)
    assert tr.end[2] == pytest.approx(math.radians(-15)) and tr.duration_s == pytest.approx(15 / 10.1 + 0.6)
    b = mm.start(cfg.index("BACKWARD_10CM"), (1.0, 1.0, 0.0), 0.0)
    assert b.end == pytest.approx((0.9, 1.0, 0.0))
    assert mm.start(0, (1.0, 1.0, 0.0), 0.0).end == (1.0, 1.0, 0.0)


def test_motion_config_validation_and_noise_reproducible():
    with pytest.raises(ValueError):
        MotionConfig(actions=(ActionSpec("FORWARD", 0.1), ActionSpec("STOP")))
    cfg = MotionConfig(noise=MotionNoise(forward_scale_bias=0.09, lateral_drift_per_m=0.2, turn_err_std_deg=1.0))
    a = MotionModel(cfg, seed=3).start(cfg.index("FORWARD_20CM"), (1, 1, 0), 0).end
    b = MotionModel(cfg, seed=3).start(cfg.index("FORWARD_20CM"), (1, 1, 0), 0).end
    assert a == b and a[0] == pytest.approx(1.0 + 0.2 * 1.09) and a[1] > 1.0  # overshoot + left drift
    assert MotionConfig.from_dict(cfg.to_dict()).to_dict() == cfg.to_dict()


# ============================================================================================ collisions
def _validator(obstacles=(), hidden=None, w=2.0):
    g = NavGrid(parse_blueprint(bp(w, w, obstacles)))
    t = GroundTruth(g, hidden or {})
    return CollisionValidator(g.static | g.keepout, t.extra_mask, RES, w, w), t


def test_collision_static_dynamic_boundary_and_turn_sweep():
    from localization.nav.grid import parse_blueprint_shape

    v, _ = _validator([rect("wall", 1.0, 1.25, 0.6, 0.1)],
                      {"box": parse_blueprint_shape({"type": "circle", "cx_m": 1.5, "cy_m": 0.5, "radius_m": 0.08})})
    mm = MotionModel()
    f20 = MotionConfig().index("FORWARD_20CM")
    ex = mm.start(f20, (1.0, 1.0, math.pi / 2), 0.0)  # straight into the wall
    r = v.run_tick({"a": (1.0, 1.0, math.pi / 2)}, {"a": ex}, 0.0, ex.motion_s, 10)
    assert r.collisions["a"] == ["static"] and r.poses["a"][1] < 1.2 - 0.05
    ex = mm.start(f20, (1.5, 0.25, math.pi / 2), 0.0)
    assert v.run_tick({"a": ex.start}, {"a": ex}, 0.0, ex.motion_s, 10).collisions["a"] == ["dynamic"]
    ex = mm.start(f20, (0.15, 0.15, math.pi), 0.0)
    assert v.run_tick({"a": ex.start}, {"a": ex}, 0.0, ex.motion_s, 10).collisions["a"] == ["boundary"]
    # body beside the wall: standing is fine, the in-place turn sweeps the front disc into it
    # the wall is rasterised conservatively (cells whose centre is within half a cell): it starts at 1.15 m
    p = (0.85, 1.2 - RES - Footprint().radius - 0.01, 0.0)  # body half-width 0.063, 1 cm gap while standing
    assert v.classify(p) is None
    ex = mm.start(MotionConfig().index("TURN_LEFT_30DEG"), p, 0.0)  # front disc swings up into the wall
    r = v.run_tick({"a": p}, {"a": ex}, 0.0, ex.motion_s, 12)
    assert r.collisions.get("a") == ["static"] and 0 < r.poses["a"][2] < math.radians(30)


def test_collision_robot_robot_head_on_and_crossing_mid_tick():
    v, _ = _validator()
    mm = MotionModel()
    f20 = MotionConfig().index("FORWARD_20CM")
    a = mm.start(f20, (0.7, 1.0, 0.0), 0.0)
    b = mm.start(f20, (1.3, 1.0, math.pi), 0.0)
    r = v.run_tick({"a": a.start, "b": b.start}, {"a": a, "b": b}, 0.0, a.motion_s, 10)
    assert "robot:b" in r.collisions["a"] and "robot:a" in r.collisions["b"]
    # perpendicular paths through the same point at the same time: end poses are apart, the crossing is not
    a = mm.start(f20, (0.9, 1.0, 0.0), 0.0)
    b = mm.start(f20, (1.0, 0.9, math.pi / 2), 0.0)
    r = v.run_tick({"a": a.start, "b": b.start}, {"a": a, "b": b}, 0.0, a.motion_s, 10)
    assert r.collisions and "robot:b" in r.collisions["a"]
    # one robot passes far behind: no contact
    c = mm.start(f20, (0.3, 0.3, 0.0), 0.0)
    assert not v.run_tick({"c": c.start, "d": (1.6, 1.6, 0.0)}, {"c": c, "d": None}, 0.0, c.motion_s, 10).collisions


def test_execution_safety_checker_uses_only_known_information():
    g = NavGrid(parse_blueprint(bp(obstacles=[rect("wall", 1.0, 1.4, 0.6, 0.1)])))
    known = ObstacleField(g.static, RES, 2.0, 2.0)
    mm, cfg = MotionModel(), MotionConfig()
    chk = ExecutionSafetyChecker()
    fwd = mm.start(cfg.index("FORWARD_20CM"), (1.0, 1.15, math.pi / 2), 0.0)
    assert not chk.check("a", fwd, known, "localized", {}, 1.0, 0.0).ok  # sweep into known wall
    free = mm.start(cfg.index("FORWARD_20CM"), (1.0, 0.5, math.pi / 2), 0.0)
    assert chk.check("a", free, known, "localized", {}, 0.7, 0.0).ok
    assert "ultrasonic" in chk.check("a", free, known, "localized", {}, 0.30, 0.0).reason  # firmware stop rule
    assert not chk.check("a", free, known, "localized", {}, None, 0.0).ok  # blind zone = invalid sonar
    assert "localization" in chk.check("a", free, known, "lost", {}, 0.7, 0.0).reason
    turn = mm.start(cfg.index("TURN_LEFT_15DEG"), (1.0, 0.5, 0.0), 0.0)
    assert chk.check("a", turn, known, "lost", {}, None, 0.0).ok  # turning in place stays allowed
    mate = {"b": {"pose": (1.0, 0.75, -math.pi / 2), "age_s": 0.0, "sweep": []}}
    assert "teammate" in chk.check("a", free, known, "localized", mate, 0.7, 0.0).reason
    chk.new_round()
    chk.commit("b", [(1.0, 0.7, 0.0)])  # b already claimed this space in the same decision round
    assert not chk.check("a", free, known, "localized", {}, 0.7, 0.0).ok


def test_simulated_sonar_sees_walls_and_robots_and_has_blind_zone():
    occ = np.zeros((40, 40), bool)
    fp = Footprint()
    d = simulate_sonar(occ, RES, 2.0, 2.0, (0.5, 1.0, 0.0), [], fp)
    assert d == pytest.approx(1.0)  # nothing within 1 m (edge 1.38 m ahead of the nose)
    d = simulate_sonar(occ, RES, 2.0, 2.0, (1.6, 1.0, 0.0), [], fp)
    assert d == pytest.approx(2.0 - 1.6 - fp.length_m / 2, abs=0.03)  # field edge
    d = simulate_sonar(occ, RES, 2.0, 2.0, (1.0, 1.0, 0.0), [(1.45, 1.0, 0.0)], fp)
    assert d == pytest.approx(0.45 - 0.1185 - 0.1185, abs=0.03)
    assert simulate_sonar(occ, RES, 2.0, 2.0, (1.0, 1.0, 0.0), [(1.25, 1.0, 0.0)], fp) is None  # < 10 cm


# ============================================================================================ missions
def test_missions_valid_reproducible_and_goal_clearance():
    a, b = generate_mission(5), generate_mission(5)
    assert a.to_dict() == b.to_dict()
    for s in list(EVAL_SEEDS)[:5]:
        m = generate_mission(s)
        cl = clearance_map(m.truth())
        g = m.truth().base
        for goal in m.goals.values():
            assert cl[g.world_to_cell(goal["x_m"], goal["y_m"])] >= MissionConfig().goal_clearance_m - 1e-9
        assert len(m.starts) == 4 and m.report["status"] == "ok"
    from localization.nav.mission import TRAIN_SEEDS

    assert not set(TRAIN_SEEDS).intersection(range(EVAL_SEEDS.start, EVAL_SEEDS.start + 10))


# ============================================================================================ Dec-POMDP env
def test_env_shapes_masks_and_spec():
    env = MultiRobotNavEnv()
    obs, info = env.reset(seed=0, options={"mission": generate_mission(1)})
    assert set(obs) == set(env.possible_agents) and all(o.shape == (env.obs_dim,) for o in obs.values())
    assert env.state().shape == (env.state_dim,)
    assert env.action_space("mechdog-01")["n"] == 8 and env.action_space("mechdog-01")["names"][0] == "STOP"
    assert all(info[r]["action_mask"].all() for r in env.agents)  # idle at start
    obs, _, _, _, info = env.step({r: MotionConfig().index("TURN_LEFT_30DEG") for r in env.agents})
    for r in env.agents:  # busy: only the running action is available
        m = info[r]["action_mask"]
        assert m.sum() == 1 and m[MotionConfig().index("TURN_LEFT_30DEG")] and not info[r]["needs_decision"]


def test_env_time_model_actions_finish_at_different_ticks():
    m = mission({"mechdog-01": (0.5, 0.5, 0.0), "mechdog-02": (1.5, 1.5, 0.0)},
                {"mechdog-01": (1.5, 0.5), "mechdog-02": (0.5, 1.5)})
    env = MultiRobotNavEnv(EnvConfig(observe=False))
    env.reset(seed=0, options={"mission": m})
    cfg = env.cfg.motion
    env.step({"mechdog-01": cfg.index("FORWARD_10CM"), "mechdog-02": cfg.index("TURN_LEFT_30DEG")})
    done_at = {}
    for _ in range(20):
        for r in env.agents:
            if env.needs_decision(r) and r not in done_at:
                done_at[r] = env.t
        env.step({})
    assert done_at["mechdog-01"] == pytest.approx(math.ceil((0.1 / 0.091 + 0.6) / 0.5) * 0.5)
    assert done_at["mechdog-02"] == pytest.approx(math.ceil((30 / 11 + 0.6) / 0.5) * 0.5)
    assert env.robots["mechdog-01"].pose[0] == pytest.approx(0.6)


def test_partial_observation_no_ground_truth_leak():
    from localization.nav.grid import parse_blueprint_shape

    starts = {"mechdog-01": (0.4, 0.4, math.pi), "mechdog-02": (0.4, 1.0, math.pi)}  # both look at the west edge
    goals = {"mechdog-01": (1.5, 0.4), "mechdog-02": (1.5, 1.0)}
    hid = {"far-box": {"type": "rect", "cx_m": 1.6, "cy_m": 1.7, "width_m": 0.2, "height_m": 0.2}}
    env_a, env_b = MultiRobotNavEnv(), MultiRobotNavEnv()
    oa, _ = env_a.reset(seed=0, options={"mission": mission(starts, goals, hidden=hid)})
    ob, _ = env_b.reset(seed=0, options={"mission": mission(starts, goals)})
    for r in env_a.agents:  # an obstacle nobody has seen changes nothing an agent receives
        assert np.array_equal(oa[r], ob[r])
        v = env_a.agent_view(r)
        cell = env_a.base.world_to_cell(1.6, 1.7)
        assert v.known[cell] == UNKNOWN
        assert not any(isinstance(x, GroundTruth) for x in vars(v).values())
    assert not np.array_equal(env_a.state(), env_b.state())  # the mixer's global state does see it
    enc = ObservationEncoder(env_a.cfg, env_a.n_actions)
    assert np.array_equal(enc.encode(env_a.agent_view("mechdog-01")), oa["mechdog-01"])
    assert parse_blueprint_shape(hid["far-box"]) is not None


def test_reward_waiting_or_spinning_never_beats_reaching_the_goal():
    m = mission({"mechdog-01": (0.4, 1.0, 0.0)}, {"mechdog-01": (1.4, 1.0)})
    cfg = EnvConfig(observe=False)
    names = cfg.motion.names

    def run(policy, ticks=200):
        env = MultiRobotNavEnv(cfg)
        env.reset(seed=0, options={"mission": m})
        total = 0.0
        for k in range(ticks):
            acts = {r: policy(env, r, k) for r in env.agents if env.needs_decision(r)}
            _, rew, term, trunc, _ = env.step(acts)
            total += rew["mechdog-01"]
            if term["mechdog-01"] or trunc["mechdog-01"]:
                break
        return total, env

    stay, _ = run(lambda e, r, k: 0)
    spin, _ = run(lambda e, r, k: names.index("TURN_LEFT_30DEG" if k % 2 else "TURN_RIGHT_30DEG"))
    drive, env = run(lambda e, r, k: names.index("FORWARD_20CM"))
    assert env.robots["mechdog-01"].arrived
    assert stay < 0 and spin < stay < drive
    assert stay == pytest.approx(200 * cfg.reward.time_per_tick)  # no reward for standing still


def test_termination_success_truncation_and_collision_fatal():
    m = mission({"mechdog-01": (0.4, 1.0, 0.0)}, {"mechdog-01": (1.4, 1.0)})
    env = MultiRobotNavEnv(EnvConfig(observe=False, max_ticks=5))
    env.reset(seed=0, options={"mission": m})
    for _ in range(5):
        _, _, term, trunc, _ = env.step({})
    assert trunc["mechdog-01"] and not term["mechdog-01"]
    env = MultiRobotNavEnv(EnvConfig(observe=False, safety=False, max_collisions=1))
    env.reset(seed=0, options={"mission": m})
    f = env.cfg.motion.index("FORWARD_20CM")
    env.robots["mechdog-01"].pose = (1.82, 1.0, 0.0)
    env.robots["mechdog-01"].goal = (0.4, 1.0)
    for _ in range(10):
        _, _, term, _, _ = env.step({"mechdog-01": f} if env.needs_decision("mechdog-01") else {})
        if term["mechdog-01"]:
            break
    assert term["mechdog-01"] and env.counters["fatal"] and env.metrics()["collision_kinds"] == ["boundary"]


def test_shared_world_feeds_agents_over_the_bus_with_delay():
    starts = {"mechdog-01": (0.5, 1.0, 0.0), "mechdog-02": (1.5, 0.4, math.pi / 2)}
    m = mission(starts, {"mechdog-01": (1.5, 1.6), "mechdog-02": (0.4, 1.6)})
    env = MultiRobotNavEnv(EnvConfig(comm_delay_ticks=2))
    env.reset(seed=0, options={"mission": m})
    assert env.robots["mechdog-02"].known_shared is None  # snapshot still in transit
    for _ in range(3):
        env.step({})
    v = env.agent_view("mechdog-02")
    seen_by_1 = env.robots["mechdog-01"].local.state != UNKNOWN
    assert v.shared_version is not None and ((v.known != UNKNOWN) & seen_by_1).any()


# ============================================================================================ A* baseline + modes
def test_astar_baseline_demo_reaches_all_goals_without_collision():
    env = MultiRobotNavEnv()
    r = run_episode(env, make_controller("astar"), demo_mission(), seed=0)
    m = r["metrics"]
    assert m["mode"] == "astar" and m["success"] and m["collisions"] == 0 and m["goals_reached"] == 4


def test_navigation_mode_selector_errors_are_explicit(tmp_path):
    from localization.nav.marl.qmix import CheckpointError

    assert isinstance(make_controller("astar"), AStarNavigationController)
    with pytest.raises(ValueError, match="unknown navigation mode"):
        make_controller("dijkstra")
    with pytest.raises(CheckpointError, match="needs a checkpoint"):
        make_controller("marl")
    with pytest.raises(CheckpointError, match="not found"):
        make_controller("marl", checkpoint=str(tmp_path / "missing.pt"))
    bad = tmp_path / "bad.pt"
    bad.write_bytes(b"not a checkpoint")
    with pytest.raises(CheckpointError):
        make_controller("marl", checkpoint=str(bad))
    c = make_controller("marl", checkpoint=str(bad), fallback="astar")  # only when asked, and recorded
    assert c.mode == "astar" and c.fallback_from.startswith("marl:")
    with pytest.raises(ValueError):
        make_controller("marl", checkpoint=str(bad), fallback="random")


def test_agent_view_fields_are_deployable():
    env = MultiRobotNavEnv()
    env.reset(seed=0, options={"mission": demo_mission()})
    v = env.agent_view("mechdog-01")
    assert isinstance(v, AgentView)
    assert set(vars(v)) == {"robot_id", "t", "base", "known", "pose", "loc_status", "pose_age_s", "goal", "arrived",
                            "idle", "remaining_s", "prev_action", "teammates", "shared_version", "shared_age_s",
                            "active", "sonar_m"}
    assert v.base is not env.truth.base  # the blueprint grid, not the truth grid


def test_backward_speed_is_the_measured_p0_2_value():
    """docs/reports/member-01/2026-11-09-p0-2-speed-and-turn.md: move(-50, 0) = 6.8 cm/s (calibration.json back50)."""
    import json

    from localization.common import repo_root

    cfg = MotionConfig()
    assert cfg.backward_speed_mps == pytest.approx(0.068)
    cal = json.loads((repo_root() / "firmware/mechdog/config/calibration.json").read_text(encoding="utf-8"))
    assert cfg.backward_speed_mps == pytest.approx(cal["linear"]["back50"]["speed_cm_s"] / 100)
    assert cfg.forward_speed_mps == pytest.approx(cal["linear"]["fwd50"]["speed_cm_s"] / 100)
    b = MotionModel(cfg).start(cfg.index("BACKWARD_10CM"), (1.0, 1.0, 0.0), 0.0)
    assert b.duration_s == pytest.approx(0.1 / 0.068 + cfg.settle_s)
    assert "2026-11-09-p0-2-speed-and-turn" in cfg.to_dict()["provenance"]["backward_speed_mps"]

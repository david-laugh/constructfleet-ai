"""Footprint safety review (2026-11-21): one body model for planner, rollout, runtime checker and simulator truth.

SIMULATION only. Maps: the two 1.2 m x 1.8 m layouts made with the team dashboard's own code
(config/blueprints/*.dashboard.v1.json = tests/fixtures/dashboard/*.message.json converted by blueprint_compat).
"""

import json
import math
from pathlib import Path

import numpy as np
import pytest

from localization.nav.astar import AStarConfig, plan_on_grid
from localization.nav.blueprint import Shape, parse_blueprint
from localization.nav.blueprint_compat import normalize_blueprint
from localization.nav.body_geometry import BodyModel, ExactObstacles, exact_sonar
from localization.nav.collision import (ExecutionSafetyChecker, Footprint, ObstacleField, SafetyConfig, pose_hits,
                                        simulate_sonar)
from localization.nav.dashsim.session import SessionConfig, SimSession
from localization.nav.footprint_eval import load_map, partition_blueprint, run_one, scenarios
from localization.nav.footprint_nav import (FootprintConfig, FootprintGrid, check_rollout, plan_footprint_safe,
                                            rollout_follow, turn_clearance)
from localization.nav.grid import INFLATED, OCCUPIED, NavGrid
from localization.nav.motion import MotionConfig, MotionModel, MotionNoise

SVC = Path(__file__).resolve().parents[1]
UP = math.pi / 2
R1, R2 = "mechdog-01", "mechdog-02"


def grid_of(name: str) -> NavGrid:
    return NavGrid(parse_blueprint(load_map(name)))


def exact_of(name: str) -> ExactObstacles:
    return ExactObstacles.from_blueprint(parse_blueprint(load_map(name)))


# ------------------------------------------------------------------ maps
def test_config_maps_are_the_converted_dashboard_fixtures():
    for cfg, fix in (("foam-1200x1800.dashboard.v1.json", "foam-1200x1800.message.json"),
                     ("foam-open-1200x1800.dashboard.v1.json", "foam-open-1200x1800.message.json")):
        a = json.loads((SVC / "config" / "blueprints" / cfg).read_text(encoding="utf-8"))
        b = normalize_blueprint(json.loads((SVC / "tests" / "fixtures" / "dashboard" / fix)
                                           .read_text(encoding="utf-8"))).blueprint
        assert a == json.loads(json.dumps(b))


# ------------------------------------------------------------------ exact geometry
def test_body_clearance_matches_brute_force_sampling():
    ex = exact_of("open")
    body = BodyModel()
    rng = np.random.default_rng(3)
    for _ in range(80):
        p = (rng.uniform(0.1, 1.1), rng.uniform(0.1, 1.7), rng.uniform(-3, 3))
        d = ex.body_clearance(body, [p])[0][0]
        u, v = np.meshgrid(np.linspace(-body.half_length, body.half_length, 120),
                           np.linspace(-body.half_width, body.half_width, 60))
        c, s = math.cos(p[2]), math.sin(p[2])
        pts = np.c_[p[0] + c * u.ravel() - s * v.ravel(), p[1] + s * u.ravel() + c * v.ravel()]
        brute = ex.point_clearance(pts).min()
        assert (d == 0.0) == (brute == 0.0) or abs(d - brute) < 0.003
        assert abs(d - brute) < 0.003


def test_two_disc_footprint_misses_the_body_side_and_corners():
    """Documents the gap that motivated this work: the default two-disc body is only +-0.030 m wide at its centre
    and does not cover the box corners. A 2 cm pole touching the middle of the body side, and one at a corner."""
    fp, body = Footprint(), BodyModel()
    pose = (0.6, 0.9, UP)
    for px, py in ((0.6 + 0.055, 0.9), (0.6 + 0.058, 0.9 + 0.113)):  # side middle / front-right corner (+1 cm r)
        ex = ExactObstacles([], [("pole", "static", px, py, 0.01)], 1.2, 1.8)
        assert ex.body_clearance(body, [pose])[0][0] == 0.0  # the real 237 x 126 mm box touches it
        c = fp.centres(pose)
        assert np.hypot(c[:, 0] - px, c[:, 1] - py).min() - 0.01 > fp.radius  # the two discs do not


def test_default_footprint_unchanged_and_rect_mode_opt_in():
    assert Footprint().shape == "discs" and Footprint().exact is None
    g = grid_of("open")
    field = ObstacleField(g.static, 0.05, 1.2, 1.8)
    for pose in [(0.6, 0.3, UP), (0.79, 0.65, UP), (1.12, 0.4, 0.0)]:
        c = Footprint().centres(pose)
        expect = ("boundary" if (field.edge(c) < Footprint().radius).any() else
                  ("obstacle" if (field.clearance(c) < Footprint().radius).any() else None))
        assert pose_hits(field, Footprint(), pose) == expect
    fp = Footprint(shape="rect", exact=exact_of("open"), static_cells=g.static)
    assert pose_hits(field, fp, (0.80, 0.65, UP)) == "obstacle"  # true box touches the pillar
    assert pose_hits(field, fp, (0.6, 0.3, UP)) is None


def test_exact_sonar_sees_through_the_hopper_passage_the_cell_sonar_does_not():
    bp = parse_blueprint(load_map("open"))
    g = NavGrid(bp)
    pose = (0.62, 0.5, UP)  # 2 cm right of the passage centre line, 0.15 m before it
    cell = simulate_sonar(g.static, 0.05, 1.2, 1.8, pose, [], Footprint())
    exact = exact_sonar(ExactObstacles.from_blueprint(bp), pose)
    assert exact == pytest.approx(1.0)  # the exact rays pass the boxes: nothing within 1 m
    assert cell is not None and cell < 0.3  # 5 cm cells widen the box -> a fake echo 0.275 m ahead
    wall = exact_sonar(ExactObstacles.from_blueprint(bp), (0.8, 0.3, 0.0))  # facing the right wall (x 1.19)
    assert wall == pytest.approx(1.19 - 0.8 - BodyModel().length_m / 2, abs=0.005)
    assert exact_sonar(ExactObstacles.from_blueprint(bp), (1.0, 0.3, 0.0)) is None  # 7 cm: blind zone (< 10 cm)


# ------------------------------------------------------------------ footprint grid
def test_footprint_grid_classes_use_exact_distances():
    bp = parse_blueprint(load_map("crowded"))
    fg = FootprintGrid(bp)
    assert (fg.nx, fg.ny) == (24, 36)
    trav = fg.traversable()
    clr = fg._static_clear
    edge = fg._edge_distance()
    need = BodyModel().half_width + FootprintConfig().lateral_margin_m
    assert not trav[(clr < need) | (edge < need)].any()  # nothing closer than half width + margin is traversable
    assert (fg.classes[fg.static] == OCCUPIED).all()
    assert (fg.classes[(clr < need) & ~fg.static] >= INFLATED).all()


# ------------------------------------------------------------------ the original problem, reproduced
def test_baseline_plan_robot02_crowded_map_touches_the_stone_when_followed():
    g = grid_of("crowded")
    res = plan_on_grid(g, (0.9, 0.25), (0.7, 1.55), AStarConfig(turn_restricted_penalty=2.0), start_yaw=UP)
    assert res.ok
    chk = check_rollout(rollout_follow(res, (0.9, 0.25, UP), (0.7, 1.55)), exact_of("crowded"))
    assert chk.body_contacts >= 1 and chk.first_violation["obstacle"] == "obstacle-02"
    sp = plan_footprint_safe(g, (0.9, 0.25, UP), (0.7, 1.55))
    assert not sp.ok and sp.plan.error_code == "NO_PATH"  # refused, not forced through


@pytest.mark.parametrize("sid", ["O1_bypass", "O2_hopper", "O8_gap_0.30"])
def test_footprint_plans_are_body_safe_when_followed(sid):
    _, build, robots = scenarios()[sid]
    bp = parse_blueprint(build())
    r = robots[0]
    sp = plan_footprint_safe(NavGrid(bp), r["start"], r["goal"])
    assert sp.ok, sp.plan.reason
    c = sp.check
    assert (c.body_contacts, c.rotation_contacts, c.boundary_exits, c.ultrasonic_stops) == (0, 0, 0, 0)
    assert c.min_clearance_m >= FootprintConfig().required_clearance_m and c.arrived
    # independent re-check of every swept pose with the exact model
    ro = rollout_follow(sp.plan, r["start"], r["goal"], sonar_fn=lambda p: exact_sonar(
        ExactObstacles.from_blueprint(bp), p))
    for s in ro.steps:
        sw = np.asarray(s.ex.sweep(0.005, math.radians(0.5)))
        assert ExactObstacles.from_blueprint(bp).body_clearance(BodyModel(), sw)[0].min() > 0.0


@pytest.mark.parametrize("gap", [0.12, 0.18])
def test_passage_narrower_than_body_plus_margins_is_no_path(gap):
    bp = parse_blueprint(partition_blueprint(gap))
    for res in (plan_on_grid(NavGrid(bp), (0.6, 0.3), (0.6, 1.3)),
                plan_footprint_safe(NavGrid(bp), (0.6, 0.3, UP), (0.6, 1.3)).plan):
        assert not res.ok and res.error_code == "NO_PATH"


def test_turn_in_a_wall_corridor_is_refused_with_a_reason():
    sp = plan_footprint_safe(grid_of("open"), (1.07, 0.62, UP), (0.6, 0.3))
    assert not sp.ok and sp.plan.error_code == "NO_PATH"
    assert "no body-safe first move from the start" in sp.plan.reason
    assert turn_clearance(exact_of("open"), BodyModel(), 1.07, 0.62) < FootprintConfig().required_clearance_m


def test_escape_waypoint_lets_the_robot_turn_after_driving_straight_out():
    """Start next to the blade, facing +x: turning there would touch it; 0.3 m straight ahead it can turn."""
    start, goal = (0.2, 0.5, 0.0), (0.3, 0.3)
    ex = exact_of("open")
    assert turn_clearance(ex, BodyModel(), 0.2, 0.5) < FootprintConfig().required_clearance_m
    sp = plan_footprint_safe(grid_of("open"), start, goal)
    assert sp.ok, sp.plan.reason
    assert any("escape waypoint (0.5, 0.5)" in w for w in sp.plan.warnings)
    assert (sp.check.rotation_contacts, sp.check.body_contacts, sp.check.clearance_violations) == (0, 0, 0)


def test_rollout_keeps_systematic_drift_and_drops_random_noise():
    g = grid_of("open")
    res = plan_on_grid(g, (0.3, 0.3), (0.3, 0.45))
    noisy = MotionConfig(noise=MotionNoise(lateral_drift_per_m=0.2, turn_err_std_deg=5.0, stop_slip_std_deg=5.0))
    a = rollout_follow(res, (0.3, 0.3, UP), (0.3, 0.45), motion=noisy)
    b = rollout_follow(res, (0.3, 0.3, UP), (0.3, 0.45), motion=noisy)
    assert [s.end for s in a.steps] == [s.end for s in b.steps]  # no random part
    first_move = next(s for s in a.steps if s.kind == "move")
    assert first_move.end[0] < 0.3 - 0.01  # lateral drift to the left (-x when heading +y) is kept


# ------------------------------------------------------------------ simulator integration
def test_session_defaults_unchanged():
    cfg = SessionConfig(blueprint=load_map("open"), robots=[{"robot_id": R1, "start": [0.6, 0.3, UP],
                                                             "goal": [0.6, 0.45]}])
    s = SimSession(cfg)
    assert (cfg.safety_profile, cfg.truth_model) == ("baseline", "grid")
    assert s.env.fp.shape == "discs" and type(s.env.validator).__name__ == "CollisionValidator"
    r = s.run()["robots"][0]
    assert r["body_contact_count"] is None and r["rotation_contact_count"] is None


def test_footprint_profile_session_arrives_without_contact_or_veto():
    res = run_one(load_map("open"), [{"robot_id": R1, "start": [0.6, 0.3, UP], "goal": [0.6, 1.15]}],
                  "footprint", seed=0, noise=False)[0]
    assert res["arrived"] and res["body_contacts"] == res["rotation_contacts"] == res["other_contacts"] == 0
    assert res["interventions"] == 0


def test_baseline_with_exact_truth_reports_contacts_footprint_does_not():
    _, build, robots = scenarios()["O5_two_up"]
    bp = build()
    base = [r for s in range(1, 4) for r in run_one(bp, robots, "baseline", s, True)]
    foot = [r for s in range(1, 4) for r in run_one(bp, robots, "footprint", s, True)]
    assert sum(r["body_contacts"] + r["rotation_contacts"] + r["other_contacts"] for r in base) > 0
    assert sum(r["body_contacts"] + r["rotation_contacts"] + r["other_contacts"] for r in foot) == 0


def test_exact_validator_splits_body_and_rotation_contacts():
    cfg = SessionConfig(blueprint=load_map("open"), truth_model="exact",
                        robots=[{"robot_id": R1, "start": [0.6, 0.3, UP], "goal": [0.6, 0.45]}])
    s = SimSession(cfg)
    v = s.env.validator
    mm = MotionModel(MotionConfig())
    pose = (0.78, 0.5, UP)  # 7 mm from the pillar's corner: standing is fine, a right turn sweeps into it
    assert v.classify(pose) is None
    turn = mm.start(MotionConfig().names.index("TURN_RIGHT_30DEG"), pose, 0.0)
    res = v.run_tick({R1: pose}, {R1: turn}, 0.0, turn.duration_s, 20)
    assert R1 in res.collisions
    assert v.counts(R1)["rotation_contacts"] >= 1 and v.counts(R1)["body_contacts"] == 0


def test_dashsim_server_accepts_the_profile_options():
    from localization.nav.dashsim.server import _session_config

    cfg = _session_config({"blueprint": load_map("open"), "robots": [
        {"robot_id": R1, "start": [0.6, 0.3, UP], "goal": [0.6, 0.45]}], "safety_profile": "footprint",
        "truth_model": "exact"}, {})
    assert (cfg.safety_profile, cfg.truth_model) == ("footprint", "exact")
    s = SimSession(cfg)
    assert s.env.fp.shape == "rect"
    with pytest.raises(ValueError):
        SimSession(SessionConfig(blueprint=load_map("open"), safety_profile="aggressive",
                                 robots=[{"robot_id": R1, "start": [0.6, 0.3, UP], "goal": [0.6, 0.45]}]))


def test_shape_import_kept():  # keeps flake-style unused-import checks honest
    assert Shape("circle", radius=1.0).area() == pytest.approx(math.pi)
    assert ExecutionSafetyChecker(Footprint(), SafetyConfig()).fp.shape == "discs"

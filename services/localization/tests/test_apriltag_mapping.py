"""SLAM Map Correction (re-estimation) + the work order's Tests A-F (SIMULATION). Pose correction and occupancy-grid
correction are judged separately (scenarios.CRITERIA, fixed before running)."""
import math

import numpy as np
import pytest

from localization.apriltag import scenarios as S
from localization.apriltag.reestimate import (FieldGrid, MapReestimator, RangeObs, SessionData, boundary_distance,
                                              load_session, optimize_pose_graph, save_session)


@pytest.mark.parametrize("name", list("ABCDEF"))
def test_scenario(name):
    r = S.run(name)
    v = r["verdict"]
    assert v["pose_correction_pass"], (name, r["pose_correction"], v)
    assert v["map_correction_pass"], (name, r["map_correction"], v)
    rr = r["_reestimate"]
    # the grid is REBUILT from observations, never resized: same shape / resolution before and after
    assert rr.before_grid.shape == rr.after_grid.shape
    assert r["pose_correction"]["overconfident_fraction"] < 0.02


def test_scale_drift_estimated_from_several_places():
    r = S.run("C")
    assert r["map_correction"]["metrics"]["scale_m_per_unit"] == pytest.approx(1.25, rel=0.05)
    assert r["map_correction"]["metrics"]["after_wall_err_mean_cm"] < r["map_correction"]["metrics"][
        "before_wall_err_mean_cm"] / 3


def test_one_fix_is_not_enough_for_map_correction():
    d = S.build_session(S.SCENARIOS["C"])
    d.fixes = d.fixes[:1]
    d.known_scale = None
    res = MapReestimator(1.2, 1.8).run(d)
    assert not res.ok and "map correction not done" in res.reason
    assert res.before_grid is not None  # the original map is still reported (unchanged)


def test_session_log_roundtrip(tmp_path):
    d = S.build_session(S.SCENARIOS["A"])
    p = save_session(tmp_path / "s.jsonl", d)
    back = load_session(p)
    assert back.robot_id == d.robot_id and len(back.refs) == len(d.refs) and len(back.fixes) == len(d.fixes)
    assert back.fixes[3].base == pytest.approx(d.fixes[3].base, abs=1e-3)  # logged with 0.1 mm resolution
    assert back.ranges[0].range_m == pytest.approx(d.ranges[0].range_m)
    res = MapReestimator(1.2, 1.8).run(back)
    assert res.ok


def test_pose_graph_pulls_drifted_chain_to_priors():
    n = 11
    x0 = np.array([[0.1 * k * 0.9, 0.0, 0.0] for k in range(n)])  # odometry says 0.9 m
    edges = [(k, k + 1, np.array([0.09, 0.0, 0.0]), np.diag([100.0, 100.0, 1000.0])) for k in range(n - 1)]
    priors = [(0, np.array([0.0, 0.0, 0.0]), np.eye(3) * 1e4), (n - 1, np.array([1.0, 0.0, 0.0]), np.eye(3) * 1e4)]
    x = optimize_pose_graph(x0, edges, priors)
    assert x[-1, 0] == pytest.approx(1.0, abs=0.005) and x[5, 0] == pytest.approx(0.5, abs=0.01)


def test_boundary_distance_and_field_grid():
    pts = np.array([[0.6, 0.0], [0.6, 0.9], [1.3, 0.9]])
    d = boundary_distance(pts, 1.2, 1.8)
    assert d == pytest.approx([0.0, 0.6, 0.1])
    g = FieldGrid(1.2, 1.8)
    for _ in range(3):  # repeated readings accumulate evidence (one reading stays below P_OCC)
        g.integrate(0.6, 0.5, -math.pi / 2, RangeObs(0.0, 0.40))
    occ = g.occupied_xy()
    assert len(occ) and np.all(np.abs(occ[:, 1] - 0.1) < 0.12)  # wall evidence near y = 0.1


def test_wrong_marker_fixes_are_not_map_constraints():
    r = S.run("F")
    rr = r["_reestimate"]
    assert rr.fixes_rejected and all("markers" in f for f in rr.fixes_rejected)
    assert r["map_correction"]["metrics"]["after_traj_err_max_cm"] < 6.0

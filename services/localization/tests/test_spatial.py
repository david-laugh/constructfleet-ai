"""2D spatial map: frames, occupancy grid, range gate, projected layer and run analysis (synthetic data)."""

import math

import numpy as np
import pytest

from localization.slam import analysis as an
from localization.spatial import layers, ranges
from localization.spatial.frames import Extrinsics, Scale, camera_to_map, heading, points_to_map
from localization.spatial.occupancy import OccupancyGrid


def _pose_wc(R=np.eye(3), t=(0, 0, 0)):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T.ravel().tolist()


def test_camera_axes_map_to_body_axes():
    ex = Extrinsics()
    # camera moved 1 unit along its optical axis (z_C) -> body forward (+X); along x_C (right) -> -Y (left is +Y)
    p, R = camera_to_map(np.array(_pose_wc(t=(0, 0, 1))).reshape(4, 4), ex, Scale())
    assert np.allclose(p, [1, 0, 0])
    p, _ = camera_to_map(np.array(_pose_wc(t=(1, 0, 0))).reshape(4, 4), ex, Scale())
    assert np.allclose(p, [0, -1, 0])
    # a point above the camera (y_C negative = up) -> +Z
    assert np.allclose(points_to_map([[0, -2, 0]], ex, Scale()), [[0, 0, 2]])
    # camera yawed left by 30 deg (rotation about -y_C) -> heading +30 deg (CCW)
    a = math.radians(30)
    Ry = np.array([[math.cos(a), 0, -math.sin(a)], [0, 1, 0], [math.sin(a), 0, math.cos(a)]])  # x_C turns towards -z? check sign
    _, R = camera_to_map(np.array(_pose_wc(R=Ry)).reshape(4, 4), ex, Scale())
    assert abs(abs(math.degrees(heading(R))) - 30) < 1e-6


def test_metric_scale_only_when_given():
    ex = Extrinsics()
    T = np.array(_pose_wc(t=(0, 0, 2))).reshape(4, 4)
    assert np.allclose(camera_to_map(T, ex, Scale())[0], [2, 0, 0])
    s = Scale(status="estimated", m_per_unit=0.25, source="test")
    assert np.allclose(camera_to_map(T, ex, s)[0], [0.5, 0, 0]) and s.unit == "m"


def test_occupancy_cone_free_then_occupied_and_reobservation():
    g = OccupancyGrid(resolution_m=0.05, half_size_m=1.5)
    for _ in range(5):
        g.integrate(0, 0, 0.0, 1.0, 0.03, math.radians(12.5))
    c = g.classes()

    def cell(x, y):
        ix = int((x + 1.5) / 0.05)
        iy = int((y + 1.5) / 0.05)
        return c[iy, ix]

    assert cell(0.5, 0.0) == 1  # inside the cone, before the echo -> free
    assert cell(1.0, 0.0) == 2  # at the echo -> occupied
    assert cell(-0.5, 0.0) == 0  # behind the sensor -> unknown
    assert cell(0.5, 0.5) == 0  # outside the cone -> unknown
    # the same cell observed as free many times later (obstacle removed) flips to free
    for _ in range(15):
        g.integrate(0, 0, 0.0, 1.4, 0.03, math.radians(12.5))
    c = g.classes()
    assert cell(1.0, 0.0) == 1


def test_gate_rejects_unscaled_and_invalid_and_untimed():
    ok = ranges.RangeObservation("mechdog-01", "u", 1.0, 0.8, True, None, 0.03, 12.5)
    bad = ranges.RangeObservation("mechdog-01", "u", 1.0, None, False, "no_echo", 0.03, 12.5)
    p_metric = ranges.PoseSample(1.0, 0, 0, 0, 0.01, 0.01, "metric", True, "test")
    p_unscaled = ranges.PoseSample(1.0, 0, 0, 0, 0.01, 0.01, "unscaled", True, "slam")
    assert ranges.check_pair(ok, p_metric) is None
    assert "unscaled" in ranges.check_pair(ok, p_unscaled)
    assert "invalid" in ranges.check_pair(bad, p_metric)
    assert ranges.check_pair(ok, None) is not None
    r = ranges.build_occupancy([(ok, p_unscaled), (bad, p_metric)], Extrinsics())
    assert r["status"] == "not_generated" and "grid" not in r
    # one wide-beam echo raises the occupancy probability on the arc but does not yet decide "occupied"
    r = ranges.build_occupancy([(ok, p_metric)], Extrinsics())
    assert r["status"] == "generated" and r["grid"]["counts"]["occupied"] == 0 and max(r["grid"]["prob_pct"]) > 50
    r = ranges.build_occupancy([(ok, p_metric)] * 5, Extrinsics())
    assert r["grid"]["counts"]["occupied"] > 0 and r["grid"]["counts"]["free"] > 0
    # time pairing
    pairs = ranges.pair_with_slam([ok], [ranges.PoseSample(1.5, 0, 0, 0, None, None, "metric", True, "s")], tolerance_s=0.1)
    assert pairs[0][1] is None


def _frames_line(n=40, resets_at=None):
    fr = []
    for i in range(1, n + 1):
        ep = 1 if resets_at and i >= resets_at else 0
        x = 0.02 * i if i <= n // 2 else 0.02 * (n - i)  # out along +x_C (right) and back
        fr.append({"seq": i, "ts": i / 8, "state": "Tracking", "pose_wc": _pose_wc(t=(x, 0, 0)),
                   "counters": {"map_resets": ep}})
    return fr


def test_return_analysis_and_first_leg():
    traj = an.trajectory_map(_frames_line())
    r = an.return_analysis(traj)
    assert r["metric"] is None and r["first_leg"]["found"]
    assert r["first_leg"]["return_over_peak"] < 0.1
    assert r["principal_fraction"] > 0.99
    rm = an.return_analysis(traj, known_excursion_m=0.4)
    assert rm["metric"]["m_per_unit"] == pytest.approx(0.4 / r["max_excursion"])


def test_only_last_map_epoch_is_used():
    fr = _frames_line(resets_at=30)
    assert {f["seq"] for f in an.tracked_final_epoch(fr)} == set(range(30, 41))


def test_projected_layer_is_not_occupancy():
    fr = _frames_line()
    snap = {"keyframes": [{"id": 0, "ts": 0.1, "pose_wc": _pose_wc()}, {"id": 1, "ts": 2.0, "pose_wc": _pose_wc(t=(0.3, 0, 0))}],
            "landmarks": {"xyz": [0, 0, 2.0, 0.5, -0.2, 2.5], "count": 2, "local_idx": [1]}}
    out = layers.slam_layer(snap, layers._traj_from_frames(fr))
    assert out["occupancy"]["status"] == "not_generated"
    assert out["scale"]["status"] == "unscaled" and out["scale"]["unit"] == "SLAM unit"
    assert len(out["projected"]["keyframes"]) == 2 and len(out["projected"]["points_xyz"]) == 6
    # same-source comparison is Sim(3)-aligned on common frames
    fr2 = [{**f, "pose_wc": _pose_wc(t=(2 * f["pose_wc"][3], 0, 0))} for f in fr]
    c = layers.align_compare(layers._traj_from_frames(fr), layers._traj_from_frames(fr2), True, Extrinsics(), "x")
    assert c["alignment"]["method"].startswith("Sim(3)") and c["alignment"]["residual_max_over_extent"] < 1e-6

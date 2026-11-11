"""Rotation estimation on SYNTHETIC renders with exact ground truth (algorithm tests, not hardware tests)."""

import math

import numpy as np
import pytest

from localization.calibration.model import CameraModel
from localization.orientation.rotation import RotationEstimator, estimate_rotation, kabsch, rot_y, yaw_of
from localization.synthetic import make_texture, render_view


@pytest.fixture(scope="module")
def world():
    cam = CameraModel.assumed(320, 240, 60.0)
    cam.source = "synthetic"
    tex = make_texture(cam.fx, 520, seed=3, markers=[])
    return cam, tex


def view(world, yaw_deg):
    cam, tex = world
    return render_view(tex, cam.fx, cam.K, (320, 240), rot_y(math.radians(yaw_deg)))


def test_kabsch_recovers_rotation():
    rng = np.random.default_rng(0)
    a = rng.normal(size=(50, 3))
    a /= np.linalg.norm(a, axis=1, keepdims=True)
    R = rot_y(0.3)
    assert np.allclose(kabsch(a, a @ R.T), R, atol=1e-9)
    assert yaw_of(R) == pytest.approx(0.3)


def test_estimate_rotation_with_outliers():
    rng = np.random.default_rng(1)
    a = rng.normal(size=(200, 3)) * [0.4, 0.3, 0] + [0, 0, 1]
    a /= np.linalg.norm(a, axis=1, keepdims=True)
    b = a @ rot_y(math.radians(-7.0)).T
    b[:60] = rng.normal(size=(60, 3))  # 30 % outliers
    b /= np.linalg.norm(b, axis=1, keepdims=True)
    fit = estimate_rotation(a, b, thr_rad=0.005)
    assert math.degrees(fit.yaw) == pytest.approx(-7.0, abs=0.05)
    assert fit.n_inliers >= 135


@pytest.mark.parametrize("yaw_deg", [5.0, -5.0, 12.0])
def test_yaw_sign_and_magnitude(world, yaw_deg):
    cam, _ = world
    est = RotationEstimator(cam)
    r0 = est.process(view(world, 0.0), 1)
    assert r0.tracking_status == "initializing"
    r1 = est.process(view(world, yaw_deg), 2)
    assert r1.tracking_status == "tracking"
    # positive yaw = camera turned left (CCW seen from above)
    assert math.degrees(r1.yaw_rad) == pytest.approx(yaw_deg, abs=0.3)


def test_full_turn_accumulates_and_detects_loop_closure(world):
    cam, _ = world
    est = RotationEstimator(cam)
    for i, y in enumerate(np.arange(0, 370, 4.0), start=1):
        r = est.process(view(world, y), i)
        assert r.tracking_status in ("initializing", "tracking"), (y, r.tracking_status)
    assert math.degrees(r.yaw_rad) == pytest.approx(368.0, abs=2.0)
    assert r.loop_closure and r.loop_closure["detected"]
    assert abs(r.loop_closure["closure_error_deg"]) < 2.0


def test_relocalizes_after_gap(world):
    cam, _ = world
    est = RotationEstimator(cam)
    for i, y in enumerate(range(0, 60, 4), start=1):
        est.process(view(world, y), i)
    est.mark_gap()  # e.g. Wi-Fi reconnect: rotation during the gap is unknown
    r = est.process(view(world, 30.0), 100)  # back to an already seen direction
    assert r.relocalized
    assert math.degrees(r.yaw_rad) == pytest.approx(30.0, abs=0.5)


def test_textureless_frame_is_not_tracked(world):
    cam, _ = world
    est = RotationEstimator(cam)
    est.process(view(world, 0.0), 1)
    r = est.process(np.full((240, 320, 3), 127, np.uint8), 2)
    assert r.tracking_status == "lost"
    assert r.yaw_rad is None  # no value is invented while lost

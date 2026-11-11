"""Re-observation, loop-closure correction, stationary drift, panorama alignment and ultrasonic fusion.
SYNTHETIC renders / constructed samples (algorithm tests, not hardware tests)."""

import math

import numpy as np
import pytest

from localization.calibration.model import CameraModel
from localization.mapping.panorama import CylindricalPanorama
from localization.mapping.range_map import apply_true_rotation, build_range_map, enrich_range_map
from localization.orientation.diagnostics import StationaryDriftMonitor
from localization.orientation.features import FeatureExtractor
from localization.orientation.rotation import RotationEstimator, RotationParams, rot_y
from localization.synthetic import make_texture, render_view


@pytest.fixture(scope="module")
def world():
    cam = CameraModel.assumed(320, 240, 60.0)
    cam.source = "synthetic"
    tex = make_texture(cam.fx, 520, seed=3, markers=[])
    return cam, tex


def view(world, yaw_deg, noise=0.0, seed=0):
    cam, tex = world
    img = render_view(tex, cam.fx, cam.K, (320, 240), rot_y(math.radians(yaw_deg)))
    if noise:
        rng = np.random.default_rng(seed)
        img = np.clip(img.astype(np.float32) + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
    return img


def test_rest_guard_stops_keyframe_random_walk(world):
    """Weak texture (few ORB features -> 40..80 inliers) at rest: legacy created a keyframe every frame."""
    cam, _ = world
    out = {}
    for name, params in (("legacy", RotationParams.legacy()), ("improved", RotationParams())):
        est = RotationEstimator(cam, extractor=FeatureExtractor(nfeatures=70), params=params)
        ys = []
        for i in range(60):
            r = est.process(view(world, 10.0, noise=6.0, seed=i), i + 1)
            if r.yaw_rad is not None:
                ys.append(math.degrees(r.yaw_rad))
        out[name] = (len(est.keyframes), max(ys) - min(ys))
    assert out["legacy"][0] > 20  # reproduces the problem
    assert out["improved"][0] <= 3
    assert out["improved"][1] < 0.3  # single reference keyframe: noise only, no random walk


def test_reobservation_reuses_keyframes_when_turning_back(world):
    cam, _ = world
    seq = list(np.arange(0, 41, 2.0)) + list(np.arange(40, -1, -2.0)) + list(np.arange(0, 41, 2.0))
    res = {}
    for name, params in (("legacy", RotationParams.legacy()), ("improved", RotationParams())):
        est = RotationEstimator(cam, params=params)
        for i, y in enumerate(seq, start=1):
            r = est.process(view(world, y), i)
        res[name] = (est._next_kf_id, est.reobservations, math.degrees(r.yaw_rad))
    assert res["improved"][1] > 0
    assert res["improved"][0] < res["legacy"][0]
    assert res["improved"][2] == pytest.approx(40.0, abs=1.0)


def test_reobservation_rejects_same_features_with_inconsistent_yaw(world):
    """A keyframe whose content matches but whose yaw disagrees (repeated structure elsewhere) is not merged."""
    cam, _ = world
    est = RotationEstimator(cam)
    est.process(view(world, 0.0), 1)
    kf0 = est.keyframes[0]
    est._new_keyframe(2, math.radians(5.0), kf0.feats, kf0.bearings)  # same content, labelled 5 deg
    est.kf = kf0
    est.last_yaw = 0.0
    est.last_raw_yaw = 0.0
    r = est.process(view(world, 7.0), 3)
    assert not r.reobserved
    assert est.reobserve_rejected >= 1
    assert math.degrees(r.yaw_rad) == pytest.approx(7.0, abs=0.5)


def test_loop_closure_correction_with_focal_length_error(world):
    """Render with the true fx, estimate with a 10 % wrong (assumed) fx -> yaw scale error. Detection reports
    the closure error; correction distributes it, the raw yaw is kept."""
    cam, tex = world
    wrong = CameraModel.assumed(320, 240, 2 * math.degrees(math.atan(160 / (cam.fx * 0.9))))
    out = {}
    for name, params in (("legacy", RotationParams.legacy()), ("improved", RotationParams())):
        est = RotationEstimator(wrong, params=params)
        for i, y in enumerate(np.arange(0, 372, 3.0), start=1):
            r = est.process(view(world, y), i)
        out[name] = (math.degrees(r.yaw_rad), math.degrees(r.yaw_raw_rad), est.loop_closure, est.loop_correction)
    true_final = 369.0
    leg, imp = out["legacy"], out["improved"]
    assert leg[2]["detected"] and leg[3] is None
    assert abs(leg[0] - true_final) > 10.0  # ~10 % scale error accumulated
    assert imp[2]["detected"] and imp[2]["correction_applied"]
    assert abs(imp[0] - true_final) < 3.0
    assert abs(imp[1] - leg[1]) < 3.0  # raw yaw is not corrected


def test_stationary_drift_monitor():
    m = StationaryDriftMonitor(min_run_s=1.0)
    for i in range(30):
        m.update(True, i * 0.125, math.radians(10.0 + 0.01 * i), 0.0)
    m.update(False, 4.0, math.radians(20.0), math.radians(5.0))
    s = m.summary()
    assert s["runs"] == 1
    assert s["runs"] and s["abs_drift_deg_per_min"] == pytest.approx(0.29 / 3.625 * 60, rel=0.05)


def test_panorama_alignment_error_sign_and_duplicate_check(world):
    cam, _ = world
    p = CylindricalPanorama(cam)
    p.add(view(world, 0.0), 0.0)
    r = p.add(view(world, 5.0), math.radians(7.0))  # placed 2 deg too far
    assert r["kind"] == "same_turn"
    assert r["error_deg"] == pytest.approx(2.0, abs=0.5)
    # one (estimated) turn later a DIFFERENT view lands on the same columns -> not blended
    q = CylindricalPanorama(cam)
    q.add(view(world, 0.0), 0.0)
    r2 = q.add(view(world, 90.0), math.radians(360.0))
    assert r2["kind"] == "cross_turn" and r2["verdict"] != "consistent" and r2["blended"] is False
    # the same view one turn later is consistent and blended
    r3 = q.add(view(world, 0.0), math.radians(360.5))
    assert r3["kind"] == "cross_turn" and r3["verdict"] == "consistent" and r3["blended"] is True


def _rm(points, **kw):
    rm = {"points": points, "planned_steps": len(points), "step_mm": 10, "scan_mode": "commanded_stepwise",
          "bearing_mode": "camera_yaw", "bearing_scale_corrected": True}
    rm.update(kw)
    return rm


def test_ultrasonic_fusion_merges_duplicates_and_keeps_conflicts():
    pts = []
    for k in range(1, 9):  # two turns over 4 directions
        b = (k - 1) * 90.0
        d = [0.5, 1.0, 0.8, 1.2][(k - 1) % 4]
        pts.append({"step": k, "bearing_deg": b, "distance_m": d, "raw_cm": d * 100, "valid": True})
    pts.append({"step": 9, "bearing_deg": 722.0, "distance_m": 0.30, "raw_cm": 30, "valid": True})  # nearer echo
    pts.append({"step": 10, "bearing_deg": None, "distance_m": None, "raw_cm": 6553.5, "valid": False})
    rm = enrich_range_map(_rm(pts))
    q = rm["quality"]
    assert q["fused_duplicates"] == 4  # second turn merged, not added
    assert q["obstacles"] == 5
    assert q["conflicts"] >= 1  # 0.5 m vs 0.30 m in the same direction
    assert q["invalid_reasons"] == {"no_echo": 1}
    ob0 = next(o for o in rm["obstacles"] if abs(o["bearing_deg"]) < 1 and abs(o["distance_m"] - 0.5) < 0.01)
    assert ob0["observations"] == 2 and ob0["distance_sigma_m"] < 0.03


def test_ultrasonic_untrusted_bearing_is_not_fused():
    pts = [{"step": k, "bearing_deg": k * 18.0, "distance_m": 0.5, "raw_cm": 50, "valid": True} for k in range(1, 41)]
    rm = enrich_range_map(_rm(pts, bearing_scale_corrected=False))
    assert rm["obstacles"] == [] and rm["quality"]["bearing_trusted"] is False
    assert rm["observations"][-1]["bearing_sigma_deg"] > 300  # 720 deg uncorrected yaw: magnitude unknown
    apply_true_rotation(rm, 340.0)  # operator total -> step-based bearings, trusted
    assert rm["quality"]["bearing_source"] == "uniform_steps_operator"
    assert rm["quality"]["obstacles"] >= 1 and rm["quality"]["walking_circle_radius_m"] is not None


def test_build_range_map_has_observation_model():
    log = [(0, "countdown", None)] + [(1000 * k, "dist_cm", [k, 50.0 + k]) for k in range(1, 6)]
    samples = [(int(1e9 * k), math.radians(10.0 * k), (1, 2, 3)) for k in range(1, 6)]
    rm = build_range_map(log, 0, samples, scale=2.0, planned_steps=5, step_mm=10)
    assert rm["points"][0]["bearing_deg"] == pytest.approx(5.0)
    assert rm["quality"]["bearing_source"] == "camera_yaw_loop_corrected"
    assert all(o["robot_position_m"] == [0.0, 0.0] for o in rm["observations"])

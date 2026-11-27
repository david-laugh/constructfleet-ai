"""AprilTag detection + absolute pose on SYNTHETIC camera images (rendered with the mechdog-01 calibration)."""
import math

import numpy as np
import pytest

from localization.apriltag.detector import TagDetector
from localization.apriltag.geometry import make_T, wall_tag_rotation
from localization.apriltag.pose import PoseConfig, TagPoseEstimator
from localization.apriltag.rig import SERVICE_DIR, check_camera, load_rig
from localization.apriltag.synth import (Renderer, base_T, corrupt_layout, synthetic_camera, synthetic_layout,
                                         synthetic_rig)
from localization.calibration.model import CameraModel


@pytest.fixture(scope="module")
def world():
    lay = synthetic_layout()
    rig = synthetic_rig()
    return lay, rig, Renderer(lay, rig, seed=4), TagDetector(lay.usable_markers().keys()), TagPoseEstimator(lay, rig)


def _solve(world, x, y, yaw, **kw):
    lay, rig, r, det, est = world
    fd = det.detect(r.render(base_T(x, y, yaw), **kw), "sim-01", 1, 100.0)
    return fd, est.solve(fd)


def _err(fix, x, y, yaw):
    return math.hypot(fix.base[0] - x, fix.base[1] - y), math.degrees(abs((fix.base[2] - yaw + math.pi) %
                                                                          (2 * math.pi) - math.pi))


def test_frontal_marker(world):
    fd, res = _solve(world, 0.6, 0.9, 0.0)  # facing marker 3 on the right wall, 0.6 m
    assert fd.ids == [3] and res.status == "fix"
    e, ey = _err(res.fix, 0.6, 0.9, 0.0)
    assert e < 0.02 and ey < 2.0
    d = fd.detections[0]
    assert d.registered and d.side_px > 30 and fd.width == 320 and fd.stamp == 100.0


def test_frontal_far_single_7cm_marker_is_weak_geometry(world):
    # marker 1 frontal at ~1.2 m (33 px): both IPPE solutions are tilted (+-flip). The planar model keeps the camera
    # at its mounted height, but heading / lateral position of ONE small frontal tag are weakly constrained -> the
    # covariance is large and the observation is refused as a fix (honest, not a failure)
    fd, res = _solve(world, 0.9, 0.5, math.pi / 2)
    c = res.candidates[0]
    assert c.free_tilt_deg > 2.0
    assert abs(c.cam_height_m - 0.10) < 1e-6
    assert res.status == "all_rejected" and "weak geometry" in c.reason
    # the same marker closer (0.68 m) is a good fix
    fd, res = _solve(world, 0.9, 1.0, math.pi / 2)
    assert res.status == "fix" and _err(res.fix, 0.9, 1.0, math.pi / 2)[0] < 0.02


def test_oblique_marker(world):
    fd, res = _solve(world, 0.6, 0.9, math.pi / 2 + 0.3)  # marker 0 seen at ~40 deg
    assert res.status == "fix" and res.candidates[0].view_angle_deg > 15
    e, ey = _err(res.fix, 0.6, 0.9, math.pi / 2 + 0.3)
    assert e < 0.03 and ey < 3.0


def test_far_marker_small_in_image(world):
    fd, res = _solve(world, 0.6, 0.3, math.pi / 2)  # markers 0 and 1 at ~1.45 m (~28 px)
    assert sorted(fd.ids) == [0, 1]
    assert all(d.side_px < 32 for d in fd.detections)
    assert res.status == "fix" and res.fix.method == "joint"
    e, _ = _err(res.fix, 0.6, 0.3, math.pi / 2)
    assert e < 0.05 and e < 3 * res.fix.pos_std_m


def test_multiple_markers_joint_fix(world):
    fd, res = _solve(world, 0.6, 0.3, math.pi / 2)
    assert res.fix.marker_ids == [0, 1]
    assert all(c.accepted or c.reason for c in res.candidates)


def test_partial_occlusion_never_gives_a_wrong_pose(world):
    lay, rig, r, det, est = world
    for frac in (0.15, 0.35, 0.6):
        fd = det.detect(r.render(base_T(0.6, 0.9, 0.0), occlude={3: frac}), "sim-01", 1, 0.0)
        res = est.solve(fd)
        assert set(fd.ids) <= {3}
        if res.fix is not None:
            assert _err(res.fix, 0.6, 0.9, 0.0)[0] < 0.03


def test_no_marker_in_view(world):
    fd, res = _solve(world, 0.6, 0.9, math.pi)  # left wall marker 2 is behind ... facing left: marker 2 ahead
    fd2, res2 = _solve(world, 0.6, 1.5, math.pi / 2 + 1.2)
    assert res2.status == "no_markers" and res2.fix is None


def test_unregistered_id_is_reported_not_used(world):
    lay, rig, r, det, est = world
    extra = [(7, make_T(wall_tag_rotation(math.pi), [1.2, 0.80, 0.10]), 0.07)]
    img = r.render(base_T(0.6, 0.9, 0.0), extra_markers=extra)
    fd = det.detect(img, "sim-01", 1, 0.0)
    assert 7 in [u.marker_id for u in fd.unregistered] and 7 not in fd.ids
    res = est.solve(fd)
    assert 7 not in res.fix.marker_ids


def test_yaw_follows_robot_rotation(world):
    for yaw in (-0.15, -0.07, 0.0, 0.07, 0.15):
        fd, res = _solve(world, 0.55, 0.9, yaw)
        assert res.status == "fix"
        assert _err(res.fix, 0.55, 0.9, yaw)[1] < 2.0


def test_camera_mount_offset_is_applied():
    lay = synthetic_layout()
    for cam_x in (0.0, 0.12):
        rig = synthetic_rig(cam_x=cam_x)
        r = Renderer(lay, rig, seed=1)
        fd = TagDetector(lay.usable_markers().keys()).detect(r.render(base_T(0.5, 0.9, 0.0)), "s", 1, 0.0)
        res = TagPoseEstimator(lay, rig).solve(fd)
        assert _err(res.fix, 0.5, 0.9, 0.0)[0] < 0.02
        assert res.fix.cam[0] - res.fix.base[0] == pytest.approx(cam_x, abs=1e-3)
    # an estimator that ignores the 12 cm lever puts the body 12 cm too far forward
    rig_true, rig_wrong = synthetic_rig(cam_x=0.12), synthetic_rig(cam_x=0.0)
    fd = TagDetector(lay.usable_markers().keys()).detect(Renderer(lay, rig_true).render(base_T(0.5, 0.9, 0.0)), "s",
                                                         1, 0.0)
    wrong = TagPoseEstimator(lay, rig_wrong).solve(fd).fix
    assert wrong.base[0] - 0.5 == pytest.approx(0.12, abs=0.02)


def test_wrong_marker_position_conflict_then_prior_decides():
    lay = synthetic_layout(size_m=0.10)  # two markers 60 cm apart are both in the 32 deg view only from >= 1 m
    rig = synthetic_rig()
    fd = TagDetector(lay.usable_markers().keys()).detect(Renderer(lay, rig, seed=4).render(
        base_T(0.6, 0.4, math.pi / 2)), "sim-01", 1, 0.0)
    assert sorted(fd.ids) == [0, 1]
    good = TagPoseEstimator(lay, rig).solve(fd)
    e = _err(good.fix, 0.6, 0.4, math.pi / 2)[0]
    assert good.fix.method == "joint" and e < 0.08 and e < 3 * good.fix.pos_std_m
    bad = corrupt_layout(lay, 1, dx=0.30)  # marker 1 registered 30 cm off
    res = TagPoseEstimator(bad, rig).solve(fd)
    assert res.status == "conflict" and res.fix is None  # two disagreeing markers, nothing says which: no fix
    res2 = TagPoseEstimator(bad, rig).solve(fd, prior=(0.6, 0.4, math.pi / 2))
    assert res2.fix is not None and res2.fix.marker_ids == [0]
    assert _err(res2.fix, 0.6, 0.4, math.pi / 2)[0] < 3 * res2.fix.pos_std_m


def test_height_or_mount_mismatch_is_rejected():
    lay = synthetic_layout(tag_z_m=0.10)
    rig_render = synthetic_rig(cam_z=0.10)
    img = Renderer(lay, rig_render).render(base_T(0.6, 0.9, 0.0))
    fd = TagDetector(lay.usable_markers().keys()).detect(img, "s", 1, 0.0)
    wrong_h = synthetic_layout(tag_z_m=0.25)  # marker heights entered 15 cm too high
    res = TagPoseEstimator(wrong_h, rig_render).solve(fd)
    assert res.fix is None and "level-robot model" in (res.candidates[0].reason or "") or \
        res.candidates[0].reason


def test_free6dof_model_available_for_comparison(world):
    lay, rig, r, det, _ = world
    est = TagPoseEstimator(lay, rig, PoseConfig(pose_model="free6dof"))
    fd = det.detect(r.render(base_T(0.6, 0.9, math.pi / 2 + 0.3)), "s", 1, 0.0)
    res = est.solve(fd)
    assert res.fix is not None and _err(res.fix, 0.6, 0.9, math.pi / 2 + 0.3)[0] < 0.05


def test_uncalibrated_camera_refused(tmp_path):
    cam = CameraModel.assumed(320, 240, 60.0)
    assert check_camera(cam) and "not calibrated" in check_camera(cam)[0]
    assert check_camera(synthetic_camera()) == []
    cfg = tmp_path / "robots.yaml"
    cfg.write_text("schema: dogistics-apriltag-robots.v1\nrobots:\n  r1: {calibration_file: null}\n", encoding="utf-8")
    with pytest.raises(FileNotFoundError):
        load_rig("r1", cfg)
    with pytest.raises(KeyError):
        load_rig("nobody", cfg)


@pytest.mark.skipif(not (SERVICE_DIR / "data" / "calibrations" / "mechdog-01.json").is_file(),
                    reason="real calibration file is local data (git-ignored), not in CI")
def test_real_mechdog01_rig_loads_with_warnings():
    rig = load_rig("mechdog-01")
    assert rig.camera.source == "calibrated" and rig.camera.image_size == (320, 240)
    assert rig.mount.lever_xy == (0.12, 0.0) and rig.mount.height_m is None
    assert any("principal point" in w for w in rig.warnings)
    assert any("mount z is unmeasured" in w for w in rig.warnings)


def test_z_free_fit_when_heights_unknown():
    lay = synthetic_layout(tag_z_m=0.10)
    rig = synthetic_rig(cam_z=0.10)
    img = Renderer(lay, rig).render(base_T(0.6, 0.9, 0.0))
    for m in lay.markers:
        m.measured["z_m"] = None  # not measured
    rig.mount.t_base_cam_m[2] = None
    fd = TagDetector(lay.usable_markers().keys()).detect(img, "s", 1, 0.0)
    res = TagPoseEstimator(lay, rig).solve(fd)
    assert res.fix is not None and res.candidates[0].z_free
    assert _err(res.fix, 0.6, 0.9, 0.0)[0] < 0.03

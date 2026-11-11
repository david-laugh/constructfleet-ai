import math

import numpy as np
import pytest

from localization.calibration.model import CameraModel
from localization.mapping.panorama import CylindricalPanorama
from localization.scan.robot_control import RobotControlUnavailable, UnavailableRotationController
from localization.scan.state import ScanError, ScanState, ScanStateMachine

S = int(1e9)


def started():
    sm = ScanStateMachine("mechdog-01", lost_timeout_s=2.0)
    sm.on_camera(True)
    assert sm.state == ScanState.CAMERA_READY
    sm.start("external_rotation", "live_camera")
    sm.begin_rotation()
    assert sm.state == ScanState.ROTATING
    return sm


def test_cannot_start_without_camera():
    with pytest.raises(ScanError):
        ScanStateMachine("mechdog-01").start("external_rotation", "live_camera")


def test_completes_after_360():
    sm = started()
    for i, deg in enumerate(range(0, 365, 5)):
        assert sm.on_frame(math.radians(deg), "tracking", i * S // 8, 50.0, None)
        if sm.after_integration(50.0):
            break
    assert sm.state == ScanState.SCAN_COMPLETE
    assert sm.session.stop_reason == "swept_360"
    sm.visualization_ready()
    assert sm.state == ScanState.VISUALIZATION


def test_camera_loss_triggers_safe_stop():
    sm = started()
    sm.on_camera(False)
    assert sm.state == ScanState.SAFE_STOP and sm.session.stop_reason == "camera_disconnected"


def test_tracking_lost_timeout_triggers_safe_stop():
    sm = started()
    sm.on_frame(None, "lost", 0, 0, None)
    sm.on_frame(None, "lost", 1 * S, 0, None)
    assert sm.state == ScanState.ROTATING
    sm.on_frame(None, "lost", 3 * S, 0, None)
    assert sm.state == ScanState.SAFE_STOP and sm.session.stop_reason == "tracking_lost_timeout"


def test_pause_resume_abort():
    sm = started()
    sm.pause()
    assert sm.state == ScanState.PAUSED
    assert not sm.on_frame(0.1, "tracking", 0, 0, None)  # frames are not integrated while paused
    sm.resume()
    sm.safe_stop("operator_abort")
    assert sm.state == ScanState.SAFE_STOP


def test_robot_control_is_disabled():
    c = UnavailableRotationController("mechdog-01")
    assert c.capabilities()["available"] is False
    with pytest.raises(RobotControlUnavailable):
        c.rotate_relative(0.2)


def test_panorama_coverage():
    cam = CameraModel.assumed(320, 240, 60.0)
    p = CylindricalPanorama(cam)
    img = np.full((240, 320, 3), 100, np.uint8)
    p.add(img, 0.0)
    assert p.coverage_percent == pytest.approx(60 / 360 * 100, abs=1.0)
    assert p.coverage_segments() == [[-30, 30]]
    for deg in range(0, 360, 30):
        p.add(img, math.radians(deg))
    assert p.coverage_percent == 100.0
    assert p.render().shape[1] == p.W

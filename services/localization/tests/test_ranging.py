"""ArUco ranging on a SYNTHETIC planar marker render with known pose."""

import math

import cv2
import numpy as np
import pytest

from localization.calibration.model import CameraModel
from localization.ranging.aruco import ArucoRanger, LandmarkMap


def render_marker(cam: CameraModel, size_m: float, t: np.ndarray, marker_id=5) -> np.ndarray:
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    px, pad = 200, 50  # marker square + white quiet zone (needed for detection)
    m = cv2.copyMakeBorder(cv2.aruco.generateImageMarker(d, marker_id, px), pad, pad, pad, pad,
                           cv2.BORDER_CONSTANT, value=255)
    s = size_m / 2
    obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float64)
    # marker frame: y up, z out of the marker -> facing the camera = 180 deg about x
    img_pts, _ = cv2.projectPoints(obj, np.array([math.pi, 0.0, 0.0]), t, cam.K, cam.dist)
    src = np.array([[pad, pad], [pad + px, pad], [pad + px, pad + px], [pad, pad + px]], np.float32)
    H = cv2.getPerspectiveTransform(src, img_pts.reshape(4, 2).astype(np.float32))
    bg = np.full((240, 320), 230, np.uint8)
    warped = cv2.warpPerspective(m, H, (320, 240), borderValue=255)
    mask = cv2.warpPerspective(np.full_like(m, 255), H, (320, 240))
    out = np.where(mask > 0, warped, bg).astype(np.uint8)
    return cv2.cvtColor(out, cv2.COLOR_GRAY2BGR)


@pytest.fixture
def cam():
    c = CameraModel.assumed(320, 240, 60.0)
    c.source = "calibrated"  # pretend measured intrinsics for this synthetic test
    return c


@pytest.mark.parametrize("dist", [0.5, 1.0, 1.5])
def test_distance_with_calibration_and_marker_size(cam, dist):
    t = np.array([0.1, 0.0, dist])
    img = render_marker(cam, 0.10, t)
    obs = ArucoRanger(cam, marker_size_m=0.10).detect(img, yaw_rad=0.0)
    assert len(obs) == 1
    o = obs[0]
    assert o.distance_source == "aruco_pnp"
    assert o.distance_m == pytest.approx(float(np.linalg.norm(t)), rel=0.03)
    # marker right of centre -> negative bearing (CW)
    assert o.bearing_rad == pytest.approx(-math.atan2(0.1, dist), abs=0.01)


def test_no_distance_without_calibration():
    cam = CameraModel.assumed(320, 240, 60.0)  # source = assumed
    img = render_marker(cam, 0.10, np.array([0.0, 0.0, 0.8]))
    o = ArucoRanger(cam, marker_size_m=0.10).detect(img, yaw_rad=0.5)[0]
    assert o.distance_m is None and o.distance_source == "bearing_only"
    assert o.distance_unavailable_reason == "camera_not_calibrated"
    assert o.bearing_rad == pytest.approx(0.5, abs=0.01)


def test_no_distance_without_marker_size(cam):
    img = render_marker(cam, 0.10, np.array([0.0, 0.0, 0.8]))
    o = ArucoRanger(cam, marker_size_m=None).detect(img, yaw_rad=None)[0]
    assert o.distance_m is None and o.distance_unavailable_reason == "marker_size_unknown"
    assert o.bearing_rad is None  # yaw unknown -> no scan-frame bearing


def test_landmark_ground_truth_error(cam):
    img = render_marker(cam, 0.10, np.array([0.0, 0.0, 1.0]))
    r = ArucoRanger(cam, marker_size_m=0.10)
    lm = LandmarkMap()
    for i in range(3):
        lm.add(r.detect(img, 0.0), i)
    lm.set_ground_truth(5, 1.0)
    s = lm.summaries()[0]
    # 10 cm marker at 1 m is only ~28 px wide at 320x240 -> a few % error is expected
    assert s["observations"] == 3 and abs(s["distance_error_m"]) < 0.06

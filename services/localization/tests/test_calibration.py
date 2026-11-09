"""Chessboard calibration on SYNTHETIC views with known intrinsics (tool test, not a camera calibration)."""

import cv2
import numpy as np
import pytest

from localization.calibration.chessboard import ChessboardCalibrator
from localization.calibration.model import CameraModel


def board_view(K, cols, rows, sq, rvec, tvec, size=(320, 240)):
    px = 40
    img = np.full(((rows + 3) * px, (cols + 3) * px), 255, np.uint8)
    for r in range(rows + 1):
        for c in range(cols + 1):
            if (r + c) % 2 == 0:
                img[px + r * px:px + (r + 1) * px, px + c * px:px + (c + 1) * px] = 0
    # board outer corners (in board coordinates [m]) -> image
    w, h = (cols + 3) * sq, (rows + 3) * sq
    obj = np.array([[-sq, -sq, 0], [w - sq, -sq, 0], [w - sq, h - sq, 0], [-sq, h - sq, 0]], np.float64)
    ip, _ = cv2.projectPoints(obj, rvec, tvec, K, np.zeros(5))
    src = np.array([[0, 0], [img.shape[1], 0], [img.shape[1], img.shape[0]], [0, img.shape[0]]], np.float32)
    H = cv2.getPerspectiveTransform(src, ip.reshape(4, 2).astype(np.float32))
    out = cv2.warpPerspective(img, H, size, borderValue=200)
    return cv2.cvtColor(out, cv2.COLOR_GRAY2BGR)


def test_calibration_recovers_focal_length():
    true = CameraModel.assumed(320, 240, 62.0)
    cols, rows, sq = 7, 5, 0.03
    cal = ChessboardCalibrator(cols, rows, sq, min_views=8, min_motion_px=3.0)
    rng = np.random.default_rng(0)
    for _ in range(30):
        rvec = rng.normal(0, 0.25, 3)
        tvec = np.array([rng.uniform(-0.12, -0.05), rng.uniform(-0.09, -0.04), rng.uniform(0.35, 0.5)])
        cal.add(board_view(true.K, cols, rows, sq, rvec, tvec))
    assert cal.views >= 8
    model = cal.calibrate()
    assert model.source == "calibrated" and model.is_metric
    assert model.fx == pytest.approx(true.fx, rel=0.03)
    assert model.rms_reprojection_px < 1.0

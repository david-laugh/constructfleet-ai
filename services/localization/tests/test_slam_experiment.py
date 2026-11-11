"""Calibration, engine-independent SLAM diagnostics and experiment helpers on synthetic data with known truth."""

import math

import cv2
import numpy as np
import pytest

from localization.calibration.capture import CoverageTracker, find_board
from localization.calibration.chessboard import ChessboardCalibrator
from localization.slam import diagnostics as dg
from localization.slam import experiment as ex
from localization.slam.frames import SlamFrame

K_TRUE = np.array([[540.0, 0, 162.0], [0, 538.0, 118.0], [0, 0, 1]])
D_TRUE = np.array([-0.12, 0.25, 0.001, -0.0015, 0.0])
W, H = 320, 240


def _board_image(rvec, tvec, cols=9, rows=6, sq=0.024):
    """Render a chessboard by sampling the board plane for every pixel (exact, incl. distortion)."""
    R, _ = cv2.Rodrigues(np.asarray(rvec, float))
    t = np.asarray(tvec, float).reshape(3)
    # dense grid of board points, project, splat (supersampled) -> robust renderer without inverse distortion
    img = np.full((H * 2, W * 2), 255, np.uint8)
    n = 600
    u = np.linspace(-sq, (cols + 1) * sq, n)
    v = np.linspace(-sq, (rows + 1) * sq, n)
    U, V = np.meshgrid(u, v)
    P = np.stack([U.ravel(), V.ravel(), np.zeros(U.size)], 1)
    black = ((np.floor(U / sq) + np.floor(V / sq)) % 2 == 0).ravel()
    inside = ((U >= 0) & (U < (cols + 1) * sq) & (V >= 0) & (V < (rows + 1) * sq)).ravel()
    pix, _ = cv2.projectPoints(P[black & inside], R, t, K_TRUE, D_TRUE)
    pix = np.round(pix.reshape(-1, 2) * 2).astype(int)
    ok = (pix[:, 0] >= 0) & (pix[:, 0] < W * 2) & (pix[:, 1] >= 0) & (pix[:, 1] < H * 2)
    img[pix[ok, 1], pix[ok, 0]] = 0
    img = cv2.morphologyEx(img, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    img = cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA)
    # board corner (0,0) of the inner grid is at (sq, sq) in this rendering's board frame
    return img


def _poses():
    rng = np.random.default_rng(3)
    out = []
    for i in range(80):
        z = rng.uniform(0.40, 0.70)
        rv = rng.uniform(-0.45, 0.45, 3)
        rv[2] = rng.uniform(-0.2, 0.2)
        R, _ = cv2.Rodrigues(rv)
        centre = R @ np.array([5 * 0.024, 3.5 * 0.024, 0])
        off = np.array([rng.uniform(-0.09, 0.09) * z / 0.5, rng.uniform(-0.06, 0.06) * z / 0.5, z])
        out.append((rv, off - centre))
    return out


def test_calibration_recovers_known_intrinsics():
    cal = ChessboardCalibrator(9, 6, 0.024, min_views=12, min_motion_px=5)
    for rv, t in _poses():
        cal.add(cv2.cvtColor(_board_image(rv, t), cv2.COLOR_GRAY2BGR))
    assert cal.views >= 15, cal.views
    m = cal.calibrate()
    assert abs(m.fx - 540) / 540 < 0.03 and abs(m.fy - 538) / 538 < 0.03
    assert abs(m.cx - 162) < 6 and abs(m.cy - 118) < 6
    assert m.rms_reprojection_px < 1.0
    assert cal.report["image_coverage_4x3"] > 0.5
    assert math.isclose(math.degrees(m.hfov_rad), 2 * math.degrees(math.atan(160 / 540)), abs_tol=1.5)


def test_coverage_tracker_and_partial_board():
    rv, t = _poses()[0]
    img = _board_image(rv, t)
    c = find_board(img, (9, 6))
    assert c is not None
    cov = CoverageTracker((W, H), (9, 6))
    assert cov.add(c) and not cov.add(c)  # identical view rejected
    assert cov.status()["views"] == 1 and 0 < cov.status()["coverage"] <= 1
    crop = cv2.resize(img[60:180, 80:240], (W, H))  # only part of the board visible
    assert find_board(crop, (9, 6)) is None


# ------------------------------------------------------------------ two-view parallax on a synthetic textured scene
def _scene_frames(motion: str, n=20):
    rng = np.random.default_rng(1)
    tex = (rng.random((900, 1200)) * 255).astype(np.uint8)
    tex = cv2.GaussianBlur(cv2.resize(cv2.resize(tex, (150, 112)), (1200, 900), interpolation=cv2.INTER_NEAREST), (3, 3), 0)
    K = np.array([[270.0, 0, 160], [0, 270.0, 120], [0, 0, 1]])
    # two fronto-parallel planes (depth 1.5 m and 4 m) -> translation creates parallax between them
    frames = []
    for i in range(n):
        if motion == "rotation":
            R, _ = cv2.Rodrigues(np.array([0, math.radians(1.0) * i, 0]))
            C = np.zeros(3)
        elif motion == "translation":
            R, C = np.eye(3), np.array([0.03 * i, 0, 0])
        else:
            R, C = np.eye(3), np.zeros(3)
        img = np.zeros((240, 320), np.uint8)
        ys, xs = np.mgrid[0:240, 0:320]
        rays = np.linalg.inv(K) @ np.stack([xs.ravel(), ys.ravel(), np.ones(xs.size)])
        rays_w = R.T @ rays  # camera -> world (R is world->camera rotation)
        for depth, scale, off in ((4.0, 120.0, 0), (1.5, 260.0, 300)):
            lam = (depth - C[2]) / rays_w[2]
            X = C.reshape(3, 1) + rays_w * lam
            u = (X[0] * scale + 600 + off).astype(int) % 1200
            v = (X[1] * scale + 450).astype(int) % 900
            layer = tex[v, u].reshape(240, 320)
            if depth == 1.5:
                mask = (xs > 100) & (xs < 230)
                img[mask] = layer[mask]
            else:
                img = layer.copy()
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 95])
        frames.append(SlamFrame(seq=i + 1, timestamp_s=i / 8.0, image_bytes=jpg.tobytes(), source_ref=str(i)))
    return frames, K


def test_parallax_separates_translation_from_rotation_and_static():
    res = {}
    for motion in ("translation", "rotation", "static"):
        fr, K = _scene_frames(motion)
        res[motion] = dg.parallax(fr, K, np.zeros(5), gaps=(8,), stride=2)["gaps"]["8"]
    assert res["static"]["static_fraction"] == 1.0 and res["static"]["init_feasible_fraction"] == 0.0
    assert res["translation"]["init_feasible_fraction"] > 0.5
    assert res["translation"]["median_parallax_deg"] > dg.STELLA_PARALLAX_DEG_THR
    assert res["rotation"]["init_feasible_fraction"] < 0.2
    # the essential-matrix triangulation angle is NOT reliable on pure rotation; the rotation-only residual is
    assert res["rotation"]["median_rotation_only_residual_deg"] < 0.5
    assert res["translation"]["median_rotation_only_residual_deg"] > 0.8
    assert abs(res["rotation"]["median_rotation_deg"] - 8.0) < 1.0  # 1 deg/frame x gap 8


def test_image_quality_counts_duplicates_and_fps():
    fr, _ = _scene_frames("static", n=10)
    q = dg.image_quality(fr)
    assert q["frames"] == 10 and abs(q["input_fps"] - 8.0) < 1e-6
    assert q["identical_frames"] == 9


def test_experiment_label_roundtrip(tmp_path):
    (tmp_path / "meta.json").write_text("{}", encoding="utf-8")
    ex.write_label(tmp_path, "b", note="held", motion="40 cm left")
    lab = ex.read_label(tmp_path)
    assert lab["type"] == "B" and lab["expected_motion"] == "40 cm left"
    with pytest.raises(ValueError):
        ex.write_label(tmp_path, "D")


def test_trajectory_structure_linear():
    kfs = [{"id": i, "ts": float(i), "pose_wc": [1, 0, 0, 0.1 * i, 0, 1, 0, 0.001 * (i % 2), 0, 0, 1, 0, 0, 0, 0, 1]}
           for i in range(10)]
    snap = {"keyframes": kfs, "landmarks": {"count": 2, "xyz": [0, 0, 2.0, 0.5, 0, 2.0]}}
    s = ex.trajectory_structure(snap)
    assert s["linearity"] > 0.9 and s["path_over_depth"] > 0.3

"""Stepwise (still-frame) rotation tracking for commanded robot scans."""

import json
import math
from pathlib import Path

import cv2
import numpy as np
import pytest

from localization.calibration.model import CameraModel
from localization.orientation.rotation import RotationEstimator, rot_y
from localization.orientation.stepwise import StepwiseRotationEstimator
from localization.synthetic import make_texture, render_view

RECS = Path(__file__).resolve().parents[1] / "data" / "recordings"
# (recording, reference time [s after recording start], min steps, min final yaw [deg])
REAL_RUNS = [
    ("mechdog-01_rotscan_20261109T034605Z", 13.3, 16, 240.0),  # 16 steps (+1 jolt when unplugging)
    ("mechdog-01_rotscan_20261109T035656Z", 13.5, 19, 340.0),  # 22 steps, one standstill view unmatched
]


def _step_sequence(step_deg=18.0, steps=6, seed=3):
    """Still views (3 frames each) separated by shaking, motion-blurred walking frames."""
    cam = CameraModel.assumed(320, 240, 60.0)
    tex = make_texture(cam.fx, 520, seed=seed, markers=[])
    rng = np.random.default_rng(seed)
    frames = []
    for k in range(steps + 1):
        y = k * step_deg
        still = render_view(tex, cam.fx, cam.K, (320, 240), rot_y(math.radians(y)))
        frames += [still] * 3
        if k < steps:
            for j in range(6):  # walking: random shake + horizontal motion blur
                yy = y + step_deg * (j + 1) / 7 + rng.normal(0, 4)
                img = render_view(tex, cam.fx, cam.K, (320, 240),
                                  rot_y(math.radians(yy)) @ cv2.Rodrigues(np.array([rng.normal(0, 0.05), 0, 0]))[0])
                ker = np.zeros((1, 25), np.float32)
                ker[0, :] = 1 / 25
                frames.append(cv2.filter2D(img, -1, ker))
    return cam, frames, steps * step_deg


def test_stepwise_tracks_all_steps_through_blur():
    cam, frames, total = _step_sequence()
    est = StepwiseRotationEstimator(cam)
    last = None
    for i, img in enumerate(frames):
        r = est.process(img, i)
        if r.motion == "still" and r.yaw_rad is not None:
            last = math.degrees(r.yaw_rad)
    assert last == pytest.approx(total, abs=1.5)
    summ = est.step_summary()
    assert summ["accepted_steps"] == 6 and summ["median_deg_per_step"] == pytest.approx(18.0, abs=0.5)


@pytest.mark.parametrize("name,t_ref,min_steps,min_yaw", REAL_RUNS)
def test_real_robot_recording_stepwise_beats_per_frame(name, t_ref, min_steps, min_yaw):
    REAL = RECS / name
    if not REAL.is_dir():
        pytest.skip("real robot recording not available (data/ is not in git)")
    rows = [json.loads(line) for line in (REAL / "frames.jsonl").read_text().splitlines()]
    t0 = rows[0]["recv_wall_s"]
    cam = CameraModel.assumed(320, 240, 60.0)
    step, per_frame = StepwiseRotationEstimator(cam), RotationEstimator(cam)
    ys, yp = None, None
    for r in rows:
        if r["recv_wall_s"] - t0 < t_ref:  # yaw reference ~2 s before the robot moved (as the engine does)
            step.process(cv2.imdecode(np.fromfile(str(REAL / r["file"]), np.uint8), cv2.IMREAD_COLOR), r["seq"])
            step.reset()
            continue
        img = cv2.imdecode(np.fromfile(str(REAL / r["file"]), np.uint8), cv2.IMREAD_COLOR)
        a, b = step.process(img, r["seq"]), per_frame.process(img, r["seq"])
        ys = a.yaw_rad if a.yaw_rad is not None and a.motion == "still" else ys
        yp = b.yaw_rad if b.yaw_rad is not None else yp
    summ = step.step_summary()
    # ~16-18 deg/step with the assumed 60 deg HFOV
    assert summ["accepted_steps"] >= min_steps
    assert 15.0 < summ["median_deg_per_step"] < 20.0
    assert math.degrees(ys) > min_yaw
    assert yp is None or math.degrees(yp) < math.degrees(ys) - 100.0


def test_loop_closure_recovers_scale_with_wrong_assumed_hfov():
    """Real camera narrower than assumed -> yaw inflated; re-seeing the start view gives the true scale."""
    true_cam = CameraModel.assumed(320, 240, 50.0)
    assumed = CameraModel.assumed(320, 240, 60.0)
    tex = make_texture(true_cam.fx, 520, seed=11, markers=[])
    est = StepwiseRotationEstimator(assumed)
    yaw_true = 0.0
    for k in range(24):  # 24 x 16 deg = 384 deg true
        img = render_view(tex, true_cam.fx, true_cam.K, (320, 240), rot_y(math.radians(yaw_true)))
        for _ in range(3):
            est.process(img, k)
        est.process(np.zeros_like(img), k)  # one "moving" frame between standstills
        yaw_true += 16.0
    lc = est.loop_closure
    expected = true_cam.fx / assumed.fx
    assert lc is not None and lc["scale_measured_over_true"] == pytest.approx(expected, rel=0.03)
    assert lc["implied_hfov_deg"] == pytest.approx(50.0, abs=1.5)

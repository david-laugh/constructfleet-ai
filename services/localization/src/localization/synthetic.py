"""SYNTHETIC (simulation) 360-degree rotation recordings with exact ground-truth yaw.

Purpose: algorithm regression tests and dashboard demos without hardware. Output is clearly marked
`source_kind = "synthetic"` and must never be reported as a MechDog measurement.

World model: a textured cylinder of radius `radius_m` around the camera (texture = random shapes +
ArUco markers at known bearings). The pinhole camera rotates about its vertical axis with a stop-and-go
yaw profile plus small pitch/roll jitter (simulated walking sway).
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import cv2
import numpy as np

from localization.calibration.model import CameraModel
from localization.camera.recorder import RECORDING_FORMAT
from localization.common import utc_iso, wall_time, write_bytes, write_json
from localization.orientation.rotation import rot_y


def _rot_x(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def make_texture(f_tex: float, height: int, seed: int, markers: list[tuple[int, float]],
                 aruco_dict: str = "DICT_4X4_50") -> np.ndarray:
    rng = np.random.default_rng(seed)
    W = int(round(2 * math.pi * f_tex))
    tex = np.full((height, W, 3), 128, np.uint8)
    noise = rng.integers(0, 60, (height // 8 + 1, W // 8 + 1, 3), dtype=np.uint8)
    tex = cv2.add(tex, cv2.resize(noise, (W, height), interpolation=cv2.INTER_CUBIC))
    for _ in range(int(W * height / 900)):
        color = tuple(int(c) for c in rng.integers(0, 255, 3))
        x, y = int(rng.integers(0, W)), int(rng.integers(0, height))
        k = rng.integers(0, 4)
        if k == 0:
            cv2.rectangle(tex, (x, y), (x + int(rng.integers(6, 40)), y + int(rng.integers(6, 40))), color, -1)
        elif k == 1:
            cv2.circle(tex, (x, y), int(rng.integers(3, 20)), color, -1)
        elif k == 2:
            cv2.line(tex, (x, y), (x + int(rng.integers(-60, 60)), y + int(rng.integers(-60, 60))), color, 2)
        else:
            cv2.putText(tex, chr(int(rng.integers(65, 90))), (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                        float(rng.uniform(0.5, 1.5)), color, 2)
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, aruco_dict))
    for mid, bearing_deg in markers:
        size = int(height * 0.28)
        m = cv2.aruco.generateImageMarker(d, mid, size)
        m = cv2.copyMakeBorder(m, size // 6, size // 6, size // 6, size // 6, cv2.BORDER_CONSTANT, value=255)
        col = int(round(W / 2.0 - math.radians(bearing_deg) * f_tex)) % W
        x0, y0 = col - m.shape[1] // 2, height // 2 - m.shape[0] // 2
        cols = (np.arange(m.shape[1]) + x0) % W
        tex[y0:y0 + m.shape[0], cols] = cv2.cvtColor(m, cv2.COLOR_GRAY2BGR)
    return tex


def yaw_profile(n_frames: int, total_deg: float, step_deg: float = 15.0, move_frames: int = 5,
                hold_frames: int = 3) -> np.ndarray:
    """Stop-and-go profile: rotate `step_deg` over `move_frames`, hold `hold_frames` frames."""
    yaws = [0.0] * hold_frames
    cur = 0.0
    while cur < total_deg and len(yaws) < n_frames:
        step = min(step_deg, total_deg - cur)
        for i in range(1, move_frames + 1):
            yaws.append(cur + step * (0.5 - 0.5 * math.cos(math.pi * i / move_frames)))
        cur += step
        yaws.extend([cur] * hold_frames)
    while len(yaws) < n_frames:
        yaws.append(cur)
    return np.radians(np.array(yaws[:n_frames]))


def render_view(tex: np.ndarray, f_tex: float, K: np.ndarray, size: tuple[int, int], R_cam: np.ndarray) -> np.ndarray:
    """R_cam maps start-frame bearings to current camera bearings (b = R a)."""
    w, h = size
    H, W = tex.shape[:2]
    u, v = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    rays = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)], -1)
    a = rays @ R_cam  # a = R^T b  (row vectors)
    theta = np.arctan2(a[..., 0], a[..., 2])
    elev = a[..., 1] / np.hypot(a[..., 0], a[..., 2])
    map_x = (W / 2.0 + theta * f_tex) % W
    map_y = elev * f_tex + H / 2.0
    return cv2.remap(tex, map_x.astype(np.float32), map_y.astype(np.float32), cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_WRAP)


def generate(out_dir: Path, n_frames: int = 260, total_deg: float = 380.0, width: int = 320, height: int = 240,
             hfov_deg: float = 60.0, fps: float = 8.0, seed: int = 7, jitter_deg: float = 0.6,
             noise_sigma: float = 3.0, jpeg_quality: int = 80) -> dict:
    out_dir = Path(out_dir)
    if out_dir.exists():
        raise FileExistsError(out_dir)
    (out_dir / "frames").mkdir(parents=True)
    cam = CameraModel.assumed(width, height, hfov_deg)
    cam.source = "synthetic"
    cam.note = "exact intrinsics of the synthetic renderer"
    K = cam.K
    f_tex = K[0, 0]
    markers = [(3, 40.0), (7, 160.0), (11, -95.0)]
    tex = make_texture(f_tex, int(height * 2.2), seed, markers)
    yaws = yaw_profile(n_frames, total_deg)
    rng = np.random.default_rng(seed + 1)
    t0 = wall_time()
    period_ns = int(1e9 / fps)
    with (out_dir / "frames.jsonl").open("w", encoding="utf-8") as fh:
        for i, yaw in enumerate(yaws, start=1):
            pitch = math.radians(rng.normal(0, jitter_deg))
            roll = math.radians(rng.normal(0, jitter_deg))
            R = _rot_z(roll) @ _rot_x(pitch) @ rot_y(float(yaw))
            img = render_view(tex, f_tex, K, (width, height), R)
            img = np.clip(img.astype(np.float32) + rng.normal(0, noise_sigma, img.shape), 0, 255).astype(np.uint8)
            ok, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, jpeg_quality])
            fname = f"frames/{i:06d}.jpg"
            write_bytes(out_dir / fname, enc.tobytes())
            fh.write(json.dumps({"seq": i, "file": fname, "recv_wall_s": t0 + (i - 1) / fps,
                                 "recv_mono_ns": (i - 1) * period_ns, "board_timestamp_s": None,
                                 "gt_yaw_rad": float(yaw)}) + "\n")
    meta = {
        "format": RECORDING_FORMAT,
        "robot_id": "mechdog-01",
        "source_kind": "synthetic",
        "WARNING": "SIMULATION DATA - rendered frames with ground-truth yaw, NOT captured by a MechDog camera",
        "created_utc": utc_iso(t0),
        "frame_count": n_frames,
        "frame_width": width,
        "frame_height": height,
        "start_utc": utc_iso(t0),
        "end_utc": utc_iso(t0 + (n_frames - 1) / fps),
        "duration_s": (n_frames - 1) / fps,
        "camera_model": cam.to_dict(),
        "synthetic": {
            "seed": seed, "total_yaw_deg": total_deg, "hfov_deg": hfov_deg, "pitch_roll_jitter_std_deg": jitter_deg,
            "noise_sigma": noise_sigma, "fps": fps,
            "ground_truth_markers": [{"marker_id": m, "bearing_deg": b} for m, b in markers],
        },
    }
    write_json(out_dir / "meta.json", meta)
    return meta

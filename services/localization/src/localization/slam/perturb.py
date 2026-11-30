"""Controlled perturbations of a recording (derived copies; the original recording is never modified).

    python -m localization.slam.perturb <recording> --kind control|half_fps|shake|blur [--seed 0]

control   re-encoded with the same JPEG quality as the other variants, nothing else changed
half_fps  every 2nd frame dropped (inter-frame motion x2, frame interval x2)
fps_div3 / fps_div4  keep every 3rd / 4th frame (~2.7 / ~2 fps: what the PC hotspot delivered on 11-30)
shake     gait-like camera rotation added per frame: roll (about the optical axis) and pitch (vertical image shift),
          2 Hz sinusoid + noise, sized so that the frame-to-frame roll / pitch p90 match the walking recording
          (C: roll p90 2.7 deg, pitch p90 1.5 deg). A rotation about the camera centre is exactly a homography
          K R K^-1, so this is a valid emulation of rotational vibration (lens distortion ignored).
blur      motion blur (5 px line kernel, random direction per frame): sharpness falls to the C walking level
Borders created by the warp are filled by edge replication (no artificial corners).
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
from pathlib import Path

import cv2
import numpy as np

from localization.calibration.model import CameraModel
from localization.common import read_json, write_json
from localization.config import Settings

JPEG_Q = 90


def _shake_angles(t: np.ndarray, rng, amp_roll=1.7, amp_pitch=0.95, f_hz=2.0):
    ph = rng.uniform(0, 2 * np.pi, 2)
    roll = amp_roll * np.sin(2 * np.pi * f_hz * t + ph[0]) + rng.normal(0, 0.35, len(t))
    pitch = amp_pitch * np.sin(2 * np.pi * f_hz * t + ph[1]) + rng.normal(0, 0.2, len(t))
    return roll, pitch


def derive(settings, rec: str, kind: str, seed: int = 0) -> Path:
    src = Path(settings.recordings_dir) / rec
    dst = Path(settings.recordings_dir) / f"{rec}__{kind}"
    if dst.exists():
        shutil.rmtree(dst)
    (dst / "frames").mkdir(parents=True)
    idx = [json.loads(x) for x in (src / "frames.jsonl").read_text(encoding="utf-8").splitlines() if x.strip()]
    if kind == "half_fps":
        idx = idx[::2]
    elif kind in ("fps_div3", "fps_div4"):   # 11-30: hotspot camera delivers ~2.5 fps instead of ~8 fps
        idx = idx[::int(kind[-1])]
    cam = CameraModel.load(settings.resolved_calibration_file())
    K = cam.K
    rng = np.random.default_rng(seed)
    t = np.array([(f["recv_mono_ns"] - idx[0]["recv_mono_ns"]) / 1e9 for f in idx])
    roll, pitch = _shake_angles(t, rng)
    out = []
    for i, f in enumerate(idx):
        img = cv2.imdecode(np.fromfile(str(src / f["file"]), np.uint8), cv2.IMREAD_COLOR)
        h, w = img.shape[:2]
        if kind == "shake":
            r, p = math.radians(roll[i]), math.radians(pitch[i])
            Rz = np.array([[math.cos(r), -math.sin(r), 0], [math.sin(r), math.cos(r), 0], [0, 0, 1]])
            Rx = np.array([[1, 0, 0], [0, math.cos(p), -math.sin(p)], [0, math.sin(p), math.cos(p)]])
            H = K @ (Rx @ Rz) @ np.linalg.inv(K)
            img = cv2.warpPerspective(img, H, (w, h), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        elif kind == "blur":
            L = 5
            k = np.zeros((L, L), np.float32)
            k[L // 2, :] = 1.0 / L
            M = cv2.getRotationMatrix2D((L / 2 - 0.5, L / 2 - 0.5), float(rng.uniform(0, 180)), 1.0)
            k = cv2.warpAffine(k, M, (L, L))
            k /= k.sum()
            img = cv2.filter2D(img, -1, k)
        name = f"frames/{i + 1:06d}.jpg"
        cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_Q])[1].tofile(str(dst / name))
        out.append({**f, "seq": i + 1, "file": name, "source_file": f["file"]})
    (dst / "frames.jsonl").write_text("".join(json.dumps(r) + "\n" for r in out), encoding="utf-8")
    meta = read_json(src / "meta.json")
    meta.update(frame_count=len(out), derived_from=rec, perturbation=kind, perturbation_seed=seed,
                source_kind="derived_real_camera",
                derived_note=f"DERIVED copy of {rec} ({kind}); not a new robot recording. See slam/perturb.py")
    write_json(dst / "meta.json", meta)
    if (src / "experiment.json").is_file():
        e = read_json(src / "experiment.json")
        e["note"] = f"{e.get('note', '')} | DERIVED: {kind}"
        write_json(dst / "experiment.json", e)
    return dst


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("recording")
    ap.add_argument("--kind", required=True, choices=["control", "half_fps", "fps_div3", "fps_div4", "shake", "blur"])
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args(argv)
    print(derive(Settings.from_env(), a.recording, a.kind, a.seed))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""Rebuild a range map from a SAVED robot scan (scan_result.json + its recording) and the robot log.

Used when the live pairing was lost (server restart before the USB cable was reconnected) or to redo it
offline. Everything is in the PC wall-clock domain:
- run start  = commands[0].timestamp (taken right after the REPL start call returned)
- still yaws = replay of the scan recording through the stepwise estimator, with the same reference rule
  as LIVE (0 deg re-anchored on every still frame until the SCAN_READY -> ROTATING event)
"""

from __future__ import annotations

import json
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from localization.calibration.model import CameraModel
from localization.common import read_json
from localization.mapping.range_map import build_range_map
from localization.orientation.stepwise import StepwiseRotationEstimator


def _wall(iso: str) -> float:
    return datetime.fromisoformat(iso.replace("Z", "+00:00")).timestamp()


def still_samples_from_recording(rec_dir: Path, camera: CameraModel, rotation_start_wall: float) -> list:
    rows = [json.loads(line) for line in (rec_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines()]
    est = StepwiseRotationEstimator(camera)
    out = []
    for r in rows:
        img = cv2.imdecode(np.fromfile(str(rec_dir / r["file"]), np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            continue
        res = est.process(img, r["seq"])
        t = r["recv_wall_s"]
        if t < rotation_start_wall:
            if res.motion == "still":
                est.reset()
                res = est.process(img, r["seq"])
            continue
        if res.motion == "still":
            h, w = img.shape[:2]
            col = img[h // 4: 3 * h // 4, w // 2 - 12: w // 2 + 12].reshape(-1, 3).mean(axis=0)
            # raw (measured) yaw: build_range_map applies the loop scale itself
            yaw = res.yaw_raw_rad if (res.yaw_raw_rad is not None and res.tracking_status != "lost") else None
            out.append((int(t * 1e9), yaw, tuple(int(c) for c in col)))
    return out


def rebuild_range_map(scan_dir: Path, recordings_dir: Path, robot_status: dict, camera: CameraModel) -> dict:
    r = read_json(scan_dir / "scan_result.json")
    cmds = r.get("commanded_rotations") or []
    if not cmds:
        raise ValueError("not a robot (commanded) scan")
    cmd = cmds[0]
    if robot_status.get("tag") != cmd["command_id"]:
        raise ValueError(f"robot log belongs to run {robot_status.get('tag')}, scan used {cmd['command_id']}")
    if not r.get("recording"):
        raise ValueError("scan has no recording")
    rot = next((e["t"] for e in r.get("events", []) if e.get("to") == "ROTATING"), None)
    if rot is None:
        raise ValueError("scan never started rotating")
    samples = still_samples_from_recording(recordings_dir / r["recording"], camera, _wall(rot))
    lc = r.get("loop_closure") or {}
    rm = build_range_map(robot_status.get("log", []), int(_wall(cmd["timestamp"]) * 1e9), samples,
                         lc.get("scale_measured_over_true"), planned_steps=cmd["params"].get("steps"),
                         step_mm=cmd["params"].get("step_mm"))
    rm.update(scan_id=r["scan_id"], command_id=cmd["command_id"], robot_phase=robot_status.get("phase"),
              robot_reason=robot_status.get("reason"), rotscan_version=robot_status.get("version"),
              rebuilt_from_recording=r["recording"])
    return rm

"""SLAM map -> world alignment file from MARKER observations (no tape measurement), reusable per map file.

Inputs (all recorded, nothing moves):
    recording   data/recordings/<name>   camera frames of a walk through the field (localization `record`)
    slam run    data/outputs/slam/<run>  stella_vslam on that recording, LOCALISATION ONLY on the prior map
                                         (`slam-run recording:<name> --map-in <map> --localize-only`)
For every frame that SLAM tracked AND that gives a marker fix (apriltag pose estimator, the robot's own calibration
and mount), one correspondence:  SLAM camera point (slam units, same projection as apriltag/live.LivePipeline)
<-> camera point in the world (metres). AlignmentEstimator (RANSAC Sim2 + leave-one-out scale check) fits
rotation / translation / SCALE; outliers are removed.

The file is written always, but "valid": true only when ALL acceptance checks pass:
    mode sim2 (scale estimated)       scale leave-one-out spread <= 5 %
    inlier rms <= 0.06 m              >= 60 % inliers
    >= 6 distinct places (>= 1 s apart and >= 0.15 m apart), spatial spread >= 0.60 m, >= 3 distinct markers
    hold-out check: fit on the first half of the places, error on the other half (median) <= 0.10 m
live_fleet --slam ROBOT=map,<file>,... refuses a file with valid false, a different map hash or calibration.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import time
from pathlib import Path

import numpy as np

SVC = Path(__file__).resolve().parents[3]
FORMAT = "dogistics-slam-map-alignment.v1"
ACCEPT = {"scale_rel_std_max": 0.05, "rms_max_m": 0.06, "inlier_frac_min": 0.6, "places_min": 6,
          "spread_min_m": 0.60, "markers_min": 3, "holdout_median_max_m": 0.10}


def _sha(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()[:12]


def correspondences(recording: Path, run_dir: Path, robot_id: str, layout_file: Path | None = None) -> tuple[list, dict]:
    from localization.apriltag.alignment import Correspondence
    from localization.apriltag.detector import TagDetector
    from localization.apriltag.layout import MarkerLayout
    from localization.apriltag.pose import TagPoseEstimator
    from localization.apriltag.rig import load_rig
    from localization.nav.frames import base_pose_in_slam
    from localization.spatial.frames import Extrinsics

    layout = MarkerLayout.load(layout_file or SVC / "markers" / "marker_layout.yaml")
    rig = load_rig(robot_id)
    det = TagDetector(layout.usable_markers().keys())
    est = TagPoseEstimator(layout, rig)
    ex_cam = Extrinsics(camera_pitch_deg=rig.mount.pitch_deg, note="camera point (lever 0) for apriltag")
    lx, ly = rig.mount.lever_xy
    poses, keys = {}, {}
    for line in (run_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines():
        r = json.loads(line)
        if r.get("type") == "frame" and r.get("state") == "Tracking" and r.get("pose_wc"):
            p = base_pose_in_slam(r["pose_wc"], ex_cam)
            poses[int(r["seq"])] = (p.x, p.y, p.yaw)
            keys[int(r["seq"])] = int((r.get("counters") or {}).get("map_resets", 0))
    frames = [json.loads(x) for x in (recording / "frames.jsonl").read_text(encoding="utf-8").splitlines() if x]
    corrs, stats = [], {"frames": len(frames), "tracked": len(poses), "detected": 0, "fixes": 0}
    for f in frames:
        seq = int(f["seq"])
        if seq not in poses:
            continue
        img = (recording / f["file"]).read_bytes()
        fd = det.detect(img, robot_id, seq, float(f.get("recv_wall_s") or seq))
        if not fd.detections:
            continue
        stats["detected"] += 1
        res = est.solve(fd)
        if res.fix is None:
            continue
        stats["fixes"] += 1
        b = res.fix.base
        c, s = math.cos(b[2]), math.sin(b[2])
        cam = (b[0] + c * lx - s * ly, b[1] + s * lx + c * ly, b[2])
        corrs.append(Correspondence(float(f.get("recv_wall_s") or seq), poses[seq], cam, res.fix.pos_std_m,
                                    res.fix.yaw_std_rad, list(res.fix.marker_ids), f"epoch{keys[seq]}"))
    eps = {c.key for c in corrs}
    stats["map_epochs"] = sorted(eps)
    if len(eps) > 1:                                    # a map reset splits frames: keep the dominant epoch only
        dom = max(eps, key=lambda k: sum(1 for c in corrs if c.key == k))
        corrs = [c for c in corrs if c.key == dom]
    return corrs, {**stats, "calibration_file": str(rig.calibration_file) if rig.calibration_file else None,
                   "mount": rig.mount.to_dict() if hasattr(rig.mount, "to_dict") else None}


def _places(corrs, dt=1.0, dm=0.15):
    """Cluster correspondences into distinct places (time gap and world distance)."""
    out = []
    for c in sorted(corrs, key=lambda c: c.stamp):
        if out and c.stamp - out[-1][-1].stamp < dt and math.dist(c.map[:2], out[-1][-1].map[:2]) < dm:
            out[-1].append(c)
        elif out and any(math.dist(c.map[:2], g[0].map[:2]) < dm for g in out):
            next(g for g in out if math.dist(c.map[:2], g[0].map[:2]) < dm).append(c)
        else:
            out.append([c])
    return out


def fit(corrs: list) -> dict:
    from localization.apriltag.alignment import AlignConfig, AlignmentEstimator
    cfg = AlignConfig(window_s=None, max_points=100000, min_scale_spread_m=0.30)
    res = AlignmentEstimator(cfg).fit(corrs)
    places = _places([corrs[i] for i in res.inliers]) if res.inliers else []
    markers = {m for c in corrs for m in c.marker_ids}
    spread = float(res.spread_m or 0.0)
    hold = None
    if res.mode == "sim2" and len(places) >= 4:
        half = len(places) // 2
        a = [c for g in places[:half] for c in g]
        b = [c for g in places[half:] for c in g]
        ra = AlignmentEstimator(cfg).fit(a)
        if ra.sim is not None and ra.sim.has_scale:
            errs = [math.dist(ra.sim.apply_xy(c.ref[0], c.ref[1]), c.map[:2]) for c in b]
            hold = float(np.median(errs))
    checks = {
        "sim2": res.mode == "sim2",
        "scale_rel_std": res.scale_rel_std is not None and res.scale_rel_std <= ACCEPT["scale_rel_std_max"],
        "rms": res.rms_m is not None and res.rms_m <= ACCEPT["rms_max_m"],
        "inliers": bool(corrs) and len(res.inliers) / len(corrs) >= ACCEPT["inlier_frac_min"],
        "places": len(places) >= ACCEPT["places_min"],
        "spread": spread >= ACCEPT["spread_min_m"],
        "markers": len(markers) >= ACCEPT["markers_min"],
        "holdout": hold is not None and hold <= ACCEPT["holdout_median_max_m"],
    }
    return {"result": res, "checks": checks, "valid": all(checks.values()), "places": len(places),
            "markers": sorted(markers), "spread_m": spread, "holdout_median_m": hold,
            "n": len(corrs), "inliers": len(res.inliers)}


def write_alignment(out: Path, map_file: Path, robot_id: str, f: dict, stats: dict, recording: Path,
                    run_dir: Path) -> dict:
    from localization.nav.slam_pose import slam_map_id
    res = f["result"]
    cal = stats.get("calibration_file")
    calp = (SVC / cal) if cal and not Path(cal).is_absolute() else (Path(cal) if cal else None)
    doc = {"format": FORMAT, "robot_id": robot_id, "valid": f["valid"],
           "sim2": res.sim.to_dict() if res.sim is not None else None,
           "slam_map_id": slam_map_id(map_file.name), "map_sha256_12": _sha(map_file),
           "calibration_file": cal, "calibration_sha256_12": _sha(calp) if calp and calp.is_file() else None,
           "mount": stats.get("mount"), "projection": "camera point, lever 0 (apriltag/live.LivePipeline)",
           "validation": {"checks": f["checks"], "accept": ACCEPT, "n": f["n"], "inliers": f["inliers"],
                          "outliers": len(res.outliers), "rms_m": res.rms_m, "scale_rel_std": res.scale_rel_std,
                          "places": f["places"], "markers": f["markers"], "spread_m": round(f["spread_m"], 3),
                          "holdout_median_m": f["holdout_median_m"], "reason": res.reason},
           "inputs": {"recording": str(recording), "slam_run": str(run_dir), **{k: stats[k] for k in
                                                                              ("frames", "tracked", "detected", "fixes")}},
           "created_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}
    out.write_text(json.dumps(doc, indent=2, ensure_ascii=False, default=str), encoding="utf-8")
    return doc


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m localization.nav.slam_align")
    ap.add_argument("--recording", required=True, help="data/recordings/<name> (or a path)")
    ap.add_argument("--slam-run", required=True, help="data/outputs/slam/<run> of a --localize-only run on --map")
    ap.add_argument("--map", required=True, help="prior map file name in data/slam_maps")
    ap.add_argument("--robot-id", default="mechdog-01")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    rec = Path(a.recording) if Path(a.recording).exists() else SVC / "data" / "recordings" / a.recording
    run = Path(a.slam_run) if Path(a.slam_run).exists() else SVC / "data" / "outputs" / "slam" / a.slam_run
    mapf = SVC / "data" / "slam_maps" / a.map
    corrs, stats = correspondences(rec, run, a.robot_id)
    f = fit(corrs)
    out = Path(a.out) if a.out else mapf.with_name(mapf.name + f".{a.robot_id}.align.json")
    doc = write_alignment(out, mapf, a.robot_id, f, stats, rec, run)
    print(json.dumps({"valid": doc["valid"], "out": str(out), "sim2": doc["sim2"], **doc["validation"],
                      "inputs": doc["inputs"]}, indent=1, default=str))
    return 0 if doc["valid"] else 3


if __name__ == "__main__":
    raise SystemExit(main())

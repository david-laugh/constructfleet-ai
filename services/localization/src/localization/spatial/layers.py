"""Build the 2D spatial view of a SLAM run (saved or live) in the map frame M.

Layer "projected_slam_points": the engine's map points / keyframes / trajectories transformed into M and dropped onto
the assumed ground plane. Units are SLAM units unless a metric scale is given. This layer is NOT an occupancy map:
a map point is a textured 3D feature, not proof of an obstacle, and absence of points is not free space.

Layer "occupancy": only from range observations that pass spatial/ranges.check_pair (metric pose, valid reading,
time pairing). For SLAM runs no range data exists today, so the layer is reported as not generated with the reason.
"""

from __future__ import annotations

import math

import numpy as np

from localization.slam.analysis import epoch_of
from localization.slam.evaluation import umeyama
from localization.spatial.frames import Extrinsics, Scale, camera_to_map, frames_doc, heading, points_to_map, pose16

MAX_POINTS = 6000


def _traj_from_frames(frames: list[dict]) -> list[tuple[int, float, list]]:
    if not frames:
        return []
    last = max(epoch_of(f) for f in frames)
    return [(f["seq"], f["ts"], f["pose_wc"]) for f in frames
            if f.get("state") == "Tracking" and f.get("pose_wc") and epoch_of(f) == last]


def slam_layer(snapshot: dict | None, traj: list[tuple[int, float, list]], ex: Extrinsics | None = None,
               scale: Scale | None = None, current_pose_wc: list | None = None, compare: list[dict] | None = None,
               meta: dict | None = None) -> dict:
    """traj: [(seq, ts, pose_wc16)] of the current map epoch (online frame poses)."""
    ex, scale = ex or Extrinsics(), scale or Scale()
    out = {"frames": frames_doc(ex, scale), "scale": scale.to_dict(), "meta": meta or {},
           "projected": None, "occupancy": {"status": "not_generated",
                                            "reason": "no range (ultrasonic) observations were recorded with this SLAM run; "
                                                      "SLAM poses are also unscaled (no metric scale source)"},
           "sensor_observations": []}
    cam, robot = [], []
    for seq, ts, p in traj:
        T = pose16(p)
        pm, R = camera_to_map(T, ex, scale)
        cam_c = points_to_map(T[:3, 3], ex, scale)[0]  # camera centre (differs from body only with a lever arm)
        cam.append([seq, ts, *map(float, cam_c)])
        robot.append([seq, ts, float(pm[0]), float(pm[1]), float(pm[2]), heading(R)])
    proj = {"camera_trajectory": cam, "robot_trajectory": robot, "keyframes": [], "points_xyz": [], "current": None,
            "note": "Projected SLAM Points: engine map points / poses dropped onto the assumed ground plane. Not occupancy."}
    if snapshot:
        X = np.array(snapshot["landmarks"]["xyz"], float).reshape(-1, 3)
        step = max(1, int(math.ceil(len(X) / MAX_POINTS)))
        Xm = points_to_map(X[::step], ex, scale) if len(X) else np.zeros((0, 3))
        local = set(snapshot["landmarks"].get("local_idx") or [])
        proj["points_xyz"] = np.round(Xm, 4).ravel().tolist()
        proj["points_local"] = [i // step for i in sorted(local) if i % step == 0]
        proj["points_total"] = int(len(X))
        kfs = []
        for k in sorted(snapshot.get("keyframes") or [], key=lambda k: k["ts"]):
            pm, R = camera_to_map(pose16(k["pose_wc"]), ex, scale)
            kfs.append({"id": k["id"], "ts": k["ts"], "x": float(pm[0]), "y": float(pm[1]), "z": float(pm[2]),
                        "heading_rad": heading(R), "loops": k.get("loops") or []})
        proj["keyframes"] = kfs
        if len(Xm):
            lo, hi = np.percentile(Xm, 2, axis=0), np.percentile(Xm, 98, axis=0)
            proj["bounds_xyz"] = [lo.tolist(), hi.tolist()]
    if current_pose_wc:
        pm, R = camera_to_map(pose16(current_pose_wc), ex, scale)
        proj["current"] = {"x": float(pm[0]), "y": float(pm[1]), "z": float(pm[2]), "heading_rad": heading(R)}
    out["projected"] = proj
    if compare:
        out["compare"] = compare
    return out


def align_compare(ref_traj: list[tuple[int, float, list]], other_traj: list[tuple[int, float, list]],
                  same_source: bool, ex: Extrinsics, label: str) -> dict:
    """Bring another run's trajectory into the reference map frame for visual comparison.
    same_source (same recording -> same frame numbers): Sim(3) on common frames (scale differs between runs).
    otherwise: start-aligned and scaled so that the max excursion matches (shape comparison only)."""
    A = {s: pose16(p)[:3, 3] for s, _, p in ref_traj}
    B = {s: pose16(p)[:3, 3] for s, _, p in other_traj}
    common = sorted(set(A) & set(B))
    if same_source and len(common) >= 10:
        src = np.array([B[s] for s in common]); dst = np.array([A[s] for s in common])
        s, R, t = umeyama(src, dst)
        allb = np.array([B[k] for k, _, _ in other_traj])
        aligned = (s * (R @ allb.T)).T + t
        res = np.linalg.norm((s * (R @ src.T)).T + t - dst, axis=1)
        ext = float(np.linalg.norm(np.ptp(dst, axis=0))) or 1.0
        how = {"method": "Sim(3) on common frames", "common_frames": len(common), "scale": float(s),
               "residual_median_over_extent": float(np.median(res) / ext), "residual_max_over_extent": float(res.max() / ext)}
    else:
        a0 = np.array([A[k] for k, _, _ in ref_traj]); b0 = np.array([B[k] for k, _, _ in other_traj])
        if len(a0) < 2 or len(b0) < 2:
            return {"label": label, "trajectory": [], "alignment": {"method": "none (too few frames)"}}
        ea = np.max(np.linalg.norm(a0 - a0[0], axis=1)) or 1.0
        eb = np.max(np.linalg.norm(b0 - b0[0], axis=1)) or 1.0
        aligned = (b0 - b0[0]) * (ea / eb) + a0[0]
        how = {"method": "start-aligned, scaled to equal max excursion (different input: shape only)",
               "scale": float(ea / eb)}
    pm = points_to_map(aligned, ex, Scale())
    return {"label": label, "trajectory": np.round(pm, 4).tolist(), "alignment": how}


def traj_from_saved(run: dict) -> list[tuple[int, float, list]]:
    return _traj_from_frames(run["frames"])

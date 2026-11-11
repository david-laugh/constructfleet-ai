"""Post-hoc analysis of a saved stella_vslam run (no new robot motion; reads data/outputs/slam/<run>/ + the recording).

* trajectory in the map frame M (start-aligned body axes: X forward, Y left, Z up; see spatial/frames.py)
* return / closure analysis (start vs end, closest return after the farthest excursion) in SLAM units, converted to
  metres ONLY when a real distance is supplied (`known_excursion_m` = true distance between the start and the farthest
  point of the path, measured by the operator)
* per-frame table linking engine state / keypoints / tracked map points with image measurements (sharpness,
  brightness, ORB matches and flow to the previous frame, inter-frame rotation split into yaw / pitch / roll)
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import cv2
import numpy as np

from localization.common import read_json
from localization.spatial.frames import Extrinsics, Scale, camera_to_map, heading, pose16, R_BC


def load_run(run_dir: Path) -> dict:
    run_dir = Path(run_dir)
    frames = [json.loads(x) for x in (run_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines() if x.strip()]
    events = []
    if (run_dir / "events.jsonl").is_file():
        events = [json.loads(x) for x in (run_dir / "events.jsonl").read_text(encoding="utf-8").splitlines() if x.strip()]
    m = run_dir / "map_final.json"
    if not m.is_file():
        m = run_dir / "map_last.json"
    snap = read_json(m) if m.is_file() else None
    return {"run_id": run_dir.name, "run": read_json(run_dir / "run.json") if (run_dir / "run.json").is_file() else {},
            "frames": frames, "events": events, "map": snap}


def epoch_of(frame: dict) -> int:
    return int((frame.get("counters") or {}).get("map_resets", 0))


def tracked_final_epoch(frames: list[dict]) -> list[dict]:
    """Tracked frames of the last map epoch: only these share the coordinate frame of the final map."""
    if not frames:
        return []
    last = max(epoch_of(f) for f in frames)
    return [f for f in frames if f.get("state") == "Tracking" and f.get("pose_wc") and epoch_of(f) == last]


def trajectory_map(frames: list[dict], ex: Extrinsics | None = None, scale: Scale | None = None) -> list[dict]:
    ex, scale = ex or Extrinsics(), scale or Scale()
    out = []
    for f in tracked_final_epoch(frames):
        p, R = camera_to_map(pose16(f["pose_wc"]), ex, scale)
        out.append({"seq": f["seq"], "ts": f["ts"], "x": float(p[0]), "y": float(p[1]), "z": float(p[2]),
                    "heading_rad": heading(R)})
    return out


def return_analysis(traj: list[dict], known_excursion_m: float | None = None) -> dict | None:
    """Start/end relation of a there-and-back motion. All lengths in the trajectory's units; `*_m` only with a known
    real distance. Heading change uses the start-aligned map frame (yaw about the assumed up axis)."""
    if len(traj) < 3:
        return None
    P = np.array([[t["x"], t["y"], t["z"]] for t in traj])
    start, end = P[0], P[-1]
    d0 = np.linalg.norm(P - start, axis=1)
    imax = int(np.argmax(d0))
    excursion = float(d0[imax])
    path = float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum())
    after = d0[imax:]
    iret = imax + int(np.argmin(after)) if len(after) > 1 else imax
    dh = math.degrees((traj[-1]["heading_rad"] - traj[0]["heading_rad"] + math.pi) % (2 * math.pi) - math.pi)
    # principal axis of the motion (where did it go?)
    c = P - P.mean(axis=0)
    u = np.linalg.svd(c, full_matrices=False)[2][0]
    proj = c @ u
    res = {
        "frames": len(traj), "unit": "SLAM unit",
        "path_length": path,
        "max_excursion": excursion, "max_excursion_seq": traj[imax]["seq"],
        "max_excursion_direction_xyz": [float(v) for v in (P[imax] - start) / (excursion or 1)],
        "end_minus_start": [float(v) for v in end - start], "end_to_start": float(np.linalg.norm(end - start)),
        "end_to_start_over_excursion": float(np.linalg.norm(end - start) / excursion) if excursion else None,
        "end_to_start_over_path": float(np.linalg.norm(end - start) / path) if path else None,
        "closest_return_after_excursion": float(d0[iret]), "closest_return_seq": traj[iret]["seq"],
        "closest_return_over_excursion": float(d0[iret] / excursion) if excursion else None,
        "heading_change_start_to_end_deg": dh,
        "vertical_extent": float(np.ptp(P[:, 2])), "vertical_over_excursion": float(np.ptp(P[:, 2]) / excursion) if excursion else None,
        "principal_axis_xyz": [float(v) for v in u],
        "principal_fraction": float(np.var(proj) / (np.var(c, axis=0).sum() or 1)),
    }
    res["first_leg"] = first_leg(P, [t["seq"] for t in traj], [t["heading_rad"] for t in traj])
    if known_excursion_m:
        s = known_excursion_m / excursion
        res["metric"] = {"m_per_unit": s, "source": f"operator-measured max excursion {known_excursion_m} m",
                         "path_length_m": path * s, "end_to_start_m": res["end_to_start"] * s,
                         "closest_return_m": res["closest_return_after_excursion"] * s}
    else:
        res["metric"] = None
        res["metric_note"] = "no real distance known -> no metre values (monocular scale is arbitrary)"
    return res


def first_leg(P: np.ndarray, seqs: list, headings: list, drop: float = 0.25) -> dict | None:
    """First out-and-back leg: the path leaves the start, reaches a peak distance, and comes back (distance to the
    start falls below `drop` x peak). The return point is the closest approach to the start in that dip, before the
    path moves away again. Return error = distance to the start there (relative to the peak) and heading difference.
    This does not depend on what the path does after returning (e.g. continuing to the other side)."""
    d0 = np.linalg.norm(P - P[0], axis=1)
    if len(d0) < 5 or d0.max() <= 0:
        return None
    run_max, j = 0.0, None
    for i, v in enumerate(d0):
        run_max = max(run_max, v)
        if run_max > 0.1 * d0.max() and v < drop * run_max:
            j = i
            break
    if j is None:
        return {"found": False, "reason": "the path never came back to within "
                                          f"{int(drop * 100)} % of its first peak distance from the start"}
    peak = int(np.argmax(d0[:j + 1]))
    k = j
    while k + 1 < len(d0) and d0[k + 1] < drop * d0[peak]:
        k += 1
    ret = j + int(np.argmin(d0[j:k + 1]))
    dh = math.degrees((headings[ret] - headings[0] + math.pi) % (2 * math.pi) - math.pi)
    return {"found": True, "peak_seq": seqs[peak], "peak_distance": float(d0[peak]), "return_seq": seqs[ret],
            "return_distance": float(d0[ret]), "return_over_peak": float(d0[ret] / d0[peak]),
            "return_offset_xyz": [float(v) for v in P[ret] - P[0]], "heading_diff_at_return_deg": dh,
            "path_length_leg": float(np.linalg.norm(np.diff(P[:ret + 1], axis=0), axis=1).sum())}


# --------------------------------------------------------------------------------------------- per-frame image metrics
def _rot_ypr_body(R_c: np.ndarray) -> tuple[float, float, float]:
    """Camera-frame relative rotation -> (yaw, pitch, roll) in degrees about body z, y, x (assumed extrinsics)."""
    R_b = R_BC @ R_c @ R_BC.T
    v = cv2.Rodrigues(R_b)[0].ravel()
    return float(np.degrees(v[2])), float(np.degrees(v[1])), float(np.degrees(v[0]))


def per_frame(run: dict, recording_dir: Path, K: np.ndarray, dist: np.ndarray) -> list[dict]:
    """Image metrics for every frame of the recording joined with the engine's per-frame report.
    Inter-frame rotation = best pure rotation between bearing vectors of ORB matches (calibrated); with a 32 deg
    camera, sideways translation also appears as yaw, so yaw is "image yaw", not true body yaw."""
    rec = Path(recording_dir)
    idx = [json.loads(x) for x in (rec / "frames.jsonl").read_text(encoding="utf-8").splitlines() if x.strip()]
    eng = {f["seq"]: f for f in run["frames"]}
    orb = cv2.ORB_create(1000, 1.2, 6, fastThreshold=12)
    bf = cv2.BFMatcher(cv2.NORM_HAMMING)
    prev = None
    rows = []
    t0 = idx[0]["recv_mono_ns"] / 1e9 if idx else 0.0
    for i, f in enumerate(idx, start=1):
        g = cv2.imdecode(np.fromfile(str(rec / f["file"]), np.uint8), cv2.IMREAD_GRAYSCALE)
        kp, des = orb.detectAndCompute(g, None)
        row = {"seq": i, "t_s": f["recv_mono_ns"] / 1e9 - t0, "sharpness": float(cv2.Laplacian(g, cv2.CV_64F).var()),
               "brightness": float(g.mean()), "orb_keypoints": len(kp), "matches_prev": None, "flow_px": None,
               "rot_deg": None, "yaw_deg": None, "pitch_deg": None, "roll_deg": None, "dt_ms": None}
        if prev is not None:
            row["dt_ms"] = (f["recv_mono_ns"] - prev["t"]) / 1e6
            if des is not None and prev["des"] is not None:
                good = [m[0] for m in bf.knnMatch(prev["des"], des, k=2) if len(m) == 2 and m[0].distance < 0.8 * m[1].distance]
                row["matches_prev"] = len(good)
                if len(good) >= 12:
                    p0 = np.float64([prev["kp"][m.queryIdx].pt for m in good])
                    p1 = np.float64([kp[m.trainIdx].pt for m in good])
                    row["flow_px"] = float(np.median(np.linalg.norm(p1 - p0, axis=1)))
                    n0 = cv2.undistortPoints(p0.reshape(-1, 1, 2), K, dist).reshape(-1, 2)
                    n1 = cv2.undistortPoints(p1.reshape(-1, 1, 2), K, dist).reshape(-1, 2)
                    _, mask = cv2.findHomography(n0, n1, cv2.RANSAC, 3.0 / K[0, 0])
                    sel = mask.ravel() > 0 if mask is not None else np.ones(len(n0), bool)
                    if sel.sum() >= 8:
                        b0 = np.hstack([n0[sel], np.ones((sel.sum(), 1))]); b0 /= np.linalg.norm(b0, axis=1, keepdims=True)
                        b1 = np.hstack([n1[sel], np.ones((sel.sum(), 1))]); b1 /= np.linalg.norm(b1, axis=1, keepdims=True)
                        U, _, Vt = np.linalg.svd(b1.T @ b0)
                        Rc = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
                        row["rot_deg"] = float(np.degrees(np.linalg.norm(cv2.Rodrigues(Rc)[0])))
                        row["yaw_deg"], row["pitch_deg"], row["roll_deg"] = _rot_ypr_body(Rc)
                else:
                    row["matches_prev"] = len(good)
        e = eng.get(i, {})
        row.update(state=e.get("state"), num_keypoints=e.get("num_keypoints"),
                   num_tracked_landmarks=e.get("num_tracked_landmarks"), epoch=epoch_of(e) if e else None)
        rows.append(row)
        prev = {"kp": kp, "des": des, "t": f["recv_mono_ns"]}
    return rows


def failure_windows(rows: list[dict], events: list[dict], before: int = 6) -> list[dict]:
    """Image metrics in the `before` frames that precede each map reset / tracking loss vs. stable tracked frames."""
    out = []
    for e in events:
        if e.get("kind") not in ("map_reset", "tracking_lost"):
            continue
        s = int(e["seq"])
        win = [r for r in rows if s - before <= r["seq"] < s]
        out.append({"kind": e["kind"], "seq": s, **_stats(win)})
    return out


def _stats(rows: list[dict]) -> dict:
    def med(k):
        v = [r[k] for r in rows if r.get(k) is not None]
        return float(np.median(v)) if v else None

    def p90abs(k):
        v = [abs(r[k]) for r in rows if r.get(k) is not None]
        return float(np.percentile(v, 90)) if v else None

    return {"frames": len(rows), "sharpness_med": med("sharpness"), "matches_prev_med": med("matches_prev"),
            "flow_px_med": med("flow_px"), "rot_deg_med": med("rot_deg"), "rot_deg_p90": p90abs("rot_deg"),
            "pitch_abs_p90": p90abs("pitch_deg"), "roll_abs_p90": p90abs("roll_deg"), "yaw_abs_p90": p90abs("yaw_deg"),
            "tracked_landmarks_med": med("num_tracked_landmarks"), "dt_ms_med": med("dt_ms")}


def state_split(rows: list[dict], start_seq: int = 1) -> dict:
    """Image metrics of tracked vs not-tracked frames (after `start_seq`)."""
    t = [r for r in rows if r["seq"] >= start_seq and r.get("state") == "Tracking"]
    n = [r for r in rows if r["seq"] >= start_seq and r.get("state") and r.get("state") != "Tracking"]
    return {"tracked": _stats(t), "not_tracked": _stats(n)}


def run_summary(run: dict) -> dict:
    r = run["run"]
    fm = r.get("final_map") or {}
    sc = r.get("state_counts") or {}
    n = r.get("frames_sent") or len(run["frames"])
    ev = r.get("events") or {}
    return {"run_id": run["run_id"], "source": (r.get("source") or {}).get("spec"), "verdict": (r.get("outcome") or {}).get("label"),
            "initialised": r.get("first_init_seq") is not None, "init_frame": r.get("first_init_seq"),
            "initialisations": ev.get("initialized", 0), "tracked_fraction": sc.get("Tracking", 0) / n if n else None,
            "tracking_after_init": (r.get("outcome") or {}).get("tracking_ratio_after_init"),
            "lost_events": ev.get("tracking_lost", 0), "map_resets": r.get("map_resets"),
            "relocalizations": r.get("relocalizations"), "loop_closures": r.get("loop_closures"),
            "keyframes": fm.get("keyframes"), "map_points": fm.get("landmarks"),
            "baseline_ratio": (r.get("outcome") or {}).get("baseline_ratio"), "frames": n,
            "camera": (r.get("intrinsics") or {}).get("source")}

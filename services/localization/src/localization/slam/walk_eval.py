"""Walking recording evaluation: fresh SLAM settings vs. map reuse from a hand-carried recording of the same path.

    python -m localization.slam.walk_eval <walking recording> --map-recording <hand-carried recording> [--repeats 3]

Only recordings on disk are used; no robot command is sent, no camera setting is changed.

Steps
1. Motion onset of each recording from the images (median feature displacement vs frame 1 >= 3 px). Still frames
   cannot initialise a monocular map; initialisations before the onset are counted as `init_before_motion`.
2. Same place? (engine-independent, slam/overlap.py: ORB + fundamental-matrix RANSAC, >= 40 inliers)
   * start check: do the first walking frames match the first frames of the map recording?
   * path check : fraction of walking frames that see the map recording, and which map frames they match
3. Conditions on the SAME walking recording, real-time replay, calibrated camera, `repeats` each:
     v1_baseline        previous default features (qvga_v1)
     v2_morefeat        increased features (qvga_v2, current default)
     v2_skip_still      qvga_v2, input starts 3 frames before the motion onset
     map_loc_only       qvga_v2, map of the hand-carried recording loaded, localisation only (map not extended)
     map_loc_and_map    qvga_v2, map loaded, localisation + mapping (map extended)
4. Metrics per run (slam/validity.py): engine tracking state and own Map Validity are reported separately.
     valid initialisation (success, frames from motion onset), tracking retention after the first valid frame,
     valid fraction / engine-tracked fraction after the motion onset, losses, resets, relocalisations.
   Map reuse runs additionally: first relocalisation vs. first walking frame that sees the map (latency), and every
   walking frame is classified:
     tracked_in_overlap      tracked and the frame sees the map recording
     tracked_outside_overlap tracked, frame does not (clearly) see the map recording
     visual_tracking_failure NOT tracked although the frame sees the map recording  -> engine / image problem
     scene_mismatch          NOT tracked and the frame does not see the map recording -> nothing to relocalise on
   Pose consistency: map_loc_and_map trajectory vs. a valid v2 fresh run on common frames, Sim(3) residual.
5. Applicability of prior-map localisation for walking, criteria fixed BEFORE looking at the data (CRITERIA).
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from localization.calibration.model import CameraModel
from localization.common import write_json
from localization.config import Settings
from localization.slam import analysis as an
from localization.slam import stages
from localization.slam import validity as va
from localization.slam.configs import QVGA_V1, QVGA_V2
from localization.slam.experiment import Variant, run_one

STILL_FLOW_PX = 2.0
# Pre-registered acceptance criteria for "prior-map localisation is applicable to walking" (README §18.3).
CRITERIA = {
    "relocalisation_success_runs": "map_loc_only relocalises in >= 2/3 of the runs",
    "relocalisation_latency_frames": "median latency <= 15 frames (~2 s) after the first walking frame that sees the map",
    "coverage_in_overlap": "map_loc_only: tracked frames / walking frames that see the map >= 0.80 (median over runs)",
    "visual_failures": "map_loc_only: visual_tracking_failure <= 0.20 of the walking frames that see the map (median)",
    "better_than_fresh": "map_loc_and_map valid fraction after onset >= the best fresh condition (median)",
    "pose_consistency": "map_loc_and_map vs valid v2 fresh run: Sim(3) residual median <= 10 % of the trajectory extent",
    "real_time": "no frame slower than the input interval in any map reuse run",
}


def motion_profile(rows: list[dict]) -> dict:
    flow = [(r["seq"], r["flow_px"]) for r in rows if r.get("flow_px") is not None]
    moving = [s for s, f in flow if f >= STILL_FLOW_PX]
    st = an._stats(rows)
    return {"frames": len(rows), "moving_frames": len(moving),
            "flow_px_median_moving": float(np.median([f for _, f in flow if f >= STILL_FLOW_PX])) if moving else None,
            "rot_deg_p90": st["rot_deg_p90"], "roll_abs_p90": st["roll_abs_p90"], "pitch_abs_p90": st["pitch_abs_p90"],
            "sharpness_med": st["sharpness_med"]}


def cumulative_onset(rec_dir: Path, min_disp_px: float = 3.0, max_frames: int = 400) -> dict:
    """First frame whose median feature displacement relative to frame 1 reaches `min_disp_px` (frame-to-frame flow
    misses slow drift). Measured on C: frames 1-40 had 0.0 px displacement, yet the engine reported an initialised map."""
    import cv2

    idx = [json.loads(x) for x in (rec_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines() if x.strip()]
    orb = cv2.ORB_create(1000, 1.2, 6, fastThreshold=12)
    bf = cv2.BFMatcher(cv2.NORM_HAMMING)

    def load(i):
        return cv2.imdecode(np.fromfile(str(rec_dir / idx[i - 1]["file"]), np.uint8), cv2.IMREAD_GRAYSCALE)

    k0, d0 = orb.detectAndCompute(load(1), None)
    for i in range(2, min(len(idx), max_frames) + 1):
        k, d = orb.detectAndCompute(load(i), None)
        if d is None or d0 is None:
            continue
        good = [m[0] for m in bf.knnMatch(d0, d, k=2) if len(m) == 2 and m[0].distance < 0.8 * m[1].distance]
        if len(good) < 20:
            return {"onset_seq": i, "reason": "view changed (few matches to frame 1)"}
        disp = float(np.median([np.hypot(k0[m.queryIdx].pt[0] - k[m.trainIdx].pt[0], k0[m.queryIdx].pt[1] - k[m.trainIdx].pt[1]) for m in good]))
        if disp >= min_disp_px:
            return {"onset_seq": i, "displacement_px": disp, "reason": f"median displacement vs frame 1 >= {min_disp_px} px"}
    return {"onset_seq": None, "reason": "no displacement within the checked frames"}


def same_place(settings, map_rec: str, walk_rec: str) -> dict:
    """Start and path check (every 2nd walking frame; the nearest sample is used for the others)."""
    from localization.slam import overlap as ov

    res = ov.overlap(settings, map_rec, [walk_rec], every=2)["others"][walk_rec]
    rows = res["rows"]
    n_map = sum(1 for x in (Path(settings.recordings_dir) / map_rec / "frames.jsonl").read_text(encoding="utf-8").splitlines() if x.strip())
    first = rows[:5]
    start_hits = [r for r in first if r["inliers"] >= ov.MIN_INLIERS]
    start_ref = [r["ref_seq"] for r in start_hits]
    seen = [r for r in rows if r["inliers"] >= ov.MIN_INLIERS]
    refs = [r["ref_seq"] for r in seen]
    rho = None
    if len(seen) >= 5:  # monotonic progress along the map recording (rank correlation walk seq vs matched map seq)
        a = np.argsort(np.argsort([r["seq"] for r in seen]))
        b = np.argsort(np.argsort(refs))
        rho = float(np.corrcoef(a, b)[0, 1])
    return {
        "map_recording_frames": n_map, "walk_frames_checked": len(rows),
        "start": {"first_walk_frames_checked": len(first), "matched": len(start_hits), "matched_map_frames": start_ref,
                  "same_start": bool(len(start_hits) >= 3 and start_ref and np.median(start_ref) <= 0.25 * n_map)},
        "path": {"fraction_seeing_map": res["fraction"], "frames_seeing_map": len(seen),
                 "matched_map_frame_range": [min(refs), max(refs)] if refs else None,
                 "rank_correlation_walk_vs_map": rho},
        "rows": rows, "min_inliers": ov.MIN_INLIERS}


def _sees_map(rows: list[dict], min_inliers: int):
    s = {r["seq"]: r["inliers"] >= min_inliers for r in rows}
    keys = sorted(s)

    def near(q):
        i = min(range(len(keys)), key=lambda j: abs(keys[j] - q))
        return s[keys[i]]

    return near


def reuse_breakdown(run: dict, sees) -> dict:
    c = {"tracked_in_overlap": 0, "tracked_outside_overlap": 0, "visual_tracking_failure": 0, "scene_mismatch": 0}
    first_seen = None
    for f in run["frames"]:
        seen = sees(f["seq"])
        if seen and first_seen is None:
            first_seen = f["seq"]
        tr = f.get("state") == "Tracking"
        key = ("tracked_in_overlap" if seen else "tracked_outside_overlap") if tr else (
            "visual_tracking_failure" if seen else "scene_mismatch")
        c[key] += 1
    reloc = next((e["seq"] for e in run["events"] if e.get("kind") == "relocalized"), None)
    in_ov = c["tracked_in_overlap"] + c["visual_tracking_failure"]
    return {**c, "first_frame_seeing_map": first_seen, "first_relocalisation_seq": reloc,
            "relocalisation_latency_frames": (reloc - first_seen) if reloc is not None and first_seen is not None else None,
            "coverage_in_overlap": c["tracked_in_overlap"] / in_ov if in_ov else None,
            "visual_failure_share_in_overlap": c["visual_tracking_failure"] / in_ov if in_ov else None}


def moving_still_split(run: dict, rows: list[dict], validity: list[str] | None, onset: int | None) -> dict:
    """Stop-and-go walking: tracking on moving frames (frame-to-frame flow >= 2 px) vs. still frames, after the motion
    onset, and how long it takes to be tracked again after each loss (relocalisation or re-initialisation)."""
    flow = {r["seq"]: r.get("flow_px") for r in rows}
    res = {}
    for name, pred in (("moving", lambda f: (flow.get(f["seq"]) or 0) >= STILL_FLOW_PX),
                       ("still", lambda f: flow.get(f["seq"]) is not None and flow[f["seq"]] < STILL_FLOW_PX)):
        idx = [i for i, f in enumerate(run["frames"]) if (onset is None or f["seq"] >= onset) and pred(f)]
        n = len(idx)
        res[name] = {"frames": n,
                     "engine_tracked": sum(1 for i in idx if run["frames"][i].get("state") == "Tracking") / n if n else None,
                     "valid": (sum(1 for i in idx if validity[i] == "valid") / n) if (n and validity) else None}
    # recovery: frames from each loss of tracking until the next tracked frame
    gaps, cur = [], None
    for f in run["frames"]:
        if onset and f["seq"] < onset:
            continue
        tr = f.get("state") == "Tracking"
        if not tr and cur is None:
            cur = f["seq"]
        elif tr and cur is not None:
            gaps.append(f["seq"] - cur)
            cur = None
    res["recoveries"] = len(gaps)
    res["recovery_frames_median"] = float(np.median(gaps)) if gaps else None
    res["unrecovered_at_end"] = cur is not None
    return res


def _traj(run: dict) -> dict:
    out = {}
    for f in run["frames"]:
        if f.get("state") == "Tracking" and f.get("pose_wc") and (f.get("counters") or {}).get("map_resets", 0) == 0:
            p = f["pose_wc"]
            out[f["seq"]] = np.array([p[3], p[7], p[11]])
    return out


def consistency(a: dict, b: dict) -> dict | None:
    from localization.slam.evaluation import umeyama

    common = sorted(set(a) & set(b))
    if len(common) < 10:
        return None
    A = np.array([a[s] for s in common])
    B = np.array([b[s] for s in common])
    sc, R, t = umeyama(A, B)
    res = np.linalg.norm((sc * (R @ A.T)).T + t - B, axis=1)
    ext = float(np.linalg.norm(np.ptp(B, axis=0))) or 1.0
    return {"common_frames": len(common), "residual_median_over_extent": float(np.median(res) / ext),
            "residual_max_over_extent": float(res.max() / ext)}


def _f(v):
    return "-" if v is None else f"{v:.2f}"


def summarise(runs: list[dict]) -> dict:
    out = {}
    for name in dict.fromkeys(r["variant"] for r in runs):
        rs = [r for r in runs if r["variant"] == name]

        def med(get):
            v = [get(r) for r in rs if get(r) is not None]
            return float(np.median(v)) if v else None

        out[name] = {"runs": len(rs), "valid_init": sum(1 for r in rs if r["validity"].get("valid_init")),
                     "frames_to_valid_median": med(lambda r: r["validity"].get("frames_to_valid")),
                     "retention_median": med(lambda r: r["validity"].get("retention_after_valid_init")),
                     "valid_fraction_median": med(lambda r: r["validity"].get("valid_fraction")),
                     "engine_tracked_median": med(lambda r: r["validity"].get("engine_tracked_fraction")),
                     "init_before_motion": sum(1 for r in rs if r["init_before_motion"]),
                     "resets": sum(r["map_resets"] or 0 for r in rs), "relocalisations": sum(r["relocalizations"] or 0 for r in rs),
                     "slower_than_input": sum(r["frames_slower_than_input"] for r in rs),
                     "moving_engine_tracked_median": med(lambda r: (r.get("moving_vs_still") or {}).get("moving", {}).get("engine_tracked")),
                     "still_engine_tracked_median": med(lambda r: (r.get("moving_vs_still") or {}).get("still", {}).get("engine_tracked")),
                     "moving_valid_median": med(lambda r: (r.get("moving_vs_still") or {}).get("moving", {}).get("valid")),
                     "still_valid_median": med(lambda r: (r.get("moving_vs_still") or {}).get("still", {}).get("valid")),
                     "recoveries_median": med(lambda r: (r.get("moving_vs_still") or {}).get("recoveries")),
                     "recovery_frames_median": med(lambda r: (r.get("moving_vs_still") or {}).get("recovery_frames_median"))}
        if any("reuse" in r for r in rs):
            out[name]["reuse"] = {k: med(lambda r, k=k: (r.get("reuse") or {}).get(k)) for k in
                                  ("relocalisation_latency_frames", "coverage_in_overlap", "visual_failure_share_in_overlap",
                                   "tracked_in_overlap", "tracked_outside_overlap", "visual_tracking_failure", "scene_mismatch")}
            out[name]["reuse"]["relocalised_runs"] = sum(1 for r in rs if (r.get("reuse") or {}).get("first_relocalisation_seq") is not None)
        if any("consistency_vs_fresh" in r for r in rs):
            out[name]["consistency_residual_median"] = med(lambda r: (r.get("consistency_vs_fresh") or {}).get("residual_median_over_extent"))
    return out


MIN_SCENE_OVERLAP = 0.20  # fraction of walking frames that must see the map recording to evaluate reuse at all


def applicability(summary: dict, runs: list[dict], place: dict | None = None) -> dict:
    frac = ((place or {}).get("path") or {}).get("fraction_seeing_map")
    if place is not None and (frac or 0) < MIN_SCENE_OVERLAP:
        return {"label": "not evaluable (scene mismatch)", "checks": {},
                "reason": f"only {100 * (frac or 0):.0f} % of the walking frames see the map recording "
                          f"(< {100 * MIN_SCENE_OVERLAP:.0f} %): the recordings do not show the same place, so a "
                          "relocalisation failure says nothing about walking localisation"}
    lo, lm = summary.get("map_loc_only"), summary.get("map_loc_and_map")
    fresh = [summary[k]["valid_fraction_median"] or 0 for k in ("v1_baseline", "v2_morefeat", "v2_skip_still") if k in summary]
    fresh_best = max(fresh) if fresh else 0.0
    checks = {}
    if lo:
        r = lo.get("reuse") or {}
        checks["relocalisation_success_runs"] = r.get("relocalised_runs", 0) * 3 >= 2 * lo["runs"]
        checks["relocalisation_latency_frames"] = r.get("relocalisation_latency_frames") is not None and r["relocalisation_latency_frames"] <= 15
        checks["coverage_in_overlap"] = (r.get("coverage_in_overlap") or 0) >= 0.80
        checks["visual_failures"] = r.get("visual_failure_share_in_overlap") is not None and r["visual_failure_share_in_overlap"] <= 0.20
    if lm:
        checks["better_than_fresh"] = (lm["valid_fraction_median"] or 0) >= fresh_best
        c = lm.get("consistency_residual_median")
        checks["pose_consistency"] = None if c is None else c <= 0.10
    checks["real_time"] = all(r["frames_slower_than_input"] == 0 for r in runs if r["variant"].startswith("map_"))
    failed = [k for k, v in checks.items() if v is False]
    label = ("applicable" if not failed and all(v is True for v in checks.values()) else
             "conditionally applicable" if checks.get("relocalisation_success_runs") and checks.get("coverage_in_overlap") else
             "not applicable (on this data)")
    return {"label": label, "checks": checks, "passed": [k for k, v in checks.items() if v is True], "failed": failed,
            "not_evaluable": [k for k, v in checks.items() if v is None], "fresh_best_valid_fraction": fresh_best}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("recording", help="walking recording (Type C)")
    ap.add_argument("--map-recording", help="hand-carried recording of the same path (Type B) -> map built, saved, reused")
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--engine", default=None)
    a = ap.parse_args(argv)
    s = Settings.from_env()
    import os

    if a.engine:
        os.environ["LOC_SLAM_ENGINE"] = a.engine
    from localization.slam.api import engine_address, probe_engine

    if not probe_engine(engine_address())["reachable"]:
        print(f"engine not reachable at {engine_address()}")
        return 2
    calib = s.resolved_calibration_file()
    cam = CameraModel.load(calib)
    rec_dir = Path(s.recordings_dir) / a.recording
    rows = an.per_frame({"frames": []}, rec_dir, cam.K, cam.dist)
    mp = motion_profile(rows)
    mp["cumulative"] = cumulative_onset(rec_dir)
    onset = mp["cumulative"]["onset_seq"]
    print("walk motion:", json.dumps(mp))

    variants = [Variant("v1_baseline", calibration_file=str(calib), overrides=dict(QVGA_V1)),
                Variant("v2_morefeat", calibration_file=str(calib), overrides=dict(QVGA_V2))]
    if onset and onset > 5:
        variants.append(Variant("v2_skip_still", calibration_file=str(calib), overrides=dict(QVGA_V2),
                                map_opts={"start_frame": max(1, onset - 3)}))
    reuse, place = None, None
    if a.map_recording:
        reuse = {"map_recording": a.map_recording, "map_motion_onset": cumulative_onset(Path(s.recordings_dir) / a.map_recording)}
        place = same_place(s, a.map_recording, a.recording)
        print("same place:", json.dumps({k: v for k, v in place.items() if k != "rows"}))
        map_name = f"{a.map_recording}.msg"
        # map build quality gate, fixed before any walking run: up to 3 attempts, the first one with verdict OK and a
        # valid map (validity sidecar) is used. Monocular initialisation is not deterministic (B2: SUSPECT / OK).
        attempts = []
        for k in range(3):
            mb = run_one(s, engine_address(), f"recording:{a.map_recording}",
                         Variant("map_build", calibration_file=str(calib), overrides=dict(QVGA_V2), map_opts={"map_out": map_name}), speed=1.0)
            side = va.read_map_sidecar(Path(s.data_dir) / "slam_maps" / map_name)
            attempts.append({"run_id": mb["run_id"], "verdict": mb["verdict"], "valid": (side or {}).get("valid"),
                             "keyframes": mb["keyframes"], "map_points": mb["map_points"]})
            print(f"map build attempt {k + 1}: {mb['verdict']} valid={(side or {}).get('valid')}", flush=True)
            if mb["verdict"] == "OK" and (side or {}).get("valid"):
                break
        reuse["map_build_attempts"] = attempts
        mrun = an.load_run(Path(s.outputs_dir) / "slam" / mb["run_id"])
        reuse.update(map_file=map_name, map_build_run=mb["run_id"], map_build_verdict=mb["verdict"],
                     map_saved=(mrun["run"].get("done") or {}).get("map_saved"), map_valid=(side or {}).get("valid"),
                     map_validity_reason=(side or {}).get("validity_reason"), map_keyframes=mb["keyframes"], map_points=mb["map_points"])
        print("map build:", json.dumps(reuse))
        if reuse["map_saved"]:
            variants += [Variant("map_loc_only", calibration_file=str(calib), overrides=dict(QVGA_V2),
                                 map_opts={"map_in": map_name, "mapping": False}),
                         Variant("map_loc_and_map", calibration_file=str(calib), overrides=dict(QVGA_V2),
                                 map_opts={"map_in": map_name})]
    sees = _sees_map(place["rows"], place["min_inliers"]) if place and place["rows"] else None

    runs = []
    for v in variants:
        for i in range(a.repeats):
            m = run_one(s, engine_address(), f"recording:{a.recording}", v, speed=1.0)
            d = Path(s.outputs_dir) / "slam" / m["run_id"]
            run = an.load_run(d)
            loaded_valid = (reuse or {}).get("map_valid") if "map_in" in v.map_opts else None
            vv = va.per_frame(run["frames"], va.load_history(d), loaded_valid=loaded_valid)
            met = va.metrics(run["frames"], vv, start_seq=onset)
            cl = stages.classify_run(run, rows)
            first_init = cl["stages"]["A_first_init_seq"]
            eng = [f.get("engine_ms") for f in run["frames"] if f.get("engine_ms") is not None]
            ts = [f.get("ts") for f in run["frames"]]
            dt = [(b - c) * 1000 for c, b in zip(ts, ts[1:]) if b is not None and c is not None]
            row = {**m, "variant": v.name, "repeat": i + 1, "validity": met, "stages": cl["stages"],
                   "init_before_motion": bool(onset and first_init is not None and first_init < onset),
                   "frames_slower_than_input": sum(1 for e, i2 in zip(eng[1:], dt) if e > i2),
                   "engine_ms_median": float(np.median(eng)) if eng else None}
            row["moving_vs_still"] = moving_still_split(run, rows, vv, onset)
            if sees and "map_in" in v.map_opts:
                row["reuse"] = reuse_breakdown(run, sees)
            runs.append(row)
            print(f"{v.name} #{i + 1}: engine {m['verdict']} | valid init {met.get('valid_init')} (first valid {met.get('first_valid_seq')}) "
                  f"| retention {_f(met.get('retention_after_valid_init'))} | valid {_f(met.get('valid_fraction'))} vs engine "
                  f"{_f(met.get('engine_tracked_fraction'))} | resets {m['map_resets']} reloc {m['relocalizations']}"
                  + (f" | reuse {json.dumps(row['reuse'])}" if "reuse" in row else ""), flush=True)

    fresh = [r for r in runs if r["variant"] in ("v2_morefeat", "v2_skip_still") and r["validity"].get("valid_init")]
    fresh.sort(key=lambda r: -(r["validity"].get("valid_fraction") or 0))
    if fresh:
        ref = _traj(an.load_run(Path(s.outputs_dir) / "slam" / fresh[0]["run_id"]))
        for r in runs:
            if r["variant"] == "map_loc_and_map":
                r["consistency_vs_fresh"] = consistency(_traj(an.load_run(Path(s.outputs_dir) / "slam" / r["run_id"])), ref)

    summary = summarise(runs)
    verdict = applicability(summary, runs, place) if a.map_recording else None
    tag = f"__map_{a.map_recording.split('_')[1]}" if a.map_recording else ""  # one folder per (walk, map) pair
    out = Path(s.outputs_dir) / "slam_experiments" / f"walk_eval_{a.recording}{tag}"
    write_json(out / "report.json", {"recording": a.recording, "motion": mp, "map_reuse": reuse,
                                     "same_place": {k: v for k, v in place.items() if k != "rows"} if place else None,
                                     "same_place_rows": (place or {}).get("rows"), "criteria": CRITERIA,
                                     "applicability": verdict, "summary": summary, "runs": runs})
    lines = ["| condition | runs | valid init | frames to valid (median) | retention after valid init (median) | "
             "valid / engine-tracked after onset (median) | init before motion | resets | relocalisations |",
             "|---|---|---|---|---|---|---|---|---|"]
    for k, v in summary.items():
        lines.append(f"| {k} | {v['runs']} | {v['valid_init']}/{v['runs']} | {v['frames_to_valid_median']} | {_f(v['retention_median'])} | "
                     f"{_f(v['valid_fraction_median'])} / {_f(v['engine_tracked_median'])} | {v['init_before_motion']} | {v['resets']} | {v['relocalisations']} |")
    lines += ["", "| condition | valid on moving frames | valid on still frames | engine-tracked moving / still | recoveries (median) | frames to recover (median) |",
              "|---|---|---|---|---|---|"]
    for k, v in summary.items():
        lines.append(f"| {k} | {_f(v['moving_valid_median'])} | {_f(v['still_valid_median'])} | {_f(v['moving_engine_tracked_median'])} / "
                     f"{_f(v['still_engine_tracked_median'])} | {v['recoveries_median']} | {v['recovery_frames_median']} |")
    (out / "table.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    if verdict:
        print("applicability:", json.dumps(verdict, indent=1))
    print("saved", out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

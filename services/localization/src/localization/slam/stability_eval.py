"""Part B localization stability experiments E1-E6 on SAVED recordings (stella_vslam engine replays, no robot command).

    python -m localization.slam.stability_eval e1|e3|e4|e6|all [--repeats N] [--engine host:port]

    E1  static tracking stability   : static recording (fresh map) + jitter of the 11-10 LIVE still run
    E3  in-place rotation tracking  : rotscan recordings (step turns, rotscan firmware), fresh map, per-frame image metrics
    E4  turn -> stop -> relocalise  : prior map built from one rotscan recording, localisation-only replays of the same and
                                      of another recording of the same place
    E6  relocalisation, start unknown: prior map B4 (hand-carried), MechDog walking recording C4 started at different
                                      frames (no initial pose given); every relocalisation is checked against a reference
                                      run on the same map (false relocalisation = pose disagrees)
    E2 (walking) and E5 (map <-> blueprint alignment) are not run here: E2 = existing walk_eval results (11-10 report),
    E5 needs measured reference points on the floor (none recorded) -> reported as not verified.

Criteria are fixed in CRITERIA before the runs. All numbers are SLAM units unless stated (monocular: no metric scale).
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

from localization.calibration.model import CameraModel
from localization.common import utc_iso, wall_time, write_json
from localization.config import Settings
from localization.slam import analysis as an
from localization.slam import lost_study as ls
from localization.slam import validity as va
from localization.slam.configs import QVGA_V2
from localization.slam.experiment import Variant, run_one

ROTSCANS = ["mechdog-01_rotscan_20261109T074500Z", "mechdog-01_rotscan_20261109T044139Z",
            "mechdog-01_rotscan_20261109T035656Z", "mechdog-01_rotscan_20261109T034605Z"]
STATIC = "mechdog-01_static_20261109T005944Z"
LIVE_STILL_RUN = "slam-20261110T223826Z-live"
E4_MAP_REC = "mechdog-01_rotscan_20261109T074500Z"
E4_QUERY_RECS = ["mechdog-01_rotscan_20261109T074500Z", "mechdog-01_rotscan_20261109T044139Z"]
E6_MAP_FILE = "mechdog-01_B4_20261110T044045Z.msg"
E6_MAP_REC = "mechdog-01_B4_20261110T044045Z"
E6_QUERY_REC = "mechdog-01_C4_20261110T043806Z"
E6_STARTS = [1, 50, 100, 150, 200, 250, 300, 350, 400]
E6_WINDOW = 40  # frames given to each relocalisation attempt (~5 s at 8 fps)

STILL_ROT_DEG = 0.5  # |image rotation| per frame below which a frame counts as "still" (rotscan settle phase)
CRITERIA = {
    "E1_static_jitter": "rotation jitter p95 <= 0.5 deg and position jitter p95 <= 1% of median scene depth while still",
    "E3_rotation": "report only (no pass mark): tracked fraction on moving vs still frames, max tracked rotation per map epoch",
    "E4_relocalise_after_turn": "settle periods (>=3 still frames) that see the map: relocalised in >= 80 %",
    "E6_unknown_start": "relocalised within 15 frames in >= 2/3 of the starts that see the map, 0 false relocalisations "
                        "(false = position differs from the reference run by > 0.1 SLAM units or rotation by > 5 deg)",
}


def _variant(name: str, calib: Path, **map_opts) -> Variant:
    return Variant(name, calibration_file=str(calib), overrides=dict(QVGA_V2), map_opts=map_opts)


def _run(s: Settings, eng: str, rec: str, v: Variant, max_frames: int | None = None) -> tuple[dict, dict, Path]:
    m = run_one(s, eng, f"recording:{rec}", v, speed=1.0, max_frames=max_frames)
    d = Path(s.outputs_dir) / "slam" / m["run_id"]
    return m, an.load_run(d), d


# ------------------------------------------------------------------------------------------------ metrics


def still_jitter(run: dict) -> dict:
    """Pose noise while nothing moves: per tracked frame, rotation (deg) and position (units) vs the median pose of a
    sliding 2 s window (slow drift is not counted as jitter)."""
    P = [(f["ts"], np.array(f["pose_wc"], float).reshape(4, 4)) for f in run["frames"] if f.get("pose_wc")]
    if len(P) < 20:
        return {"frames": len(P)}
    ts = np.array([p[0] for p in P])
    C = np.array([p[1][:3, 3] for p in P])
    rot, pos = [], []
    for i, (t, A) in enumerate(P):
        j = np.where(np.abs(ts - t) <= 1.0)[0]
        c = np.median(C[j], axis=0)
        pos.append(float(np.linalg.norm(C[i] - c)))
        k = j[len(j) // 2]
        R = P[k][1][:3, :3].T @ A[:3, :3]
        rot.append(float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))))
    return {"frames": len(P), "rot_jitter_deg_median": float(np.median(rot)), "rot_jitter_deg_p95": float(np.percentile(rot, 95)),
            "pos_jitter_units_median": float(np.median(pos)), "pos_jitter_units_p95": float(np.percentile(pos, 95))}


def epoch_rotation(run: dict) -> list[dict]:
    """Per map epoch: largest rotation (deg) reached from the epoch's first tracked pose while still tracking, and how
    the epoch ended. Pure rotation cannot triangulate new points, so this is bounded by what the map covers."""
    out, cur = [], None
    for f in run["frames"]:
        ep = an.epoch_of(f)
        if cur is None or ep != cur["epoch"]:
            if cur:
                out.append(cur)
            cur = {"epoch": ep, "first_pose": None, "max_rot_deg": 0.0, "tracked": 0, "frames": 0}
        cur["frames"] += 1
        if f.get("pose_wc"):
            A = np.array(f["pose_wc"], float).reshape(4, 4)
            if cur["first_pose"] is None:
                cur["first_pose"] = A
            R = cur["first_pose"][:3, :3].T @ A[:3, :3]
            cur["max_rot_deg"] = max(cur["max_rot_deg"], float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))))
            cur["tracked"] += 1
    if cur:
        out.append(cur)
    for c in out:
        c.pop("first_pose", None)
    return out


def still_moving(rows: list[dict], run: dict) -> dict:
    st = {f["seq"]: f.get("state") for f in run["frames"]}
    res = {}
    for name, pred in (("moving", lambda r: r.get("rot_deg") is not None and abs(r["rot_deg"]) >= STILL_ROT_DEG),
                       ("still", lambda r: r.get("rot_deg") is not None and abs(r["rot_deg"]) < STILL_ROT_DEG),
                       ("unmeasurable", lambda r: r.get("rot_deg") is None and r["seq"] > 1)):
        sel = [r for r in rows if pred(r) and st.get(r["seq"])]
        res[name] = {"frames": len(sel), "tracked": (sum(st[r["seq"]] == "Tracking" for r in sel) / len(sel)) if sel else None}
    return res


def settle_periods(rows: list[dict], min_len: int = 3) -> list[list[int]]:
    """Runs of >= min_len consecutive still frames (rotscan: the robot stands between two step turns)."""
    out, cur = [], []
    for r in rows:
        if r.get("rot_deg") is not None and abs(r["rot_deg"]) < STILL_ROT_DEG:
            cur.append(r["seq"])
        else:
            if len(cur) >= min_len:
                out.append(cur)
            cur = []
    if len(cur) >= min_len:
        out.append(cur)
    return out


def _pose_diff(A: list, B: list) -> tuple[float, float]:
    a = np.array(A, float).reshape(4, 4)
    b = np.array(B, float).reshape(4, 4)
    R = a[:3, :3].T @ b[:3, :3]
    return float(np.linalg.norm(a[:3, 3] - b[:3, 3])), float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


# ------------------------------------------------------------------------------------------------ experiments


def e1(s, eng, calib, repeats) -> dict:
    runs = []
    for i in range(repeats):
        m, run, d = _run(s, eng, STATIC, _variant("e1_static", calib))
        runs.append({"run_id": m["run_id"], "verdict": m["verdict"], "init_frame": m["init_frame"],
                     "tracked_fraction": m["tracked_fraction"], "map_resets": m["map_resets"], "jitter": still_jitter(run)})
    live = an.load_run(Path(s.outputs_dir) / "slam" / LIVE_STILL_RUN)
    geo = live["run"].get("map_geometry") or {}
    lj = still_jitter(live)
    depth = geo.get("median_point_depth")
    return {"static_recording": STATIC, "static_runs": runs,
            "live_still_run": {"run_id": LIVE_STILL_RUN, "state_counts": live["run"].get("state_counts"),
                               "map_resets": live["run"].get("map_resets"), "jitter": lj, "median_point_depth": depth,
                               "pos_jitter_p95_over_depth": (lj.get("pos_jitter_units_p95") / depth) if depth and lj.get("pos_jitter_units_p95") is not None else None,
                               "note": "LIVE run: 25 min, robot standing except one 2 deg walk step and one 12.5 deg turn"},
            "criterion": CRITERIA["E1_static_jitter"]}


def e3(s, eng, calib, repeats) -> dict:
    cam = CameraModel.load(calib)
    out = []
    for rec in ROTSCANS:
        for i in range(repeats):
            m, run, d = _run(s, eng, rec, _variant("e3_rotation_fresh", calib))
            rows = an.per_frame(run, Path(s.recordings_dir) / rec, cam.K, cam.dist)
            st = ls.study(d)
            out.append({"recording": rec, "repeat": i + 1, "run_id": m["run_id"], "verdict": m["verdict"],
                        "init_frame": m["init_frame"], "tracked_fraction": m["tracked_fraction"],
                        "lost_events": m["lost_events"], "map_resets": m["map_resets"], "relocalizations": m["relocalizations"],
                        "keyframes": m["keyframes"], "map_points": m["map_points"],
                        "still_vs_moving": still_moving(rows, run), "rotation_bins": ls.image_rotation_bins(rows),
                        "epochs": epoch_rotation(run), "failure_windows": an.failure_windows(rows, run["events"]),
                        "loss_events": st["loss_events"], "hfov_deg": st["hfov_deg"]})
            print(f"E3 {rec} #{i + 1}: {m['verdict']} tracked {m['tracked_fraction']:.2f} resets {m['map_resets']} "
                  f"still/moving {json.dumps(out[-1]['still_vs_moving'])}", flush=True)
    return {"runs": out, "criterion": CRITERIA["E3_rotation"]}


def e4(s, eng, calib, repeats) -> dict:
    from localization.slam import walk_eval as we

    cam = CameraModel.load(calib)
    map_name = f"e4_{E4_MAP_REC}.msg"
    attempts = []
    for k in range(3):
        m, run, d = _run(s, eng, E4_MAP_REC, _variant("e4_map_build", calib, map_out=map_name))
        side = va.read_map_sidecar(Path(s.data_dir) / "slam_maps" / map_name)
        saved = (run["run"].get("done") or {}).get("map_saved")
        attempts.append({"run_id": m["run_id"], "verdict": m["verdict"], "map_saved": saved, "valid": (side or {}).get("valid"),
                         "keyframes": m["keyframes"], "map_points": m["map_points"], "epochs": epoch_rotation(run)})
        print(f"E4 map build {k + 1}: {m['verdict']} saved={saved} valid={(side or {}).get('valid')} kf={m['keyframes']}", flush=True)
        if saved and m["verdict"] == "OK" and (side or {}).get("valid"):
            break
    res = {"map_recording": E4_MAP_REC, "map_file": map_name, "map_build_attempts": attempts, "queries": []}
    if not attempts[-1]["map_saved"]:
        res["note"] = "map not saved -> E4 not evaluated"
        return res
    for q in E4_QUERY_RECS:
        place = we.same_place(s, E4_MAP_REC, q) if q != E4_MAP_REC else None
        sees = we._sees_map(place["rows"], place["min_inliers"]) if place else (lambda seq: True)
        rows = None
        for i in range(repeats):
            m, run, d = _run(s, eng, q, _variant("e4_loc_only", calib, map_in=map_name, mapping=False))
            if rows is None:
                rows = an.per_frame(run, Path(s.recordings_dir) / q, cam.K, cam.dist)
            st = {f["seq"]: f.get("state") for f in run["frames"]}
            periods = settle_periods(rows)
            seen_p = [p for p in periods if sees(p[len(p) // 2])]
            ok = [p for p in seen_p if any(st.get(x) == "Tracking" for x in p)]
            # frames from the start of each settle period to the first tracked frame in it
            lat = [next(j for j, x in enumerate(p) if st.get(x) == "Tracking") for p in ok]
            res["queries"].append({
                "query": q, "repeat": i + 1, "same_recording_as_map": q == E4_MAP_REC, "run_id": m["run_id"],
                "tracked_fraction": m["tracked_fraction"], "relocalizations": m["relocalizations"],
                "still_vs_moving": still_moving(rows, run),
                "settle_periods": len(periods), "settle_periods_seeing_map": len(seen_p),
                "settle_periods_relocalised": len(ok),
                "settle_success": (len(ok) / len(seen_p)) if seen_p else None,
                "frames_into_settle_until_tracked_median": float(np.median(lat)) if lat else None,
                "reuse": we.reuse_breakdown(run, sees),
                "fraction_frames_seeing_map": (place or {}).get("path", {}).get("fraction_seeing_map") if place else 1.0})
            print(f"E4 {q} #{i + 1}: settle {len(ok)}/{len(seen_p)} tracked {m['tracked_fraction']:.2f}", flush=True)
    res["criterion"] = CRITERIA["E4_relocalise_after_turn"]
    return res


def e6(s, eng, calib, repeats) -> dict:
    from localization.slam import walk_eval as we

    place = we.same_place(s, E6_MAP_REC, E6_QUERY_REC)
    sees = we._sees_map(place["rows"], place["min_inliers"])
    ref_m, ref, _ = _run(s, eng, E6_QUERY_REC, _variant("e6_reference", calib, map_in=E6_MAP_FILE, mapping=False))
    ref_pose = {f["seq"]: f["pose_wc"] for f in ref["frames"] if f.get("pose_wc")}
    out = []
    for st in E6_STARTS:
        for i in range(repeats):
            m, run, d = _run(s, eng, E6_QUERY_REC, _variant("e6_unknown_start", calib, map_in=E6_MAP_FILE, mapping=False,
                                                             start_frame=st), max_frames=E6_WINDOW)
            first = next((f for f in run["frames"] if f.get("pose_wc")), None)
            row = {"start_frame": st, "repeat": i + 1, "run_id": m["run_id"], "sees_map_at_start": sees(st),
                   "frames_sent": m["frames"], "relocalised": first is not None,
                   "latency_frames": (first["seq"] - st) if first else None}
            if first is not None:
                if first["seq"] in ref_pose:
                    dp, dr = _pose_diff(first["pose_wc"], ref_pose[first["seq"]])
                    row.update(ref_pos_diff_units=dp, ref_rot_diff_deg=dr, false_relocalisation=(dp > 0.1 or dr > 5.0))
                else:
                    row.update(ref_pos_diff_units=None, ref_rot_diff_deg=None, false_relocalisation=None,
                               note="reference run not tracked at this frame: correctness not checkable")
            out.append(row)
            print(f"E6 start {st} #{i + 1}: sees_map={row['sees_map_at_start']} reloc={row['relocalised']} "
                  f"lat={row['latency_frames']} diff={row.get('ref_pos_diff_units')}/{row.get('ref_rot_diff_deg')}", flush=True)
    seen = [r for r in out if r["sees_map_at_start"]]
    fast = [r for r in seen if r["relocalised"] and r["latency_frames"] is not None and r["latency_frames"] <= 15]
    return {"map": E6_MAP_FILE, "query": E6_QUERY_REC, "window_frames": E6_WINDOW,
            "reference_run": {"run_id": ref_m["run_id"], "tracked_fraction": ref_m["tracked_fraction"]},
            "same_place": {k: v for k, v in place.items() if k != "rows"}, "attempts": out,
            "summary": {"attempts": len(out), "attempts_seeing_map": len(seen), "relocalised_within_15": len(fast),
                        "success_rate_seeing_map": len(fast) / len(seen) if seen else None,
                        "false_relocalisations": sum(1 for r in out if r.get("false_relocalisation")),
                        "relocalised_while_not_seeing_map": sum(1 for r in out if r["relocalised"] and not r["sees_map_at_start"]),
                        "latency_median": float(np.median([r["latency_frames"] for r in fast])) if fast else None},
            "criterion": CRITERIA["E6_unknown_start"]}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m localization.slam.stability_eval")
    ap.add_argument("exp", choices=["e1", "e3", "e4", "e6", "all"])
    ap.add_argument("--repeats", type=int, default=2)
    ap.add_argument("--engine")
    a = ap.parse_args(argv)
    import os

    if a.engine:
        os.environ["LOC_SLAM_ENGINE"] = a.engine
    from localization.slam.api import engine_address, probe_engine

    eng = engine_address()
    if not probe_engine(eng)["reachable"]:
        print(f"engine not reachable at {eng}")
        return 2
    s = Settings.from_env()
    calib = s.resolved_calibration_file()
    exps = ["e1", "e3", "e4", "e6"] if a.exp == "all" else [a.exp]
    out_dir = Path(s.outputs_dir) / "slam_experiments" / "stability"
    for e in exps:
        t0 = time.monotonic()
        res = {"e1": e1, "e3": e3, "e4": e4, "e6": e6}[e](s, eng, calib, a.repeats)
        res.update(experiment=e, created_utc=utc_iso(wall_time()), wall_s=time.monotonic() - t0, camera=str(calib))
        write_json(out_dir / f"{e}.json", res)
        print(f"saved {out_dir / (e + '.json')}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

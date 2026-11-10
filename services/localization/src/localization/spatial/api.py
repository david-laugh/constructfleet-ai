"""HTTP API of the 2D spatial map (mounted next to /api/slam in the localization server).

  GET /api/spatial/sources                       saved SLAM runs, robot scans with ultrasonic ranges
  GET /api/spatial/slam?run=<run_id|live>[&compare=<run_id>][&known_excursion_m=]
                                                 projected SLAM layer (+ comparison run) in the map frame M
  GET /api/spatial/scan/<scan_id>                occupancy grid from real ultrasonic ranges of a robot scan
  GET /api/spatial/analysis/<run_id>[?known_excursion_m=]   trajectory / return analysis + per-frame metrics
"""

from __future__ import annotations

import threading
from pathlib import Path

import numpy as np
from fastapi import APIRouter, HTTPException

from localization.common import read_json, write_json
from localization.slam import analysis as an
from localization.spatial import layers, ranges
from localization.spatial.frames import Extrinsics, Scale

_lock = threading.Lock()


def _run_dir(settings, run_id: str) -> Path:
    base = (Path(settings.outputs_dir) / "slam").resolve()
    d = (base / run_id).resolve()
    if d.parent != base or not (d / "frames.jsonl").is_file():
        raise HTTPException(404, "unknown run")
    return d


def _scale_from_known(run: dict, known_excursion_m: float | None) -> Scale:
    if not known_excursion_m:
        return Scale()
    ra = an.return_analysis(an.trajectory_map(run["frames"]), known_excursion_m)
    if not ra or not ra.get("metric"):
        return Scale()
    return Scale(status="estimated", m_per_unit=ra["metric"]["m_per_unit"], source=ra["metric"]["source"])


def _intrinsics(run_json: dict):
    i = run_json.get("intrinsics") or {}
    if not i.get("fx"):
        return None
    K = np.array([[i["fx"], 0, i["cx"]], [0, i["fy"], i["cy"]], [0, 0, 1.0]])
    d = np.array([i.get("k1", 0), i.get("k2", 0), i.get("p1", 0), i.get("p2", 0), i.get("k3", 0)], float)
    return K, d, i.get("source")


def per_frame_cached(settings, run_dir: Path, run: dict) -> dict | None:
    """Per-frame image metrics joined with engine states, cached in <run>/analysis/per_frame.json."""
    cache = run_dir / "analysis" / "per_frame.json"
    if cache.is_file():
        return read_json(cache)
    spec = (run["run"].get("source") or {}).get("spec") or ""
    if not spec.startswith("recording:"):
        return None
    rec = Path(settings.recordings_dir) / spec.split(":", 1)[1]
    intr = _intrinsics(run["run"])
    if not rec.is_dir() or intr is None:
        return None
    K, d, src = intr
    with _lock:
        rows = an.per_frame(run, rec, K, d)
    res = {"recording": rec.name, "intrinsics_source": src, "rows": rows,
           "note": "image yaw/pitch/roll = best pure rotation between consecutive frames, in assumed body axes; "
                   "with a 32 deg camera sideways translation also appears as yaw"}
    write_json(cache, res)
    return res


def make_spatial_router(settings, slam_mgr) -> APIRouter:
    r = APIRouter()
    ex = Extrinsics()

    @r.get("/api/spatial/sources")
    def sources():
        return {"slam_runs": slam_mgr.list_runs(), "scans": ranges.scans_with_ranges(Path(settings.scans_dir)),
                "live_active": bool(slam_mgr.current and slam_mgr.current.active)}

    @r.get("/api/spatial/slam")
    def slam(run: str = "live", compare: str | None = None, known_excursion_m: float | None = None):
        if run == "live":
            cur = slam_mgr.current
            if not cur:
                return {"status": "idle", "projected": None}
            with cur._lock:
                traj = [(seq, ts, p) for (ep, seq, ts, p) in cur.trajectory if ep == cur.map_epoch]
                snap = cur.map_snapshot
                lf = cur.last_frame or {}
            meta = {"run_id": cur.run_id, "mode": "LIVE" if cur.opts.source == "live" else "REPLAY (running)",
                    "source": cur.opts.source, "status": cur.status, "tracking_state": lf.get("state"),
                    "map_version": cur.map_version, "map_epoch": cur.map_epoch, "frames_sent": cur.frames_sent}
            return layers.slam_layer(snap, traj, ex, Scale(), current_pose_wc=lf.get("pose_wc"), meta=meta)
        d = _run_dir(settings, run)
        saved = an.load_run(d)
        traj = layers.traj_from_saved(saved)
        scale = _scale_from_known(saved, known_excursion_m)
        cmp = None
        if compare:
            other = an.load_run(_run_dir(settings, compare))
            same = (other["run"].get("source") or {}).get("spec") == (saved["run"].get("source") or {}).get("spec")
            cmp = [layers.align_compare(traj, layers.traj_from_saved(other), same, ex, compare)]
        meta = {"run_id": run, "mode": "SAVED", "source": (saved["run"].get("source") or {}).get("spec"),
                "verdict": (saved["run"].get("outcome") or {}).get("label"), "map_final": bool((saved["map"] or {}).get("final"))}
        return layers.slam_layer(saved["map"], traj, ex, scale, compare=cmp, meta=meta)

    @r.get("/api/spatial/scan/{scan_id}")
    def scan(scan_id: str):
        base = Path(settings.scans_dir).resolve()
        d = (base / scan_id).resolve()
        if d.parent != base or not (d / "scan_result.json").is_file():
            raise HTTPException(404, "unknown scan")
        obs, poses, info = ranges.from_robot_scan(d)
        occ = ranges.build_occupancy(list(zip(obs, poses)), ex)
        return {"meta": {"scan_id": scan_id, "mode": "SAVED robot scan", **info},
                "scale": {"status": "metric", "unit": "m", "source": "ultrasonic ranges (metric); pose = rotation only"},
                "pose_source": poses[0].source if poses else None,
                "robot_trajectory": [[0.0, 0.0, p.heading_rad] for p in poses if np.isfinite(p.heading_rad)],
                "occupancy": occ, "projected": None,
                "note": "occupancy from REAL ultrasonic readings. Pose: camera yaw of the rotation scan, robot position "
                        "fixed at the scan start (translation while turning not estimated). Not a SLAM pose."}

    @r.get("/api/spatial/timeline/{run_id}")
    def timeline(run_id: str):
        """Compact per-frame engine report of a saved run (for side-by-side comparison of two runs)."""
        from localization.slam import stages

        d = _run_dir(settings, run_id)
        run = an.load_run(d)
        fr = run["frames"]
        ts = [f.get("ts") for f in fr]
        dt = [None] + [round((b - a) * 1000, 1) if a is not None and b is not None else None for a, b in zip(ts, ts[1:])]
        eng = [f.get("engine_ms") for f in fr]
        ev = [{"seq": e.get("seq"), "kind": e.get("kind")} for e in run["events"]
              if e.get("kind") in ("initialized", "tracking_lost", "relocalized", "map_reset", "loop_closure")]
        e_ok = [v for v in eng if v is not None]
        d_ok = [v for v in dt if v]
        cls = stages.classify_run(run, None)
        from localization.slam import validity as va

        side = None
        mr = run["run"].get("map_reuse") or {}
        if mr.get("map_in"):
            side = va.read_map_sidecar(Path(settings.data_dir) / "slam_maps" / mr["map_in"])
        vv = va.per_frame(fr, va.load_history(d), loaded_valid=(side or {}).get("valid"))
        return {"run_id": run_id, "label": run["run"].get("label"), "overrides": run["run"].get("config_overrides"),
                "source": (run["run"].get("source") or {}).get("spec"), "verdict": (run["run"].get("outcome") or {}).get("label"),
                "seq": [f["seq"] for f in fr], "state": [(f.get("state") or "?")[0] for f in fr],
                "validity": [{"valid": "V", "unvalidated": "u", "not_tracking": "."}[x] for x in vv] if vv else None,
                "validity_metrics": va.metrics(fr, vv),
                "kf": [f.get("num_keyframes") for f in fr], "lm": [f.get("num_landmarks") for f in fr],
                "tracked": [f.get("num_tracked_landmarks") for f in fr], "keypoints": [f.get("num_keypoints") for f in fr],
                "engine_ms": eng, "input_interval_ms": dt, "events": ev,
                "timing": {"engine_ms_median": float(np.median(e_ok)) if e_ok else None,
                           "engine_ms_p95": float(np.percentile(e_ok, 95)) if e_ok else None,
                           "engine_ms_max": float(max(e_ok)) if e_ok else None,
                           "input_interval_ms_median": float(np.median(d_ok)) if d_ok else None,
                           "frames_slower_than_input": int(sum(1 for a, b in zip(eng, dt) if a is not None and b and a > b)),
                           "note": "engine_ms = tracking-thread time per frame (feed_monocular_frame); local mapping and "
                                   "loop closing run in other threads and are not included"},
                "stages": cls["stages"],
                "episodes": [{k: v for k, v in e.items() if k in ("start_seq", "start_kind", "end_seq", "end_state", "length",
                                                                   "lm_start", "after_loss")} for e in cls["episodes"]]}

    @r.get("/api/spatial/analysis/{run_id}")
    def analysis(run_id: str, known_excursion_m: float | None = None, per_frame: bool = True):
        d = _run_dir(settings, run_id)
        run = an.load_run(d)
        traj = an.trajectory_map(run["frames"])
        pf = per_frame_cached(settings, d, run) if per_frame else None
        out = {"summary": an.run_summary(run), "return": an.return_analysis(traj, known_excursion_m),
               "trajectory_axes": "M: X forward, Y left, Z up of the camera/body at map initialisation (assumed)",
               "per_frame": pf}
        if pf:
            out["failure_windows"] = an.failure_windows(pf["rows"], run["events"])
            first = run["run"].get("first_init_seq") or 1
            out["state_split"] = an.state_split(pf["rows"], start_seq=first)
        return out

    return r

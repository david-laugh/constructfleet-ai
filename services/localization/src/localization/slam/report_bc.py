"""Type B vs Type C comparison on identical criteria (saved runs only; no robot motion).

    python -m localization.slam.report_bc [--b <recording>] [--c <recording>] [--live <run_id> ...] [--out <dir>]

Selects every saved run whose source is the given recording AND whose camera model is "calibrated", computes the
same summary per run (analysis.run_summary), aggregates (rates over runs, medians over runs), the per-frame image
metrics of the recordings joined with each run's engine states, and the windows preceding each map reset / loss.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from localization.common import write_json
from localization.config import Settings
from localization.slam import analysis as an
from localization.spatial.api import per_frame_cached


def _runs_for(settings, recording: str) -> list[Path]:
    out = []
    for d in sorted((Path(settings.outputs_dir) / "slam").iterdir()):
        f = d / "run.json"
        if not f.is_file():
            continue
        r = json.loads(f.read_text(encoding="utf-8"))
        if ((r.get("source") or {}).get("spec") == f"recording:{recording}"
                and (r.get("intrinsics") or {}).get("source") == "calibrated"
                and r.get("status") == "finished" and not r.get("config_overrides")):  # default settings, complete runs
            out.append(d)
    return out


def _agg(sums: list[dict]) -> dict:
    n = len(sums)

    def med(k):
        v = [s[k] for s in sums if s.get(k) is not None]
        return float(np.median(v)) if v else None

    def rng(k):
        v = [s[k] for s in sums if s.get(k) is not None]
        return [float(min(v)), float(max(v))] if v else None

    return {"runs": n,
            "initialisation_success_rate": sum(1 for s in sums if s["initialised"]) / n if n else None,
            "ok_rate": sum(1 for s in sums if s["verdict"] == "OK") / n if n else None,
            "verdicts": {v: sum(1 for s in sums if s["verdict"] == v) for v in sorted({s["verdict"] for s in sums})},
            "init_frame_median": med("init_frame"), "init_frame_range": rng("init_frame"),
            "initialisations_median": med("initialisations"),
            "tracked_fraction_median": med("tracked_fraction"), "tracked_fraction_range": rng("tracked_fraction"),
            "lost_events_total": int(sum(s["lost_events"] or 0 for s in sums)), "lost_events_range": rng("lost_events"),
            "map_resets_total": int(sum(s["map_resets"] or 0 for s in sums)), "map_resets_range": rng("map_resets"),
            "map_points_median": med("map_points"), "map_points_range": rng("map_points"),
            "keyframes_median": med("keyframes")}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--b", default="mechdog-01_B_20261109T223401Z")
    ap.add_argument("--c", default="mechdog-01_C_20261109T224503Z")
    ap.add_argument("--live", action="append", default=["slam-20261109T224145Z-live"])
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    s = Settings.from_env()
    res = {"criteria": "finished saved runs of the recording, calibrated intrinsics, default engine settings, real-time replay; same verdict rules (session._outcome)"}
    for key, rec in (("B", a.b), ("C", a.c)):
        dirs = _runs_for(s, rec)
        runs = [an.load_run(d) for d in dirs]
        sums = [an.run_summary(r) for r in runs]
        block = {"recording": rec, "runs": sums, "aggregate": _agg(sums)}
        # per-frame image metrics (same recording for every run) + engine states of each run
        windows, splits = [], []
        for d, r in zip(dirs, runs):
            pf = per_frame_cached(s, d, r)
            if not pf:
                continue
            windows += [{"run_id": r["run_id"], **w} for w in an.failure_windows(pf["rows"], r["events"])]
            splits.append(an.state_split(pf["rows"], start_seq=r["run"].get("first_init_seq") or 1))
        block["failure_windows"] = windows
        block["state_split_per_run"] = splits
        if dirs:
            pf = per_frame_cached(s, dirs[0], runs[0])
            rows = pf["rows"] if pf else []
            block["image_whole_recording"] = an._stats(rows)
            block["return_analysis_per_run"] = [an.return_analysis(an.trajectory_map(r["frames"])) for r in runs]
        res[key] = block
    live = []
    for rid in a.live:
        d = Path(s.outputs_dir) / "slam" / rid
        if (d / "run.json").is_file():
            r = an.load_run(d)
            live.append({**an.run_summary(r), "return": an.return_analysis(an.trajectory_map(r["frames"]))})
    res["B_live"] = live
    out = Path(a.out) if a.out else Path(s.outputs_dir) / "slam_experiments" / "stage3_BC_analysis"
    write_json(out / "bc_analysis.json", res)
    print(json.dumps({k: (v["aggregate"] if isinstance(v, dict) and "aggregate" in v else None) for k, v in res.items()
                      if k in ("B", "C")}, indent=1))
    print(f"saved: {out / 'bc_analysis.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

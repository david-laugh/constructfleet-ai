"""Default vs. increased-feature ("morefeat") settings on every dataset, identical criteria.

    python -m localization.slam.settings_compare [--memory-csv data/outputs/slam_experiments/stage4_memory.csv]

Selects finished saved runs (no map reuse) per source; MechDog recordings only with the calibrated camera.
Setting = "morefeat" when Feature.ini_fast_threshold == 7, "default" when no override, other overrides are skipped.
Timing comes from the engine's per-frame report (tracking thread, feed_monocular_frame); memory from `docker stats`
samples of the engine container taken during the runs (only runs inside the sampled period have a value).
"""

from __future__ import annotations

import argparse
import csv
import json
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

from localization.common import write_json
from localization.config import Settings
from localization.slam import analysis as an
from localization.slam import stages

SOURCES = ["tum:fr1_xyz_mechdoglike_qvga_7fps", "tum:fr3_long_office_mechdoglike_qvga_7fps",
           "recording:mechdog-01_B_20261109T223401Z", "recording:mechdog-01_C_20261109T224503Z"]


def _setting(run_dir: Path) -> str | None:
    """qvga_v1 / qvga_v2 / tum (640x480 profile) from the effective engine config of the run."""
    from localization.slam.configs import feature_profile

    f = run_dir / "engine_config.yaml"
    if not f.is_file():
        return None
    cfg = json.loads(f.read_text(encoding="utf-8"))
    other = {k: v for k, v in cfg.items() if k not in ("Camera", "Preprocessing", "Feature", "Mapping")}
    if other:  # Initializer / Tracking ... overrides: a different experiment
        return None
    return feature_profile(cfg)


def _mem_samples(path: Path | None) -> list[tuple[float, float]]:
    out = []
    if not path or not path.is_file():
        return out
    for row in csv.reader(path.read_text(encoding="utf-8").splitlines()):
        if len(row) < 2 or not row[1]:
            continue
        try:
            t = datetime.strptime(row[0], "%Y-%m-%dT%H:%M:%S").replace(tzinfo=timezone.utc).timestamp()
            used = row[1].split("/")[0].strip()
            v = float(used[:-3]) * (1024 if used.endswith("GiB") else 1) if used[-3:] in ("MiB", "GiB") else None
            if v is not None:
                out.append((t, v))
        except ValueError:
            continue
    return out


def _iso(s: str | None) -> float | None:
    if not s:
        return None
    return datetime.strptime(s[:19], "%Y-%m-%dT%H:%M:%S").replace(tzinfo=timezone.utc).timestamp()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--memory-csv", default=None)
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    s = Settings.from_env()
    mem = _mem_samples(Path(a.memory_csv) if a.memory_csv else Path(s.outputs_dir) / "slam_experiments" / "stage4_memory.csv")
    groups: dict[tuple, list] = {}
    for d in sorted((Path(s.outputs_dir) / "slam").iterdir()):
        f = d / "run.json"
        if not f.is_file():
            continue
        r = json.loads(f.read_text(encoding="utf-8"))
        spec = (r.get("source") or {}).get("spec")
        if spec not in SOURCES or r.get("status") != "finished" or r.get("map_reuse") or r.get("start_frame", 1) not in (1, None):
            continue
        if spec.startswith("recording:") and (r.get("intrinsics") or {}).get("source") != "calibrated":
            continue
        if spec.startswith("tum:") and (r.get("speed") if "speed" in r else None) == 0:
            continue
        st = _setting(d)
        if st is None:
            continue
        run = an.load_run(d)
        if spec.startswith("tum:") and _is_max_speed(run):
            continue  # stage-2 max-speed replays are not comparable (README §15.2)
        eng = [x.get("engine_ms") for x in run["frames"] if x.get("engine_ms") is not None]
        ts = [x.get("ts") for x in run["frames"]]
        dt = [(b - c) * 1000 for c, b in zip(ts, ts[1:]) if b is not None and c is not None]
        slow = sum(1 for e, i in zip(eng[1:], dt) if e > i)
        t0, t1 = _iso(r.get("started_utc")), _iso(r.get("ended_utc"))
        mm = [v for t, v in mem if t0 and t1 and t0 <= t <= t1 + 2]
        cl = stages.classify_run(run, None)
        summ = an.run_summary(run)
        groups.setdefault((spec, st), []).append({
            **summ, "engine_ms_median": float(np.median(eng)) if eng else None,
            "engine_ms_p95": float(np.percentile(eng, 95)) if eng else None, "engine_ms_max": float(max(eng)) if eng else None,
            "input_interval_ms_median": float(np.median(dt)) if dt else None, "frames_slower_than_input": slow,
            "engine_mem_peak_mib": max(mm) if mm else None, "stages": cl["stages"]})
    table = []
    for (spec, st), rs in sorted(groups.items()):
        def med(k):
            v = [x[k] for x in rs if x.get(k) is not None]
            return float(np.median(v)) if v else None

        def tot(k):
            return int(sum(x[k] or 0 for x in rs))

        mems = [x["engine_mem_peak_mib"] for x in rs if x["engine_mem_peak_mib"] is not None]
        table.append({"source": spec, "setting": st, "runs": len(rs),
                      "verdicts": {k: sum(1 for x in rs if x["verdict"] == k) for k in sorted({x["verdict"] for x in rs})},
                      "initialised_runs": sum(1 for x in rs if x["initialised"]), "init_frame_median": med("init_frame"),
                      "tracked_median": med("tracked_fraction"), "tracked_min": min(x["tracked_fraction"] or 0 for x in rs),
                      "lost_total": tot("lost_events"), "resets_total": tot("map_resets"), "relocalised_total": tot("relocalizations"),
                      "map_points_median": med("map_points"), "keyframes_median": med("keyframes"),
                      "engine_ms_median": med("engine_ms_median"), "engine_ms_p95_median": med("engine_ms_p95"),
                      "engine_ms_max": max(x["engine_ms_max"] or 0 for x in rs), "input_interval_ms": med("input_interval_ms_median"),
                      "frames_slower_than_input_total": tot("frames_slower_than_input"),
                      "engine_mem_peak_mib": max(mems) if mems else None, "mem_runs": len(mems),
                      "run_ids": [x["run_id"] for x in rs]})
    out = Path(a.out) if a.out else Path(s.outputs_dir) / "slam_experiments" / "stage4_settings_compare"
    write_json(out / "settings_compare.json", {"note": __doc__, "table": table})
    hdr = "| source | setting | runs | verdicts | init (median frame) | tracked median (min) | lost | resets | reloc | MP median | KF | engine ms med / p95 / max | input ms | slower frames | mem peak MiB |"
    lines = [hdr, "|" + "---|" * hdr.count("|")[:-1] if False else "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for t in table:
        lines.append(f"| {t['source'].split(':', 1)[1].replace('mechdog-01_', '')} | {t['setting']} | {t['runs']} | {t['verdicts']} | "
                      f"{t['initialised_runs']}/{t['runs']} ({t['init_frame_median']}) | {t['tracked_median']:.3f} ({t['tracked_min']:.3f}) | "
                      f"{t['lost_total']} | {t['resets_total']} | {t['relocalised_total']} | {t['map_points_median']} | {t['keyframes_median']} | "
                      f"{t['engine_ms_median']:.1f} / {t['engine_ms_p95_median']:.1f} / {t['engine_ms_max']:.1f} | {t['input_interval_ms']:.0f} | "
                      f"{t['frames_slower_than_input_total']} | {t['engine_mem_peak_mib'] if t['engine_mem_peak_mib'] is None else round(t['engine_mem_peak_mib'])} ({t['mem_runs']} runs) |")
    (out / "table.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    print("saved", out)
    return 0


def _is_max_speed(run: dict) -> bool:
    """Max-speed replays (speed 0) finish much faster than the recording duration."""
    r = run["run"]
    t0, t1 = _iso(r.get("started_utc")), _iso(r.get("ended_utc"))
    ts = [f.get("ts") for f in run["frames"] if f.get("ts") is not None]
    if not (t0 and t1 and len(ts) > 2):
        return False
    return (t1 - t0) < 0.6 * (ts[-1] - ts[0])


if __name__ == "__main__":
    raise SystemExit(main())

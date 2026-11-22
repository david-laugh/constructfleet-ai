"""Statistics of recorded calibration trials. Only rows with external measurements produce numbers; with no
measured REAL rows the result says so and contains no distance / drift / yaw values."""

from __future__ import annotations

import statistics
from collections import Counter

from localization.motioncal.schema import MAX_DRIFT_YAW_DEG, REQUIRED_MOTION, fnum


def _stats(xs: list[float]) -> dict | None:
    if not xs:
        return None
    return {"n": len(xs), "mean": statistics.fmean(xs), "std": statistics.stdev(xs) if len(xs) > 1 else None,
            "min": min(xs), "max": max(xs), "median": statistics.median(xs)}


def missing_fields(row: dict) -> list[str]:
    return [k for k in REQUIRED_MOTION if str(row.get(k, "")).strip() == ""]


def analyze(rows: list[dict], include_sample: bool = False) -> dict:
    kinds = Counter(r.get("data_kind", "") for r in rows)
    use = [r for r in rows if r.get("data_kind") == "REAL" or (include_sample and r.get("data_kind") == "SAMPLE")]
    label = "+".join(k for k in ("SAMPLE", "REAL") if kinds.get(k) and (k == "REAL" or include_sample))
    out = {"data_kind": label or "none",
           "rows_by_kind": dict(kinds), "experiments": {}, "warnings": []}
    if kinds.get("SAMPLE") and not include_sample:
        out["warnings"].append(f"{kinds['SAMPLE']} SAMPLE row(s) ignored (invented examples, not measurements)")
    if include_sample and kinds.get("SAMPLE"):
        out["warnings"].append("SAMPLE rows included: the numbers below are NOT measurements")
    bad = [r.get("trial_id") for r in rows if r.get("data_kind") not in ("REAL", "SAMPLE")]
    if bad:
        out["warnings"].append(f"rows without data_kind REAL / SAMPLE ignored: {bad}")
    for exp in sorted({r["experiment"] for r in use if r.get("experiment") in ("M1", "M2")}):
        out["experiments"][exp] = _one(exp, [r for r in use if r.get("experiment") == exp])
    m0 = [r for r in use if r.get("experiment") == "M0"]
    if m0:
        out["m0"] = [{"trial_id": r["trial_id"], "battery_voltage": fnum(r["battery_voltage"]),
                      "firmware_version": r["firmware_version"], "sonar_cm": fnum(r["sonar_cm_pre"]),
                      "sonar_tape_cm": fnum(r["sonar_tape_cm"]),
                      "sonar_minus_tape_cm": (fnum(r["sonar_cm_pre"]) - fnum(r["sonar_tape_cm"])
                                              if fnum(r["sonar_cm_pre"]) is not None
                                              and fnum(r["sonar_tape_cm"]) is not None else None),
                      "notes": r["notes"]} for r in m0]
    if not out["experiments"]:
        out["warnings"].append("no M1 / M2 trials recorded: nothing to analyse")
    return out


def _one(exp: str, rows: list[dict]) -> dict:
    res = {"trials": len(rows)}
    results = Counter(f"{r.get('command_result') or '?'}/{r.get('result_reason') or '?'}" for r in rows)
    normal = [r for r in rows if r.get("command_result") == "completed" and r.get("result_reason") == "done"]
    res["command_results"] = dict(results)
    res["abnormal_terminations"] = len(rows) - len(normal)
    res["abnormal_trials"] = [{"trial_id": r["trial_id"], "result": r.get("command_result"),
                               "reason": r.get("result_reason")} for r in rows if r not in normal]
    status = Counter(r.get("measurement_status") or "?" for r in rows)
    res["measurement_status"] = dict(status)
    res["missing"] = {r["trial_id"]: m for r in rows if (m := missing_fields(r))
                      and r.get("measurement_status") != "INVALID"}
    meas = [r for r in normal if r.get("measurement_status") == "MEASURED"]
    res["measured_normal_trials"] = len(meas)
    if not meas:
        res["note"] = "no externally measured normal trial: no distance / drift / yaw statistics"
        return res
    tgt = fnum(meas[0]["target_distance_m"])
    fwd = [fnum(r["actual_forward_m"]) for r in meas]
    lat = [fnum(r["actual_lateral_m"]) for r in meas]
    yaw = [fnum(r["actual_yaw_deg"]) for r in meas]
    imu = [fnum(r["imu_yaw_deg"]) for r in meas if fnum(r["imu_yaw_deg"]) is not None]
    err = [f - tgt for f in fwd] if tgt is not None else []
    straight = [(la, f) for la, f, y in zip(lat, fwd, yaw) if abs(y) < MAX_DRIFT_YAW_DEG and f > 0.02]
    res.update({
        "target_distance_m": tgt,
        "forward_m": _stats(fwd),
        "forward_error_m": _stats(err),
        "forward_error_pct": _stats([100.0 * e / tgt for e in err]) if tgt else None,
        "lateral_m": _stats(lat),
        "lateral_drift_m_per_m": _stats([la / f for la, f in straight]),
        "drift_excluded_trials": len(meas) - len(straight),
        "drift_rule": f"lateral / forward, only trials with |external yaw| < {MAX_DRIFT_YAW_DEG} deg",
        "yaw_external_deg": _stats(yaw),
        "yaw_imu_deg": _stats(imu),
        "yaw_external_minus_imu_deg": _stats([fnum(r["actual_yaw_deg"]) - fnum(r["imu_yaw_deg"]) for r in meas
                                              if fnum(r["imu_yaw_deg"]) is not None]),
        "abs_forward_error_max_m": max(abs(e) for e in err) if err else None,
        "abs_lateral_max_m": max(abs(v) for v in lat),
        "abs_yaw_max_deg": max(abs(v) for v in yaw),
    })
    if len(meas) < 10:
        res["note"] = f"only {len(meas)} measured normal trial(s); the plan asks for 10"
    return res


def format_report(a: dict) -> str:
    def f(v, unit="", k=1.0, nd=2):
        return "-" if v is None else f"{v * k:.{nd}f}{unit}"

    def line(name, s, unit, k=1.0, nd=2):
        if not s:
            return f"  {name}: -"
        return (f"  {name}: mean {f(s['mean'], unit, k, nd)}  std {f(s['std'], unit, k, nd)}  "
                f"min {f(s['min'], unit, k, nd)}  max {f(s['max'], unit, k, nd)}  (n={s['n']})")

    out = [f"data: {a['data_kind']}   rows by kind: {a['rows_by_kind']}"]
    out += [f"WARNING: {w}" for w in a["warnings"]]
    for m in a.get("m0", []):
        out.append(f"M0 {m['trial_id']}: battery {m['battery_voltage']} V, fw {m['firmware_version']}, sonar "
                   f"{m['sonar_cm']} cm vs tape {m['sonar_tape_cm']} cm (diff {f(m['sonar_minus_tape_cm'], ' cm')})")
    for exp, e in a["experiments"].items():
        out.append(f"\n{exp}: {e['trials']} trial(s), results {e['command_results']}, "
                   f"abnormal {e['abnormal_terminations']}, measurement {e['measurement_status']}")
        for t in e["abnormal_trials"]:
            out.append(f"  abnormal: {t['trial_id']} {t['result']}/{t['reason']}")
        for tid, m in e["missing"].items():
            out.append(f"  missing in {tid}: {', '.join(m)}")
        if "forward_m" in e:
            out.append(f"  target {f(e['target_distance_m'], ' cm', 100, 1)}")
            out.append(line("forward", e["forward_m"], " cm", 100))
            out.append(line("forward error", e["forward_error_m"], " cm", 100))
            out.append(line("forward error %", e["forward_error_pct"], " %", 1, 1))
            out.append(line("lateral (+left)", e["lateral_m"], " cm", 100))
            out.append(line("drift m/m (+left)", e["lateral_drift_m_per_m"], "", 1, 3)
                       + f"  [{e['drift_excluded_trials']} excluded: |yaw| >= {MAX_DRIFT_YAW_DEG} deg]")
            out.append(line("yaw external (+left)", e["yaw_external_deg"], " deg", 1, 1))
            out.append(line("yaw IMU (robot)", e["yaw_imu_deg"], " deg", 1, 1))
            out.append(line("yaw external - IMU", e["yaw_external_minus_imu_deg"], " deg", 1, 1))
        if e.get("note"):
            out.append(f"  note: {e['note']}")
    return "\n".join(out)

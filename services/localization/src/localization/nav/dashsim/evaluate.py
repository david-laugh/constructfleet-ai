"""Reproducible batch evaluation of the A* dashboard simulation (SIMULATION ONLY).

    preset scenarios (S1-S7, A-D)                 expectation met?  (stopping safely can be the expected result)
    random missions, 1 robot and 2 robots         generate_mission(EVAL_SEEDS.start + 500 + i): same seed -> same map
each run twice: corner_recovery on (Part B dashboard controller) and off (the unmodified base follower).

Output (data/outputs/nav/astar_dashboard_sim/eval_<time>/): summary.json, robots.csv (one row per robot and run),
index.html (tables), runs/<mode>/<run>/ (result.json, config.json, events.jsonl, trajectories.json per run).
"""

from __future__ import annotations

import csv
import html
import json
import statistics
import time
from collections import Counter
from pathlib import Path

from .scenarios import check_expectation, random_mission_config, scenarios
from .session import LABEL, SimSession

CSV_FIELDS = ["group", "mode", "run", "robot_id", "map_id", "map_version", "final_status", "goal_reached",
              "goal_position_error_m", "goal_heading_error_deg", "planned_path_length_m", "final_plan_length_m",
              "actual_travel_m", "sim_time_s", "macro_action_count", "replanning_count", "safety_intervention_count",
              "collision_count", "corner_recoveries", "failure_reason"]


def _reason_key(r: dict) -> str:
    if r["final_status"] == "arrived":
        return "arrived"
    fr = r.get("failure_reason") or r["final_status"]
    return fr.split(":")[0].split(" ")[0]


def run_one(cfg, corner_recovery: bool, save_dir: Path | None = None) -> dict:
    cfg.corner_recovery = corner_recovery
    t0 = time.perf_counter()
    s = SimSession(cfg)
    res = s.run()
    res["wall_s"] = round(time.perf_counter() - t0, 3)
    if save_dir is not None:
        res["saved_to"] = str(s.save(save_dir))
    return res


def summarise(results: list[dict]) -> dict:
    rows = [r for res in results for r in res["robots"]]
    act = [r for r in rows if r["final_status"] != "rejected"]
    arr = [r for r in act if r["final_status"] == "arrived"]

    def mean(xs):
        xs = [x for x in xs if x is not None]
        return round(statistics.fmean(xs), 3) if xs else None

    return {"runs": len(results), "robots": len(rows), "arrived": len(arr),
            "robot_success_rate": round(len(arr) / len(act), 3) if act else None,
            "runs_all_arrived": sum(1 for res in results if res["all_arrived"]),
            "outcomes": dict(Counter(_reason_key(r) for r in rows)),
            "mean_goal_error_m": mean(r["goal_position_error_m"] for r in arr),
            "max_goal_error_m": max((r["goal_position_error_m"] for r in arr), default=None),
            "mean_travel_over_plan": mean(r["actual_travel_m"] / r["planned_path_length_m"] for r in arr
                                          if r.get("planned_path_length_m")),
            "mean_time_s": mean(r["sim_time_s"] for r in arr),
            "collisions": sum(r.get("collision_count") or 0 for r in rows),
            "safety_interventions": sum(r.get("safety_intervention_count") or 0 for r in rows),
            "replans": sum(r.get("replanning_count") or 0 for r in rows),
            "deadlocks": sum(1 for r in rows if (r.get("failure_reason") or "").startswith("DEADLOCK"))}


def evaluate(out: str | Path, n_random: int = 12, robots=(1, 2), modes=("recovery", "base"),
             scenario_ids: list[str] | None = None, log=print) -> dict:
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    sc = scenarios()
    ids = scenario_ids or list(sc)
    report = {"label": LABEL, "created": time.strftime("%Y-%m-%d %H:%M:%S"), "n_random": n_random,
              "robots": list(robots), "modes": list(modes), "groups": {}}
    csv_rows = []
    for mode in modes:
        cr = mode == "recovery"
        runs_dir = out / "runs" / mode
        # ---- scenarios
        sres = []
        for sid in ids:
            cfg = sc[sid]["build"]()
            res = run_one(cfg, cr, runs_dir)
            ex = check_expectation(cfg, res)
            res["expectation"] = ex
            res["title"] = sc[sid]["title"]
            sres.append(res)
            log(f"[{mode}] {sid:22s} {'MET ' if ex['met'] else 'MISS'} "
                + ", ".join(f"{r['robot_id']}={r['final_status']}" for r in res["robots"]))
        report["groups"][f"scenarios/{mode}"] = {
            "summary": {**summarise(sres), "expectations_met": sum(1 for r in sres if r["expectation"]["met"]),
                        "scenarios": len(sres)},
            "runs": [{"run": r["session"], "title": r["title"], "met": r["expectation"]["met"],
                      "checks": r["expectation"]["checks"], "robots": r["robots"], "world": r["world"],
                      "saved_to": r.get("saved_to")} for r in sres]}
        for r in sres:
            for x in r["robots"]:
                csv_rows.append({"group": "scenarios", "mode": mode, "run": r["session"], **x})
        # ---- random missions
        for n in robots:
            rres = []
            for i in range(n_random):
                cfg = random_mission_config(n, i)
                res = run_one(cfg, cr, runs_dir)
                rres.append(res)
                log(f"[{mode}] {cfg.name:22s} " + ", ".join(f"{r['robot_id']}={r['final_status']}"
                                                            for r in res["robots"]))
            report["groups"][f"random{n}/{mode}"] = {
                "summary": summarise(rres),
                "runs": [{"run": r["session"], "description": r["description"], "robots": r["robots"],
                          "world": r["world"], "saved_to": r.get("saved_to")} for r in rres]}
            for r in rres:
                for x in r["robots"]:
                    csv_rows.append({"group": f"random{n}", "mode": mode, "run": r["session"], **x})
    (out / "summary.json").write_text(json.dumps(report, indent=1, ensure_ascii=False, default=str), encoding="utf-8")
    with (out / "robots.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=CSV_FIELDS, extrasaction="ignore")
        w.writeheader()
        w.writerows(csv_rows)
    (out / "index.html").write_text(render_html(report), encoding="utf-8")
    return report


def render_html(rep: dict) -> str:
    e = html.escape
    parts = [f"<!doctype html><meta charset='utf-8'><title>A* dashboard simulation evaluation</title>"
             "<style>body{font:14px system-ui,'Malgun Gothic',sans-serif;margin:24px;color:#1b1f24}"
             "table{border-collapse:collapse;margin:8px 0 24px}td,th{border:1px solid #ccd;padding:4px 8px;"
             "font-variant-numeric:tabular-nums}th{background:#eef1f6}.ok{color:#137333}.bad{color:#b3261e}"
             ".sim{display:inline-block;background:#b3261e;color:#fff;padding:2px 10px;border-radius:6px;"
             "font-weight:700}</style>",
             f"<p><span class='sim'>SIMULATION</span> {e(rep['label'])} · {e(rep['created'])}</p>",
             "<h1>A* Navigation 가상 주행 평가</h1>"]
    parts.append("<h2>요약</h2><table><tr><th>그룹</th><th>runs</th><th>로봇</th><th>도착</th><th>성공률</th>"
                 "<th>기대 충족</th><th>평균 오차 m</th><th>이동/계획</th><th>충돌</th><th>안전 개입</th>"
                 "<th>교착</th><th>결과 분포</th></tr>")
    for g, d in rep["groups"].items():
        s = d["summary"]
        met = f"{s['expectations_met']}/{s['scenarios']}" if "expectations_met" in s else "-"
        parts.append(f"<tr><td>{e(g)}</td><td>{s['runs']}</td><td>{s['robots']}</td><td>{s['arrived']}</td>"
                     f"<td>{s['robot_success_rate']}</td><td>{met}</td><td>{s['mean_goal_error_m']}</td>"
                     f"<td>{s['mean_travel_over_plan']}</td><td>{s['collisions']}</td>"
                     f"<td>{s['safety_interventions']}</td><td>{s['deadlocks']}</td>"
                     f"<td>{e(json.dumps(s['outcomes'], ensure_ascii=False))}</td></tr>")
    parts.append("</table>")
    for g, d in rep["groups"].items():
        parts.append(f"<h2>{e(g)}</h2><table><tr><th>run</th><th>로봇</th><th>결과</th><th>오차 m</th>"
                     "<th>계획 m</th><th>이동 m</th><th>시간 s</th><th>행동</th><th>재계획</th><th>개입</th>"
                     "<th>충돌</th><th>실패 원인</th></tr>")
        for run in d["runs"]:
            name = run["run"] + ("" if "met" not in run else (" ✔" if run["met"] else " ✘"))
            for r in run["robots"]:
                cls = "ok" if r["final_status"] == "arrived" else "bad"
                parts.append(f"<tr><td>{e(name)}</td><td>{e(r['robot_id'])}</td><td class='{cls}'>"
                             f"{e(r['final_status'])}</td><td>{r.get('goal_position_error_m')}</td>"
                             f"<td>{r.get('planned_path_length_m')}</td><td>{r.get('actual_travel_m')}</td>"
                             f"<td>{r.get('sim_time_s')}</td><td>{r.get('macro_action_count')}</td>"
                             f"<td>{r.get('replanning_count')}</td><td>{r.get('safety_intervention_count')}</td>"
                             f"<td>{r.get('collision_count')}</td><td>{e(r.get('failure_reason') or '')}</td></tr>")
        parts.append("</table>")
    return "\n".join(parts)

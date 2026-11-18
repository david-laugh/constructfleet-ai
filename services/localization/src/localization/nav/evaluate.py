"""A* vs QMIX / COMA / MAPPO under identical conditions (simulation).

Same for every method: mission (blueprint, hidden obstacles, starts, goals), env config (motion model, timing, sensor,
fusion policy, comm delay, noise, dynamic events), seeds, execution safety checker, collision validator, metrics.
Missions come from EVAL_SEEDS (never used for training or validation): every map / goal combination is unseen.

Scenarios (task 2026-11-19 extension)
    A_single       1 robot, static map, known obstacles, random goal
    B_crossing     4 robots, known map, start->goal lines of >= 2 robot pairs cross (simultaneous-motion risk)
    C_partial      4 robots, limited FOV, hidden obstacles, shared world model
    D_dynamic      goals re-assigned, obstacles added AND removed during the episode, comm delay, noise, dropouts
    E_generalize   unseen map family: field sizes never trained on (2.25 / 2.75 m), denser obstacles, more hidden ones
    demo           site-demo blueprint + hidden box (hand-placed goals)
    *_nosafety     same missions with the execution safety checker OFF: collisions here are the POLICY's own
                   (with the checker on, "0 collisions" may only mean the checker vetoed the risky actions)
MARL methods are reported per checkpoint (training seed) and as mean / std across checkpoints of one algorithm.
"""

from __future__ import annotations

import collections
import json
import time
from pathlib import Path

import numpy as np

from .controllers import make_controller
from .episode import run_episode, summarize
from .marl.env import EnvConfig, MultiRobotNavEnv
from .mission import EVAL_SEEDS, MissionConfig, demo_mission, generate_mission

_STAGE4 = {"knowledge": "shared", "max_ticks": 400, "dynamic_obstacles": (1, 2), "dynamic_remove_prob": 1.0,
           "comm_delay_ticks": 1, "loc_dropout_prob": 0.005, "obs_false_occupied": 0.002, "obs_missed_occupied": 0.02,
           "goal_change_prob": 0.5}
SCENARIOS = {
    "A_single": ({"knowledge": "blueprint_full", "max_ticks": 300},
                 {"n_robots": 1, "sizes_m": (1.5, 2.0), "n_obstacles": (0, 2), "n_hidden": (0, 0)}),
    "B_crossing": ({"knowledge": "blueprint_full", "max_ticks": 400}, {"n_robots": 4, "n_hidden": (0, 0),
                                                                        "min_crossings": 2}),
    "C_partial": ({"knowledge": "shared", "max_ticks": 400}, {"n_robots": 4, "n_hidden": (1, 2)}),
    "D_dynamic": (_STAGE4, {"n_robots": 4, "n_hidden": (1, 2)}),
    "E_generalize": ({"knowledge": "shared", "max_ticks": 400},
                     {"n_robots": 4, "sizes_m": (2.25, 2.75), "n_obstacles": (5, 8), "n_hidden": (1, 3)}),
    "demo": ({"knowledge": "shared", "max_ticks": 400}, None),
    "B_crossing_nosafety": ({"knowledge": "blueprint_full", "max_ticks": 400, "safety": False},
                            {"n_robots": 4, "n_hidden": (0, 0), "min_crossings": 2}),
    "C_partial_nosafety": ({"knowledge": "shared", "max_ticks": 400, "safety": False},
                           {"n_robots": 4, "n_hidden": (1, 2)}),
}
MISSION_FAMILY = {"B_crossing_nosafety": "B_crossing", "C_partial_nosafety": "C_partial"}  # same missions
KEYS = ("success_rate", "goal_rate", "collisions", "episodes_with_collision", "safety_interventions",
        "sim_time_s_success", "travel_m", "mean_ticks_to_goal", "replans", "shared_map_coverage",
        "observation_conflicts", "truncated", "comm_kb")


def missions_for(name: str, n: int, offset: int = 0):
    fam = MISSION_FAMILY.get(name, name)
    _, mc = SCENARIOS[fam]
    if mc is None:
        return [demo_mission()]
    cfg = MissionConfig(**mc)
    base = EVAL_SEEDS.start + 1000 * list(SCENARIOS).index(fam) + offset
    return [generate_mission(base + i, cfg) for i in range(n)]


def _method_name(mode: str, algorithm: str | None) -> str:
    return "astar" if mode == "astar" else f"marl:{algorithm}"


def evaluate(modes: list[str], checkpoints: list[str], scenarios: list[str], n: int, out: Path | None = None,
             log=print) -> dict:
    """modes: astar and/or marl. MARL checkpoints may mix algorithms; each is grouped by its own algorithm."""
    from .marl.base import read_checkpoint

    groups: dict[str, list[str]] = collections.OrderedDict()
    if "astar" in modes:
        groups["astar"] = [None]
    if "marl" in modes:
        for ck in checkpoints:
            groups.setdefault(_method_name("marl", read_checkpoint(ck)["algorithm"]), []).append(ck)
    results: dict = {"conditions": {}, "results": {}, "methods": {m: [c for c in cks if c] for m, cks in groups.items()}}
    for sc in scenarios:
        env_over, mc = SCENARIOS[sc]
        ms = missions_for(sc, n)
        results["conditions"][sc] = {"env": env_over, "mission": mc, "episodes": len(ms),
                                     "mission_ids": [m.mission_id for m in ms]}
        for method, cks in groups.items():
            per_ck = {}
            for ck in cks:
                env = MultiRobotNavEnv(EnvConfig(**env_over))
                if method == "astar":
                    ctl = make_controller("astar")
                else:
                    ctl = make_controller("marl", checkpoint=ck, env_spec=env.spec(), algorithm=method.split(":")[1])
                t = time.time()
                eps = [run_episode(env, ctl, m, seed=(m.seed or 0)) for m in ms]
                s = summarize(eps)
                s["failures"] = dict(collections.Counter(e["metrics"]["failure"] for e in eps
                                                         if e["metrics"]["failure"]))
                s["comm_kb"] = {"mean": round(float(np.mean([e["metrics"]["comm"]["bytes_est"] for e in eps])) / 1000, 1),
                                "std": round(float(np.std([e["metrics"]["comm"]["bytes_est"] for e in eps])) / 1000, 1)}
                s["per_episode"] = [e["metrics"] for e in eps]
                per_ck[ck or "astar"] = s
                log(f"{sc:20s} {method:11s} {Path(ck).parent.name if ck else '':16s} success {s['success_rate']:.2f} "
                    f"goals {s['goal_rate']:.2f} coll/ep {s['collisions']['mean']:.2f} ({time.time() - t:.0f}s)")
            results["results"].setdefault(sc, {})[method] = {"aggregate": _aggregate(list(per_ck.values())),
                                                             "runs": per_ck}
    if out:
        out.mkdir(parents=True, exist_ok=True)
        (out / "evaluation.json").write_text(json.dumps(results, indent=1, default=str), encoding="utf-8")
        (out / "evaluation.md").write_text(table(results), encoding="utf-8")
    return results


def _aggregate(summaries: list[dict]) -> dict:
    """Across checkpoints: mean / std of each run's summary value (one value per run)."""
    out = {"runs": len(summaries)}
    for k in KEYS:
        vals = []
        for s in summaries:
            v = s.get(k)
            if isinstance(v, dict):
                v = v.get("mean")
            if v is not None:
                vals.append(float(v))
        out[k] = None if not vals else {"mean": round(float(np.mean(vals)), 3), "std": round(float(np.std(vals)), 3)}
    fails = collections.Counter()
    for s in summaries:
        fails.update(s.get("failures") or {})
    out["failures_total"] = dict(fails)
    return out


def _fmt(v, nd=2):
    if v is None:
        return "-"
    return f"{v['mean']:.{nd}f} ± {v['std']:.{nd}f}" if v["std"] else f"{v['mean']:.{nd}f}"


def table(results: dict) -> str:
    rows = ["| scenario | method | runs | all-agent success | goal rate | collisions/ep | safety vetoes/ep | "
            "time to success [s] | travel [m] | coverage | comm [kB/ep] | failures (all runs) |",
            "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for sc, methods in results["results"].items():
        for method, r in methods.items():
            a = r["aggregate"]
            f = ", ".join(f"{k} {v}" for k, v in sorted(a.get("failures_total", {}).items(), key=lambda kv: -kv[1]))
            rows.append(f"| {sc} | {method} | {a['runs']} | {_fmt(a['success_rate'])} | {_fmt(a['goal_rate'])} | "
                        f"{_fmt(a['collisions'])} | {_fmt(a['safety_interventions'], 1)} | "
                        f"{_fmt(a['sim_time_s_success'], 1)} | {_fmt(a['travel_m'])} | "
                        f"{_fmt(a['shared_map_coverage'])} | {_fmt(a['comm_kb'], 0)} | {f or '-'} |")
    return "\n".join(rows) + "\n"

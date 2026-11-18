"""A* vs MARL evaluation under identical conditions (simulation).

Same for every mode: mission (blueprint, hidden obstacles, starts, goals), env config (motion model, timing, sensor,
fusion policy, comm delay, noise, dynamic events), seeds, execution safety checker, collision validator, metrics.
Missions come from EVAL_SEEDS (never used for training or validation) -> every map is unseen by the policy.

Scenarios
    S1_single        1 robot, small field, blueprint complete           (curriculum stage 1 conditions)
    S2_known         4 robots, blueprint complete                       (stage 2)
    S3_partial       4 robots, hidden obstacles, shared world model     (stage 3)
    S4_dynamic       + dynamic obstacles, goal changes, comm delay, localization dropouts, observation noise (stage 4)
    S5_dense_ood     4 robots, 5-8 obstacles, 1-3 hidden: denser than anything in training (out of distribution)
    demo             site-demo blueprint + hidden box (hand-placed goals)
MARL results are reported per checkpoint (training seed) and as mean / std across checkpoints.
"""

from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np

from .controllers import make_controller
from .episode import run_episode, summarize
from .marl.env import EnvConfig, MultiRobotNavEnv
from .mission import EVAL_SEEDS, MissionConfig, demo_mission, generate_mission

SCENARIOS = {
    "S1_single": ({"knowledge": "blueprint_full", "max_ticks": 300},
                  {"n_robots": 1, "sizes_m": (1.5, 2.0), "n_obstacles": (0, 2), "n_hidden": (0, 0)}),
    "S2_known": ({"knowledge": "blueprint_full", "max_ticks": 400}, {"n_robots": 4, "n_hidden": (0, 0)}),
    "S3_partial": ({"knowledge": "shared", "max_ticks": 400}, {"n_robots": 4, "n_hidden": (0, 2)}),
    "S4_dynamic": ({"knowledge": "shared", "max_ticks": 400, "dynamic_obstacles": (0, 2), "comm_delay_ticks": 1,
                    "loc_dropout_prob": 0.005, "obs_false_occupied": 0.002, "obs_missed_occupied": 0.02,
                    "goal_change_prob": 0.3}, {"n_robots": 4, "n_hidden": (0, 2)}),
    "S5_dense_ood": ({"knowledge": "shared", "max_ticks": 400}, {"n_robots": 4, "n_obstacles": (5, 8), "n_hidden": (1, 3)}),
    "demo": ({"knowledge": "shared", "max_ticks": 400}, None),
}
KEYS = ("success_rate", "goal_rate", "collisions", "episodes_with_collision", "safety_interventions",
        "sim_time_s_success", "travel_m", "mean_ticks_to_goal", "replans", "shared_map_coverage",
        "observation_conflicts", "truncated")


def missions_for(name: str, n: int, offset: int = 0):
    env_over, mc = SCENARIOS[name]
    if mc is None:
        return [demo_mission()]
    cfg = MissionConfig(**mc)
    base = EVAL_SEEDS.start + 1000 * list(SCENARIOS).index(name) + offset
    return [generate_mission(base + i, cfg) for i in range(n)]


def evaluate(modes: list[str], checkpoints: list[str], scenarios: list[str], n: int, out: Path | None = None,
             log=print) -> dict:
    results: dict = {"conditions": {}, "results": {}}
    for sc in scenarios:
        env_over, mc = SCENARIOS[sc]
        ms = missions_for(sc, n)
        results["conditions"][sc] = {"env": env_over, "mission": mc, "episodes": len(ms),
                                     "mission_ids": [m.mission_id for m in ms]}
        for mode in modes:
            runs = [None] if mode == "astar" else checkpoints
            per_ck = {}
            for ck in runs:
                env = MultiRobotNavEnv(EnvConfig(**env_over))
                ctl = make_controller(mode, checkpoint=ck, env_spec=env.spec() if mode == "marl" else None)
                t = time.time()
                eps = [run_episode(env, ctl, m, seed=(m.seed or 0)) for m in ms]
                s = summarize(eps)
                s["per_episode"] = [e["metrics"] for e in eps]
                per_ck[ck or "astar"] = s
                log(f"{sc:13s} {mode:5s} {Path(ck).parent.name if ck else '':12s} success {s['success_rate']:.2f} "
                    f"goals {s['goal_rate']:.2f} coll/ep {s['collisions']['mean']:.2f} ({time.time() - t:.0f}s)")
            agg = _aggregate(list(per_ck.values()))
            results["results"].setdefault(sc, {})[mode] = {"aggregate": agg, "runs": per_ck}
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
    return out


def _fmt(v, nd=2):
    if v is None:
        return "-"
    return f"{v['mean']:.{nd}f} ± {v['std']:.{nd}f}" if v["std"] else f"{v['mean']:.{nd}f}"


def table(results: dict) -> str:
    rows = ["| scenario | mode | runs | success | goals | collisions/ep | episodes w/ collision | safety vetoes/ep | "
            "time to success [s] | travel [m] | replans/ep | coverage | truncated |",
            "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for sc, modes in results["results"].items():
        for mode, r in modes.items():
            a = r["aggregate"]
            rows.append(f"| {sc} | {mode} | {a['runs']} | {_fmt(a['success_rate'])} | {_fmt(a['goal_rate'])} | "
                        f"{_fmt(a['collisions'])} | {_fmt(a['episodes_with_collision'], 1)} | "
                        f"{_fmt(a['safety_interventions'], 1)} | {_fmt(a['sim_time_s_success'], 1)} | "
                        f"{_fmt(a['travel_m'])} | {_fmt(a['replans'], 1)} | {_fmt(a['shared_map_coverage'])} | "
                        f"{_fmt(a['truncated'], 1)} |")
    return "\n".join(rows) + "\n"

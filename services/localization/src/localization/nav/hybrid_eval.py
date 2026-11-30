"""A* only vs MAPPO only vs MAPPO + A* supervisor (hybrid), SAME missions / env / seeds / safety, per-robot metrics.

Fixes the 12-01 evaluation defect: a robot's goal success is read from env.metrics()["robots_detail"][rid]["arrived"]
(never inferred from travel distance); a robot that did not arrive is a failure with a reason, and its (short)
travel is never reported as efficient. Efficiency is computed on successful robots only.

Per robot: goal_success, completion_time_s, path_length_m, reference_length_m (A* on the robot's first view of the
shared map, from the start pose), efficiency, max_xte_m (trajectory vs that reference), stagnation events by cause
(arrived / pose_lost / no_path / safety_wait / yield / policy_stall, classified per tick), recoveries (hybrid),
collisions, safety vetoes, pose_valid_ratio, failure_reason.

Scenarios are generic (no hopper / robot id / coordinates baked into the controllers); `detour_behind` is the
12-01 real scene used as a regression case. PC SIMULATION ONLY.
"""

from __future__ import annotations

import collections
import json
import math
import random
import time
from pathlib import Path

import numpy as np

from .astar import plan_on_grid
from .controllers import AStarNavigationController, make_controller
from .marl.env import EnvConfig, MultiRobotNavEnv
from .mission import EVAL_SEEDS, Mission, MissionConfig, generate_mission
from .path_supervisor import ReferencePath
from .world_model import planning_view

SVC = Path(__file__).resolve().parents[3]
CKPTS = [f"data/outputs/nav/marl/mappo-train.v2_mappo_seed{i}/final.pt" for i in range(3)]


# ================================================================================================ missions
def _bp(mid, w, h, obstacles, starts):
    return {"schema_version": "site-blueprint.v1", "blueprint_id": f"{mid}@v1", "map_id": mid, "map_version": 1,
            "timestamp": "2026-12-01T00:00:00.000Z",
            "coordinate_frame": {"frame_id": "map", "origin": "bottom_left", "x_axis": "right", "y_axis": "up",
                                 "units": "m"},
            "width_m": w, "height_m": h, "zones": [], "materials": [], "obstacles": obstacles,
            "robot_starts": [{"robot_id": r, "x_m": s[0], "y_m": s[1], "heading_rad": s[2]} for r, s in starts.items()]}


def _rect(oid, cx, cy, w, h, kind="static"):
    return {"obstacle_id": oid, "kind": kind, "shape": {"type": "rect", "cx_m": cx, "cy_m": cy, "width_m": w,
                                                        "height_m": h, "yaw_rad": 0.0}}


def _jit(rng, s, m=0.04, deg=5.0):
    return (s[0] + rng.uniform(-m, m), s[1] + rng.uniform(-m, m), s[2] + math.radians(rng.uniform(-deg, deg)))


def m_detour_behind(i: int) -> Mission:
    """12-01 real scene: robot 1 near its goal in front of two posts, robot 2 must pass behind robot 1."""
    rng = random.Random(1000 + i)
    starts = {"mechdog-01": _jit(rng, (0.78, 1.12, math.radians(-79.5))),
              "mechdog-02": _jit(rng, (0.472, 0.902, math.radians(-102.4)))}
    obs = [_rect(f"post-{k}", x, 0.24, 0.05, 0.20, "hopper_box") for k, x in (("a", 1.056), ("b", 0.676))]
    goals = {"mechdog-01": (0.866, 0.79), "mechdog-02": (0.866, 1.39)}
    return Mission(f"detour_behind-{i:02d}", i, _bp("detour_behind", 1.2, 1.8, obs, starts), {}, starts,
                   {r: {"x_m": g[0], "y_m": g[1], "kind": "goal", "zone_id": r} for r, g in goals.items()},
                   {"status": "ok"})


def m_narrow_swap(i: int) -> Mission:
    """Head-on through one 0.5 m gap in a wall across the field (both robots need the same passage)."""
    rng = random.Random(2000 + i)
    starts = {"mechdog-01": _jit(rng, (0.6, 0.45, math.pi / 2)), "mechdog-02": _jit(rng, (0.6, 1.35, -math.pi / 2))}
    gap = 0.50
    wl = (1.2 - gap) / 2
    obs = [_rect("wall-l", wl / 2, 0.9, wl, 0.08), _rect("wall-r", 1.2 - wl / 2, 0.9, wl, 0.08)]
    goals = {"mechdog-01": (0.6 + rng.uniform(-0.1, 0.1), 1.45), "mechdog-02": (0.6 + rng.uniform(-0.1, 0.1), 0.35)}
    return Mission(f"narrow_swap-{i:02d}", i, _bp("narrow_swap", 1.2, 1.8, obs, starts), {}, starts,
                   {r: {"x_m": g[0], "y_m": g[1], "kind": "goal", "zone_id": r} for r, g in goals.items()},
                   {"status": "ok"})


def m_hidden_on_path(i: int) -> Mission:
    """A box NOT in the blueprint (truth only) between robot 2 and its goal; robot 1 starts facing it and sees it
    first -> the shared world model is the only way robot 2 can know it before reaching it."""
    rng = random.Random(3000 + i)
    # robot 2 starts facing the side wall (the box is outside its view); robot 1 faces the box from the side
    starts = {"mechdog-01": _jit(rng, (0.28, 1.05, 0.0)), "mechdog-02": _jit(rng, (0.85, 0.30, 0.0), deg=3.0)}
    goals = {"mechdog-01": (0.30, 1.45), "mechdog-02": (0.85, 1.45)}   # >= 0.32 m from walls (MissionConfig.goal_clearance_m)
    hidden = {"hidden-1": {"type": "rect", "cx_m": 0.80 + rng.uniform(-0.04, 0.04), "cy_m": 1.05, "width_m": 0.40,
                           "height_m": 0.16, "yaw_rad": 0.0}}
    return Mission(f"hidden_on_path-{i:02d}", i, _bp("hidden_on_path", 1.2, 1.8, [], starts), hidden, starts,
                   {r: {"x_m": g[0], "y_m": g[1], "kind": "goal", "zone_id": r} for r, g in goals.items()},
                   {"status": "ok"})


def _gen(cfg):
    return lambda i: generate_mission(EVAL_SEEDS.start + 500 + i, cfg)


SCENARIOS = {
    # name: (mission builder, env overrides)
    "far_goals": (_gen(MissionConfig(n_robots=2, n_hidden=(0, 0))), {"knowledge": "blueprint_full"}),
    "crossing": (_gen(MissionConfig(n_robots=2, n_hidden=(0, 0), min_crossings=1)), {"knowledge": "blueprint_full"}),
    "detour_behind": (m_detour_behind, {"knowledge": "blueprint_full"}),
    "narrow_swap": (m_narrow_swap, {"knowledge": "blueprint_full"}),
    "hidden_on_path": (m_hidden_on_path, {"knowledge": "shared"}),
    "new_obstacles": (_gen(MissionConfig(n_robots=2, n_hidden=(1, 2))), {"knowledge": "shared",
                                                                          "dynamic_obstacles": (1, 1)}),
    "pose_loss": (m_detour_behind, {"knowledge": "blueprint_full", "loc_dropout_prob": 0.02}),
    "comm_delay": (_gen(MissionConfig(n_robots=2, n_hidden=(0, 0), min_crossings=1)),
                   {"knowledge": "blueprint_full", "comm_delay_ticks": 3}),
    "four_robots": (_gen(MissionConfig(n_robots=4, n_hidden=(0, 0), min_crossings=2)), {"knowledge": "blueprint_full"}),
    # 12-01 P0 extra delay conditions (one tick = 0.5 s)
    "comm_delay_0.5s": (_gen(MissionConfig(n_robots=2, n_hidden=(0, 0), min_crossings=1)),
                        {"knowledge": "blueprint_full", "comm_delay_ticks": 1}),
    "comm_delay_2s": (_gen(MissionConfig(n_robots=2, n_hidden=(0, 0), min_crossings=1)),
                      {"knowledge": "blueprint_full", "comm_delay_ticks": 4}),
    "comm_delay_3s_4robots": (_gen(MissionConfig(n_robots=4, n_hidden=(0, 0), min_crossings=2)),
                              {"knowledge": "blueprint_full", "comm_delay_ticks": 6}),
}
CORE = ("far_goals", "crossing", "detour_behind", "narrow_swap", "hidden_on_path", "new_obstacles", "pose_loss",
        "comm_delay", "four_robots")


# ================================================================================================ episode
def run_detailed(env: MultiRobotNavEnv, ctl, mission: Mission, seed: int, stall_window_s: float = 6.0,
                 stall_progress_m: float = 0.05, yield_radius_m: float = 0.40) -> dict:
    """run_episode with a per-tick record per robot (truth pose for metrics only, loc status, veto, action)."""
    obs, info = env.reset(seed=seed, options={"mission": mission})
    ctl.reset(env)
    refs, ticks = {}, collections.defaultdict(list)
    for rid in env.agents:          # reference = A* on the robot's FIRST view of the shared map, from its start
        v = env.agent_view(rid)
        a = AStarNavigationController()
        a.reset(env)
        p = a._plan(rid, v, "initial")
        refs[rid] = ReferencePath(rid, tuple(v.goal), [tuple(w) for w in p.waypoints] if p.ok else [], None, 0.0,
                                  valid=bool(p.ok), reason=p.error_code)
    while True:
        need = [r for r in env.possible_agents if info[r]["needs_decision"]]
        views = {r: env.agent_view(r) for r in need}
        dec = ctl.decide(views) if need else {}
        obs, rew, term, trunc, info = env.step({r: d.action for r, d in dec.items()})
        ctl.feedback(env.last_decisions)
        for rid in env.agents:
            r = env.robots[rid]
            d = env.last_decisions.get(rid)
            ticks[rid].append({"t": env.t, "xy": tuple(r.pose[:2]), "loc": r.loc_status, "arrived": r.arrived,
                               "veto": bool(d and d["safety"] and not d["safety"]["ok"]),
                               "mode": (dec[rid].meta.get("hybrid") if rid in dec else None),
                               "mates": [tuple(env.robots[o].pose[:2]) for o in env.agents
                                         if o != rid and not env.robots[o].arrived]})
        if any(term.values()) or any(trunc.values()):
            break
    m = env.metrics()
    m.update(controller_stats=ctl.stats(), truncated=bool(any(trunc.values())))
    per = {}
    hyb = (ctl.stats().get("hybrid") or {}).get("robots", {})
    dt = env.cfg.dt_s
    for rid in env.agents:
        r = env.robots[rid]
        det = m["robots_detail"][rid]
        ref = refs[rid]
        tk = ticks[rid]
        xte = max((ref.project(x["xy"])[0] for x in tk if not x["arrived"]), default=0.0) if ref.valid else None
        # stagnation events: windows of stall_window_s with < stall_progress_m net movement, not arrived
        n = max(2, int(stall_window_s / dt))
        events, cur = collections.Counter(), None
        for k in range(n, len(tk)):
            a, b = tk[k - n], tk[k]
            stalled = not b["arrived"] and math.dist(a["xy"], b["xy"]) < stall_progress_m
            if not stalled:
                cur = None
                continue
            win = tk[k - n:k + 1]
            if any(x["loc"] not in ("localized", "degraded") for x in win):
                c = "pose_lost"
            elif not ref.valid:
                c = "no_path"
            elif any(math.dist(m_, b["xy"]) < yield_radius_m for m_ in b["mates"]):
                c = "yield"
            elif sum(x["veto"] for x in win) >= 2:
                c = "safety_wait"
            else:
                c = "policy_stall"
            if c != cur:
                events[c] += 1
                cur = c
        arrived = bool(det["arrived"])
        travel = det["travel_m"]
        rec = (hyb.get(rid) or {}).get("recoveries", 0)
        if arrived:
            fail = None
        elif det["collisions"]:
            fail = "collided"
        elif (hyb.get(rid) or {}).get("terminal"):
            fail = f"supervisor: {hyb[rid]['terminal']}"
        elif tk and tk[-1]["loc"] not in ("localized", "degraded"):
            fail = "pose_lost"
        elif det["moved_last_60_ticks_m"] < 0.02:
            fail = "stuck_or_idle"
        elif (det.get("remaining_geo_m") or 9) < 0.5:
            fail = "timeout_near_goal"
        else:
            fail = "timeout_far"
        per[rid] = {"goal_success": arrived, "completion_time_s": None if not arrived else round(r.arrive_tick * dt, 1),
                    "path_length_m": travel, "reference_length_m": round(ref.length_m, 3) if ref.valid else None,
                    "efficiency": (round(min(1.0, max(ref.length_m - env.cfg.goal_tolerance_m, 0.0) / travel), 3)
                                   if arrived and ref.valid and travel > 1e-6 else None),
                    "max_xte_m": None if xte is None else round(xte, 3), "stagnation": dict(events),
                    "policy_stalls": events.get("policy_stall", 0), "recoveries": rec,
                    "success_after_recovery": arrived and rec > 0, "collisions": det["collisions"],
                    "safety_vetoes": det["interventions"],
                    "pose_valid_ratio": round(sum(x["loc"] in ("localized", "degraded") for x in tk) / max(1, len(tk)), 3),
                    "failure_reason": fail, "remaining_geo_m": det.get("remaining_geo_m")}
    return {"metrics": m, "robots": per}


# ================================================================================================ aggregation
def aggregate(eps: list[dict]) -> dict:
    rows = [r for e in eps for r in e["robots"].values()]
    ok = [r for r in rows if r["goal_success"]]

    def ms(vals):
        vals = [v for v in vals if v is not None]
        return None if not vals else {"mean": round(float(np.mean(vals)), 3), "std": round(float(np.std(vals)), 3),
                                      "n": len(vals)}
    by_robot = collections.defaultdict(list)
    for e in eps:
        for rid, r in e["robots"].items():
            by_robot[rid].append(r)
    return {
        "episodes": len(eps), "robot_runs": len(rows),
        "mission_success_rate": round(sum(e["metrics"]["success"] for e in eps) / max(1, len(eps)), 3),
        "robot_success_rate": round(len(ok) / max(1, len(rows)), 3),
        "per_robot_success_rate": {rid: round(sum(r["goal_success"] for r in v) / len(v), 3)
                                   for rid, v in sorted(by_robot.items())},
        "success_after_recovery": sum(r["success_after_recovery"] for r in rows),
        "success_without_recovery": sum(r["goal_success"] and not r["recoveries"] for r in rows),
        "efficiency_success": ms([r["efficiency"] for r in ok]),
        "path_length_success_m": ms([r["path_length_m"] for r in ok]),
        "completion_time_s": ms([r["completion_time_s"] for r in ok]),
        "max_xte_m": ms([r["max_xte_m"] for r in rows]),
        "policy_stalls_per_robot": ms([r["policy_stalls"] for r in rows]),
        "stagnation_events": dict(sum((collections.Counter(r["stagnation"]) for r in rows), collections.Counter())),
        "recoveries_per_robot": ms([r["recoveries"] for r in rows]),
        "collisions": sum(r["collisions"] for r in rows),
        "episodes_with_collision": sum(1 for e in eps if e["metrics"]["collisions"]),
        "safety_vetoes_per_robot": ms([r["safety_vetoes"] for r in rows]),
        "pose_valid_ratio": ms([r["pose_valid_ratio"] for r in rows]),
        "failures": dict(collections.Counter(r["failure_reason"] for r in rows if r["failure_reason"])),
    }


def evaluate(scenarios: list[str], n: int, methods: list[str], out: Path | None = None, max_ticks: int = 400,
             log=print) -> dict:
    res = {"label": "PC SIMULATION ONLY: simulated poses / sensors / truth; no robot moved", "n": n, "results": {}}
    for sc in scenarios:
        build, over = SCENARIOS[sc]
        missions = [build(i) for i in range(n)]
        for meth in methods:
            env = MultiRobotNavEnv(EnvConfig(**{"max_ticks": max_ticks, **over}))
            if meth == "astar":
                ctl = make_controller("astar")
            else:
                kind, k = meth.split(":")
                ctl = make_controller("marl" if kind == "mappo" else "hybrid", checkpoint=str(SVC / CKPTS[int(k)]),
                                      env_spec=env.spec(), algorithm="mappo")
            t0 = time.time()
            eps = [run_detailed(env, ctl, m, seed=m.seed or i) for i, m in enumerate(missions)]
            agg = aggregate(eps)
            agg["wall_s"] = round(time.time() - t0, 1)
            res["results"].setdefault(sc, {})[meth] = {"aggregate": agg,
                                                       "episodes": [{"mission": m.mission_id, **e["metrics"],
                                                                     "robots": e["robots"]}
                                                                    for m, e in zip(missions, eps)]}
            log(f"{sc:15s} {meth:9s} robot-succ {agg['robot_success_rate']:.2f} mission-succ "
                f"{agg['mission_success_rate']:.2f} eff {(agg['efficiency_success'] or {}).get('mean')} stalls "
                f"{(agg['policy_stalls_per_robot'] or {}).get('mean')} rec {(agg['recoveries_per_robot'] or {}).get('mean')} "
                f"coll {agg['collisions']} fail {agg['failures']} ({agg['wall_s']}s)")
            if out:
                out.mkdir(parents=True, exist_ok=True)
                (out / "hybrid_eval.json").write_text(json.dumps(res, indent=1, default=str), encoding="utf-8")
    if out:
        (out / "hybrid_eval.md").write_text(table(res), encoding="utf-8")
    return res


def table(res: dict) -> str:
    lines = ["| scenario | method | robot success | mission success | per robot | eff (succ) | max XTE m | "
             "policy stalls/robot | recoveries/robot | collisions | failures |", "|" + "---|" * 11]
    for sc, ms_ in res["results"].items():
        for meth, d in ms_.items():
            a = d["aggregate"]
            f = lambda x: "-" if x is None else x["mean"]  # noqa: E731
            lines.append(f"| {sc} | {meth} | {a['robot_success_rate']:.2f} | {a['mission_success_rate']:.2f} | "
                         f"{a['per_robot_success_rate']} | {f(a['efficiency_success'])} | {f(a['max_xte_m'])} | "
                         f"{f(a['policy_stalls_per_robot'])} | {f(a['recoveries_per_robot'])} | {a['collisions']} | "
                         f"{a['failures']} |")
    return "\n".join(lines) + "\n"


def main(argv=None) -> int:
    import argparse
    ap = argparse.ArgumentParser(prog="python -m localization.nav.hybrid_eval")
    ap.add_argument("--scenarios", default=",".join(CORE))
    ap.add_argument("--methods", default="astar,mappo:0,mappo:1,mappo:2,hybrid:0,hybrid:1,hybrid:2")
    ap.add_argument("--n", type=int, default=30)
    ap.add_argument("--max-ticks", type=int, default=400)
    ap.add_argument("--out", default=str(SVC / "data" / "outputs" / "nav" / "hybrid_eval"))
    a = ap.parse_args(argv)
    evaluate(a.scenarios.split(","), a.n, a.methods.split(","), Path(a.out), a.max_ticks)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

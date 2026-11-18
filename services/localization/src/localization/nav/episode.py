"""One episode runner for every navigation mode (same env, same safety layer, same metrics).

    views (no ground truth) -> controller.decide -> env.step (safety veto, motion, true contacts) -> feedback
The episode record (trajectories, per-decision actions, safety vetoes) feeds the visualisation. Everything is
SIMULATED: a successful episode is not a real MechDog result.
"""

from __future__ import annotations

import time

import numpy as np


def run_episode(env, controller, mission, seed: int = 0, record: bool = False, frame_every: int = 10) -> dict:
    obs, info = env.reset(seed=seed, options={"mission": mission})
    controller.reset(env)
    ret, frames, decisions = 0.0, [], []
    last_frame = -10
    t0 = time.perf_counter()
    while True:
        need = [r for r in env.possible_agents if info[r]["needs_decision"]]
        views = {r: env.agent_view(r) for r in need}
        dec = controller.decide(views) if need else {}
        obs, rew, term, trunc, info = env.step({r: d.action for r, d in dec.items()})
        controller.feedback(env.last_decisions)
        ret += env.team_reward
        if record:
            vetoed_now = {rid for rid, d in env.last_decisions.items() if d["safety"] and not d["safety"]["ok"]}
            for rid, d in env.last_decisions.items():
                decisions.append({"tick": env.tick - 1, "robot_id": rid, "action": d["name"], "requested":
                                  env.cfg.motion.names[d["requested"]], "safety": d["safety"],
                                  "meta": dec[rid].meta if rid in dec else {}})
            if env.tick % frame_every == 0 or (vetoed_now and env.tick - last_frame >= 3) or any(term.values())                     or any(trunc.values()):
                frames.append(snapshot(env, controller))
                last_frame = env.tick
        if any(term.values()) or any(trunc.values()):
            break
    m = env.metrics()
    m.update(mode=controller.mode, team_return=round(ret, 3), wall_s=round(time.perf_counter() - t0, 3),
             truncated=bool(any(trunc.values())), **controller.stats())
    if controller.fallback_from:
        m["fallback_from"] = controller.fallback_from
    out = {"metrics": m}
    if record:
        out.update(frames=frames, decisions=decisions,
                   trajectories={r: env.robots[r].trajectory for r in env.agents},
                   collisions={r: env.robots[r].collisions for r in env.agents},
                   goals={r: env.robots[r].goal for r in env.agents}, controller=controller.describe())
    return out


def snapshot(env, controller) -> dict:
    """Frame for the viewer. Contains ground truth on purpose (simulator display), never fed to a policy."""
    paths = {}
    if controller.mode == "astar":
        for rid, st in getattr(controller, "r", {}).items():
            p = st.get("plan")
            if p is not None and p.ok:
                paths[rid] = [tuple(w) for w in p.waypoints]
    return {"tick": env.tick, "t": env.t, "truth": env.truth.occupied.copy(), "shared": env.world.state.copy(),
            "robots": {r: {"pose": env.robots[r].pose, "goal": env.robots[r].goal, "arrived": env.robots[r].arrived,
                           "action": None if env.robots[r].ex is None else env.robots[r].ex.spec.name,
                           "collided": bool(env.robots[r].collisions and env.robots[r].collisions[-1][0] == env.tick),
                           "vetoed": bool((env.last_decisions.get(r) or {}).get("safety") and
                                          not env.last_decisions[r]["safety"]["ok"]),
                           "proposed": (lambda d: None if d is None else env.cfg.motion.names[d["requested"]])(
                               env.last_decisions.get(r)),
                           "local": env.robots[r].local.state.copy(), "loc": env.robots[r].loc_status}
                       for r in env.agents},
            "paths": paths, "trails": {r: [p[1:3] for p in env.robots[r].trajectory] for r in env.agents}}


def summarize(results: list[dict]) -> dict:
    ms = [r["metrics"] if "metrics" in r else r for r in results]
    if not ms:
        return {}

    def mean_std(key, only=None):
        vals = [m[key] for m in ms if m.get(key) is not None and (only is None or only(m))]
        return None if not vals else {"mean": round(float(np.mean(vals)), 3), "std": round(float(np.std(vals)), 3)}

    succ = [m for m in ms if m["success"]]
    return {
        "episodes": len(ms), "success_rate": round(len(succ) / len(ms), 3),
        "goal_rate": round(sum(m["goals_reached"] for m in ms) / max(1, sum(m["robots"] for m in ms)), 3),
        "collisions": mean_std("collisions"), "episodes_with_collision": sum(1 for m in ms if m["collisions"]),
        "safety_interventions": mean_std("safety_interventions"),
        "sim_time_s_success": mean_std("sim_time_s", lambda m: m["success"]),
        "travel_m": mean_std("travel_m"), "mean_ticks_to_goal": mean_std("mean_ticks_to_goal"),
        "replans": mean_std("replans"), "waits": mean_std("waits"),
        "shared_map_coverage": mean_std("shared_map_coverage"),
        "observation_conflicts": mean_std("observation_conflicts"), "team_return": mean_std("team_return"),
        "truncated": sum(1 for m in ms if m.get("truncated")), "unsolvable": sum(1 for m in ms if m.get("unsolvable")),
    }

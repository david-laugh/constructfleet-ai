"""Phase 2 evaluation in simulation: run the exploration controller in simulated rooms and score the result against
the ground truth. Nothing here touches a real robot.

    python -m localization.explore.evaluate [--worlds a,b] [--seeds 5] [--out <dir>]

Metrics per run:
    end state / reason, iterations, simulated time, travelled distance, collisions, firmware safety stops,
    minimum true clearance between the robot centre and a wall,
    coverage      = observed-free cells / free cells connected to the start (ground truth)
    false free    = cells mapped FREE that are walls (ground truth, tolerance one cell)
    wall recall   = wall cells mapped OCCUPIED within one cell / wall cells inside the observed area
    unreachable leak = cells mapped FREE inside regions the robot cannot reach AND cannot see (closed boxes)
    pose error    = estimate vs truth at the end (simulated SLAM drift + corrections)
    revisit consistency = cells whose class flipped between FREE and OCCUPIED after first being decided
"""

from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np

from .config import ExploreConfig
from .controller import TERMINAL, ExplorationController
from .frontier import dilate
from .sim import SimParams, SimPoseParams, SimPoseSource, SimRobotAdapter, truth_free_reachable, worlds


def run(world_name: str, seed: int = 0, cfg: ExploreConfig | None = None, sim: SimParams | None = None,
        posep: SimPoseParams | None = None, allow_init=True, keep=False) -> dict:
    cfg = cfg or ExploreConfig(allow_lost_recovery_turn=True)
    world = worlds()[world_name]
    robot = SimRobotAdapter(world, cfg, sim or SimParams(seed=seed))
    pose = SimPoseSource(robot, posep or SimPoseParams(seed=seed))
    c = ExplorationController(robot, pose, cfg)
    c.do_arm()
    c.arm.allow_init_steps = allow_init
    c.do_start()
    decided = None
    flips = 0
    while c.tick() not in TERMINAL:
        cl = c.map.classes()
        if decided is None:
            decided = np.zeros(cl.shape, np.uint8)
        flips += int((((decided == 1) & (cl == 2)) | ((decided == 2) & (cl == 1))).sum())
        decided = np.where(cl > 0, cl, decided)
    m = metrics(c, robot, pose, world, cfg)
    m.update(world=world_name, seed=seed, class_flips=flips)
    if keep:
        m["_controller"] = c
    return m


def metrics(c, robot, pose, world, cfg) -> dict:
    reach, free_conn, wall = truth_free_reachable(world, cfg)
    cl = c.map.classes()
    wall_tol = dilate(wall, 1.0)
    observed_free = cl == 1
    coverage = float((observed_free & free_conn).sum() / max(1, free_conn.sum()))
    false_free = int((observed_free & wall).sum())
    occ = cl == 2
    seen_area = dilate(cl > 0, 1.0)
    wall_seen = wall & seen_area
    wall_recall = float((dilate(occ, 1.0) & wall_seen).sum() / max(1, wall_seen.sum()))
    occ_precision = float((occ & wall_tol).sum() / max(1, occ.sum()))
    leak = int((observed_free & ~free_conn & ~wall_tol).sum())
    tx, ty, th = robot.true
    last = c.traj[-1] if c.traj else None
    pos_err = math.hypot(last["x"] - tx, last["y"] - ty) if last else None
    return {"end_state": c.state, "result": c.result, "iterations": c.i, "sim_time_s": round(robot.t, 1),
            "travel_m": round(robot.travel_m, 3), "collisions": robot.collisions, "safety_stops": robot.safety_stops,
            "min_true_clearance_m": round(robot.min_clearance, 3), "coverage": round(coverage, 3),
            "false_free_cells": false_free, "wall_recall": round(wall_recall, 3), "occupied_precision": round(occ_precision, 3),
            "unreachable_free_leak_cells": leak, "end_pose_error_m": None if pos_err is None else round(pos_err, 3),
            "pose_events": [e["event"] for e in pose.events], "map_rebuilds": c.map.rebuilds,
            "blacklisted_goals": len(c.blacklist), "goals_reached": len(c.visited_goals),
            "commands": sum(1 for r in c.log if r.command and r.command.get("kind") in ("turn", "forward")),
            "blocked_reasons": sorted({x for r in c.log for x in r.reasons})[:12]}


def summarise(rows: list[dict]) -> dict:
    out = {}
    for w in sorted({r["world"] for r in rows}):
        rs = [r for r in rows if r["world"] == w]
        out[w] = {"runs": len(rs), "end_states": {s: sum(r["end_state"] == s for r in rs) for s in sorted({r["end_state"] for r in rs})},
                  "collisions": sum(r["collisions"] for r in rs), "safety_stops": sum(r["safety_stops"] for r in rs),
                  "coverage_median": float(np.median([r["coverage"] for r in rs])),
                  "coverage_min": float(min(r["coverage"] for r in rs)),
                  "false_free_max": max(r["false_free_cells"] for r in rs),
                  "wall_recall_median": float(np.median([r["wall_recall"] for r in rs])),
                  "occupied_precision_median": float(np.median([r["occupied_precision"] for r in rs])),
                  "leak_max": max(r["unreachable_free_leak_cells"] for r in rs),
                  "min_clearance_m": min(r["min_true_clearance_m"] for r in rs),
                  "sim_time_median_s": float(np.median([r["sim_time_s"] for r in rs])),
                  "class_flips_median": float(np.median([r["class_flips"] for r in rs])),
                  "map_rebuilds_total": sum(r["map_rebuilds"] for r in rs)}
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--worlds", default=",".join(worlds()))
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    rows = []
    t0 = time.time()
    for w in a.worlds.split(","):
        for s in range(a.seeds):
            r = run(w, s)
            rows.append(r)
            print(f"{w:20s} seed {s}: {r['end_state']:20s} cov {r['coverage']:.2f} coll {r['collisions']} "
                  f"ff {r['false_free_cells']} leak {r['unreachable_free_leak_cells']} it {r['iterations']} "
                  f"t {r['sim_time_s']}s  {(r['result'] or {}).get('reason', '')}", flush=True)
    summ = summarise(rows)
    print(json.dumps(summ, indent=1))
    if a.out:
        out = Path(a.out)
        out.mkdir(parents=True, exist_ok=True)
        (out / "runs.json").write_text(json.dumps(rows, indent=1, default=str), encoding="utf-8")
        (out / "summary.json").write_text(json.dumps({"summary": summ, "config": ExploreConfig().to_dict(),
                                                      "wall_time_s": round(time.time() - t0, 1),
                                                      "note": "SIMULATION ONLY - not a real-robot result"},
                                                     indent=1, default=str), encoding="utf-8")


if __name__ == "__main__":
    main()

"""Scenarios A-D of the 2026-11-18 Part B task (shared world model + A*). Used by the CLI and by the tests.

    A  single-robot A* on the blueprint grid with a known obstacle (dog1 start spot -> zone C)
    B  4 robots, seeded random placement, one observation each, fusion, local vs shared map
    C  dog2 plans through unobserved floor; dog1 sees an obstacle there (dog2 cannot); the shared map update reaches
       dog2 over the bus; dog2's path is blocked -> A* re-plan around it
    D  dog3 and dog4 disagree about the same cells within the conflict window -> CONFLICT (blocking, provenance kept),
       later resolved by repeated free observations

Every pose is SIMULATED; the true world exists only inside the simulator. Nothing here drives a robot.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

from .grid import DynamicObstacle, NavGrid, parse_blueprint_shape
from .blueprint import parse_blueprint
from .multisim import MultiRobotSim, place_robots, validate_placement
from .observation import CONFLICT, UNKNOWN, ObservationNoise

SVC = Path(__file__).resolve().parents[3]
DEMO_BLUEPRINT = SVC / "config" / "blueprints" / "site-demo.v1.json"

# obstacle NOT in the blueprint (e.g. a box left in the earthwork area): exists only in the simulated truth
BOX = {"type": "rect", "cx_m": 1.5, "cy_m": 1.4, "width_m": 0.2, "height_m": 0.2}
PHANTOM = {"type": "circle", "cx_m": 1.05, "cy_m": 1.72, "radius_m": 0.06}

C_POSES = {  # scenario C (scripted so the story is guaranteed; validated like random poses)
    "mechdog-01": (1.0, 0.85, math.atan2(1.4 - 0.85, 1.5 - 1.0)),  # looks at the box
    "mechdog-02": (0.35, 1.35, math.pi),  # looks west, away from the box
    "mechdog-03": (0.45, 2.55, -math.pi / 2),  # looks south at mat-A (blueprint object)
    "mechdog-04": (2.45, 0.85, math.pi / 2),  # looks north at pillar-1 (blueprint obstacle)
}
C_GOAL = (2.3, 1.35)
D_POSES = {"mechdog-03": (0.55, 1.72, 0.0), "mechdog-04": (1.65, 1.72, math.pi),
           "mechdog-01": (0.6, 0.25, math.pi / 2), "mechdog-02": (2.4, 0.25, math.pi / 2)}


def demo_blueprint() -> dict:
    return json.loads(DEMO_BLUEPRINT.read_text(encoding="utf-8"))


def _cells_hit(path_wps, mask: np.ndarray, grid: NavGrid) -> int:
    """Count samples of the polyline that fall on `mask` (path validity against a truth layer)."""
    n = 0
    for i in range(len(path_wps) - 1):
        a, b = path_wps[i], path_wps[i + 1]
        k = int(math.ceil(math.dist(a, b) / (grid.cfg.resolution_m / 8))) + 1
        for t in np.linspace(0, 1, k):
            c = grid.world_to_cell(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            n += int(c is not None and mask[c])
    return n


def truth_check(sim: MultiRobotSim, wps) -> dict:
    """Score a plan against the TRUE world (simulator-side only): does the robot centre enter a non-traversable cell
    of the truth grid (obstacle + robot-size inflation)?"""
    tg = sim.truth.planning_grid()
    hits = _cells_hit(wps, ~tg.traversable(), tg)
    return {"truth_collision_samples": hits, "collision_free_in_truth": hits == 0}


# ============================================================================================ A
def scenario_a(bp: dict | None = None) -> dict:
    bp = bp or demo_blueprint()
    g = NavGrid(parse_blueprint(bp))
    start, goal = (0.6, 0.2, math.pi / 2), (2.4, 2.55)
    plain = g.plan(start[:2], goal, start_yaw=start[2])
    g.update_obstacles([DynamicObstacle("box-1", parse_blueprint_shape(BOX), "operator", 0.0, None)], "operator")
    with_box = g.plan(start[:2], goal, start_yaw=start[2])
    bad = ~g.traversable()
    return {"start": start, "goal": goal, "grid": g, "plan_blueprint_only": plain, "plan_with_box": with_box,
            "with_box_hits_blocked": _cells_hit(with_box.waypoints, bad, g),
            "plain_hits_box_now": _cells_hit(plain.waypoints, bad, g)}


# ============================================================================================ B
def scenario_b(seed: int = 7, bp: dict | None = None, sim: MultiRobotSim | None = None) -> dict:
    sim = sim or MultiRobotSim(bp or demo_blueprint(), {"box-1": parse_blueprint_shape(BOX)})
    poses = place_robots(sim.truth, seed=seed)
    problems = validate_placement(sim.truth, poses)
    sim.place(poses)
    sim.capture("1. placement", f"4 virtual robots, random placement seed={seed} (simulated poses)",
                panels=("truth",))
    sim.advance(0.5)
    obs = sim.observe()
    sim.capture("2. observation + sharing", "each robot sees only its 32.4 deg / 1.2 m wedge; observations sent as "
                "local-observation.v1 on dogistics/robots/<id>/nav/observation")
    w = sim.world
    shared_known = w.state != UNKNOWN
    per_robot = {}
    for rid, r in sim.robots.items():
        own_known = r.local.state != UNKNOWN
        per_robot[rid] = {"alias": r.alias, "pose": poses[rid], "local_counts": r.local.counts(),
                          "visible_obstacles": r.visible_obstacles,
                          "cells_known_only_via_shared": int((shared_known & ~own_known & ~w.base.static).sum()),
                          "observation_id": obs[rid]["observation_id"]}
    return {"sim": sim, "seed": seed, "poses": poses, "placement_problems": problems, "per_robot": per_robot,
            "shared_counts": w.counts(), "shared_map_version": w.shared_map_version,
            "messages_on_bus": len(sim.br.messages("dogistics/robots/+/nav/observation")),
            "world_counters": dict(w.counters)}


# ============================================================================================ C
def scenario_c(bp: dict | None = None) -> dict:
    sim = MultiRobotSim(bp or demo_blueprint(), {"box-1": parse_blueprint_shape(BOX)})
    problems = validate_placement(sim.truth, C_POSES)
    sim.place(C_POSES)
    sim.capture("C1. placement", "dog1 faces the box, dog2 faces west (cannot see it)", panels=("truth",))
    sim.advance(0.5)
    sim.observe(["mechdog-02", "mechdog-03", "mechdog-04"])  # dog1 not yet
    d2 = sim.robots["mechdog-02"]
    before = d2.plan_to(C_GOAL, request_id="sim-c-1")
    v_before = sim.world.shared_map_version
    sim.capture("C2. dog2 plans", "dog2 A* on shared map v%d: the box area is still unknown (passable, penalised)"
                % v_before, paths={"dog2 before": before.waypoints})
    box_cells = np.argwhere(sim.truth.extra_mask)
    dog2_saw_box = bool(any(d2.local.state[tuple(c)] != UNKNOWN for c in box_cells))
    sim.advance(1.0)
    n_ev = len(sim.br.messages("dogistics/nav/world/events"))
    obs1 = sim.observe(["mechdog-01"])["mechdog-01"]  # -> bus -> world -> snapshot -> dog2 -> replan
    events = sim.br.messages("dogistics/nav/world/events")[n_ev:]
    after = d2.planned_path
    rec = d2.replans[-1] if d2.replans else None
    sim.capture("C3. dog1 observes, shared map updated",
                f"dog1 publishes {len(obs1['cells']['occupied'])} occupied cells; shared map v{sim.world.shared_map_version}",
                paths={"dog2 before": before.waypoints})
    sim.capture("C4. dog2 re-plans", "dog2's old path crosses the shared obstacle -> A* again on its updated view",
                paths={"dog2 before": before.waypoints, "dog2 after": after.waypoints if after and after.ok else []},
                highlight="mechdog-02")
    central = sim.world.plan(C_POSES["mechdog-02"][:2], C_GOAL, start_yaw=C_POSES["mechdog-02"][2])
    return {"sim": sim, "placement_problems": problems, "goal": C_GOAL, "before": before, "after": after,
            "replan": rec, "dog2_saw_box_itself": dog2_saw_box,
            "dog2_local_box_cells_unknown": int(sum(d2.local.state[tuple(c)] == UNKNOWN for c in box_cells)),
            "box_cells": int(len(box_cells)), "shared_version_before": v_before,
            "shared_version_after": sim.world.shared_map_version,
            "dog1_observation_id": obs1["observation_id"], "events": events,
            "before_truth": truth_check(sim, before.waypoints),
            "after_truth": truth_check(sim, after.waypoints) if after and after.ok else None,
            "central_plan": central}


# ============================================================================================ D
def scenario_d(bp: dict | None = None) -> dict:
    noise = {"mechdog-04": ObservationNoise(phantoms=[parse_blueprint_shape(PHANTOM)])}  # dog4 misdetection
    sim = MultiRobotSim(bp or demo_blueprint(), {"box-1": parse_blueprint_shape(BOX)}, noise=noise)
    problems = validate_placement(sim.truth, D_POSES)
    sim.place(D_POSES)
    sim.advance(0.5)
    sim.observe(["mechdog-03"])  # sees free floor there
    sim.advance(0.5)
    sim.observe(["mechdog-04"])  # reports a phantom obstacle at the same place, 0.5 s later
    w = sim.world
    conflicts = w.conflicts()
    n_conf = int((w.state == CONFLICT).sum())
    g, _ = w.planning_view()
    phantom_xy = (PHANTOM["cx_m"], PHANTOM["cy_m"])
    blocked_in_planning = not bool(g.traversable()[g.world_to_cell(*phantom_xy)])
    sim.capture("D1. conflict", f"dog3 free vs dog4 occupied within {w.policy.conflict_window_s} s -> {n_conf} "
                "CONFLICT cells (blocking, need re-observation)", highlight="mechdog-04")
    # resolution: dog3 looks again twice, beyond the window; dog4 is not re-observing
    sim.advance(w.policy.conflict_window_s + 1.0)
    r1 = sim.observe(["mechdog-03"])["mechdog-03"]
    after_one = int((w.state == CONFLICT).sum())
    sim.advance(1.0)
    sim.observe(["mechdog-03"])
    after_two = int((w.state == CONFLICT).sum())
    sim.capture("D2. re-observed", f"{w.policy.clear_confirmations} newer free observations clear the conflict",
                highlight="mechdog-03")
    return {"sim": sim, "placement_problems": problems, "conflict_cells": n_conf, "conflicts": conflicts,
            "blocked_in_planning": blocked_in_planning, "conflicts_after_one_reobs": after_one,
            "conflicts_after_two_reobs": after_two, "reobs_id": r1["observation_id"]}


def run_all(seed: int = 7) -> dict:
    return {"A": scenario_a(), "B": scenario_b(seed), "C": scenario_c(), "D": scenario_d()}


__all__ = ["scenario_a", "scenario_b", "scenario_c", "scenario_d", "run_all", "truth_check", "BOX", "PHANTOM",
           "C_POSES", "C_GOAL", "D_POSES"]

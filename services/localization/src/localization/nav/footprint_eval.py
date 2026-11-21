"""Footprint safety evaluation on the 1.2 m x 1.8 m Dashboard maps (SIMULATION, no robot, no MQTT).

Same map, same starts / goals, same seeds for both profiles; only the navigation side changes:

    baseline   GuardedAStarController (grid A*, 0.083 m from 5 cm cells) + two-disc body in the safety checker
    footprint  FootprintAStarController (exact-distance grid + follower rollout with the 237 x 126 mm body and the
               predicted ultrasonic; NO_PATH if no plan passes) + 237 x 126 mm box in the safety checker

The simulator's contact judgement is the SAME for both: truth_model="exact" (237 x 126 mm box against the exact
blueprint shapes and the field edge). Runs per scenario and profile: one deterministic run (seed 0, no motion noise)
and `seeds` runs with the measured MechDog motion error model (dashsim.session.measured_motion_noise).

Maps (both made with the team dashboard's own code, config/blueprints/*.dashboard.v1.json):
    crowded  stage-1 fixture: pillar, hopper boxes and blade form a barrier at y ~ 0.6-0.7 m; the hopper passage
             (0.24 m) is the only way up.
    open     same items, spaced out: hopper passage in the middle and a 0.24 m corridor at the right wall.

    python -m localization.nav footprint-eval [--seeds 10] [--out DIR]
"""

from __future__ import annotations

import copy
import json
import math
import time
from pathlib import Path

from .dashsim.session import SessionConfig, SimSession
from .mission import SVC

MAPS = {"crowded": SVC / "config" / "blueprints" / "foam-1200x1800.dashboard.v1.json",
        "open": SVC / "config" / "blueprints" / "foam-open-1200x1800.dashboard.v1.json"}
R1, R2 = "mechdog-01", "mechdog-02"
UP, DOWN, RIGHT, LEFT = math.pi / 2, -math.pi / 2, 0.0, math.pi
PROFILES = ("baseline", "footprint")


def load_map(name: str) -> dict:
    return json.loads(MAPS[name].read_text(encoding="utf-8"))


def partition_blueprint(gap_m: float, base: str = "open") -> dict:
    """`base` map + a partition wall across y = 1.0 m (in the work zone) that leaves ONE opening of `gap_m` centred
    at x = 0.6 m. Start below, goal above: the opening is the only way. (Map variant for the narrow-passage cases.)"""
    bp = copy.deepcopy(load_map(base))
    t, y = 0.02, 1.0
    left, right = 0.6 - gap_m / 2, 0.6 + gap_m / 2
    for oid, x0, x1 in (("partition-left", 0.0, left), ("partition-right", right, 1.2)):
        bp["obstacles"].append({"obstacle_id": oid, "kind": "wall", "shape": {
            "type": "rect", "cx_m": round((x0 + x1) / 2, 4), "cy_m": y, "width_m": round(x1 - x0, 4),
            "height_m": t, "yaw_rad": 0.0}})
    bp["map_version"] = 100 + int(round(gap_m * 100))
    bp["blueprint_id"] = f"{bp['map_id']}@v{bp['map_version']}"
    return bp


def scenarios() -> dict:
    """id -> (title, blueprint builder, robots). Goals keep the head-on approach clear of the ultrasonic stop
    (nothing within ~0.27 m straight ahead of the nose at the goal) unless the case is about that."""
    m = load_map
    return {
        # ---- open map
        "O1_bypass": ("1대 장애물 우회: 기둥이 직선 경로를 막음", lambda: m("open"),
                      [{"robot_id": R1, "start": [0.9, 0.3, UP], "goal": [0.9, 1.0]}]),
        "O2_hopper": ("좁은 호퍼 통로 통과 (상자 사이 0.24 m, 정면 진입)", lambda: m("open"),
                      [{"robot_id": R1, "start": [0.6, 0.3, UP], "goal": [0.6, 1.15]}]),
        "O3_turn_corridor": ("장애물 인접 회전: 0.24 m 벽쪽 통로 안에서 뒤로 돌아야 함", lambda: m("open"),
                             [{"robot_id": R1, "start": [1.07, 0.62, UP], "goal": [0.6, 0.3]}]),
        "O4_cross": ("2대 교차: 아래쪽 빈 공간에서 좌우 자리 바꾸기", lambda: m("open"),
                     [{"robot_id": R1, "start": [0.3, 0.3, RIGHT], "goal": [0.9, 0.42]},
                      {"robot_id": R2, "start": [0.9, 0.3, LEFT], "goal": [0.3, 0.42]}]),
        "O5_two_up": ("2대 동시에 위쪽 목표 (목표 구역 / 기둥 너머)", lambda: m("open"),
                      [{"robot_id": R1, "start": [0.3, 0.3, UP], "goal": [0.45, 1.45]},
                       {"robot_id": R2, "start": [0.9, 0.3, UP], "goal": [0.9, 1.0]}]),
        "O6_gap_0.12": ("통과 불가 통로: 폭 0.12 m (< 몸체 폭 0.126 m)", lambda: partition_blueprint(0.12),
                        [{"robot_id": R1, "start": [0.6, 0.3, UP], "goal": [0.6, 1.3]}]),
        "O7_gap_0.18": ("좁은 통로: 폭 0.18 m (몸체 + 양옆 2.7 cm)", lambda: partition_blueprint(0.18),
                        [{"robot_id": R1, "start": [0.6, 0.3, UP], "goal": [0.6, 1.3]}]),
        "O8_gap_0.30": ("통로: 폭 0.30 m", lambda: partition_blueprint(0.30),
                        [{"robot_id": R1, "start": [0.6, 0.3, UP], "goal": [0.6, 1.3]}]),
        # ---- crowded map (stage-1 fixture)
        "C1_hopper_only": ("혼잡 배치: 호퍼 통로가 유일한 길 (2호기 → 위쪽)", lambda: m("crowded"),
                           [{"robot_id": R2, "start": [0.9, 0.25, UP], "goal": [0.75, 1.1]}]),
        "C2_cross": ("혼잡 배치: 2대 교차 (아래쪽)", lambda: m("crowded"),
                     [{"robot_id": R1, "start": [0.3, 0.25, RIGHT], "goal": [0.85, 0.35]},
                      {"robot_id": R2, "start": [0.9, 0.25, LEFT], "goal": [0.35, 0.35]}]),
    }


def run_one(bp: dict, robots: list, profile: str, seed: int, noise: bool, max_time_s: float = 240.0,
            drift_per_m: float | None = None) -> list[dict]:
    over = {} if drift_per_m is None else {"lateral_drift_per_m": drift_per_m}
    cfg = SessionConfig(blueprint=copy.deepcopy(bp), robots=copy.deepcopy(robots), seed=seed, motion_noise=noise,
                        safety_profile=profile, truth_model="exact", max_time_s=max_time_s,
                        motion_noise_overrides=over,
                        name=f"{profile}-s{seed}{'-noise' if noise else ''}")
    s = SimSession(cfg)
    first_plan = {}
    if s.active:
        s.plan()
        for rid in s.active:
            p = s.ctl.r[rid].get("plan")
            first_plan[rid] = bool(p is not None and p.ok)
    res = s.run()
    out = []
    for r in res["robots"]:
        rid = r["robot_id"]
        reason = r.get("failure_reason") or ""
        body = r.get("body_contact_count") or 0
        rot = r.get("rotation_contact_count") or 0
        out.append({
            "robot_id": rid, "profile": profile, "seed": seed, "noise": noise,
            "planned": first_plan.get(rid, False),
            "arrived": r["final_status"] == "arrived",
            "body_contacts": body, "rotation_contacts": rot,
            "other_contacts": max(0, (r.get("collision_count") or 0) - body - rot),
            "interventions": r.get("safety_intervention_count") or 0,
            "travel_m": r.get("actual_travel_m") or 0.0, "replans": r.get("replanning_count") or 0,
            "deadlock": "DEADLOCK" in reason or "BLOCKED_BY_PARKED" in reason,
            "goal_error_m": r.get("goal_position_error_m"), "final_status": r["final_status"],
            "reason": reason[:200]})
    return out


def summarise(rows: list[dict]) -> dict:
    n = len(rows)
    if not n:
        return {}
    arr = [r for r in rows if r["arrived"]]
    return {"runs": n,
            "path_planning_success_rate": round(sum(r["planned"] for r in rows) / n, 3),
            "goal_arrival_rate": round(len(arr) / n, 3),
            "body_collisions": sum(r["body_contacts"] for r in rows),
            "rotation_collisions": sum(r["rotation_contacts"] for r in rows),
            "other_contacts": sum(r["other_contacts"] for r in rows),
            "runs_with_contact": sum(1 for r in rows if r["body_contacts"] + r["rotation_contacts"]
                                     + r["other_contacts"] > 0),
            "safety_interventions": sum(r["interventions"] for r in rows),
            "mean_travel_m": round(sum(r["travel_m"] for r in rows) / n, 3),
            "replans": sum(r["replans"] for r in rows),
            "deadlocks": sum(r["deadlock"] for r in rows),
            "mean_goal_error_m_arrived": (round(sum(r["goal_error_m"] for r in arr) / len(arr), 3) if arr else None),
            "final_status": {k: sum(1 for r in rows if r["final_status"] == k)
                             for k in sorted({r["final_status"] for r in rows})}}


def evaluate(seeds: int = 10, only: list[str] | None = None, out: Path | None = None) -> dict:
    t0 = time.time()
    rows: list[dict] = []
    sc = scenarios()
    for sid, (title, build, robots) in sc.items():
        if only and sid not in only:
            continue
        bp = build()
        for profile in PROFILES:
            for seed, noise in [(0, False)] + [(k, True) for k in range(1, seeds + 1)]:
                for r in run_one(bp, robots, profile, seed, noise):
                    rows.append({"scenario": sid, **r})
    result = {"label": "SIMULATION - virtual MechDog, no robot moved",
              "maps": {k: str(v.relative_to(SVC)) for k, v in MAPS.items()},
              "truth": "exact: 237 x 126 mm box vs exact blueprint shapes + field edge (same for both profiles)",
              "runs_per_profile_and_scenario": f"1 deterministic + {seeds} with measured motion noise",
              "elapsed_s": None, "scenarios": {}, "overall": {}}
    for sid, (title, _, robots) in sc.items():
        if only and sid not in only:
            continue
        result["scenarios"][sid] = {"title": title, "robots": robots}
        for profile in PROFILES:
            sel = [r for r in rows if r["scenario"] == sid and r["profile"] == profile]
            result["scenarios"][sid][profile] = {"deterministic": summarise([r for r in sel if not r["noise"]]),
                                                 "with_noise": summarise([r for r in sel if r["noise"]]),
                                                 "all": summarise(sel),
                                                 "reasons": sorted({r["reason"] for r in sel if r["reason"]})[:5]}
    for profile in PROFILES:
        result["overall"][profile] = summarise([r for r in rows if r["profile"] == profile])
    result["elapsed_s"] = round(time.time() - t0, 1)
    if out is not None:
        out = Path(out)
        out.mkdir(parents=True, exist_ok=True)
        (out / "summary.json").write_text(json.dumps(result, ensure_ascii=False, indent=1), encoding="utf-8")
        (out / "runs.jsonl").write_text("\n".join(json.dumps(r, ensure_ascii=False) for r in rows) + "\n",
                                        encoding="utf-8")
    return result


DRIFT_SCENARIOS = ("O1_bypass", "O2_hopper", "O8_gap_0.30")


def drift_sensitivity(drifts=(0.0, 0.05, 0.10, 0.20), seeds: int = 10) -> dict:
    """Footprint and baseline arrival vs the lateral drift of the motion model (other measured noise unchanged).
    0.20 m/m = the worst value measured on mechdog-01 (P0-2, open loop?); the firmware heading hold may reduce it -
    unverified. Single-robot scenarios only."""
    sc = scenarios()
    out = {}
    for d in drifts:
        out[str(d)] = {}
        for profile in PROFILES:
            rows = []
            for sid in DRIFT_SCENARIOS:
                _, build, robots = sc[sid]
                bp = build()
                for k in range(1, seeds + 1):
                    rows += [{"scenario": sid, **r} for r in run_one(bp, robots, profile, k, True, drift_per_m=d)]
            out[str(d)][profile] = summarise(rows)
    return out


__all__ = ["drift_sensitivity", "evaluate", "scenarios", "run_one", "summarise", "load_map", "partition_blueprint"]

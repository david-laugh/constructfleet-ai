"""Preset test scenarios (1 robot: S1-S7, 2 robots: A-D) and reproducible random missions. SIMULATION ONLY.

Every scenario states what is expected (`expect`), so the evaluation can report "expectation met" separately from
"arrived": a scenario that is SUPPOSED to stop (localization lost, stale pose, wrong map version) passes when the
robot stops safely, and the 2-robot head-on corridor is kept as a reproducible deadlock case (independent A* is not
MAPF). Maps are small 3 m x 3 m site blueprints (site-blueprint.v1, Part B format) + the team's site-demo map.
"""

from __future__ import annotations

import copy
import json
import math

from ..mission import EVAL_SEEDS, SVC, MissionConfig, generate_mission
from .session import SessionConfig

D = math.radians
R1, R2 = "mechdog-01", "mechdog-02"


def _rect(cx, cy, w, h):
    return {"type": "rect", "cx_m": cx, "cy_m": cy, "width_m": w, "height_m": h}


def field_blueprint(map_id: str, obstacles: list[dict] | None = None, version: int = 1, size: float = 3.0) -> dict:
    return {"schema_version": "site-blueprint.v1", "blueprint_id": f"{map_id}@v{version}", "map_id": map_id,
            "map_version": version, "coordinate_frame": {"frame_id": "map", "origin": "bottom_left", "x_axis": "right",
                                                         "y_axis": "up", "units": "m"},
            "width_m": size, "height_m": size, "zones": [],
            "obstacles": [{"obstacle_id": o.get("id", f"obs-{i + 1}"), "kind": "static", "shape": o["shape"]}
                          for i, o in enumerate(obstacles or [])],
            "materials": [], "robot_starts": [], "note": "Part B dashboard simulation test map"}


def site_demo() -> dict:
    return json.loads((SVC / "config" / "blueprints" / "site-demo.v1.json").read_text(encoding="utf-8"))


def maps() -> dict[str, dict]:
    return {
        "sim-open": field_blueprint("sim-open"),
        "sim-box": field_blueprint("sim-box", [{"id": "box", "shape": _rect(1.5, 1.5, 0.6, 0.6)}]),
        "sim-corridor": field_blueprint("sim-corridor", [{"id": "block-south", "shape": _rect(1.5, 0.66, 1.4, 1.32)},
                                                         {"id": "block-north", "shape": _rect(1.5, 2.34, 1.4, 1.32)}]),
        "site-demo": site_demo(),
    }


def _robot(rid, sx, sy, syaw_deg, gx, gy, tol=0.12, **kw):
    return {"robot_id": rid, "start": [sx, sy, D(syaw_deg)], "goal": [gx, gy], "tol_m": tol, **kw}


SHARED_WALL = {"wall": _rect(1.7, 2.0, 1.4, 0.12)}  # truth only (not on the blueprint)


def _c_robots():
    return [_robot(R1, 1.2, 1.3, 0, 1.2, 2.6), _robot(R2, 1.8, 0.35, -90, 1.8, 2.6)]


def scenarios() -> dict[str, dict]:
    """id -> {"robots": n, "title", "build": () -> SessionConfig}"""
    m = maps()
    S = {}

    def add(sid, title, n, desc, **kw):
        bp = kw.pop("bp")
        S[sid] = {"id": sid, "title": title, "robots": n, "description": desc,
                  "build": lambda bp=bp, kw=kw: SessionConfig(blueprint=copy.deepcopy(bp), name=sid, description=desc,
                                                              **copy.deepcopy(kw))}

    # ---------------------------------------------------------------- 1 robot
    add("S1_open", "S1 장애물 없는 지도", 1, "빈 3x3 m 지도, 대각선 목표", bp=m["sim-open"],
        robots=[_robot(R1, 0.5, 0.5, 0, 2.4, 2.4)], expect={R1: "arrived"})
    add("S2_detour", "S2 장애물 우회", 1, "시작-목표 직선 위에 0.6 m 상자 (청사진 장애물)", bp=m["sim-box"],
        robots=[_robot(R1, 0.45, 1.5, 0, 2.55, 1.5)], expect={R1: "arrived", "no_collision": True})
    add("S3_heading", "S3 방향 전환", 1, "목표 반대 방향(-90°)을 보고 출발: 회전 후 전진", bp=m["sim-open"],
        robots=[_robot(R1, 1.5, 0.6, -90, 1.5, 2.4)], expect={R1: "arrived", "min_turn_actions": 6})
    add("S4_map_change", "S4 지도 버전 변경 + 목표 변경", 1,
        "site-demo v1 에서 출발, 12 s 에 경로 위 장애물이 든 v2 적용, 35 s 에 목표를 구역 B 로 변경",
        bp=m["site-demo"], robots=[_robot(R1, 0.6, 0.2, 90, 0.5, 2.6)],
        events=[{"at_s": 12.0, "kind": "map_update", "on_path_of": R1, "ahead_m": 0.6, "size_m": 0.3},
                {"at_s": 35.0, "kind": "set_goal", "robot_id": R1, "x_m": 1.5, "y_m": 2.6}],
        expect={R1: "arrived", "min_replans": 2, "final_goal": [1.5, 2.6]})
    add("S5_dynamic", "S5 동적 장애물", 1, "8 s 에 경로 0.7 m 앞에 장애물 등장 (청사진에 없음, 관측해야 앎)",
        bp=m["sim-open"], robots=[_robot(R1, 0.5, 1.5, 0, 2.5, 1.5)],
        events=[{"at_s": 8.0, "kind": "add_obstacle", "on_path_of": R1, "ahead_m": 0.7, "radius_m": 0.1, "id": "dyn-1"}],
        expect={R1: "arrived", "min_replans": 1, "no_collision": True})
    add("S6_loc_lost", "S6 위치 추정 실패", 1, "10 s 부터 끝까지 Localization Lost: 정지해야 함",
        bp=m["sim-open"], robots=[_robot(R1, 0.5, 1.5, 0, 2.5, 1.5)],
        events=[{"at_s": 10.0, "kind": "loc_lost", "robot_id": R1, "duration_s": None}],
        expect={R1: "localization_lost", "no_move_while_lost": True})
    add("S6b_loc_recover", "S6b 위치 추정 일시 실패", 1, "10 s 에 5 s 동안 Lost 후 복구: 멈췄다가 다시 이동",
        bp=m["sim-open"], robots=[_robot(R1, 0.5, 1.5, 0, 2.5, 1.5)],
        events=[{"at_s": 10.0, "kind": "loc_lost", "robot_id": R1, "duration_s": 5.0}],
        expect={R1: "arrived", "no_move_while_lost": True})
    add("S7_noise", "S7 실측 이동 오차 + 위치 오차", 1,
        "S2 + MotionNoise(실측: 전진 +9 %, 측면 0.20 m/m, 우회전 중심 이동 0.23 m/rad) + 위치 오차 2 cm / 1° (가정)",
        bp=m["sim-box"], robots=[_robot(R1, 0.45, 1.5, 0, 2.55, 1.5)], motion_noise=True, loc_noise_std_m=0.02,
        loc_noise_yaw_deg=1.0, seed=3, expect={R1: "arrived"})
    # ---------------------------------------------------------------- 2 robots
    add("A_independent", "A 독립 목표 (2대)", 2, "site-demo: 1호기 -> 구역 A, 2호기 -> 구역 C (각자 A*)",
        bp=m["site-demo"], robots=[_robot(R1, 0.6, 0.2, 90, 0.5, 2.6), _robot(R2, 1.1, 0.2, 90, 2.5, 2.6)],
        expect={R1: "arrived", R2: "arrived", "no_collision": True})
    add("B_crossing", "B 교차 경로 (2대)", 2, "빈 지도에서 X 자로 교차 (중앙에서 만남)", bp=m["sim-open"],
        robots=[_robot(R1, 0.5, 0.5, 45, 2.5, 2.5), _robot(R2, 2.5, 0.5, 135, 0.5, 2.5)],
        expect={R1: "arrived", R2: "arrived", "no_collision": True})
    add("B2_corridor_headon", "B2 좁은 통로 정면 대치 (2대)", 2,
        "폭 0.36 m 통로를 두 로봇이 반대 방향으로 통과: 독립 A* 는 교착 가능 (재현용 실패 사례)",
        bp=m["sim-corridor"], robots=[_robot(R1, 0.4, 1.5, 0, 2.6, 1.5), _robot(R2, 2.6, 1.5, 180, 0.4, 1.5)],
        max_time_s=240.0, expect={"no_collision": True, "deadlock_possible": True})
    add("C_shared_world", "C Shared World Model 재계획 (2대)", 2,
        "청사진에 없는 벽(숨은 장애물)을 1호기가 먼저 관측 -> 공유 지도 -> 2호기가 직접 보기 전에 재계획",
        bp=m["sim-open"], robots=_c_robots(), hidden=copy.deepcopy(SHARED_WALL),
        expect={R1: "arrived", R2: "arrived", "first_observer": {"wall": R1}, "replan_before_own_view": R2})
    add("D1_pose_delay", "D1 Pose 갱신 지연 1.5 s (2대)", 2, "자기 위치가 3 tick(1.5 s) 늦게 들어옴 -> POSE_STALE 정지",
        bp=m["sim-open"], robots=[_robot(R1, 0.5, 0.5, 0, 2.5, 0.5), _robot(R2, 0.5, 2.5, 0, 2.5, 2.5)],
        pose_delay_ticks=3, expect={R1: "failed", R2: "failed", "no_move_after_stale": True})
    add("D1b_pose_delay_small", "D1b Pose 갱신 지연 0.5 s (2대)", 2, "1 tick(0.5 s) 지연: 허용 범위, 이동 계속",
        bp=m["sim-open"], robots=[_robot(R1, 0.5, 0.5, 0, 2.5, 0.5), _robot(R2, 0.5, 2.5, 0, 2.5, 2.5)],
        pose_delay_ticks=1, expect={R1: "arrived", R2: "arrived"})
    add("D2_map_delay", "D2 공유 지도 지연 2 s (2대)", 2, "C 와 같은 배치, 관측·공유 지도·상태 메시지 4 tick(2 s) 지연",
        bp=m["sim-open"], robots=_c_robots(), hidden=copy.deepcopy(SHARED_WALL), comm_delay_ticks=4,
        expect={R1: "arrived", R2: "arrived"})
    demo_v2 = site_demo()
    demo_v2.update(map_version=2, blueprint_id="bp-demo-001@v2")
    add("D3_map_version", "D3 잘못된 지도 버전 (2대)", 2,
        "현재 지도 v2, 2호기 요청은 v1 기준 -> 거부(MAP_MISMATCH). 1호기 이동 중 v3 적용 + 통신 지연 3 s -> 지연된 v2 관측은 공유 지도가 거부",
        bp=demo_v2, robots=[_robot(R1, 0.6, 0.2, 90, 0.5, 2.6), _robot(R2, 1.1, 0.2, 90, 2.5, 2.6)],
        request={R2: {"map_id": "site-demo", "map_version": 1}}, comm_delay_ticks=6,
        events=[{"at_s": 10.0, "kind": "map_update"}],
        expect={R1: "arrived", R2: "rejected", "observations_rejected": True})
    add("D4_loc_lost_one", "D4 1호기 Localization Lost (2대)", 2, "10 s 에 1호기 위치 상실: 1호기 정지, 2호기는 계속",
        bp=m["sim-open"], robots=[_robot(R1, 0.5, 0.5, 0, 2.5, 0.5), _robot(R2, 0.5, 2.5, 0, 2.5, 2.5)],
        events=[{"at_s": 10.0, "kind": "loc_lost", "robot_id": R1, "duration_s": None}],
        expect={R1: "localization_lost", R2: "arrived", "no_move_while_lost": True})
    return S


def random_mission_config(n_robots: int, index: int, base: int = 500) -> SessionConfig:
    """Reproducible random mission: evaluation seed range (never used for MARL training), same seed -> same map."""
    seed = EVAL_SEEDS.start + base + index
    m = generate_mission(seed, MissionConfig(n_robots=n_robots))
    ids = sorted(m.starts)
    robots = [{"robot_id": f"mechdog-0{i + 1}", "start": list(m.starts[r]), "goal": [m.goals[r]["x_m"], m.goals[r]["y_m"]]}
              for i, r in enumerate(ids)]
    return SessionConfig(blueprint=m.blueprint, robots=robots, name=f"random{n_robots}_{seed}", seed=seed,
                         hidden=m.hidden, description=f"generate_mission(seed={seed}, n_robots={n_robots}), "
                         f"{m.report.get('n_hidden', 0)} hidden obstacle(s)")


def check_expectation(cfg: SessionConfig, res: dict) -> dict:
    """Compare a result with the scenario's `expect` block -> {"met": bool, "checks": [...]}."""
    ex, checks = cfg.expect or {}, []
    rob = {r["robot_id"]: r for r in res["robots"]}

    def chk(name, ok, detail=""):
        checks.append({"check": name, "ok": bool(ok), "detail": detail})

    for rid, r in rob.items():
        if rid in ex:
            chk(f"{rid} final_status == {ex[rid]}", r["final_status"] == ex[rid], r["final_status"])
            if ex[rid] == "arrived":
                chk(f"{rid} goal error <= tolerance", (r["goal_position_error_m"] or 9) <= r["goal_tolerance_m"],
                    f"{r['goal_position_error_m']} m")
    if ex.get("no_collision"):
        n = sum(r.get("collision_count") or 0 for r in rob.values())
        chk("no collision", n == 0, f"{n} contact(s)")
    if "min_replans" in ex:
        n = max(r.get("replanning_count") or 0 for r in rob.values())
        chk(f"replans >= {ex['min_replans']}", n >= ex["min_replans"], str(n))
    if "min_turn_actions" in ex:
        n = rob[R1]["macro_action_count"]
        chk("rotate then drive", n >= ex["min_turn_actions"], f"{n} macro-actions")
    if "final_goal" in ex:
        g = rob[R1]["goal_pose"]
        chk("moved to the CHANGED goal", [g["x_m"], g["y_m"]] == ex["final_goal"], str(g))
    if ex.get("no_move_while_lost"):
        for rid, r in rob.items():
            if r.get("lost_ticks"):
                chk(f"{rid}: no new motion while lost", r["nonstop_actions_while_lost"] == 0 and
                    (r["moved_while_lost_m"] or 0) <= 0.21,
                    f"{r['nonstop_actions_while_lost']} motion commands, {r['moved_while_lost_m']} m (running action)")
    if ex.get("no_move_after_stale"):
        for rid, r in rob.items():
            chk(f"{rid}: stopped on stale pose", r["pose_stale_stops"] > 0 and (r["actual_travel_m"] or 0) < 0.25,
                f"{r['pose_stale_stops']} stale STOPs, travel {r['actual_travel_m']} m")
    if "first_observer" in ex:
        fo = res["world"].get("first_observed_by", {})
        for oid, rid in ex["first_observer"].items():
            seen = fo.get(oid, {})
            first = min(seen, key=seen.get) if seen else None
            chk(f"{oid} first observed by {rid}", first == rid, str(seen))
    if "replan_before_own_view" in ex:
        rid = ex["replan_before_own_view"]
        rp = res.get("replans", {}).get(rid, [])
        own = min((v.get(rid) for v in res["world"].get("first_observed_by", {}).values() if v.get(rid) is not None),
                  default=None)
        first_rp = min((e["tick"] for e in rp if "shared map" in e["msg"]), default=None)
        chk(f"{rid} re-planned from the SHARED map before seeing the obstacle itself",
            first_rp is not None and (own is None or first_rp <= own), f"replan tick {first_rp}, own view tick {own}")
    if ex.get("observations_rejected"):
        n = res["world"].get("observations_rejected", 0)
        chk("stale-version observations rejected", n > 0, str(n))
    if ex.get("deadlock_possible"):
        dl = [r for r in rob.values() if (r.get("failure_reason") or "").startswith("DEADLOCK")]
        chk("outcome recorded (arrived or deadlock detected)", all(r["final_status"] == "arrived" for r in rob.values())
            or bool(dl), ", ".join(f"{r['robot_id']}={r['final_status']}" for r in rob.values()))
    return {"met": all(c["ok"] for c in checks), "checks": checks}

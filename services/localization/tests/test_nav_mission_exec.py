"""Common mission execution layer (nav/mission_exec.py): five task kinds on one registry + one map, common
navigation (MAPPO + A* supervisor), role assignment by capability, mock execution never reported as verified.
PC simulation for navigation, MOCK for physical actions."""

from pathlib import Path

import pytest

from localization.nav.mission_exec import (PHASES, ActionExecutor, BladeAttachmentController,
                                           EarthmovingTaskController, MissionRunner, MockExecutor, demo_site)

SVC = Path(__file__).resolve().parents[1]
CK = SVC / "data" / "outputs" / "nav" / "marl" / "mappo-train.v2_mappo_seed1" / "final.pt"
CK2 = SVC / "data" / "outputs" / "nav" / "marl" / "mappo-train.v2_mappo_seed2" / "final.pt"   # 4-robot sequence
need_ck = pytest.mark.skipif(not CK.is_file(), reason="MAPPO checkpoint not present")


@pytest.fixture(scope="module")
def four():
    bp, reg, tasks = demo_site(4)
    rep = MissionRunner(bp, nav_mode="hybrid", checkpoint=str(CK2)).run(reg, tasks)
    return reg, rep


@need_ck
def test_five_missions_in_sequence_on_one_map_four_robots(four):
    reg, rep = four
    st = {t["task"]["task_id"]: t["status"] for t in rep["tasks"]}
    assert st == {"T1-blade": "mock_verified", "T2-earth": "mock_verified", "T3-hopper": "mock_verified",
                  "T4-cargo": "mock_verified", "T5-material": "mock_verified"}, st
    for t in rep["tasks"]:
        order = [p["phase"] for p in t["phases"]]
        seen = [ph for ph in PHASES if ph in order]
        assert seen == list(PHASES), order                 # PERCEIVE .. UPDATE, in order
        assert all(p["status"] != "verified" for p in t["phases"] if p["phase"] == "VERIFY")   # mock never verified


@need_ck
def test_task_specific_roles_constraints_and_world_updates(four):
    reg, rep = four
    by = {t["task"]["task_id"]: t for t in rep["tasks"]}
    earth_legs = [p for p in by["T2-earth"]["phases"] if p["phase"] == "NAVIGATE"]
    assert len(earth_legs) >= 4                            # several waypoints in the zone
    cargo_plan = next(p for p in by["T4-cargo"]["phases"] if p["phase"] == "PLAN")
    assert set(cargo_plan["assign"]) == {"carrier#1", "carrier#2"}
    nav = next(p for p in by["T4-cargo"]["phases"] if p["phase"] == "NAVIGATE")
    assert nav["constraints"]["formation"] == "pair" and nav["constraints"]["speed_scale"] == 0.5
    assert nav["constraints"]["max_turn_deg"] == 15.0 and nav["constraints"]["footprint_scale"] > 1.0
    en = next(p for p in by["T2-earth"]["phases"] if p["phase"] == "NAVIGATE")
    assert en["constraints"]["length_scale"] > 1.0 and en["constraints"]["speed_scale"] < 1.0
    hop = next(p for p in by["T3-hopper"]["phases"] if p["phase"] == "NAVIGATE")
    assert hop["constraints"]["keepout"]                   # hopper body is a keep-out for navigation
    assert set(next(p for p in by["T3-hopper"]["phases"] if p["phase"] == "PLAN")["assign"]) == {"worker", "spotter"}
    assert reg.objects["box-1"].pose == reg.objects["dest-1"].pose and "mock" in reg.objects["box-1"].state
    assert "blade_attached" in reg.robots[next(p for p in by["T1-blade"]["phases"]
                                               if p["phase"] == "PLAN")["assign"]["worker"]].capabilities
    assert reg.objects["earth-1"].state == "leveled(mock)"


@need_ck
def test_two_robots_cargo_fails_on_roles_not_silently():
    bp, reg, tasks = demo_site(2)
    rep = MissionRunner(bp, nav_mode="hybrid", checkpoint=str(CK)).run(reg, [t for t in tasks if t.kind == "cargo_transport"])
    t = rep["tasks"][0]
    assert t["status"] == "failed"
    plan = next(p for p in t["phases"] if p["phase"] == "PLAN")
    assert "need 2 robot(s)" in plan["why"]


def test_earthmoving_needs_a_blade_first():
    bp, reg, tasks = demo_site(4)
    rep = MissionRunner(bp, nav_mode="astar").run(reg, [EarthmovingTaskController("E", "earth-1")])
    plan = next(p for p in rep["tasks"][0]["phases"] if p["phase"] == "PLAN")
    assert rep["tasks"][0]["status"] == "failed" and "blade_attached" in plan["why"]


@need_ck
def test_failed_step_fails_task_and_leaves_world_unchanged():
    bp, reg, tasks = demo_site(4)
    rep = MissionRunner(bp, nav_mode="hybrid", checkpoint=str(CK),
                        executor=MockExecutor({"blade_attachment:latch"})).run(reg, [BladeAttachmentController("B", "blade-1")])
    assert rep["tasks"][0]["status"] == "failed"
    assert reg.objects["blade-1"].state == "blade_ready"
    assert not any("blade_attached" in r.capabilities for r in reg.robots.values())


class SensorExecutor(ActionExecutor):
    """A (fake) real executor: no mock flag, reports sensor evidence items."""

    def __init__(self, evidence):
        self.evidence = evidence

    def run(self, task_kind, step, robots, params):
        return {"step": step, "ok": True, "mock": False, "evidence": self.evidence if step == "lift_check" else {}}


@need_ck
def test_verified_only_with_every_required_evidence_item():
    bp, reg, _ = demo_site(4)
    full = {"latch_sensor": True, "blade_seen_on_camera": True}
    rep = MissionRunner(bp, nav_mode="hybrid", checkpoint=str(CK), executor=SensorExecutor(full)).run(
        reg, [BladeAttachmentController("B", "blade-1")])
    assert rep["tasks"][0]["status"] == "verified"
    bp, reg, _ = demo_site(4)
    rep = MissionRunner(bp, nav_mode="hybrid", checkpoint=str(CK), executor=SensorExecutor({"latch_sensor": True})).run(
        reg, [BladeAttachmentController("B", "blade-1")])
    assert rep["tasks"][0]["status"] == "unverified"


def test_task_constraints_are_applied_not_only_reported():
    """footprint -> simulator collision body + safety sweep; speed -> motion speeds; max turn -> masked turns."""
    import math
    from types import SimpleNamespace

    from localization.nav.marl.env import EnvConfig, MultiRobotNavEnv
    from localization.nav.motion_safety import PreActionSafety, TaskFootprint
    env = MultiRobotNavEnv(EnvConfig())
    s = PreActionSafety(env.cfg.motion)
    import numpy as np
    from localization.nav.blueprint import parse_blueprint
    from localization.nav.grid import NavGrid
    bp, reg, _ = demo_site(2)
    base = NavGrid(parse_blueprint(bp))
    known = np.zeros((base.ny, base.nx), np.uint8)
    v = SimpleNamespace(pose=(1.5, 1.5, 0.0), loc_status="localized", pose_age_s=0.0, sonar_m=2.0, base=base,
                        known=known, teammates={}, blocked=lambda: base.static | base.keepout)
    names = env.cfg.motion.names
    ok_plain, _ = s.check(v, names.index("TURN_LEFT_30DEG"))
    ok_cargo, why = s.check(v, names.index("TURN_LEFT_30DEG"), TaskFootprint(max_turn_deg=15.0))
    assert ok_plain and not ok_cargo and "task limit" in why
    # a wider body hits a wall the normal body clears
    v2 = SimpleNamespace(**{**v.__dict__, "pose": (1.5, 0.11, 0.0)})
    assert s.check(v2, names.index("FORWARD_10CM"))[0]
    assert not s.check(v2, names.index("FORWARD_10CM"), TaskFootprint(width_scale=2.0))[0]


@need_ck
def test_task_constraints_reach_the_hybrid_controller():
    """12-01 regression: footprint / turn limit / formation were recorded in the report but never reached the
    controller (set only if the attribute existed, which it did not before reset)."""
    import localization.nav.hybrid_eval as he
    seen = {}
    orig = he.run_detailed

    def spy(env, ctl, mission, seed, *a, **k):
        seen[mission.mission_id] = (dict(getattr(ctl, "task_fp", {})), dict(getattr(ctl, "groups", {})))
        return orig(env, ctl, mission, seed, *a, **k)
    he.run_detailed = spy
    try:
        bp, reg, tasks = demo_site(4)
        MissionRunner(bp, nav_mode="hybrid", checkpoint=str(CK2)).run(reg, [t for t in tasks if t.task_id == "T4-cargo"])
    finally:
        he.run_detailed = orig
    carry = next(v for k, v in seen.items() if "T4-cargo" in k)              # every cargo leg carries the constraints
    assert len(carry[1]) == 2 and len(set(carry[1].values())) == 1           # both carriers in one formation group
    assert all(fp.max_turn_deg == 15.0 and fp.width_scale > 1.0 for fp in carry[0].values())

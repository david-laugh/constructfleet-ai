"""Real-motion plumbing (nav/live_exec.py), run recorder, live hopper mission (observe / refusals).
Simulated robots only; nothing here moves a real robot."""
import json
import math
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from localization.nav.live_exec import ControlLease, LeasedActuator, MotionPoseGate, PoseGateConfig
from localization.nav.pose_source import PoseSample
from localization.nav.run_recorder import RunRecorder, load_run

CK = Path(__file__).resolve().parents[1] / "data" / "outputs" / "nav" / "marl" / "mappo-train.v2_mappo_seed1" / "final.pt"


class SpyLink:
    def __init__(self):
        self.calls = []

    def move_forward(self, s, ms):
        self.calls.append(("F", s, ms))
        return SimpleNamespace(status="completed", reason="done")

    def move_backward(self, s, ms):
        self.calls.append(("B", s, ms))
        return SimpleNamespace(status="completed", reason="done")

    def turn_left(self, d):
        self.calls.append(("L", d))
        return SimpleNamespace(status="completed", reason="target")

    def turn_right(self, d):
        self.calls.append(("R", d))
        return SimpleNamespace(status="completed", reason="target")

    def stop(self):
        self.calls.append(("STOP",))
        return True

    def set_posture(self, mm, ms):
        self.calls.append(("POSTURE", mm))
        return {"status": "completed"}


def test_lease_one_owner_and_stop_always_allowed(tmp_path):
    rec = RunRecorder("real", "test", ["r1"], out_dir=tmp_path)
    link = SpyLink()
    lease = ControlLease("r1", "nav", recorder=rec)
    nav = LeasedActuator(link, lease, "nav", recorder=rec)
    hop = LeasedActuator(link, lease, "hopper", recorder=rec)
    assert nav.move_forward(50, 1100).status == "completed"
    assert hop.move_forward(50, 1100).status == "rejected"          # not the owner: never reaches the link
    assert hop.set_posture(-15, 800)["status"] == "rejected"
    assert not lease.transfer("nav", "hopper", "x", checks={"robot_stopped": False})
    assert lease.transfer("nav", "hopper", "staging", checks={"robot_stopped": True})
    assert nav.turn_left(15).status == "rejected" and hop.turn_left(15).status == "completed"
    nav.stop()                                                      # STOP from anyone
    assert [c[0] for c in link.calls] == ["F", "L", "STOP"]
    kinds = [e["kind"] for e in load_run(rec.run_id, tmp_path)["events"]]
    assert kinds.count("command_refused") == 2 and "control" in kinds


def _s(x, y, t, std=0.04, valid=True):
    return PoseSample("r1", x, y, 0.0, t, "apriltag_fused:tag_fix", valid, std, 0.05)


class Src:
    def __init__(self):
        self.s = None

    def latest(self, rid):
        return self.s

    def request(self, rid, why):
        return self.s

    def invalidate(self, rid):
        pass


def test_motion_pose_gate_rejects_uncertain_stale_and_jumping_poses():
    now = [100.0]
    src = Src()
    g = MotionPoseGate(src, PoseGateConfig(), clock=lambda: now[0])
    src.s = _s(0.5, 0.5, 100.0)
    assert g.latest("r1").valid
    src.s = _s(0.5, 0.5, 100.0, std=0.4)
    assert not g.latest("r1").valid                                 # too uncertain for motion
    src.s = _s(0.5, 0.5, 97.0)
    assert not g.latest("r1").valid                                 # 3 s old
    for k in range(2):                                              # 0.8 m jump in 0.5 s: refused ...
        now[0] = 100.5 + 0.1 * k
        src.s = _s(1.3, 0.5, now[0])
        assert not g.latest("r1").valid
    now[0] = 100.8
    src.s = _s(1.31, 0.5, 100.8)
    assert g.latest("r1").valid                                     # ... until 3 agreeing samples (re-localised)


@pytest.mark.skipif(not CK.is_file(), reason="checkpoint missing")
def test_observe_preview_issues_no_motion_command():
    from localization.nav.live_fleet import attach_policy
    from test_nav_live_fleet import make_fleet
    br, fleet, sims, ops = make_fleet({"mechdog-01": (0.4, 0.4, 0.0)}, sonar=lambda: 1.5)
    attach_policy(fleet, "hybrid", str(CK))
    r = fleet.robots["mechdog-01"]
    before = list(sims["mechdog-01"].log)
    out = r.nav_policy.step(r, (1.4, 1.0), execute=False)
    assert out["status"] == "decided" and out["action"]
    assert sims["mechdog-01"].log == before                         # no command reached the robot


def test_recorder_files_and_publish(tmp_path):
    sent = []
    rec = RunRecorder("observe", "hopper", ["a", "b"], publish=lambda t, p, q, r: sent.append((t, json.loads(p))),
                      out_dir=tmp_path, track_period_s=0.0)
    rec.stage("ROLE_ASSIGNED", "ok", worker="a")
    rec.event("safety_block", "a", why="x")
    rec.track("a", pose=[0.1, 0.2, 0.3])
    rec.finish("observe_only")
    d = load_run(rec.run_id, tmp_path)
    assert d["summary"]["result"] == "observe_only" and d["track"][0]["pose"] == [0.1, 0.2, 0.3]
    assert any(e["safety"] for e in d["events"]) and d["summary"]["stages"][0]["stage"] == "ROLE_ASSIGNED"
    topics = {t.split("/")[-1] for t, _ in sent}
    assert {"meta", "event", "track"} <= topics


def test_hopper_site_from_world_pose_not_fixed_coordinates():
    from localization.nav.mission_live import hopper_site
    a = hopper_site({"id": "h", "x": 0.866, "y": 0.34, "heading_deg": -90.0}, (1.2, 1.8))
    b = hopper_site({"id": "h", "x": 0.5, "y": 1.4, "heading_deg": 90.0}, (1.2, 1.8))
    assert a["staging"] == pytest.approx((0.866, 0.79)) and a["spotter"] == pytest.approx((0.866, 1.39))
    assert b["staging"] == pytest.approx((0.5, 0.95)) and b["spotter"][1] == pytest.approx(0.35)
    c = hopper_site({"id": "h", "x": 0.6, "y": 0.5, "heading_deg": 90.0}, (1.2, 1.8))
    assert c["spotter"] is None and c["problems"]                    # off the map -> explicit problem, no stand


def _mission(tmp_path, monkeypatch, execute=(), confirm=False):
    from localization.nav import mission_live as ml
    monkeypatch.setattr("requests.get", lambda *a, **k: SimpleNamespace(json=lambda: {"cameras": {
        r: {"state": "connected", "fps": 8.5, "newest_age_s": 0.1} for r in ("mechdog-01", "mechdog-02")}}))
    monkeypatch.setattr(ml, "calibration_status", lambda: {"mechdog-01": {"own_calibration": True},
                                                          "mechdog-02": {"own_calibration": False}})
    monkeypatch.setattr("localization.nav.run_recorder.RUNS_DIR", tmp_path)
    now = time.time()

    class Pose:
        def __init__(self, x, y):
            self.x, self.y = x, y

        def latest(self, rid):
            return PoseSample(rid, self.x, self.y, -math.pi / 2, now, "apriltag_fused:tag_fix", True, 0.05, 0.05)
    robots = {"mechdog-01": SimpleNamespace(poses=SimpleNamespace(inner=Pose(0.78, 1.12)), nav_policy=None, job=None),
              "mechdog-02": SimpleNamespace(poses=SimpleNamespace(inner=Pose(0.47, 0.90)), nav_policy=None, job=None)}
    world = SimpleNamespace(robots={r: SimpleNamespace(observations_accepted=5, localization_status="localized")
                                    for r in robots}, shared_map_version=3, base=None)
    fleet = SimpleNamespace(robots=robots, world=world)
    loc = SimpleNamespace(pose=lambda: SimpleNamespace(alignment={"mode": "rotation_only", "scale_status": "unknown"}))
    extras = {r: {"link": SimpleNamespace(tel={"estop": 0, "gait_state": "ready", "sonar_cm": 60}, stop=lambda: True),
                  "pipe": SimpleNamespace(loc=loc)} for r in robots}
    pub = []
    hop = {"id": "hopper-01", "x": 0.866, "y": 0.34, "heading_deg": -90.0, "source": "marker0+legs"}
    leases = {r: ControlLease(r, "nav") for r in execute}
    m = ml.HopperMissionLive(fleet, extras, hop, (1.2, 1.8), "mechdog-01", "mechdog-02", set(execute), leases, {},
                             "127.0.0.1", publish=lambda t, p, q, r: pub.append((t, json.loads(p))),
                             confirm_motion=confirm)
    return m, pub


def test_mission_preflight_blocks_real_modes_and_observe_runs(tmp_path, monkeypatch):
    m, pub = _mission(tmp_path, monkeypatch)
    pf = m.preflight("real_nav")
    assert not pf["ok"] and "execute_mechdog-01" in pf["blockers"]          # not started with --execute
    pf2 = m.preflight("hopper_pre_entry")
    assert "calibration_mechdog-02" in pf2["blockers"]                    # copied intrinsics block hopper steps
    out = m.start("real_nav", operator_confirm=True)
    assert not out["ok"]                                                  # refused: nothing started
    out = m.start("observe")
    assert out["ok"]
    m.thread.join(10)
    names = [e[1]["stage"] for e in pub if e[0] == "dogistics/mission/state" and e[1].get("stage")]
    assert names[:3] == ["MISSION_STARTED", "WORLD_MODEL_READY", "ROLE_ASSIGNED"]


def test_real_mode_needs_operator_confirmation(tmp_path, monkeypatch):
    m, pub = _mission(tmp_path, monkeypatch, execute=("mechdog-01", "mechdog-02"), confirm=True)
    out = m.start("real_nav", operator_confirm=False)
    assert not out["ok"] and "confirmation" in out["why"]


# ---------------------------------------------------------------- 12-01 (2): T1 / T2 goal modes, limits, guidance
def test_single_nav_locks_the_other_robot_and_records(tmp_path, monkeypatch):
    m, pub = _mission(tmp_path, monkeypatch, execute=("mechdog-01", "mechdog-02"), confirm=True)
    spy = {r: SpyLink() for r in ("mechdog-01", "mechdog-02")}
    acts = {r: LeasedActuator(spy[r], m.leases[r], "nav") for r in spy}

    class Pol:
        def run(self, robot, goal, should_abort=None, limits=None):
            acts["mechdog-01"].move_forward(50, 1100)
            refused = acts["mechdog-02"].move_forward(50, 1100)      # anything reaching robot 2 must be refused
            assert refused.status == "rejected"
            assert limits is not None and limits.max_travel_m == 0.4 and limits.pose_wait_s > 0
            return {"status": "arrived", "reason": "test", "steps": [{}]}
    for r in m.fleet.robots.values():
        r.nav_policy = Pol()
    params = {"robot": "mechdog-01", "goal": [0.78, 0.82]}
    pf = m.preflight("single_nav", params)
    assert pf["ok"], pf["blockers"]
    assert pf["robots"] == ["mechdog-01"] and "calibration_mechdog-02" not in [c["check"] for c in pf["checks"]]
    out = m.start("single_nav", operator_confirm=True, params=params)
    assert out["ok"], out
    m.thread.join(10)
    assert [c[0] for c in spy["mechdog-01"].calls] == ["F"] and spy["mechdog-02"].calls == []
    assert m.leases["mechdog-02"].owner == "nav"                       # unlocked again after the run
    d = load_run(out["run_id"], tmp_path)
    assert d["meta"]["mission"] == "t1_single_nav" and d["summary"]["result"] == "nav_arrived"
    assert any(s["stage"] == "ROBOT_ARRIVED" for s in d["summary"]["stages"])


def test_single_nav_preflight_refuses_far_goal_and_missing_execute(tmp_path, monkeypatch):
    m, _ = _mission(tmp_path, monkeypatch, execute=("mechdog-01",), confirm=True)
    pf = m.preflight("single_nav", {"robot": "mechdog-01", "goal": [0.78, 0.30]})      # 0.82 m > 0.40 m limit
    assert "goal_mechdog-01" in pf["blockers"]
    pf = m.preflight("single_nav", {"robot": "mechdog-02", "goal": [0.47, 0.60]})
    assert "execute_mechdog-02" in pf["blockers"]                       # not started with --execute mechdog-02
    out = m.start("single_nav", operator_confirm=True, params={"robot": "mechdog-01", "goal": [0.78, 0.30]})
    assert not out["ok"] and m.thread is None


def test_legacy_path_refuses_execute_list():
    from localization.nav.live_fleet import main
    assert main(["--host", "127.0.0.1", "--robots", "mechdog-01", "--blueprint", "nonexistent.json",
                 "--execute", "mechdog-01", "--confirm-motion"]) == 2


@pytest.mark.skipif(not CK.is_file(), reason="checkpoint missing")
def test_run_limits_stop_on_travel_and_on_lost_pose():
    from localization.nav.live_fleet import attach_policy
    from localization.nav.live_policy import RunLimits
    from test_nav_live_fleet import make_fleet
    br, fleet, sims, ops = make_fleet({"mechdog-01": (0.4, 0.4, 0.0)}, sonar=lambda: 1.5)
    attach_policy(fleet, "hybrid", str(CK))
    r = fleet.robots["mechdog-01"]
    out = r.nav_policy.run(r, (1.6, 0.4), limits=RunLimits(max_steps=12, max_travel_m=0.05))
    assert out["status"] == "failed" and "travel limit" in out["reason"]
    # after a motion no fresh valid pose arrives -> stop, never a blind next step
    real = r.poses.inner.latest
    t_frozen = time.time()

    def stale(rid):
        s = real(rid)
        return None if s is None else PoseSample(rid, s.x_m, s.y_m, s.yaw_rad, t_frozen, s.source, s.valid,
                                                 s.position_std_m, s.heading_std_rad)
    r.poses.inner.latest = stale
    out = r.nav_policy.run(r, (1.6, 0.4), limits=RunLimits(max_steps=12, pose_wait_s=0.3))
    assert out["status"] == "failed" and "not re-acquired" in out["reason"], out


def test_passage_lease_is_held_when_the_holder_is_lost():
    import numpy as np
    from localization.nav.passage import Lease, PassageManager
    pm = PassageManager()
    pm.labels = -np.ones((10, 10), dtype=int)
    pm.labels[4:6, 4:6] = 0
    pm.base = SimpleNamespace(world_to_cell=lambda x, y: (int(y / 0.1), int(x / 0.1)),
                              cell_to_world=lambda iy, ix: ((ix + 0.5) * 0.1, (iy + 0.5) * 0.1))
    pm.leases[0] = Lease(0, "b", 0.0, 0.0, 1.0)
    v = SimpleNamespace(pose=(0.45, 0.20, 1.57), arrived=False)
    mates = {"b": {"pose": (0.5, 0.5, 0.0), "age_s": 20.0, "arrived": False}}
    pm.passages_on = lambda ref, s, a: [0]
    ref = SimpleNamespace(valid=True, project=lambda p: (0.0, 0.0))
    blocked = pm.step("a", v, ref, 1.0, mates, 30.0)
    assert 0 in blocked and pm.holder(0) == "b"                       # NOT released for a lost holder
    assert any(e["event"] == "holder_lost_hold" for e in pm.events)
    # a free passage is not granted while a stale robot could still be in it
    pm.leases.clear()
    blocked = pm.step("a", v, ref, 1.0, {"b": {"pose": (0.8, 0.5, 0.0), "age_s": 10.0, "arrived": False}}, 31.0)
    assert 0 in blocked and pm.holder(0) is None


def test_localization_guidance_explains_rejected_far_marker():
    from localization.nav.loc_init import readiness
    now = time.time()

    def pipe(cands, mode="rotation_only", base=None, allowed=False, det_age=0.5):
        fp = SimpleNamespace(alignment={"mode": mode, "scale_status": "unknown", "spread_m": 0.07}, base=base,
                             motion_allowed=allowed, status="lost" if base is None else "tag_fix",
                             reason="moved since the last fix and the reference has no metric registration",
                             pos_std_m=None if base is None else 0.06)
        return SimpleNamespace(loc=SimpleNamespace(pose=lambda: fp), last_detection={"stamp": now - det_age},
                               last_solve={"candidates": cands})
    far = {"marker_id": 0, "range_m": 0.88, "view_angle_deg": 3.0, "side_px": 53, "pos_std_m": 0.25,
           "reason": "weak geometry (position std 25 cm > 20 cm)"}
    r = readiness(pipe([far]), None, now)
    assert r["stage"] == "fix_rejected" and not r["ready_for_motion"] and "closer" in " ".join(r["guidance"])
    assert readiness(pipe([], det_age=10.0), None, now)["stage"] == "no_marker"
    ok = SimpleNamespace(valid=True)
    r = readiness(pipe([dict(far, range_m=0.62, pos_std_m=0.06, reason=None)], base=(0.9, 0.7, -1.57), allowed=True),
                  ok, now)
    assert r["stage"] == "fix_only" and r["ready_for_motion"] and not r["metric_registration"]


CK2 = CK.parents[1] / "mappo-train.v2_mappo_seed2" / "final.pt"


@pytest.mark.skipif(not CK2.is_file(), reason="checkpoint missing")
def test_marker_view_constraint_keeps_anchor_marker_in_view():
    """12-01 T1 replay: pose (0.775, 1.043, -165 deg), goal 0.18 m ahead, pose only from marker 3 (0, 0.9).
    Unconstrained the policy turned left 30 deg (marker lost -> safety stop). Constrained: no action that loses it."""
    from localization.nav.live_fleet import attach_policy
    from localization.nav.live_policy import marker_view_constraint
    from test_nav_live_fleet import make_fleet
    br, fleet, sims, ops = make_fleet({"mechdog-01": (0.775, 1.043, -2.88)}, sonar=lambda: 0.43)
    attach_policy(fleet, "hybrid", str(CK2))
    r = fleet.robots["mechdog-01"]
    pol = r.nav_policy
    fn = marker_view_constraint([(0.0, 0.9)])
    v = pol.view(r, (0.605, 0.97))
    bad = fn(v, pol.ctl.specs, pol.ctl.env_motion)
    assert {"TURN_LEFT_30DEG", "TURN_LEFT_15DEG", "TURN_RIGHT_30DEG", "FORWARD_20CM"} <= set(bad)
    assert "FORWARD_10CM" not in bad
    pol.marker_hold["mechdog-01"] = lambda: [(0.0, 0.9)]
    out = pol.step(r, (0.605, 0.97), execute=False)
    assert out["action"] not in bad, out


def test_scan_mode_turns_each_robot_without_a_pose(tmp_path, monkeypatch):
    m, pub = _mission(tmp_path, monkeypatch, execute=("mechdog-01", "mechdog-02"), confirm=True)
    for r in m.fleet.robots.values():                                       # no pose: scan must still be allowed
        r.poses.inner.latest = lambda rid: None
    calls = {r: [] for r in m.fleet.robots}

    class Act:
        def __init__(self, rid):
            self.rid, self.scan_mode = rid, False

        def turn_right(self, d):
            calls[self.rid].append(("R", d, self.scan_mode))
            return SimpleNamespace(status="completed", reason="target")
    for rid, r in m.fleet.robots.items():
        r.actuator = Act(rid)
        r.publish_pose = lambda: None
        r.observe_now = lambda: None
    m.fleet.world.state = __import__("numpy").zeros((4, 4))
    params = {"robots": ["mechdog-01", "mechdog-02"], "turns": 3, "deg": 30, "settle_s": 0.0}
    pf = m.preflight("scan", params)
    assert pf["ok"], pf["blockers"]
    out = m.start("scan", operator_confirm=True, params=params)
    assert out["ok"], out
    m.thread.join(10)
    assert all(c == [("R", 30.0, True)] * 3 for c in calls.values())       # flagged scan, turns only
    d = load_run(out["run_id"], tmp_path)
    assert d["meta"]["mission"] == "map_scan" and d["summary"]["result"] == "scan_done"
    assert sum(1 for e in d["events"] if e["kind"] == "scan_turn") == 6

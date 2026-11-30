"""Hopper task logic (pure, no hardware). 2026-11-30.

T3 map change reuse, T5 run-19 regression, T6 spotter failures, T7 cooperative flow on a mock worker (policy level:
the steering law mirrors hopper_run.spot_steer, motion is a kinematic model with the measured right drift),
plus phase tracking, visibility and the observation message.
"""
from __future__ import annotations

import math
import random
from pathlib import Path

import pytest

from localization.robot.hopper_local import (
    AssistPolicy, EntryGate, HopperGeometry, PhaseError, PhaseTracker, Pose2D, RelativeObservation, SpotterChecks,
    SpotterGate, StagingError, StagingPolicy, assist_topic, hlf_to_map, hopper_pose_from_map_item, map_to_hlf,
    spotter_pose, spotter_visibility, staging_error_from_body, staging_pose,
)

G = HopperGeometry()


# ------------------------------------------------------------------------------------------------ T5 run 19
def body(Mx_cm, Mz_cm, psi_deg):
    """hopper_run 'check' line -> (Mb, nb) in the body frame."""
    p = math.radians(psi_deg)
    return (Mx_cm / 100, Mz_cm / 100), (math.sin(p), math.cos(p))


def test_run19_second_check_is_accepted_not_backed_off():
    # run 19 log: hop 1 ended at M_x -7.3, M_z 45.2, psi 0, both legs seen -> to_A 7.3 cm, bearing -88 -> back_off (old)
    pol = StagingPolicy()
    Mb, nb = body(9.4, 72.1, 4.8)
    d1 = pol.decide(staging_error_from_body(Mb, nb, 0.45, "both_legs"))
    assert d1.action == "hop"
    Mb, nb = body(-7.3, 45.2, 0.0)
    e = staging_error_from_body(Mb, nb, 0.45, "both_legs")
    assert e.lateral_m == pytest.approx(0.073, abs=1e-3) and abs(e.axial_m) < 0.01
    d2 = pol.decide(e)
    assert d2.action == "accept", d2
    # hysteresis: later noise never sends it back to approaching
    assert pol.decide(StagingError(0.2, 0.2, 0.0, "one_leg")).action == "accept"


def test_run19_sequence_cannot_loop():
    """Replay the run-19 check lines after the first back-off with the same (bad) geometry: bounded, ends in recovery."""
    pol = StagingPolicy(lateral_tol=0.05)       # even with a strict lateral tolerance it must not loop
    lines = [(9.4, 72.1, 4.8, "both_legs"), (-7.3, 45.2, 0.0, "both_legs"), (-14.4, 62.5, 0.0, "one_leg"),
             (-14.4, 82.5, 0.0, "one_leg"), (-34.3, 60.4, 0.0, "one_leg"), (-32.9, 80.8, 0.0, "one_leg"),
             (-39.0, 88.3, 0.0, "one_leg")]
    actions = []
    for mx, mz, psi, q in lines:
        Mb, nb = body(mx, mz, psi)
        d = pol.decide(staging_error_from_body(Mb, nb, 0.45, q))
        actions.append(d.action)
        if d.action in ("accept", "recovery"):
            break
    assert actions.count("back_off") <= 1
    assert actions[-1] in ("accept", "recovery")
    assert len(actions) <= 4


def test_old_criterion_would_have_backed_off():
    """Document the root cause: Euclidean 3 cm + bearing > 30 deg near A."""
    Mb, nb = body(-7.3, 45.2, 0.0)
    A = (Mb[0] - nb[0] * 0.45, Mb[1] - nb[1] * 0.45)
    assert math.hypot(*A) > 0.03 and abs(math.degrees(math.atan2(A[0], A[1]))) > 30


def test_near_but_outside_goes_to_recovery_not_back_off():
    pol = StagingPolicy()
    d = pol.decide(StagingError(0.0, 0.10, 0.0, "both_legs"))       # 10 cm purely sideways, 10 cm from A
    assert d.action == "recovery" and d.reason == "near_but_outside"


def test_no_progress_and_lost_observation():
    pol = StagingPolicy()
    assert pol.decide(StagingError(-0.40, 0.05, 0.0, "both_legs")).action == "hop"
    assert pol.decide(StagingError(-0.39, 0.05, 0.0, "both_legs")).action == "hop"
    assert pol.decide(StagingError(-0.395, 0.05, 0.0, "both_legs")).action == "recovery"
    pol = StagingPolicy()
    assert [pol.decide(StagingError(0, 0, 0, "none")).action for _ in range(3)] == ["remeasure", "remeasure", "recovery"]


def test_max_steps_is_recovery_not_entry():
    pol = StagingPolicy(max_steps=2, min_progress_m=0.0, stall_steps=99)
    acts = [pol.decide(StagingError(-0.8 + 0.1 * k, 0.0, 0.0, "both_legs")).action for k in range(3)]
    assert acts == ["hop", "hop", "recovery"]


# ------------------------------------------------------------------------------------------------ T3 maps
@pytest.mark.parametrize("hopper", [
    Pose2D(0.30, 0.65, math.radians(90)),          # sample 1.2 x 1.8 m (foam blueprint hopper-01)
    Pose2D(2.40, 1.20, math.radians(200)),         # hypothetical 3.0 x 2.7 m mission map
])
def test_same_geometry_on_any_map(hopper):
    st = staging_pose(hopper, G)
    u, v, h = map_to_hlf(hopper, st)
    assert (u, v, h) == pytest.approx((-G.staging_m, 0.0, 0.0), abs=1e-9)
    sp = spotter_pose(hopper, G)
    u, v, _ = map_to_hlf(hopper, sp)
    assert (u, v) == pytest.approx((-1.05, 0.0), abs=1e-9)
    # a worker 6 cm right of the axis, 5 deg right, at the staging distance: same local error on every map
    w = hlf_to_map(hopper, -G.staging_m, 0.06, math.radians(5))
    assert map_to_hlf(hopper, w) == pytest.approx((-G.staging_m, 0.06, math.radians(5)), abs=1e-9)


def test_map_item_forms():
    a = hopper_pose_from_map_item({"pose": {"x": 1.0, "y": 2.0, "heading_deg": 90}})
    b = hopper_pose_from_map_item({"x_m": 1.0, "y_m": 2.0, "heading_rad": math.pi / 2})
    assert (a.x, a.y, a.yaw) == pytest.approx((b.x, b.y, b.yaw))
    c = hopper_pose_from_map_item({"x_m": 1.0, "y_m": 2.0, "heading_rad": math.pi / 2, "entrance_offset_m": 0.1})
    assert (c.x, c.y) == pytest.approx((1.0, 1.9))


def test_hopper_run_has_no_map_coordinates():
    src = Path(__file__).resolve().parents[1] / "src" / "localization" / "robot" / "hopper_run.py"
    text = src.read_text(encoding="utf-8")
    for word in ("blueprint", "MapStore", "foam-1200x1800", "\"x_m\"", "\"y_m\"", "site/"):
        assert word not in text


def test_geometry_from_json(tmp_path):
    p = tmp_path / "geometry.json"
    p.write_text('{"gap_s": [0.37, 0.38, 0.39], "off_s": [-0.03], "w2e": [0.33, 0.34, 0.35]}', encoding="utf-8")
    g = HopperGeometry.from_json(p)
    assert (g.leg_gap_m, g.wall_to_entrance_m, g.wall_marker_offset_m) == pytest.approx((0.38, 0.34, -0.03))


# ------------------------------------------------------------------------------------------------ visibility
def test_spotter_on_axis_keeps_legs_clear_side_offset_does_not():
    on = spotter_visibility(G, 1.05, 0.0)
    assert on["both_legs_in_fov"] and on["legs_clear_from_staging"]
    assert on["markers"][G.wall_id]["occluded_at_u"]               # marker 0 hidden by the worker -> legs-only axis
    side = spotter_visibility(G, 1.1, 0.28)
    assert not side["legs_clear_from_staging"]                     # leg 8 hidden at staging (run-19 style placement)


# ------------------------------------------------------------------------------------------------ T6 spotter failures
def obs(valid=True, lat=0.01, t=100.0, conf=0.9, reason=""):
    return RelativeObservation("hopper", "hopper-01", "mechdog-02", "mechdog-01", t, valid, lateral_m=lat,
                               axial_m=-0.3, confidence=conf, reason=reason)


def test_assist_policy_zones():
    ap = AssistPolicy()
    assert ap.choose("entry", obs(), False, 101.0).action == "use_spotter"
    assert ap.choose("entry", obs(t=90.0), False, 101.0).action == "stop"               # stale
    assert ap.choose("entry", obs(valid=False, reason="camera timeout"), False, 101.0).action == "stop"
    assert ap.choose("entry", obs(conf=0.2), True, 101.0).action == "use_worker"          # low confidence, own markers
    assert ap.choose("entry", None, False, 101.0).params["phase"] == "SPOTTER_UNAVAILABLE"
    assert ap.choose("staging", None, True, 101.0).action == "use_worker"
    # inside: one blind step in the last 20 cm, then stop
    assert ap.choose("inside", None, False, 101.0, remain_m=0.15).action == "blind_step"
    assert ap.choose("inside", None, False, 101.0, remain_m=0.10).action == "stop"
    ap2 = AssistPolicy()
    assert ap2.choose("inside", None, False, 101.0, remain_m=0.40).action == "stop"       # far from the end: no blind


def test_spotter_gate():
    ok = SpotterChecks(camera_fps=0.86, newest_age_s=1.2, axis_ok=True, worker_seen=True, relative_ok=True,
                       obs_age_s=1.5, worker_link_ok=True, spotter_link_ok=True)
    assert SpotterGate().ready(ok) == (True, [])
    r, bad = SpotterGate().ready(SpotterChecks(camera_fps=0.2, newest_age_s=9, axis_ok=False))
    assert not r and "hopper_axis" in bad and any(b.startswith("camera_fps") for b in bad)
    assert not SpotterGate(require_battery=True).ready(ok)[0]                  # battery_mv null -> unknown -> blocked
    assert SpotterGate().ready(ok)[0]                                          # default: unknown battery is reported


def test_entry_gate_not_relaxed():
    g = EntryGate()
    assert g.decide(0.015, 2.0).action == "enter"
    assert g.decide(0.05, 0.0).action == "correct"
    assert g.decide(0.05, 0.0).action == "correct"
    assert g.decide(0.05, 0.0).action == "correct"
    assert g.decide(0.05, 0.0).action == "recovery"
    assert EntryGate().decide(0.09, 0.0).action == "recovery"
    assert EntryGate().decide(None, 0.0).action == "stop"


# ------------------------------------------------------------------------------------------------ phases
def test_phase_tracker():
    p = PhaseTracker()
    for s in ("HOPPER_DETECTED", "SPOTTER_ASSIGNED", "STAGING_APPROACH", "SPOTTER_READY", "LOCAL_ALIGNMENT"):
        p.go(s)
    p.go("STAGING_APPROACH")                       # one retreat to staging is allowed
    with pytest.raises(PhaseError):
        p.go("HOPPER_DETECTED")                    # no other backwards move
    p.go("LOCAL_ALIGNMENT")
    assert p.go("STAGING_APPROACH") == "RECOVERY_REQUIRED"   # third entry -> recovery
    assert p.terminal
    with pytest.raises(PhaseError):
        p.go("HOPPER_ENTRY")


def test_relative_observation_roundtrip():
    o = obs()
    o2 = RelativeObservation.from_json(o.to_json())
    assert o2 == o and assist_topic("mechdog-01") == "dogistics/robots/mechdog-01/assist"


# ------------------------------------------------------------------------------------------------ T7 mock coop flow
class MockWorker:
    """Kinematics in the Hopper Local Frame. Drift: heading turns right while walking (11-30: 10-18 cm per 50 cm)."""

    def __init__(self, u, v, h_deg, rng, drift_rad_per_m=0.6, turn_gain=0.93):
        self.u, self.v, self.h = u, v, math.radians(h_deg)
        self.rng, self.k, self.tg = rng, drift_rad_per_m, turn_gain

    def turn(self, deg):                        # + = right
        self.h += math.radians(deg) * self.tg

    def forward(self, d):
        n = 10
        for _ in range(n):
            self.h += self.k * d / n * (0.7 + 0.6 * self.rng.random())
            self.u += d / n * math.cos(self.h)
            self.v += d / n * math.sin(self.h)

    def back(self, d):
        self.u -= d * math.cos(self.h)
        self.v -= d * math.sin(self.h)

    def body_obs(self):
        """What hopper_run's own camera gives: entrance centre M and axis n in the body frame."""
        dx, dy = -self.u, -self.v              # body -> M in HLF
        c, s = math.cos(self.h), math.sin(self.h)
        Mb = (-dx * s + dy * c + self.rng.gauss(0, 0.01), dx * c + dy * s + self.rng.gauss(0, 0.01))
        nb = (-s, c)
        return Mb, nb


def run_coop(seed, spotter_drop_at=None):
    rng = random.Random(seed)
    w = MockWorker(-1.05, 0.10 * (1 if seed % 2 else -1), 6.0, rng)
    ph, pol = PhaseTracker(), StagingPolicy()
    ph.go("HOPPER_DETECTED"); ph.go("SPOTTER_ASSIGNED"); ph.go("STAGING_APPROACH")
    while True:
        Mb, nb = w.body_obs()
        d = pol.decide(staging_error_from_body(Mb, nb, G.staging_m, "both_legs"))
        if d.action == "accept":
            break
        if d.action == "recovery":
            ph.go("RECOVERY_REQUIRED", d.reason)
            return ph, w
        if d.action == "back_off":
            w.back(0.2)
            continue
        w.turn(d.params["bearing"]); w.forward(d.params["go_m"]); w.turn(d.params["then"])
    w.turn(math.degrees(-w.h) + rng.gauss(0, 1.0))           # face the axis (gyro, ~1 deg error)
    ph.go("SPOTTER_READY"); ph.go("LOCAL_ALIGNMENT")
    assist, gate, t = AssistPolicy(), EntryGate(), 0.0
    steps = 0

    def spot():
        nonlocal steps
        steps += 1
        if spotter_drop_at is not None and steps >= spotter_drop_at:
            return None
        return obs(lat=w.v + rng.gauss(0, 0.006), t=t, conf=0.9)

    def steer(o):                                              # hopper_run.spot_steer: aim at the axis 0.20 m ahead
        target = -math.degrees(math.atan2(o.lateral_m, 0.20))
        target = max(-20.0, min(20.0, target))
        h_est = math.degrees(w.h) + rng.gauss(0, 1.5)
        if abs(target - h_est) >= 2.0:
            w.turn(target - h_est)

    def walk_to(u_stop, zone):
        nonlocal t
        while w.u < u_stop - 0.01:
            t += 1.0
            o = spot()
            dd = assist.choose(zone, o, worker_ok=False, now_mono=t + 0.5, remain_m=-w.u)
            if dd.action == "stop":
                return dd
            if dd.action == "use_spotter":
                steer(o)
            w.forward(min(0.10 if zone == "entry" else 0.10, u_stop - w.u))
        return None

    while True:
        bad = walk_to(-0.30, "entry")
        if bad:
            ph.go(bad.params["phase"], bad.reason)
            return ph, w
        t += 1.0
        o = spot()
        g = gate.decide(None if o is None else o.lateral_m, math.degrees(w.h))
        if g.action == "enter":
            break
        if g.action == "correct":
            w.back(0.20)
            continue
        ph.go("ALIGNMENT_FAILED" if g.action == "recovery" else "OBSERVATION_STALE", g.reason)
        return ph, w
    ph.go("HOPPER_ENTRY")
    bad = walk_to(G.trigger_in_m, "inside")
    if bad:
        ph.go(bad.params["phase"], bad.reason)
        return ph, w
    for s in ("HOPPER_ACTUATION", "HOPPER_RETREAT", "TASK_COMPLETED"):
        ph.go(s)
    return ph, w


def test_mock_coop_flow_reaches_centre():
    ok = 0
    for seed in range(10):
        ph, w = run_coop(seed)
        if ph.phase == "TASK_COMPLETED" and abs(w.v) <= 0.03:
            ok += 1
        assert ph.terminal                                     # never loops forever
    assert ok >= 9, ok


def test_mock_spotter_lost_during_entry_stops():
    ph, w = run_coop(1, spotter_drop_at=2)
    assert ph.phase in ("SPOTTER_UNAVAILABLE", "OBSERVATION_STALE")
    assert w.u < -0.1                                          # stopped before the legs, did not crawl in blind

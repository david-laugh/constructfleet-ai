"""Bridge gate for remote AI action proposals (nav/bridge_gate.py): stale / duplicate / out-of-order / map / FSM /
lease / AI link / pose checks. The example envelope of contracts/ is the reference message."""
import copy
import json
from datetime import datetime, timezone
from pathlib import Path

from localization.nav.bridge_gate import ActionGate

EX = json.loads((Path(__file__).resolve().parents[3] / "contracts" / "examples" /
                 "bridge-ai-envelope.v1.example.json").read_text(encoding="utf-8"))
T0 = datetime(2026, 12, 2, 1, 0, 0, 500000, tzinfo=timezone.utc).timestamp()


def gate():
    now = [T0]
    g = ActionGate("constructfleet-demo-site-v1", 3, clock=lambda: now[0], fsm_state="P7-03")
    g.robots["mechdog-01"] = __import__("localization.nav.bridge_gate", fromlist=["RobotCtx"]).RobotCtx()
    g.set_pose("mechdog-01", (0.82, 0.86, 3.08), T0 - 0.2, 0.04, True, "Tracking")
    g.ai_heartbeat(T0 - 0.1)
    return g, now


def env(**kw):
    e = copy.deepcopy(EX)
    e["_received_at"] = T0
    for k, v in kw.items():
        e[k] = v
    return e


def test_fresh_proposal_is_accepted_once():
    g, now = gate()
    assert g.check(env()) == (True, "accepted")
    assert g.check(env())[1] == "duplicate request_id"
    assert "out of order" in g.check(env(request_id="x2"))[1]               # same sequence 42


def test_stale_and_mismatched_proposals_are_refused():
    g, now = gate()
    now[0] = T0 + 1.5
    assert "stale" in g.check(env(request_id="a", sequence=50))[1]          # ttl 1000 ms from receipt
    g, now = gate()
    assert "map mismatch" in g.check(env(request_id="b", sequence=51, map_version=2))[1]
    assert "FSM state mismatch" in g.check(env(request_id="c", sequence=52, fsm_state="P7-04"))[1]
    g.robots["mechdog-01"].lease_owner = "hopper"
    assert "lease" in g.check(env(request_id="d", sequence=53))[1]


def test_ai_link_and_pose_conditions_block_motion_but_not_stop():
    g, now = gate()
    g.ai_heartbeat(T0 - 5)
    assert g.check(env(request_id="e", sequence=60))[1] == "AI link timeout"
    stop = env(request_id="f", sequence=61)
    stop["payload"] = dict(stop["payload"], action="STOP")
    assert g.check(stop)[0]                                                  # STOP always passes
    g, now = gate()
    g.set_pose("mechdog-01", (0.82, 0.86, 3.08), T0 - 3.0, 0.04, True)
    assert "pose stale" in g.check(env(request_id="g", sequence=62))[1]
    g.set_pose("mechdog-01", (1.10, 0.86, 3.08), T0 - 0.1, 0.04, True)     # robot is 28 cm from the proposal's pose
    assert "different pose" in g.check(env(request_id="h", sequence=63))[1]
    g.set_pose("mechdog-01", (0.82, 0.86, 3.08), T0 - 0.1, 0.30, True)
    assert "uncertain" in g.check(env(request_id="i", sequence=64))[1]


def test_scan_turns_pass_without_pose_but_never_forward():
    g, now = gate()
    g.fsm_state = "SCANNING"
    g.set_pose("mechdog-01", None, None, None, False)                      # no pose at all (not localized yet)
    e = env(request_id="s1", sequence=70, fsm_state="SCANNING")
    e["payload"] = dict(e["payload"], action="TURN_RIGHT_30DEG", scan=True)
    assert g.check(e)[0]
    f = env(request_id="s2", sequence=71, fsm_state="SCANNING")
    f["payload"] = dict(f["payload"], action="FORWARD_10CM", scan=True)
    assert g.check(f) == (False, "scan proposals may only turn in place")
    t = env(request_id="s3", sequence=72, fsm_state="SCANNING")
    t["payload"] = dict(t["payload"], action="TURN_LEFT_15DEG")              # not flagged scan -> pose required
    assert not g.check(t)[0]
    w = env(request_id="s4", sequence=73, fsm_state="P7-03")
    w["payload"] = dict(w["payload"], action="TURN_RIGHT_30DEG", scan=True)  # wrong FSM state: still refused
    assert "FSM state mismatch" in g.check(w)[1]

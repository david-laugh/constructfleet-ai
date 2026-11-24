"""P1 / P2 contract check of the Arduino bridge 0.4.0-a4 over MQTT - DRY BUILD ONLY (no servo signal).

    services/localization/.venv/Scripts/python firmware/mechdog/arduino_bridge/tools/dga_contract.py [--out f.json]

Uses the PC client (localization.robot.mqtt_link.MechDogMqttLink, mqtt_session.json from
`python -m localization.robot.arduino_setup session`) and sends, besides the normal client calls, hand-made commands
(duplicate id, stale robot_t_ms, old sequence, wrong session / boot, out-of-range parameters, retained command).
Refuses to run unless the robot's telemetry says gait == "dry": the motion requests (TURN, FORWARD, BACKWARD) in
this check must never reach real servos. Each case: expected robot answer vs the answer received.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "services" / "localization" / "src"))


def main(argv=None) -> int:
    from localization.robot.mqtt_link import MechDogMqttLink

    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    L = MechDogMqttLink()
    out: list[dict] = []
    try:
        tel = L.wait_telemetry(5.0)
        if tel.get("gait") != "dry" or tel.get("src") != "arduino":
            print(json.dumps({"refused": f"robot gait={tel.get('gait')} src={tel.get('src')}: DRY Arduino build only"}))
            return 2

        def case(name, ok, got, expect):
            out.append({"case": name, "pass": bool(ok), "expect": expect, "got": got})
            print(f"{'PASS' if ok else 'FAIL'} {name}: expect {expect} got {got}", flush=True)

        def raw(action, params=None, seq=None, cid=None, session=None, boot=None, rt="tel", retain=False):
            t = L.wait_telemetry(2.0)
            L._n += 1
            cid = cid or f"x-{L.session_id[:6]}-{L._n}"
            msg = {"command_id": cid, "session_id": L.session_id if session is None else session,
                   "boot_id": t.get("boot_id") if boot is None else boot, "sequence": seq, "action": action,
                   "parameters": params or {}, "max_duration_ms": None,
                   "robot_t_ms": t.get("t_ms") if rt == "tel" else rt, "ttl_ms": 1000}
            L.sent[cid] = time.monotonic()
            L.c.publish(L._t("command"), json.dumps(msg), qos=1, retain=retain)
            return cid

        def answers(cid, wait=1.5):
            time.sleep(wait)
            return [(r.get("status"), r.get("reason")) for r in L.results.get(cid, [])]

        # ---- P1: E-STOP latch, CLEAR, STOP
        case("estop_completed", L.emergency_stop(), "completed", "completed EMERGENCY_STOP")
        time.sleep(0.6)
        t = L.wait_telemetry(2.0)
        case("estop_in_telemetry", t.get("estop") == 1 and t.get("estop_reason") == "operator",
             [t.get("estop"), t.get("estop_reason")], [1, "operator"])
        r = L.turn_left(30)
        case("motion_refused_while_latched", r.status == "rejected" and r.reason == "estop_latched",
             [r.status, r.reason], ["rejected", "estop_latched"])
        case("clear_estop", L.clear_estop(), "completed", "completed CLEAR_ESTOP")
        time.sleep(0.6)
        case("estop_cleared", L.wait_telemetry(2.0).get("estop") == 0, L.tel.get("estop"), 0)
        case("stop_completed", L.stop(), "completed", "completed STOP")

        # ---- P2: contract rejections (same reasons as dgmqtt)
        cid = raw("PING")
        raw("PING", cid=cid)  # same command_id again
        got = answers(cid)
        case("duplicate_id_ignored", got == [("completed", "pong")], got, [("completed", "pong")])
        seq0 = L._next_seq()
        got = answers(raw("TURN_LEFT", {"angle_deg": 30}, seq=seq0, session="000000000000"))
        case("wrong_session", got == [("rejected", "session")], got, [("rejected", "session")])
        got = answers(raw("TURN_LEFT", {"angle_deg": 30}, seq=seq0, boot="ffffff"))
        case("wrong_boot", got == [("rejected", "session")], got, [("rejected", "session")])
        t_ms = L.wait_telemetry(2.0)["t_ms"]
        got = answers(raw("TURN_LEFT", {"angle_deg": 30}, seq=seq0, rt=t_ms - 5000))
        case("stale_robot_t", got == [("rejected", "stale")], got, [("rejected", "stale")])
        got = answers(raw("TURN_LEFT", {"angle_deg": 120}, seq=L._next_seq()))
        case("angle_out_of_range", got and got[0] == ("rejected", "angle_out_of_range"), got, "angle_out_of_range")
        got = answers(raw("BACKWARD", {"step_mm": 50, "duration_ms": 1500}, seq=L._next_seq()))
        case("backward_over_1s", got and got[0] == ("rejected", "ms_out_of_range"), got, "ms_out_of_range")
        got = answers(raw("FORWARD", {"step_mm": 5, "duration_ms": 500}, seq=L._next_seq()))
        case("step_out_of_range", got and got[0] == ("rejected", "step_out_of_range"), got, "step_out_of_range")
        got = answers(raw("JUMP", seq=L._next_seq()))
        case("unknown_action", got == [("rejected", "unknown_action")], got, [("rejected", "unknown_action")])
        # forward judged on the ultrasonic (whatever is in front now: accepted only if >= 16.5 cm and no near lock)
        cm = L.wait_telemetry(2.0).get("sonar_cm")
        nl = L.tel.get("near_lock")
        got = answers(raw("FORWARD", {"step_mm": 50, "duration_ms": 500}, seq=L._next_seq()), 2.0)
        exp = "accepted" if (cm is not None and cm - 1.5 >= 15 and not (nl and cm >= 30)) else "rejected"
        case("forward_sonar_gate", bool(got) and got[0][0] == exp, [got, cm, nl], f"{exp} (cm={cm}, near_lock={nl})")
        L.stop()
        time.sleep(1.0)
        # a motion that runs (DRY), then STOP in the middle -> final "stopped"/"stop"
        seq = L._next_seq()
        cid = raw("TURN_RIGHT", {"angle_deg": 45}, seq=seq)
        time.sleep(1.0)
        mid = L.wait_telemetry(2.0)
        L.stop()
        got = answers(cid, 1.5)
        case("turn_runs_then_stop", ("accepted", None) in got and ("stopped", "stop") in got and
             mid.get("state") == "turn", [got, mid.get("state"), mid.get("action")], "accepted, state=turn, stopped/stop")
        got = answers(raw("TURN_LEFT", {"angle_deg": 30}, seq=seq), 1.0)  # same sequence again
        case("old_sequence", got == [("rejected", "old_sequence")], got, [("rejected", "old_sequence")])
        # Retained commands: a broker delivers a retained message WITH the retain flag only on (re)subscribe; to a
        # client already subscribed it arrives as a normal message. The robot-side check therefore needs a
        # reconnect to be tested (11-23: retained PING + serial `reboot` -> no result, bad +1; README 10-5).
        # link loss is NOT tested here (needs Wi-Fi drop): see README 10-5 P1
    finally:
        try:
            L.stop()
        finally:
            L.close()
    res = {"cases": out, "passed": sum(c["pass"] for c in out), "failed": sum(not c["pass"] for c in out),
           "time": time.strftime("%Y-%m-%dT%H:%M:%S")}
    if a.out:
        Path(a.out).write_text(json.dumps(res, indent=2, ensure_ascii=False, default=str), encoding="utf-8")
    print(json.dumps({"passed": res["passed"], "failed": res["failed"]}))
    return 0 if not res["failed"] else 1


if __name__ == "__main__":
    sys.exit(main())

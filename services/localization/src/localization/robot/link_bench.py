"""Same-protocol link measurement for the UDP (dgnet) and MQTT (dgmqtt) transports on the real robot.

Phase 1 "idle":   robot standing, ping at ~5 Hz for --secs seconds.
Phase 2 "motion": --turns in-place turns of +-45 deg (motors driven, robot stays on its spot). Needs
                  --confirm-motion (user approval) and >= 30 cm free space around the robot.
Recorded per phase: round trips / losses, motion results (link_timeout = robot stopped itself), robot reboot
(UDP: robot clock went backwards; MQTT: boot_id changed), heap, average control-cycle period, MQTT telemetry
arrival statistics. Output: data/outputs/robot_bridge/link_bench_<transport>_<time>.json

    python -m localization.robot.link_bench udp  --secs 60 --turns 8 --confirm-motion
    python -m localization.robot.link_bench mqtt --secs 60 --turns 8 --confirm-motion
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

from localization.robot.bridge import BridgeError, MechDogWifiBridge
from localization.robot.mqtt_link import MechDogMqttLink, _q

OUT_DIR = Path(__file__).resolve().parents[3] / "data" / "outputs" / "robot_bridge"


def _rtt(xs, lost):
    return {"replies": len(xs), "lost": lost, "p50": _q(xs, 0.5), "p95": _q(xs, 0.95), "max": max(xs) if xs else None}


def _probe(b, kind):
    """(robot t_ms, loops, boot marker, heap dict) - one status read."""
    if kind == "udp":
        st = b.get_status()
        net = b.ping().get("net", {})
        return st["t_ms"], st["loops"], None, {k: net.get(k) for k in ("heap_free", "idf_free", "idf_largest",
                                                                        "idf_min_free", "drops", "reconnects")}
    tel = b.wait_telemetry(3.0)
    st = b.request_status() or {}
    return tel["t_ms"], tel.get("loops"), tel["boot_id"], {k: st.get(k) for k in (
        "heap_free", "idf_free", "idf_largest", "idf_min_free", "wifi_drops", "mqtt_drops", "mqtt_connects")}


def run(kind: str, secs: float, turns: int, motion: bool) -> dict:
    b = MechDogWifiBridge() if kind == "udp" else MechDogMqttLink()
    rep = {"transport": kind, "start": time.strftime("%Y-%m-%dT%H:%M:%S"), "phases": {}}
    p0 = _probe(b, kind)
    rep["probe_start"] = {"t_ms": p0[0], "loops": p0[1], "boot": p0[2], "heap": p0[3]}
    # ---- idle
    n0, l0, t0 = len(b.rtt_ms), b.lost, time.monotonic()
    errors = 0
    while time.monotonic() - t0 < secs:
        try:
            b.ping()
        except (BridgeError, OSError):
            errors += 1
        time.sleep(0.2)
    ph = {"secs": round(time.monotonic() - t0, 1), "rtt_ms": _rtt(b.rtt_ms[n0:], b.lost - l0), "call_errors": errors}
    if kind == "mqtt":
        ph["telemetry"] = b.telemetry_stats(since=t0)
    rep["phases"]["idle"] = ph
    # ---- motion (in-place turns)
    if motion and turns:
        b.clear_estop()
        n0, l0, t0 = len(b.rtt_ms), b.lost, time.monotonic()
        res = []
        for i in range(turns):
            try:
                r = b.turn_left(45) if i % 2 == 0 else b.turn_right(45)
                res.append({"status": r.status, "reason": r.reason, "run_ms": r.run_ms, "yaw": r.yaw_deg})
            except (BridgeError, OSError) as e:
                res.append({"status": "error", "reason": str(e)[:80]})
                time.sleep(3.0)
            time.sleep(0.5)
        ph = {"secs": round(time.monotonic() - t0, 1), "turns": res,
              "link_timeouts": sum(1 for r in res if r["reason"] == "link_timeout"),
              "lost_or_error": sum(1 for r in res if r["status"] in ("lost", "error")),
              "rtt_ms_during_motion": _rtt(b.rtt_ms[n0:], b.lost - l0)}
        if kind == "mqtt":
            ph["telemetry"] = b.telemetry_stats(since=t0)
        rep["phases"]["motion"] = ph
        try:
            b.emergency_stop()
        except (BridgeError, OSError):
            rep["estop_failed"] = True
    try:
        p1 = _probe(b, kind)
        rep["probe_end"] = {"t_ms": p1[0], "loops": p1[1], "boot": p1[2], "heap": p1[3]}
        rep["robot_rebooted"] = (p1[0] < p0[0]) if kind == "udp" else (p1[2] != p0[2])
        if p1[1] is not None and p0[1] is not None and p1[1] > p0[1]:
            rep["control_cycle_ms_avg"] = round((p1[0] - p0[0]) / (p1[1] - p0[1]), 2)
    except (BridgeError, OSError) as e:
        rep["probe_end"] = {"error": str(e)[:120]}
        rep["robot_rebooted"] = None
    b.close()
    return rep


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("transport", choices=["udp", "mqtt"])
    ap.add_argument("--secs", type=float, default=60.0)
    ap.add_argument("--turns", type=int, default=8)
    ap.add_argument("--confirm-motion", action="store_true")
    a = ap.parse_args(argv)
    rep = run(a.transport, a.secs, a.turns, a.confirm_motion)
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    out = OUT_DIR / f"link_bench_{a.transport}_{time.strftime('%Y%m%dT%H%M%S')}.json"
    out.write_text(json.dumps(rep, indent=2, default=str), encoding="utf-8")
    print(json.dumps(rep, indent=2, default=str))
    print("->", out)
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""가짜 로봇 N대 — 대시보드 화면을 로봇 없이 시험한다.

팀 로봇 브리지(dgmqtt.py)와 같은 토픽·필드로 telemetry(5 Hz)·status(retained)를 보내고,
command 의 EMERGENCY_STOP / STOP / CLEAR_ESTOP / PING 에 command_result 로 답한다. 걷기는 흉내 내지 않는다.

    mosquitto -p 1883
    python fake_robots.py --count 4 --battery 7.6 --drain 0.01 --process
"""
from __future__ import annotations

import argparse
import json
import math
import random
import time

import paho.mqtt.client as mqtt

PREFIX = "dogistics/robots"
STAGES = ["P0-01", "P0-06", "P1-04", "P1-05b", "P2-03", "P2-04b", "P3-02", "P4-03", "P5-05a", "P6-02b"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--count", type=int, default=4)
    ap.add_argument("--battery", type=float, default=7.8, help="시작 전압 [V]")
    ap.add_argument("--drain", type=float, default=0.005, help="초당 전압 감소 [V/s] (경고 색 시험용)")
    ap.add_argument("--process", action="store_true", help="공정 상태도 10 s 마다 다음 단계로 보냄")
    a = ap.parse_args()

    ids = [f"mechdog-{i:02d}" for i in range(1, a.count + 1)]
    boot = {rid: f"fb{random.randrange(16**4):04x}" for rid in ids}
    st = {rid: {"estop": 0, "reason": None, "bat": a.battery - i * 0.15, "seq": 0} for i, rid in enumerate(ids)}
    session = "fake-session"

    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="fake-robots")

    def status(rid, online=True):
        s = st[rid]
        c.publish(f"{PREFIX}/{rid}/status", json.dumps({
            "robot_id": rid, "connection": "online" if online else "offline", "node": "fake", "bridge": "fake",
            "boot_id": boot[rid], "session_id": session, "estop": s["estop"], "estop_reason": s["reason"]}),
            qos=0, retain=True)

    def result(rid, cid, status_, reason):
        c.publish(f"{PREFIX}/{rid}/command_result", json.dumps({
            "robot_id": rid, "command_id": cid, "sequence": None, "status": status_, "reason": reason,
            "boot_id": boot[rid], "t_ms": int(time.monotonic() * 1000)}))

    def on_message(_c, _u, msg):
        rid = msg.topic.split("/")[2]
        try:
            m = json.loads(msg.payload)
            cid, act = m["command_id"], str(m["action"]).upper()
        except (ValueError, KeyError):
            return
        s = st[rid]
        if act in ("EMERGENCY_STOP", "STOP"):
            if act == "EMERGENCY_STOP":
                s["estop"], s["reason"] = 1, "estop"
            result(rid, cid, "completed", act)
            status(rid)
            print(rid, act)
            return
        if m.get("session_id") != session or m.get("boot_id") != boot[rid]:
            result(rid, cid, "rejected", "session")
            return
        if act == "CLEAR_ESTOP":
            s["estop"], s["reason"] = 0, None
            result(rid, cid, "completed", act)
            status(rid)
            print(rid, act)
        elif act == "PING":
            result(rid, cid, "completed", "pong")
        else:
            result(rid, cid, "rejected", "unknown_action")

    def on_connect(cl, *_):
        cl.subscribe(f"{PREFIX}/+/command", qos=1)
        for rid in ids:
            status(rid)

    c.on_connect = on_connect
    c.on_message = on_message
    c.will_set(f"{PREFIX}/{ids[0]}/status", json.dumps({"robot_id": ids[0], "connection": "offline"}), retain=True)
    c.connect(a.host, a.port, keepalive=15)
    c.loop_start()
    print(f"가짜 로봇 {len(ids)}대 시작 ({a.host}:{a.port}). Ctrl+C 로 끝.")
    t0 = time.monotonic()
    stage = -1
    try:
        while True:
            now = time.monotonic()
            for rid in ids:
                s = st[rid]
                s["seq"] += 1
                s["bat"] = max(6.2, s["bat"] - a.drain * 0.2)
                c.publish(f"{PREFIX}/{rid}/telemetry", json.dumps({
                    "robot_id": rid, "seq": s["seq"], "t_ms": int(now * 1000), "boot_id": boot[rid],
                    "state": "idle", "action": None, "ready": 1, "estop": s["estop"], "estop_reason": s["reason"],
                    "near_lock": 0, "link_ok": 1, "sonar_cm": round(40 + 10 * random.random(), 1),
                    "yaw_deg": 0.0, "battery_mv": int(s["bat"] * 1000), "rssi": -55 - random.randrange(10)}))
            for i, rid in enumerate(ids):   # 가짜 위치: 3 m × 2 m 현장 안에서 타원을 그리며 이동 (RobotPose v1 필드)
                ang = (now - t0) * 0.15 + i * math.pi / 2
                c.publish(f"{PREFIX}/{rid}/pose", json.dumps({
                    "schema_version": "robot-pose.v1", "robot_id": rid, "map_id": "fake", "timestamp": None,
                    "x_m": round(1.5 + 0.9 * math.cos(ang), 3), "y_m": round(1.0 + 0.6 * math.sin(ang), 3),
                    "heading_rad": round(ang + math.pi / 2, 3), "uncertainty": {}, "tracking_status": "fake"}))
            if a.process and int((now - t0) // 10) != stage:
                stage = int((now - t0) // 10)
                sid = STAGES[stage % len(STAGES)]
                c.publish("dogistics/process/state", json.dumps({
                    "schema_version": "process-state.v1", "process_id": "fake", "state_id": sid,
                    "status": "running", "reason": "가짜 공정"}, ensure_ascii=False), qos=1, retain=True)
            time.sleep(0.2)
    except KeyboardInterrupt:
        for rid in ids:
            status(rid, online=False)
        time.sleep(0.3)
        c.loop_stop()


if __name__ == "__main__":
    main()

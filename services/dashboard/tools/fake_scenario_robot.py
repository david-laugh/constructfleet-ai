"""시험 동작 연습용 가짜 로봇 — mqtt_robot.py(RobotCommand v1)처럼 답한다. 실제 로봇 없이 대시보드 --scenario 를 시험할 때.

    python tools/fake_scenario_robot.py                 # 브로커 127.0.0.1:1883, mechdog-01
    python tools/fake_scenario_robot.py --fast 5        # 5배 빠르게

- 받은 명령마다 accepted → (어림 시간 뒤) completed. 실행 중 새 명령/stop 이 오면 이전 것은 superseded.
- PC 하트비트를 한 번도 못 받았으면 move·turn·내장 동작을 rejected (실제 로봇과 같음).
- presets 목록 밖의 내장 동작은 rejected — 로봇 ct_config.json 의 presets 를 고쳐야 하는 경우를 미리 보여 준다.
"""
from __future__ import annotations

import argparse
import json
import math
import threading
import time

import sys

import paho.mqtt.client as mqtt

sys.stdout.reconfigure(errors="replace")   # Windows 콘솔(cp949)에서 기호 때문에 죽지 않게

PRESETS = ["left_foot_kick", "right_foot_kick", "stand_four_legs",          # mqtt_robot 기본값
           "stand_two_legs", "sit_dowm", "go_prone", "scrape_a_bow"]        # 시험 동작용으로 더할 것


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--robot-id", default="mechdog-01")
    ap.add_argument("--prefix", default="dogistics/v1/robots")
    ap.add_argument("--fast", type=float, default=1.0, help="시간을 이 배수만큼 빠르게")
    ap.add_argument("--default-presets", action="store_true", help="mqtt_robot 기본 presets 3개만 허용 (설정 안 고친 로봇 흉내)")
    a = ap.parse_args()
    presets = PRESETS[:3] if a.default_presets else PRESETS
    t_cmd, t_res, t_hb = f"{a.prefix}/{a.robot_id}/command", f"{a.prefix}/{a.robot_id}/command/result", f"{a.prefix}/all/heartbeat"
    state = {"active": None, "last_hb": None, "height": 0}
    lock = threading.Lock()
    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"fake-scn-{a.robot_id}")

    def res(cid, status, code=None, msg=""):
        c.publish(t_res, json.dumps({"schema_version": "command-result.v1", "command_id": cid, "robot_id": a.robot_id,
                                     "status": status, "error": None if code is None else {"code": code, "message": msg}}))

    def finish(cid):
        with lock:
            if state["active"] == cid:
                state["active"] = None
                res(cid, "completed")
                print(f"  done {cid}")

    def on_msg(_c, _u, m):
        if m.topic == t_hb:
            state["last_hb"] = time.time()
            return
        cmd = json.loads(m.payload)
        cid, act, p = cmd["command_id"], cmd.get("action"), cmd.get("parameters") or {}
        hb_ok = state["last_hb"] is not None and time.time() - state["last_hb"] < 2.0
        with lock:
            if act in ("stop", "emergency_stop"):
                if state["active"]:
                    res(state["active"], "superseded")
                    state["active"] = None
                res(cid, "accepted"); res(cid, "completed")
                print(f"STOP {cid}")
                return
            if act in ("move", "turn", "run_preset_action") and not hb_ok:
                res(cid, "rejected", "safety_stop", "no PC heartbeat"); print(f"reject {act}: no heartbeat"); return
            if act == "run_preset_action" and p.get("preset_name") not in presets:
                res(cid, "rejected", "invalid_parameters", f"preset_name must be one of {presets}")
                print(f"reject preset {p.get('preset_name')}"); return
            if act == "move":
                d = p["distance_m"]
                t = abs(d) * 100 / (9.1 if d > 0 else 6.8)
                desc = f"move {d * 100:+.0f} cm (자세 {state['height']} mm)"
            elif act == "turn":
                deg = math.degrees(p["angle_rad"])
                t, desc = abs(deg) / 10.5, f"turn {deg:+.0f}°"
            elif act == "set_posture":
                state["height"] = p.get("height_mm", 0)
                t, desc = p.get("duration_ms", 800) / 1000, f"posture {state['height']} mm"
            elif act == "run_preset_action":
                t, desc = 4.0, f"preset {p['preset_name']}"
            else:
                res(cid, "rejected", "unsupported_action", act); return
            if state["active"]:
                res(state["active"], "superseded")
            state["active"] = cid
            res(cid, "accepted")
        print(f"run {desc}  ({t:.1f} s)")
        threading.Timer((t + 0.5) / a.fast, finish, args=(cid,)).start()

    c.on_message = on_msg
    c.on_connect = lambda cl, *_: cl.subscribe([(t_cmd, 1), (t_hb, 0)])
    c.connect(a.host, a.port)
    print(f"가짜 로봇 {a.robot_id} — {t_cmd} 대기 (Ctrl+C 끝)")
    c.loop_forever()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""가짜 MechDog 1대 — 팀장님 로봇 코드(dgbridge.py + dgmqtt.py)를 PC 에서 그대로 실행한다 (Part D, D-03 시험용).

로봇 코드는 고치지 않고 `localization.robot.mpy_sim.load_firmware()` 로 불러온다. 그래서 명령 검사
(세션·부팅 번호, robot_t_ms 유효 시간, sequence, 전진 거절 규칙, 후진 1초 제한, 하트비트 끊김 정지)가
실제 로봇과 같다. 이 파일이 흉내 내는 것은 몸(다리·초음파·자이로)과 현장뿐이다.

* 시계 배속 (--speed k): 로봇 시계가 k 배 빨리 감. 로봇 코드 안의 시간(명령 유효 시간, 하트비트 1.5 s, 정지 후
  0.6 s 대기)은 모두 로봇 시계 기준이라 k 배 빨라지고, PC 쪽(process_mqtt.py)도 하트비트를 k 배 자주 보낸다.
* 몸: move(step, turn) → 전진 속도는 step 에 따라 (step 50 = 9.1 cm/s, step 100 = 15.6 cm/s 사이를 직선으로,
  이성민 측정), 후진 step 50 = 6.8 cm/s, 제자리 회전 10 °/s. 옆 밀림·오차 없음.
* 초음파: 앞 방향 직선이 처음 만나는 것까지 거리 (현장 벽, 판대기, 자재, 인형, 다른 로봇).
  판대기·자재에 붙어 있으면(4 cm 이하) 4 cm 로 고정, 붙은 채 전진하면 그 물체를 미는 것으로 보고 후진·제자리
  회전 전까지 4 cm 유지 (물체 위치는 이동이 끝난 뒤 공정 엔진이 다시 보냄).
  10 cm 이하에서 실제 센서가 엉뚱한 값을 내는 현상(dgbridge.py 머리말)은 흉내 내지 않는다.
* 현장: `dogistics/sim/world` (공정 엔진이 보냄, 판대기·자재·인형 위치), 다른 로봇은 `dogistics/sim/robots/+/pose`.
* 이 로봇의 실제 위치는 `dogistics/sim/robots/<id>/pose` 로 보냄 (실제 시스템에서는 Localization 이 주는 값 대신).
* `dogistics/sim/robots/<id>/kill` 을 받으면 프로세스가 바로 끝남 (통신 끊김 시험, 브로커가 offline 을 대신 알림).

    python bridge_robot.py --id mechdog-01 --x 0.6 --y 0.2 --heading 90 --port 18831 --session sim --speed 5
    (보통은 process_mqtt.py 가 4대를 띄운다)
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import threading
import time as _time
from pathlib import Path

SRC = Path(__file__).resolve().parents[2] / "localization" / "src"
sys.path.insert(0, str(SRC))
from localization.robot import mpy_sim  # noqa: E402  (팀장님 코드: 로봇 펌웨어를 CPython 에서 불러오는 부분)

import paho.mqtt.client as mqtt  # noqa: E402

CONTACT_M = 0.04          # 판대기·자재에 붙었다고 보는 거리
ROBOT_R = 0.08            # 다른 로봇 몸 반지름 (위치는 앞쪽 초음파 자리, 몸 중심은 그 뒤 8 cm)
FIELD_M = 3.0


def v_forward(step):      # m/s, 이성민 측정 step 50 → 9.1, step 100 → 15.6 cm/s
    return (9.1 + (step - 50) * 0.13) / 100.0


def v_backward(step):     # m/s, step -50 → 6.8 cm/s (다른 step 은 비례로 가정)
    return 6.8 * step / 50 / 100.0


class ScaledTime(mpy_sim.MpyTime):
    """로봇 시계를 k 배 빠르게."""

    def __init__(self, k: float):
        super().__init__()
        self.k = k

    def ticks_ms(self):
        return int((_time.monotonic() - self._t0) * 1000 * self.k)

    def ticks_us(self):
        return int((_time.monotonic() - self._t0) * 1e6 * self.k)

    def sleep_ms(self, ms):
        _time.sleep(ms / 1000 / self.k)


class Body:
    """현장 위의 로봇 몸. 위치는 앞쪽 초음파 자리 (m), 방향 deg (90 = +y, 왼쪽 회전 +)."""

    def __init__(self, rid, x, y, heading, clock: ScaledTime):
        self.rid, self.x, self.y, self.hd = rid, x, y, math.radians(heading)
        self.clock = clock
        self.cmd = (0, 0)
        self.t = clock.ticks_ms()
        self.lock = threading.Lock()
        self.world: dict = {}
        self.others: dict[str, tuple[float, float, float]] = {}
        self.pushing = False   # 판대기·자재에 붙어 미는 중 (후진하거나 제자리 회전하면 풀림)

    def _advance(self):
        now = self.clock.ticks_ms()
        dt, self.t = (now - self.t) / 1000.0, now
        step, turn = self.cmd
        rate = math.radians(10.0) * (turn / 30.0)
        if step > 0:
            v = v_forward(step)
            self.hd += rate * dt * 0.3
        elif step < 0:
            v = -v_backward(-step)
        else:
            v = 0.0
            self.hd += rate * dt
        self.x += math.cos(self.hd) * v * dt
        self.y += math.sin(self.hd) * v * dt

    def move(self, step, turn):
        with self.lock:
            self._advance()
            self.cmd = (step, turn)
            if step < 0 or (step == 0 and turn != 0):
                self.pushing = False

    def pose(self):
        with self.lock:
            self._advance()
            return self.x, self.y, math.degrees(self.hd)

    def front_m(self) -> float:
        """앞 방향 직선이 처음 만나는 물체까지 거리 (m)."""
        with self.lock:
            self._advance()
            if self.pushing:
                return CONTACT_M   # 미는 물체는 로봇과 같이 감 (공정 엔진이 이동 뒤 위치를 다시 보냄)
            x, y, c, s = self.x, self.y, math.cos(self.hd), math.sin(self.hd)
        hits = []
        for wall, comp, p in ((FIELD_M, c, x), (0.0, c, x), (FIELD_M, s, y), (0.0, s, y)):
            if abs(comp) > 1e-6:
                t = (wall - p) / comp
                if t > 0:
                    hits.append((t, "wall"))
        w = self.world
        pl = w.get("plank")
        if pl and abs(s) > 1e-6:   # 판대기: x 방향으로 놓인 선분 (cx ± len/2, cy)
            t = (pl["cy"] - y) / s
            if t > -CONTACT_M and abs(x + c * t - pl["cx"]) <= pl["len"] / 2:
                hits.append((max(t, 0.0), "push"))
        circles = [(m["x"], m["y"], m.get("r", 0.07), "push") for m in w.get("materials", [])]
        circles += [(d[0], d[1], 0.05, "doll") for d in w.get("dolls", [])]
        circles += [(ox - ROBOT_R * math.cos(math.radians(oh)), oy - ROBOT_R * math.sin(math.radians(oh)), ROBOT_R,
                     "robot") for rid, (ox, oy, oh) in self.others.items() if rid != self.rid]
        for cx, cy, r, kind in circles:
            fx, fy = cx - x, cy - y
            along = fx * c + fy * s
            perp2 = fx * fx + fy * fy - along * along
            if perp2 <= r * r and along > -r:
                t = along - math.sqrt(r * r - perp2)
                if t > -CONTACT_M:
                    hits.append((max(t, 0.0), kind))
        if not hits:
            return 9.99
        t, kind = min(hits)
        if kind == "push" and t <= CONTACT_M:
            if self.cmd[0] > 0:
                self.pushing = True
            return CONTACT_M   # 붙어서 밀고 가는 중: 거리 그대로
        return t


class Sonar:
    def __init__(self, body):
        self.body = body

    def getDistance(self):   # 보정식의 역 (dgbridge: sensor = 0.9438*true + 5.21)
        cm = self.body.front_m() * 100.0
        return 6553.5 if cm > 400 else round(0.9438 * cm + 5.21, 1)


class Imu:
    def __init__(self, body):
        self.body = body

    def read_gyro_data(self):
        step, turn = self.body.cmd
        return [0.0, 0.0, 10.0 * (turn / 30.0) * (1.0 if step == 0 else 0.3)]

    def read_angle(self):
        return [0.0, 0.0]


class Dog:
    def __init__(self, body):
        self.body = body

    def move(self, step, turn):
        self.body.move(step, turn)


def main():
    ap = argparse.ArgumentParser(description="가짜 MechDog 1대 (팀장님 로봇 코드 그대로 + 흉내 낸 몸)")
    ap.add_argument("--id", required=True)
    ap.add_argument("--x", type=float, required=True)
    ap.add_argument("--y", type=float, required=True)
    ap.add_argument("--heading", type=float, default=90.0)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=18831)
    ap.add_argument("--session", default="sim-session")
    ap.add_argument("--speed", type=float, default=5.0)
    ap.add_argument("--cfg", default="{}", help='dgbridge CFG 바꿀 값 JSON (예: {"stop_cm": -100})')
    a = ap.parse_args()

    clock = ScaledTime(a.speed)
    br, net = mpy_sim.load_firmware()
    br.time = net.time = clock
    body = Body(a.id, a.x, a.y, a.heading, clock)

    # 현장·다른 로봇 위치 받기, 내 위치 보내기 (로봇 코드의 MQTT 와 별개인 시험용 연결)
    sim = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"sim-body-{a.id}")
    base = f"dogistics/sim/robots/{a.id}"

    def on_msg(c, u, m):
        try:
            d = json.loads(m.payload)
        except Exception:
            return
        if m.topic == "dogistics/sim/world":
            body.world = d
        elif m.topic == f"{base}/kill":
            print(f"{a.id}: kill → 종료", flush=True)
            os._exit(0)
        elif m.topic.endswith("/pose"):
            body.others[d["robot_id"]] = (d["x"], d["y"], d["heading_deg"])

    sim.on_message = on_msg
    sim.on_connect = lambda c, u, f, rc, p=None: (c.subscribe("dogistics/sim/world", 1),
                                                   c.subscribe("dogistics/sim/robots/+/pose", 0),
                                                   c.subscribe(f"{base}/kill", 1))
    sim.connect(a.host, a.port, keepalive=10)
    sim.loop_start()

    def pose_loop():
        while True:
            x, y, h = body.pose()
            sim.publish(f"{base}/pose", json.dumps({"robot_id": a.id, "x": round(x, 4), "y": round(y, 4),
                                                    "heading_deg": round(h, 2)}), qos=0)
            _time.sleep(0.05)

    threading.Thread(target=pose_loop, daemon=True).start()
    cfg = json.loads(a.cfg)
    print(f"{a.id}: 시작 ({a.x:.2f}, {a.y:.2f}) {a.heading:.0f}° 배속 {a.speed} cfg {cfg}", flush=True)
    net.run(None, None, a.host, a.port, None, None, a.id, a.session, dog=Dog(body), sonar=Sonar(body),
            imu=Imu(body), battery=lambda: 8000, **cfg)


if __name__ == "__main__":
    main()

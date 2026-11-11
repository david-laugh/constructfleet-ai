"""Run the REAL robot firmware (dgbridge.py + dgmqtt.py) on CPython as a mock robot.

* MicroPython shims: `time` (ticks_*), `gc` (mem_free), and a CPython port of `umqtt.simple` (same packet code,
  socket wrapped with MicroPython read/write semantics) - so the firmware's MQTT path is exercised byte for byte
  against a real Mosquitto broker.
* Virtual MechDog in a rectangular room: move(step, turn) -> ~9 cm/s forward or ~10 deg/s turn (real-time
  integration), ultrasonic = calibrated-inverse raw value of the distance to the wall ahead, gyro z with a bias.

    python -m localization.robot.mpy_sim --host 172.30.1.89 --port 1883       (credentials from data/secrets)

This is a simulation for PC-side verification only; it says nothing about the real robot's Wi-Fi.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import socket
import struct
import sys
import threading
import time as _time
import types
from pathlib import Path

FW_DIR = Path(__file__).resolve().parents[5] / "firmware" / "mechdog" / "dogistics_bridge"


# ------------------------------------------------------------------ MicroPython shims
class MpyTime:
    def __init__(self):
        self._t0 = _time.monotonic()

    def ticks_ms(self):
        return int((_time.monotonic() - self._t0) * 1000)

    def ticks_us(self):
        return int((_time.monotonic() - self._t0) * 1e6)

    def ticks_add(self, a, b):
        return a + b

    def ticks_diff(self, a, b):
        return a - b

    def sleep_ms(self, ms):
        _time.sleep(ms / 1000)

    def time(self):
        return _time.time()


class MpyGC:
    @staticmethod
    def collect():
        pass

    @staticmethod
    def mem_free():
        return 100000

    @staticmethod
    def mem_alloc():
        return 0


def _b(x):
    return x.encode() if isinstance(x, str) else bytes(x)


class _Sock:
    """CPython socket with MicroPython stream semantics (read(n) -> None when non-blocking and nothing waits)."""

    def __init__(self, s: socket.socket):
        self.s = s

    def setblocking(self, flag):
        self.s.setblocking(flag)

    def settimeout(self, t):
        self.s.settimeout(t)

    def read(self, n):
        buf = b""
        while len(buf) < n:
            try:
                d = self.s.recv(n - len(buf))
            except BlockingIOError:
                if not buf:
                    return None
                _time.sleep(0.001)
                continue
            if not d:
                return buf
            buf += d
        return buf

    def write(self, b, n=None):
        b = _b(b)
        if n is not None:
            b = b[:n]
        self.s.sendall(b)
        return len(b)

    def close(self):
        self.s.close()


class MQTTException(Exception):
    pass


class MQTTClient:
    """Port of micropython-lib umqtt.simple (MQTT 3.1.1, QoS 0/1)."""

    def __init__(self, client_id, server, port=0, user=None, password=None, keepalive=0, ssl=False, ssl_params=None):
        self.client_id = client_id
        self.sock = None
        self.server = server
        self.port = port or 1883
        self.pid = 0
        self.cb = None
        self.user = user
        self.pswd = password
        self.keepalive = keepalive
        self.lw_topic = None
        self.lw_msg = None
        self.lw_qos = 0
        self.lw_retain = False

    def _send_str(self, s):
        s = _b(s)
        self.sock.write(struct.pack("!H", len(s)))
        self.sock.write(s)

    def _recv_len(self):
        n = 0
        sh = 0
        while True:
            b = self.sock.read(1)[0]
            n |= (b & 0x7F) << sh
            if not b & 0x80:
                return n
            sh += 7

    def set_callback(self, f):
        self.cb = f

    def set_last_will(self, topic, msg, retain=False, qos=0):
        self.lw_topic, self.lw_msg, self.lw_qos, self.lw_retain = topic, msg, qos, retain

    def connect(self, clean_session=True):
        self.sock = _Sock(socket.create_connection((self.server, self.port), timeout=5))
        premsg = bytearray(b"\x10\0\0\0\0\0")
        msg = bytearray(b"\x04MQTT\x04\x02\0\0")
        sz = 10 + 2 + len(self.client_id)
        msg[6] = clean_session << 1
        if self.user is not None:
            sz += 2 + len(self.user) + 2 + len(self.pswd)
            msg[6] |= 0xC0
        if self.keepalive:
            msg[7] |= self.keepalive >> 8
            msg[8] |= self.keepalive & 0x00FF
        if self.lw_topic:
            sz += 2 + len(self.lw_topic) + 2 + len(self.lw_msg)
            msg[6] |= 0x4 | (self.lw_qos & 0x1) << 3 | (self.lw_qos & 0x2) << 3
            msg[6] |= self.lw_retain << 5
        i = 1
        while sz > 0x7F:
            premsg[i] = (sz & 0x7F) | 0x80
            sz >>= 7
            i += 1
        premsg[i] = sz
        self.sock.write(premsg, i + 2)
        self.sock.write(msg)
        self._send_str(self.client_id)
        if self.lw_topic:
            self._send_str(self.lw_topic)
            self._send_str(self.lw_msg)
        if self.user is not None:
            self._send_str(self.user)
            self._send_str(self.pswd)
        resp = self.sock.read(4)
        if not resp or resp[0] != 0x20 or resp[1] != 0x02:
            raise MQTTException("bad CONNACK %r" % (resp,))
        if resp[3] != 0:
            raise MQTTException(resp[3])
        return resp[2] & 1

    def disconnect(self):
        self.sock.write(b"\xe0\0")
        self.sock.close()

    def ping(self):
        self.sock.write(b"\xc0\0")

    def publish(self, topic, msg, retain=False, qos=0):
        topic, msg = _b(topic), _b(msg)
        pkt = bytearray(b"\x30\0\0\0")
        pkt[0] |= qos << 1 | retain
        sz = 2 + len(topic) + len(msg)
        if qos > 0:
            sz += 2
        i = 1
        while sz > 0x7F:
            pkt[i] = (sz & 0x7F) | 0x80
            sz >>= 7
            i += 1
        pkt[i] = sz
        self.sock.write(pkt, i + 1)
        self._send_str(topic)
        if qos > 0:
            self.pid += 1
            struct.pack_into("!H", pkt, 0, self.pid)
            self.sock.write(pkt, 2)
        self.sock.write(msg)

    def subscribe(self, topic, qos=0):
        topic = _b(topic)
        pkt = bytearray(b"\x82\0\0\0")
        self.pid += 1
        struct.pack_into("!BH", pkt, 1, 2 + 2 + len(topic) + 1, self.pid)
        self.sock.write(pkt)
        self._send_str(topic)
        self.sock.write(bytes((qos,)))
        while True:
            op = self.wait_msg()
            if op == 0x90:
                resp = self.sock.read(4)
                if resp[1] != pkt[2] or resp[2] != pkt[3] or resp[3] == 0x80:
                    raise MQTTException(resp[3])
                return

    def wait_msg(self):  # pragma: no cover - dgmqtt overrides it
        raise NotImplementedError

    def check_msg(self):
        self.sock.setblocking(False)
        return self.wait_msg()


# ------------------------------------------------------------------ virtual MechDog in a room
class World:
    """Rectangular room (x 0..W, y 0..H, metres), robot pose x, y, heading h (rad, CCW). Real-time integration."""

    def __init__(self, w=3.0, h=2.5, x=0.6, y=1.2, heading=0.0, v_cm_s=9.0, rate_deg_s=10.0):
        self.w, self.h, self.x, self.y, self.hd = w, h, x, y, heading
        self.v, self.rate = v_cm_s / 100.0, math.radians(rate_deg_s)
        self.cmd = (0, 0)
        self.t = _time.monotonic()
        self.lock = threading.Lock()
        self.bumped = False

    def _advance(self):
        now = _time.monotonic()
        dt, self.t = now - self.t, now
        step, turn = self.cmd
        if step > 0:
            self.x += math.cos(self.hd) * self.v * dt
            self.y += math.sin(self.hd) * self.v * dt
            if not (0.08 < self.x < self.w - 0.08 and 0.08 < self.y < self.h - 0.08):
                self.bumped = True
            self.hd += self.rate * (turn / 30.0) * dt * 0.3
        elif turn:
            self.hd += self.rate * (turn / 30.0) * dt

    def move(self, step, turn):
        with self.lock:
            self._advance()
            self.cmd = (step, turn)

    def front_cm(self):
        with self.lock:
            self._advance()
            c, s = math.cos(self.hd), math.sin(self.hd)
            ds = []
            if c > 1e-6:
                ds.append((self.w - self.x) / c)
            if c < -1e-6:
                ds.append(-self.x / c)
            if s > 1e-6:
                ds.append((self.h - self.y) / s)
            if s < -1e-6:
                ds.append(-self.y / s)
            return min(ds) * 100.0

    def gyro_z(self):
        with self.lock:
            step, turn = self.cmd
            return math.degrees(self.rate) * (turn / 30.0) * (1.0 if step == 0 else 0.3)


class SimDog:
    def __init__(self, world):
        self.world = world

    def move(self, step, turn):
        self.world.move(step, turn)


class SimSonar:
    def __init__(self, world):
        self.world = world

    def getDistance(self):
        cm = self.world.front_cm()
        return 6553.5 if cm > 400 else round(0.9438 * cm + 5.21, 1)


class SimImu:
    def __init__(self, world, bias=0.4):
        self.world, self.bias = world, bias

    def read_gyro_data(self):
        return [0.0, 0.0, self.world.gyro_z() + self.bias]

    def read_angle(self):
        return [0.0, 0.0]


def load_firmware(log_file=None):
    """Import dgbridge + dgmqtt from the firmware folder with the MicroPython shims injected."""
    t, gc_ = MpyTime(), MpyGC()
    umqtt = types.ModuleType("umqtt")
    simple = types.ModuleType("umqtt.simple")
    simple.MQTTClient = MQTTClient
    umqtt.simple = simple
    sys.modules["umqtt"], sys.modules["umqtt.simple"] = umqtt, simple
    mods = {}
    for name in ("dgbridge", "dgmqtt"):
        spec = importlib.util.spec_from_file_location(name, FW_DIR / f"{name}.py")
        m = importlib.util.module_from_spec(spec)
        sys.modules[name] = m
        spec.loader.exec_module(m)
        m.time = t
        if hasattr(m, "gc"):
            m.gc = gc_
        mods[name] = m
    mods["dgbridge"].CFG["log_file"] = log_file
    mods["dgmqtt"]._open = lambda host, port: _Sock(socket.create_connection((host, port), timeout=3))
    return mods["dgbridge"], mods["dgmqtt"]


def main(argv=None) -> int:
    from localization.robot.mqtt_link import load_mqtt_secrets

    ap = argparse.ArgumentParser(description="mock MechDog running the real dgbridge/dgmqtt firmware")
    ap.add_argument("--host", default=None)
    ap.add_argument("--port", type=int, default=None)
    ap.add_argument("--robot-id", default="mechdog-01")
    ap.add_argument("--session", default=None, help="default: data/outputs/robot_bridge/mqtt_session.json")
    a = ap.parse_args(argv)
    sec = load_mqtt_secrets()
    from localization.robot.mqtt_link import SESSION_FILE, broker_addr
    host, port = broker_addr(a.host, a.port)
    session = a.session or json.loads(SESSION_FILE.read_text(encoding="utf-8"))["session_id"]
    br, net = load_firmware()
    world = World()
    print("mock robot: room 3.0 x 2.5 m, start (0.6, 1.2) heading +x", flush=True)
    try:
        net.run(None, None, host, port, sec["robot"]["user"], sec["robot"]["password"], a.robot_id, session,
                dog=SimDog(world), sonar=SimSonar(world), imu=SimImu(world), battery=lambda: 8000)
    except KeyboardInterrupt:
        pass
    print("mock robot: bumped into a wall" if world.bumped else "mock robot: no wall contact", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""가짜 로봇: 실제 firmware/mechdog/control_timing/mqtt_robot.py 를 CPython 에서 실행한다.

MicroPython 전용 부분만 흉내 낸다:
  time.ticks_ms/ticks_diff/sleep_ms, network.WLAN, HW_MechDog.MechDog(move 기록),
  ntptime, 파일 /ct_config.json, umqtt.simple 이 쓰는 socket.read/write/setblocking.
umqtt.simple 은 micropython-lib 공식 소스를 그대로 쓴다.

사용: python -I fake_robot.py <mqtt_robot.py> <umqtt 폴더> <config.json> [--fail-ntp]
"""
import builtins
import json
import runpy
import socket as _socket
import sys
import time
import types

robot_py, umqtt_dir, cfg_path = sys.argv[1:4]
FAIL_NTP = "--fail-ntp" in sys.argv

# ---- time ----
_t0 = time.perf_counter()
time.ticks_ms = lambda: int((time.perf_counter() - _t0) * 1000)
time.ticks_diff = lambda a, b: a - b
time.sleep_ms = lambda ms: time.sleep(ms / 1000)
time.ticks_add = lambda a, b: a + b


def log(*a):
    print("[%7d ms]" % time.ticks_ms(), *a, flush=True)


# ---- /ct_config.json ----
_open = builtins.open


def fake_open(path, *a, **k):
    if path == "/ct_config.json":
        return _open(cfg_path, *a, **k)
    return _open(path, *a, **k)


builtins.open = fake_open

# ---- network ----
net = types.ModuleType("network")
net.STA_IF = 0


class WLAN:
    def __init__(self, i):
        self._on = False

    def active(self, v=None):
        self._on = v if v is not None else self._on
        return self._on

    def isconnected(self):
        return True

    def connect(self, ssid, pw):
        pass

    def ifconfig(self):
        return ("10.0.0.99", "255.255.255.0", "10.0.0.1", "10.0.0.1")   # 브로커(127.0.0.1)와 다르게


net.WLAN = WLAN
sys.modules["network"] = net

# ---- ntptime ----
ntp = types.ModuleType("ntptime")


def settime():
    if FAIL_NTP:
        raise OSError("ntp unreachable (simulated)")


ntp.settime = settime
sys.modules["ntptime"] = ntp

# ---- HW_MechDog ----
hw = types.ModuleType("HW_MechDog")


class MechDog:
    def __init__(self):
        print("robot_instance: fake")

    def move(self, step, turn):
        log("MechDog.move(%s, %s)" % (step, turn))
        return True

    _act_t = None

    def action_run(self, name):
        log("MechDog.action_run(%r)" % name)
        self._act_t = time.ticks_ms()

    def action_is_over(self):
        # 가짜: 2.5 s 뒤 끝남
        return self._act_t is None or time.ticks_ms() - self._act_t > 2500


hw.MechDog = MechDog
sys.modules["HW_MechDog"] = hw

# ---- Hiwonder_IIC (자이로 흉내: 회전 중 ±11 deg/s, 영점 0.5 deg/s) ----
_turn = {"v": 0}
_orig_move = MechDog.move


def _move(self, step, turn):
    _turn["v"] = turn
    return _orig_move(self, step, turn)


MechDog.move = _move
iic = types.ModuleType("Hiwonder_IIC")


class MPU:
    def read_angle(self):
        return [0.0, 0.5 * _world.get("pitch", 0)]

    def read_gyro_data(self):
        z = 0.5 + (11.0 if _turn["v"] > 0 else -10.0 if _turn["v"] < 0 else 0.0)
        rock = 40.0 if (_world.get("v") or _turn["v"]) else 0.0   # 걸음 흔들림 흉내 (④-3 움직임 감지)
        return [rock, 0.0, z]


iic.MPU = MPU

# 초음파 흉내: 앞 물체까지 50 cm 에서 시작, 전진/후진에 따라 변함. 낮춘 자세(z<-20)면 전진이 거의 안 됨
_world = {"dist": 50.0, "z": 0, "t": None, "v": 0.0}


def _update():
    t = time.ticks_ms()
    if _world["t"] is not None:
        _world["dist"] -= _world["v"] * (t - _world["t"]) / 1000.0
    _world["t"] = t


def _move2(self, step, turn):
    _update()
    eff = 1.0 if _world["z"] > -20 else 0.15
    _world["v"] = (9.1 * step / 50.0 * eff) if step > 0 else (6.8 * step / 50.0 if step < 0 else 0.0)
    return _move(self, step, turn)


MechDog.move = _move2
MechDog.transform = lambda self, p, r, ms: (_world.__setitem__("z", _world["z"] + p[2]), log("transform", p, r))[1] or True
MechDog.set_default_pose = lambda self, duration=500: (_world.__setitem__("z", 0), log("set_default_pose"), True)[2]
MechDog.set_pose = lambda self, p, r, ms: (_world.__setitem__("z", p[2]), log("set_pose", p, r, ms), True)[2]


class IIC:
    def __init__(self, n):
        pass


class I2CSonar:
    def __init__(self, bus):
        pass

    def getDistance(self):
        _update()
        return round(_world["dist"], 1)


iic.IIC = IIC
iic.I2CSonar = I2CSonar
sys.modules["Hiwonder_IIC"] = iic


# ---- umqtt.simple (공식 소스) + MicroPython 소켓 흉내 ----
class MPSocket:
    """MicroPython stream 소켓처럼: read(n) 은 블로킹이면 n 바이트까지, 논블로킹이면 없을 때 None."""

    def __init__(self):
        self.s = _socket.socket()
        self.blocking = True

    def settimeout(self, t):
        self.s.settimeout(t)

    def connect(self, addr):
        self.s.connect(addr)

    def setblocking(self, flag):
        self.blocking = flag
        self.s.setblocking(flag)

    def read(self, n):
        if not self.blocking:
            try:
                first = self.s.recv(n)
            except BlockingIOError:
                return None
            if first == b"":
                return b""
            self.setblocking(True)
            buf = first
        else:
            buf = b""
        while len(buf) < n:
            chunk = self.s.recv(n - len(buf))
            if not chunk:
                break
            buf += chunk
        return buf

    def write(self, data, n=None):
        if isinstance(data, str):  # MicroPython 소켓은 str 도 받는다
            data = data.encode()
        data = bytes(data if n is None else data[:n])
        self.s.sendall(data)
        return len(data)

    def close(self):
        self.s.close()


sys.path.insert(0, umqtt_dir)
import umqtt.simple as us  # noqa: E402

us.socket = types.SimpleNamespace(socket=MPSocket, getaddrinfo=_socket.getaddrinfo)


# ---- mqtt_robot._probe 가 쓰는 socket / select 흉내 (Windows CPython 에는 select.poll 이 없음) ----
class _ProbeSock:
    def __init__(self):
        self.s = _socket.socket()
        self.ok = False

    def setblocking(self, flag):
        pass

    def connect(self, addr):
        self.s.settimeout(1.5)
        self.s.connect(addr)      # 실패하면 OSError 그대로
        self.ok = True

    def close(self):
        self.s.close()


class _Poll:
    def register(self, s, mask):
        self.s = s

    def poll(self, ms):
        return [(self.s, 4)] if self.s.ok else []


sys.modules["select"] = types.SimpleNamespace(poll=_Poll, POLLOUT=4, POLLERR=8, POLLHUP=16)
_probe_socket_mod = types.SimpleNamespace(socket=_ProbeSock, getaddrinfo=_socket.getaddrinfo)

sys.modules["socket"] = _probe_socket_mod
log("fake robot start:", robot_py)
runpy.run_path(robot_py, run_name="__main__")

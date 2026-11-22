"""Robot-side MQTT node (firmware/mechdog/dogistics_bridge/dgmqtt.py) on CPython with a virtual clock and a fake
MQTT client: command validation (session, reboot, staleness, duplicates, sequence, stop priority), JSON validity of
everything the robot publishes, and "never reconnect while moving". No broker, no hardware.
The broker path is covered by the mock-robot end-to-end run (localization.robot.mpy_sim)."""

import importlib.util
import json
import sys
import types

import pytest

from localization.common import repo_root

FW = repo_root() / "firmware" / "mechdog" / "dogistics_bridge"


class VTime:
    def __init__(self):
        self.now = 0

    def ticks_ms(self):
        return self.now

    def ticks_us(self):
        return self.now * 1000

    def ticks_add(self, a, b):
        return a + b

    def ticks_diff(self, a, b):
        return a - b

    def sleep_ms(self, ms):
        self.now += ms


class GC:
    collect = staticmethod(lambda: None)
    mem_free = staticmethod(lambda: 50000)
    mem_alloc = staticmethod(lambda: 1000)


class FakeClient:
    def __init__(self):
        self.pub = []

    def publish(self, topic, msg, retain=False, qos=0):
        self.pub.append((topic, msg, retain))

    def check_msg(self):
        return None


class Dog:
    def __init__(self):
        self.cmd = (0, 0)

    def move(self, s, t):
        self.cmd = (s, t)


class Sonar:
    raw = 0.9438 * 80 + 5.21

    def getDistance(self):
        return self.raw


class Imu:
    def __init__(self, dog):
        self.dog = dog

    def read_gyro_data(self):
        return [0, 0, 10.0 * self.dog.cmd[1] / 30.0]

    def read_angle(self):
        return [0, 0]


@pytest.fixture
def node():
    if not (FW / "dgmqtt.py").is_file():
        pytest.skip("firmware not in this build context")
    umqtt = types.ModuleType("umqtt")
    simple = types.ModuleType("umqtt.simple")
    simple.MQTTClient = object
    umqtt.simple = simple
    sys.modules["umqtt"], sys.modules["umqtt.simple"] = umqtt, simple
    mods = {}
    for name in ("dgbridge", "dgmqtt"):
        spec = importlib.util.spec_from_file_location(name, FW / f"{name}.py")
        m = importlib.util.module_from_spec(spec)
        sys.modules[name] = m
        spec.loader.exec_module(m)
        mods[name] = m
    br, net = mods["dgbridge"], mods["dgmqtt"]
    t = VTime()
    br.time = net.time = t
    net.gc = GC
    br.CFG["log_file"] = None
    dog = Dog()
    br.start(dog, sonar=Sonar(), imu=Imu(dog), battery=lambda: 8000, spawn=False)
    br._running = True
    for _ in range(90):  # calibration 1.5 s
        t.now += 20
        br.loop_once()
    assert br._S["ready"]
    for k, s in (("tel", "telemetry"), ("status", "status"), ("cmd", "command"), ("res", "command_result")):
        net._T[k] = "dogistics/robots/mechdog-01/" + s
    net._st.update(rid="mechdog-01", boot="b00t01", sess="sess01", up=True)
    net._c = FakeClient()
    br.clear_estop()
    return br, net, dog, t


def cmd(net, action, **kw):
    m = {"command_id": kw.pop("cid", "c-%s-%d" % (action, net.time.now)), "session_id": "sess01",
         "boot_id": "b00t01", "sequence": kw.pop("seq", 10 + net.time.now), "action": action,
         "parameters": kw.pop("parameters", {"step_mm": 50, "duration_ms": 1000}),
         "max_duration_ms": kw.pop("max_ms", 1000),
         "robot_t_ms": kw.pop("robot_t_ms", net.time.now - 150), "ttl_ms": 1000}
    m.update(kw)
    net._on_msg(b"dogistics/robots/mechdog-01/command", json.dumps(m).encode())
    return m["command_id"]


def results(net, cid=None):
    out = [json.loads(m) for t, m, _ in net._c.pub if t.endswith("/command_result")]
    return [r for r in out if cid is None or r["command_id"] == cid]


def test_forward_accepted_and_runs(node):
    br, net, dog, t = node
    cid = cmd(net, "FORWARD")
    assert results(net, cid)[-1]["status"] == "accepted"
    t.now += 20
    br.loop_once()
    assert dog.cmd[0] == 50


def test_stop_and_estop_win_regardless_of_session(node):
    br, net, dog, t = node
    cmd(net, "FORWARD")
    t.now += 20
    br.loop_once()
    cid = cmd(net, "EMERGENCY_STOP", session_id="someone-else", boot_id="old")
    assert dog.cmd == (0, 0) and br._S["estop"]
    assert results(net, cid)[-1]["status"] == "completed"


@pytest.mark.parametrize("kw,reason", [({"session_id": "old"}, "session"), ({"boot_id": "beforereboot"}, "session"),
                                       ({"robot_t_ms": -5000}, "stale"), ({"robot_t_ms": None}, "stale"),
                                       ({"seq": 1}, None)])
def test_invalid_motion_commands_are_refused(node, kw, reason):
    br, net, dog, t = node
    t.now = 20000
    net._st["last_seq"] = 5
    if "robot_t_ms" in kw and kw["robot_t_ms"] is not None:
        kw["robot_t_ms"] = t.now + kw["robot_t_ms"]
    cid = cmd(net, "FORWARD", **kw)
    r = results(net, cid)[-1]
    assert r["status"] == "rejected"
    assert r["reason"] == (reason or "old_sequence")
    t.now += 20
    br.loop_once()
    assert dog.cmd == (0, 0)


def test_duplicate_command_id_is_not_executed_twice(node):
    br, net, dog, t = node
    cid = cmd(net, "FORWARD", cid="dup-1", seq=100)
    cmd(net, "FORWARD", cid="dup-1", seq=101)
    assert [r["status"] for r in results(net, "dup-1")] == ["accepted"]
    assert net._st["dup"] == 1


def test_max_ms_caps_the_requested_duration(node):
    br, net, dog, t = node
    cmd(net, "FORWARD", parameters={"step_mm": 50, "duration_ms": 3000}, max_ms=500)
    t.now += 20
    br.loop_once()
    assert br._S["plan_ms"] == 500


def test_published_messages_are_valid_json(node):
    br, net, dog, t = node
    cmd(net, "PING", seq=None)
    net._telemetry(t.now)
    net._status()
    for topic, msg, _ in net._c.pub:
        json.loads(msg)
    tel = [json.loads(m) for tp, m, _ in net._c.pub if tp.endswith("telemetry")][-1]
    assert tel["boot_id"] == "b00t01" and tel["sonar_valid"] == 1 and abs(tel["sonar_cm"] - 80) < 0.1


def test_final_result_is_published_after_the_walk(node):
    br, net, dog, t = node
    cid = cmd(net, "FORWARD", parameters={"step_mm": 50, "duration_ms": 400}, max_ms=400)
    for _ in range(80):
        t.now += 20
        br.hb()
        br.loop_once()
        net.poll()
    fin = [r for r in results(net, cid) if r["status"] in ("completed", "stopped")]
    assert fin and fin[0]["reason"] == "done" and "run_ms" in fin[0]


def test_no_reconnect_attempt_while_moving(node, monkeypatch):
    br, net, dog, t = node
    calls = []
    monkeypatch.setattr(net, "_connect", lambda: calls.append(t.now))
    cmd(net, "FORWARD", parameters={"step_mm": 50, "duration_ms": 3000}, max_ms=3000)
    t.now += 20
    br.loop_once()
    net._st["up"] = False  # link lost while walking
    net._st["t_try"] = -10000
    for _ in range(40):  # 0.8 s: still walking (heartbeat kept alive here)
        t.now += 20
        br.hb()
        br.loop_once()
        net.poll()
    assert br._S["mode"] == "forward" and calls == []
    for _ in range(200):  # no heartbeat -> robot stops by itself, then reconnect is allowed
        t.now += 20
        br.loop_once()
        net.poll()
    assert br._S["mode"] == "idle" and dog.cmd == (0, 0) and calls


def test_backward_is_time_limited_and_needs_no_sonar(node):
    br, net, dog, t = node
    cid = cmd(net, "BACKWARD", parameters={"step_mm": 40, "duration_ms": 800}, max_ms=800)
    assert results(net, cid)[-1]["status"] == "accepted"
    t.now += 20
    br.loop_once()
    assert dog.cmd == (-40, 0)
    cid = "too-long"
    for _ in range(80):
        t.now += 20
        br.hb()
        br.loop_once()
    assert dog.cmd == (0, 0)
    cmd(net, "BACKWARD", cid=cid, parameters={"step_mm": 40, "duration_ms": 3000}, max_ms=3000)
    assert results(net, cid)[-1]["reason"] == "ms_out_of_range"


def test_turn_right_is_negative(node):
    br, net, dog, t = node
    cmd(net, "TURN_RIGHT", parameters={"angle_deg": 30})
    t.now += 20
    br.loop_once()
    assert dog.cmd[1] < 0


def test_link_loss_stops_and_latches_until_clear(node):
    br, net, dog, t = node
    cmd(net, "FORWARD", parameters={"step_mm": 50, "duration_ms": 3000}, max_ms=3000)
    t.now += 20
    br.loop_once()
    assert dog.cmd[0] == 50
    net._drop("wifi_lost")
    assert dog.cmd == (0, 0) and br._S["estop"] and br._S["estop_reason"] == "link_lost"
    net._st["up"] = True
    net._c = FakeClient()
    cid = cmd(net, "FORWARD")
    assert results(net, cid)[-1]["reason"] == "estop_latched"
    for _ in range(40):  # settle after the stop (clear is refused while not idle)
        t.now += 20
        br.loop_once()
    c2 = cmd(net, "CLEAR_ESTOP")
    assert results(net, c2)[-1]["status"] == "completed"
    cid = cmd(net, "FORWARD")
    assert results(net, cid)[-1]["status"] == "accepted"


def test_status_follows_safety_state_change(node):
    br, net, dog, t = node
    net._status()
    n = len([1 for tp, m, r in net._c.pub if tp.endswith("/status")])
    cmd(net, "EMERGENCY_STOP")
    net._telemetry(t.now)
    st = [json.loads(m) for tp, m, r in net._c.pub if tp.endswith("/status")]
    assert len(st) == n + 1 and st[-1]["estop"] == 1 and st[-1]["connection"] == "online"


def test_failed_connect_closes_its_socket(node, monkeypatch):
    """0.2.1 leaked one socket (IDF heap) per failed reconnect; 0.2.2 closes it."""
    br, net, dog, t = node
    closed = []

    class Sock:
        def settimeout(self, v):
            pass

        def connect(self, addr):
            raise OSError(113)  # ECONNABORTED, as logged on the robot

        def close(self):
            closed.append(True)

    fake = types.ModuleType("socket")
    fake.socket = Sock
    fake.getaddrinfo = lambda h, p: [(0, 0, 0, "", (h, p))]
    monkeypatch.setitem(sys.modules, "socket", fake)
    with pytest.raises(OSError):
        net._open("172.30.1.89", 1883)
    assert closed == [True]


def test_drop_logs_memory_before_the_drop(node):
    br, net, dog, t = node
    for _ in range(12):
        t.now += 200
        net._telemetry(t.now)
    net._drop("io:test")
    lines = [" ".join(str(x) for x in a) for a in net._plog]
    assert any(l.startswith("mem before drop") and ":" in l for l in lines)
    tel = [json.loads(m) for tp, m, _ in net._c.pub if tp.endswith("telemetry")] if net._c else []


def test_tel_ms_zero_stops_periodic_telemetry_but_ping_still_answers(node, monkeypatch):
    """Cause-isolation experiment (Member 03, 2026-11-22): tel_ms=0 -> no telemetry stream; requests still answered."""
    br, net, dog, t = node
    monkeypatch.setattr(net, "TEL_MS", 0)
    for _ in range(100):  # 2 s
        t.now += 20
        net.poll()
    assert not [m for tp, m, _ in net._c.pub if tp.endswith("/telemetry")]
    cid = cmd(net, "PING", seq=None)
    assert [r for r in results(net, cid) if r["reason"] == "pong"]
    monkeypatch.setattr(net, "TEL_MS", 400)
    for _ in range(100):
        t.now += 20
        net.poll()
    assert 4 <= len([m for tp, m, _ in net._c.pub if tp.endswith("/telemetry")]) <= 6


def test_telemetry_on_request_with_stream_off(node, monkeypatch):
    """Request-response telemetry: tel_ms=0 and the PC asks; one TELEMETRY command -> exactly one telemetry message."""
    br, net, dog, t = node
    monkeypatch.setattr(net, "TEL_MS", 0)
    for _ in range(50):
        t.now += 20
        net.poll()
    cmd(net, "TELEMETRY", seq=None)
    tel = [json.loads(m) for tp, m, _ in net._c.pub if tp.endswith("/telemetry")]
    assert len(tel) == 1 and tel[0]["boot_id"] == "b00t01"
    assert not [r for r in results(net) if r["command_id"].startswith("c-TELEMETRY")]


def test_telemetry_switches_skip_driver_calls(node, monkeypatch):
    """Experiment switches: tel_bat / tel_idf / tel_rssi = False -> that call is skipped, the field is null."""
    br, net, dog, t = node
    calls = {"bat": 0}
    monkeypatch.setattr(br, "battery_mv", lambda: calls.__setitem__("bat", calls["bat"] + 1) or 8000)
    monkeypatch.setattr(net, "_idf", lambda: (_ for _ in ()).throw(AssertionError("idf called")))
    monkeypatch.setitem(net._TOPT, "bat", False)
    monkeypatch.setitem(net._TOPT, "idf", False)
    monkeypatch.setitem(net._TOPT, "rssi", False)
    net._st["bat"] = None
    net._st["estop_pub"] = (br._S["estop"], br._S["estop_reason"])  # no status publish (that path reads idf too)
    for _ in range(6):
        t.now += 400
        net._telemetry(t.now)
    tel = [json.loads(m) for tp, m, _ in net._c.pub if tp.endswith("/telemetry")]
    assert calls["bat"] == 0 and len(tel) == 6
    assert tel[-1]["battery_mv"] is None and tel[-1]["idf_free"] is None and tel[-1]["rssi"] is None
    assert "yaw_deg" in tel[-1] and "sonar_cm" in tel[-1]  # sensor fields still sent


def test_tx_guard_pauses_telemetry_while_idf_heap_is_low(node, monkeypatch):
    """Back-pressure experiment: below tx_guard the stream pauses (queue can drain), resumes when memory returns."""
    br, net, dog, t = node
    free = [48 * 1024]
    monkeypatch.setattr(net, "_idf", lambda: (free[0], free[0], free[0]))
    monkeypatch.setattr(net, "TX_GUARD", 30 * 1024)
    monkeypatch.setattr(net, "TEL_MS", 400)
    logs = []
    monkeypatch.setattr(net, "_log", lambda *a: logs.append(a))

    def run(ms):
        for _ in range(ms // 20):
            t.now += 20
            net.poll()
        return len([m for tp, m, _ in net._c.pub if tp.endswith("/telemetry")])

    n0 = run(2000)
    assert 4 <= n0 <= 6
    free[0] = 4 * 1024
    assert run(2000) == n0  # paused
    free[0] = 46 * 1024
    assert run(2000) >= n0 + 4  # resumed
    assert [a[0] for a in logs if a[0].startswith("tx")] == ["tx pause", "tx resume"]

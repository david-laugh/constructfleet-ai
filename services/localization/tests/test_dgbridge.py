"""Robot-side bridge (firmware/mechdog/dogistics_bridge/dgbridge.py) run on CPython with a virtual clock and fake
MechDog / sonar / IMU. Checks the robot-side safety: heartbeat timeout, obstacle stop, invalid sonar, e-stop latch,
time limit, gyro-stopped turn. No hardware is used."""

import importlib.util

import pytest

from localization.common import repo_root

SRC = repo_root() / "firmware" / "mechdog" / "dogistics_bridge" / "dgbridge.py"


class VirtualTime:
    def __init__(self):
        self.now = 0

    def ticks_ms(self):
        return self.now

    def ticks_add(self, a, b):
        return a + b

    def ticks_diff(self, a, b):
        return a - b

    def sleep_ms(self, ms):
        self.now += ms


class FakeDog:
    def __init__(self):
        self.moves = []
        self.cmd = (0, 0)

    def move(self, step, turn):
        self.moves.append((step, turn))
        self.cmd = (step, turn)


class FakeSonar:
    def __init__(self, dog, raw=60.0, approach_cm_s=0.0):
        self.dog, self.raw, self.v = dog, raw, approach_cm_s

    def getDistance(self):
        return self.raw


class FakeImu:
    """Yaw rate follows the commanded turn (10 deg/s at |turn|=30), plus a constant bias."""

    def __init__(self, dog, bias=0.5):
        self.dog, self.bias = dog, bias

    def read_gyro_data(self):
        step, turn = self.dog.cmd
        rate = 10.0 * turn / 30.0 if step == 0 else 0.0
        return [0.0, 0.0, rate + self.bias]

    def read_angle(self):
        return [0.1, 0.2]


@pytest.fixture
def br():
    if not SRC.is_file():
        pytest.skip("firmware not in this build context")
    spec = importlib.util.spec_from_file_location("dgbridge_under_test", SRC)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.time = VirtualTime()
    mod.CFG["log_file"] = None  # no event log in the working directory (test_event_log enables it in tmp_path)
    dog = FakeDog()
    sonar = FakeSonar(dog)
    imu = FakeImu(dog)
    mod.start(dog, sonar=sonar, imu=imu, battery=lambda: 8000, spawn=False)
    mod._running = True
    mod._test = (dog, sonar, imu)
    run(mod, 1700)  # calibration
    assert mod.status()["ready"]
    return mod


def run(mod, ms, hb=True, every=None):
    for _ in range(ms // mod.CFG["loop_ms"]):
        mod.time.now += mod.CFG["loop_ms"]
        if hb:
            mod.hb()
        if every:
            every(mod)
        mod.loop_once()


def test_start_calibrates_without_motion(br):
    dog, _, imu = br._test
    assert set(dog.moves) == {(0, 0)}
    assert br.status()["gyro_bias"] == pytest.approx(imu.bias)


def test_forward_runs_for_the_time_limit_then_settles(br):
    dog, _, _ = br._test
    assert br.forward(1, 50, 600)["status"] == "accepted"
    run(br, 1400)
    r = br.result(1)
    assert r["status"] == "completed" and r["reason"] == "done"
    assert 580 <= r["run_ms"] <= 640
    assert dog.moves[-1] == (0, 0) and (50, 0) in dog.moves
    assert abs(r["yaw_deg"]) < 0.5  # bias removed


def test_heartbeat_loss_stops_on_the_robot(br):
    dog, _, _ = br._test
    br.forward(2, 50, 3000)
    run(br, 200)
    run(br, br.CFG["hb_timeout_ms"] + 800, hb=False)  # PC silent (timeout + settle)
    r = br.result(2)
    assert r["reason"] == "link_timeout" and r["run_ms"] < 200 + br.CFG["hb_timeout_ms"] + 100
    assert dog.cmd == (0, 0)


def test_obstacle_stops_forward(br):
    dog, sonar, _ = br._test
    br.forward(3, 50, 3000)

    def approach(mod):
        if dog.cmd[0] > 0:  # only while walking, ~20 cm/s
            sonar.raw = max(5.0, sonar.raw - 0.4)

    run(br, 3000, every=approach)
    r = br.result(3)
    assert r["reason"] == "obstacle"
    true_cm = (sonar.raw - br.CFG["sonar_b"]) / br.CFG["sonar_a"]
    assert true_cm >= br.CFG["stop_cm"] + br.CFG["margin_cm"] - 2.5  # stopped within one sonar period
    assert dog.cmd == (0, 0)


def test_forward_refused_when_close_or_sonar_invalid(br):
    _, sonar, _ = br._test
    sonar.raw = 19.0  # ~14.6 cm true
    run(br, 200)
    assert br.forward(4, 50, 500)["reason"] == "obstacle"
    sonar.raw = 0.0  # invalid / no echo
    run(br, 600)
    assert br.forward(5, 50, 500)["reason"] == "sonar_invalid"


def test_sonar_dropout_mid_walk_stops(br):
    _, sonar, _ = br._test
    br.forward(6, 50, 3000)
    run(br, 300)
    sonar.raw = 999.0
    run(br, 1500)
    assert br.result(6)["reason"] == "sonar_invalid"


def test_estop_latches_until_cleared(br):
    dog, _, _ = br._test
    br.forward(7, 50, 3000)
    run(br, 300)
    br.estop()
    run(br, 800)
    assert br.result(7)["reason"] == "stop" and dog.cmd == (0, 0)
    assert br.forward(8, 50, 500)["reason"] == "estop_latched"
    assert br.turn(9, 10)["reason"] == "estop_latched"
    assert br.clear_estop()
    assert br.forward(10, 50, 500)["status"] == "accepted"


def test_turn_stops_on_gyro_yaw(br):
    dog, _, _ = br._test
    assert br.turn(11, 20)["status"] == "accepted"
    run(br, 4000)
    r = br.result(11)
    assert r["reason"] == "target" and (0, 30) in dog.moves and dog.cmd == (0, 0)
    assert 17.5 <= r["yaw_deg"] <= 19.0  # stop requested turn_lead_deg early
    assert br.turn(12, -20)["status"] == "accepted"
    run(br, 4000)
    assert br.result(12)["yaw_deg"] < -17.5 and (0, -30) in dog.moves


def test_parameter_limits(br):
    assert br.forward(13, 200, 500)["reason"] == "step_out_of_range"
    assert br.forward(14, 50, 10000)["reason"] == "ms_out_of_range"
    assert br.turn(15, 180)["reason"] == "angle_out_of_range"
    br.forward(16, 50, 3000)
    assert br.forward(17, 50, 500)["reason"] == "busy"


def test_loop_exception_latches_estop(br):
    dog, _, imu = br._test

    def boom():
        raise OSError("i2c")

    imu.read_gyro_data = boom  # handled as imu error, not fatal
    br.turn(90, 30)  # idle1/2: the gyro is read every loop only while a command runs
    run(br, 100)
    assert br.status()["errors"]["imu"] > 0 and not br.status()["estop"]


def test_idle1_sensors_slow_while_idle_full_rate_while_moving(br):
    """0.4.0+idle2: idle -> gyro + roll/pitch every idle_imu_ms (2.5 Hz), sonar every idle_sonar_ms (3 Hz);
    a running command reads the gyro every loop and the sonar every sonar_ms (unchanged)."""
    _, sonar, imu = br._test
    n = {"gyro": 0, "sonar": 0, "angle": 0}
    g0, s0, a0 = imu.read_gyro_data, sonar.getDistance, imu.read_angle
    imu.read_gyro_data = lambda: (n.__setitem__("gyro", n["gyro"] + 1), g0())[1]
    sonar.getDistance = lambda: (n.__setitem__("sonar", n["sonar"] + 1), s0())[1]
    imu.read_angle = lambda: (n.__setitem__("angle", n["angle"] + 1), a0())[1]
    yaw0 = br.status()["yaw_deg"]
    run(br, 2000)
    assert 4 <= n["gyro"] <= 6 and 4 <= n["angle"] <= 6
    assert 5 <= n["sonar"] <= 7
    assert br.status()["yaw_deg"] == pytest.approx(yaw0, abs=1e-6)  # idle reads do not integrate yaw
    n.update(gyro=0, sonar=0)
    assert br.turn(91, 90)["status"] == "accepted"
    run(br, 1000)
    assert n["gyro"] >= 45 and n["sonar"] >= 9


def test_idle_slow_off_restores_full_rate_idle_reads(br):
    """Control setting for the robot experiment: idle_slow=False reads the gyro every loop and the sonar every
    sonar_ms while idle, like 0.4.0."""
    _, sonar, imu = br._test
    n = {"gyro": 0, "sonar": 0}
    g0, s0 = imu.read_gyro_data, sonar.getDistance
    imu.read_gyro_data = lambda: (n.__setitem__("gyro", n["gyro"] + 1), g0())[1]
    sonar.getDistance = lambda: (n.__setitem__("sonar", n["sonar"] + 1), s0())[1]
    br.CFG["idle_slow"] = False
    run(br, 1000)
    assert n["gyro"] >= 48 and n["sonar"] >= 9


# ---------------------------------------------------------------- Wi-Fi transport (dgnet.py) over localhost UDP
NET = SRC.parent / "dgnet.py"


def test_wifi_transport_end_to_end_on_localhost(br):
    import socket
    import sys
    import threading
    import time as _t

    from localization.robot.bridge import BridgeError, MechDogWifiBridge

    sys.modules["dgbridge"] = br
    try:
        spec = importlib.util.spec_from_file_location("dgnet_under_test", NET)
        net = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(net)
    finally:
        sys.modules.pop("dgbridge", None)
    net.time = br.time  # dgnet >= 0.3.0 Wi-Fi watch uses MicroPython ticks
    net.open_socket("secret", 0)
    s = net._sock
    stop = threading.Event()

    def robot_clock():  # single robot thread like dgnet.run(): control cycle + datagram poll, 20 ms virtual / 2 ms real
        while not stop.is_set():
            br.time.now += br.CFG["loop_ms"]
            br.loop_once()
            net.poll_once()
            _t.sleep(0.002)

    threads = [threading.Thread(target=robot_clock, daemon=True)]
    for t in threads:
        t.start()
    try:
        b = MechDogWifiBridge("127.0.0.1", s.getsockname()[1], "secret", timeout_s=0.3)
        b.hb_period_s = 0.01
        assert b.get_status()["ready"]
        r = b.move_forward(50, 600)
        assert r.status == "completed" and r.reason == "done"
        assert b.turn_left(15).reason == "target"
        assert b.emergency_stop() is True
        assert b.move_forward(50, 600).reason == "estop_latched"
        bad = MechDogWifiBridge("127.0.0.1", s.getsockname()[1], "wrong", timeout_s=0.1, retries=1)
        with pytest.raises(BridgeError):
            bad.get_status()  # wrong token: ignored, no reply
        assert net._st["bad"] >= 1
        n_rx = net._st["rx"]
        mid = b.mid
        b.mid = mid - 1  # resend the same id -> cached reply, not executed again
        b._call("clear_estop")
        assert net._st["rx"] == n_rx
        b.close()
        bad.close()
    finally:
        stop.set()
        s.close()
        for t in threads:
            t.join(1)


# ---------------------------------------------------------------- near-field blind zone (field failure 2026-11-11)
# Real robot: walking toward a board from 43 cm it did not stop and ended 5.5 cm from it; standing there the sensor
# read 52-73 cm (false far echoes) or 6553.5. The fake below reproduces that: true distance shrinks while walking,
# below `blind_cm` the sensor reports a plausible FAR value.

class BlindSonar:
    def __init__(self, dog, true_cm, v_cm_s=12.5, blind_cm=10.0, false_raw=52.4, a=0.9438, b=5.21):
        self.dog, self.d, self.v, self.blind, self.false_raw, self.a, self.b = dog, true_cm, v_cm_s, blind_cm, false_raw, a, b

    def step(self, dt_s):
        if self.dog.cmd[0] > 0:
            self.d -= self.v * dt_s

    def getDistance(self):
        return self.false_raw if self.d < self.blind else self.a * self.d + self.b


def _blind(br, true_cm, **kw):
    dog, _, _ = br._test
    s = BlindSonar(dog, true_cm, **kw)
    br._sonar = s
    run(br, 300)
    return dog, s


def _walk(br, s, ms):
    run(br, ms, every=lambda m: s.step(m.CFG["loop_ms"] / 1000.0))


def test_blind_zone_after_passing_the_line_still_stops_at_the_line(br):
    dog, s = _blind(br, 43.0, blind_cm=10.0)
    assert br.forward(20, 50, 3000)["status"] == "accepted"
    _walk(br, s, 4000)
    r = br.result(20)
    assert r["reason"] in ("obstacle", "budget") and dog.cmd == (0, 0)
    assert s.d > br.CFG["stop_cm"] - 1.0


def test_sensor_blind_before_the_line_stops_on_suspect_jump(br):
    dog, s = _blind(br, 43.0, blind_cm=20.0)  # false far values already from 20 cm (worse than measured)
    br.forward(21, 50, 3000)
    _walk(br, s, 4000)
    r = br.result(21)
    assert r["reason"] in ("sonar_suspect", "obstacle", "budget")
    assert s.d > 15.0 and dog.cmd == (0, 0)


def test_distance_budget_caps_walk_when_sensor_never_sees_close(br):
    # sensor "sticks" at ~36 cm from 35 cm on: no reading < near_cm and no jump -> only the budget can stop it
    dog, s = _blind(br, 43.0, blind_cm=35.0, false_raw=0.9438 * 36.0 + 5.21)
    br.forward(22, 50, 3000)
    _walk(br, s, 4000)
    r = br.result(22)
    assert r["reason"] == "budget" and r["status"] == "stopped"
    assert r["budget_ms"] < 3000 and s.d > br.CFG["stop_cm"]
    assert r["sonar_trace"] and len(r["sonar_trace"]) <= br.CFG["trace_max"]


def test_false_far_reading_after_close_is_refused_until_turn_or_operator(br):
    dog, s = _blind(br, 25.0)          # close reading -> near lock
    assert br.status()["near_lock"]
    s.d = 5.0                           # carried / slid into the blind zone: sensor now says ~50 cm
    run(br, 300)
    assert br.forward(23, 50, 1000)["reason"] == "sonar_suspect"
    assert br.turn(24, 90)["status"] == "accepted"
    run(br, 12000)
    assert br.result(24)["reason"] == "target" and not br.status()["near_lock"]
    s.d = 25.0
    run(br, 300)
    assert br.status()["near_lock"]
    s.d = 5.0
    run(br, 300)
    assert br.forward(25, 50, 1000)["reason"] == "sonar_suspect"
    assert br.clear_estop() and not br.status()["near_lock"]


# ---------------------------------------------------------------- 0.3.1: walk jump check, re-budget, event log
# Field trace 2026-11-11 (fw 0.3.0, board at 49 cm): 48.9 ... 36.9, 35.3, then 269.2, 57.7, 62.4 while walking.

class TraceSonar:
    """Replays raw readings (one per sonar_ms while walking), then holds the last value."""

    def __init__(self, dog, raws):
        self.dog, self.raws, self.i = dog, list(raws), 0

    def tick(self):
        if self.dog.cmd[0] > 0 and self.i < len(self.raws) - 1:
            self.i += 1

    def getDistance(self):
        return self.raws[self.i]


def test_false_far_echo_while_walking_stops_the_walk(br):
    dog, _, _ = br._test
    raws = [51.4, 51.2, 50.7, 49.5, 48.6, 47.3, 46.3, 45.4, 43.7, 43.2, 42.7, 41.9, 40.9, 40.8, 40.0, 38.5,
            259.3, 59.7, 64.1]
    s = TraceSonar(dog, raws)
    br._sonar = s
    run(br, 300)
    assert br.forward(30, 50, 3000)["status"] == "accepted"
    n = {"k": 0}

    def every(m):
        n["k"] += 1
        if n["k"] % (m.CFG["sonar_ms"] // m.CFG["loop_ms"]) == 0:
            s.tick()

    run(br, 4000, every=every)
    r = br.result(30)
    assert r["reason"] in ("sonar_suspect", "sonar_invalid")  # 259.3 raw is valid range -> suspect
    assert r["reason"] == "sonar_suspect"
    assert r["run_ms"] < 2000 and dog.cmd == (0, 0)


def test_rebudget_from_smallest_reading_shortens_the_walk(br):
    dog, s = _blind(br, 60.0, v_cm_s=12.5, blind_cm=0.0)
    br.forward(31, 50, 3000)
    _walk(br, s, 4000)
    r = br.result(31)
    assert r["reason"] in ("obstacle", "budget")
    assert s.d > br.CFG["stop_cm"]


def test_event_log_lines(br, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    br.CFG["log_file"] = "dglog.txt"
    br.CFG["log_alive_ms"] = 1000
    run(br, 1500)
    br.forward(32, 50, 400)
    run(br, 1500)
    br.estop()
    text = (tmp_path / "dglog.txt").read_text()
    assert " alive " in text and " res forward 32 completed done " in text and text.rstrip().endswith("estop")


def test_single_false_near_reading_does_not_stop_the_walk(br):
    # field trace 2026-11-11 (fw 0.3.1): 74.2, 74.4, 50.4, 71.9 ... stopped as suspect after 0.44 s
    dog, _, _ = br._test
    raws = [75.2, 75.4, 52.8, 73.1, 72.5, 71.8, 71.2, 70.5, 69.9, 69.2]
    s = TraceSonar(dog, raws)
    br._sonar = s
    run(br, 300)
    br.forward(33, 50, 1000)
    n = {"k": 0}

    def every(m):
        n["k"] += 1
        if n["k"] % (m.CFG["sonar_ms"] // m.CFG["loop_ms"]) == 0:
            s.tick()

    run(br, 2000, every=every)
    assert br.result(33)["reason"] == "done"

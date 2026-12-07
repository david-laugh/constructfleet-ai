"""Host tests for the Arduino bridge A1 PoC: PC tools (log summary, receiver accounting) and static checks of the
sketch sources (payload size, concurrency rule, no secrets). No hardware, no broker.

    services/localization/.venv/Scripts/python -m pytest firmware/mechdog/arduino_bridge/tools/tests -q
"""

import json
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
TOOLS = HERE.parent
SK = TOOLS.parent / "dg_arduino_bridge"
sys.path.insert(0, str(TOOLS))

import dga_log  # noqa: E402
import dga_monitor  # noqa: E402


def _define(name: str) -> str:
    m = re.search(rf"^#define {name} (\S+)", (SK / "config.h").read_text(encoding="utf-8"), re.M)
    assert m, name
    return m.group(1)


# ---------------------------------------------------------------- sketch: static checks (0.4.0-a4)
REPO = TOOLS.parents[3]
DGBRIDGE = REPO / "firmware" / "mechdog" / "dogistics_bridge" / "dgbridge.py"
DGMQTT = REPO / "firmware" / "mechdog" / "dogistics_bridge" / "dgmqtt.py"
MQTT_LINK = REPO / "services" / "localization" / "src" / "localization" / "robot" / "mqtt_link.py"


def _dgbridge_cfg() -> dict:
    import ast

    tree = ast.parse(DGBRIDGE.read_text(encoding="utf-8"))
    node = next(n.value for n in tree.body if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") == "CFG")
    return {k.value: ast.literal_eval(v) for k, v in zip(node.keys, node.values)}


def _core_defaults() -> dict:
    src = (SK / "dg_core.h").read_text(encoding="utf-8")
    body = src[src.index("struct CoreCfg"):src.index("};", src.index("struct CoreCfg"))]
    out = {}
    for typ, name, val in re.findall(r"^\s*(uint32_t|float|int|bool) (\w+) = ([^;]+);", body, re.M):
        val = val.strip().rstrip("f")
        out[name] = {"true": True, "false": False}.get(val, None)
        if out[name] is None:
            out[name] = float(val) if typ == "float" else int(val)
    return out


def test_defaults_match_production_micropython_bridge():
    assert _define("DGA_VERSION") == '"0.4.4-a4"'   # 0.4.4: battery_mv from GPIO34 (12-02)
    assert _define("DGA_TICK_MS") == "20"          # dgbridge CFG loop_ms
    assert _define("DGA_MQTT_KEEPALIVE_S") == "5"  # dgmqtt KEEPALIVE_S
    assert _define("DGA_SEEN_MAX") == "8" and _define("DGA_TTL_DEFAULT_MS") == "1000"  # dgmqtt SEEN_MAX, ttl default
    assert _define("DGA_TEL_MS") == "200"          # A-3 verified 5 Hz (< the PC's 1 s freshness limit)
    assert _define("DGA_TOPIC_PREFIX") == '"dogistics/robots"'
    assert _define("DGA_GAIT") == "DGA_GAIT_DRY"   # the committed default never drives a servo


def test_core_config_equals_dgbridge_cfg():
    """Every RobotCore default is the dgbridge.py CFG value of the same name (the port must not drift)."""
    cfg, core = _dgbridge_cfg(), _core_defaults()
    only_core = {"fresh_sonar_ms"}  # A4 addition (sonar read async), README; near lock / jump check removed 11-24
    for k, v in core.items():
        if k in only_core:
            continue
        assert k in cfg, f"{k} is not a dgbridge CFG key"
        assert v == cfg[k], f"{k}: core {v} != dgbridge {cfg[k]}"
    for k in ("hb_timeout_ms", "max_move_ms", "max_turn_ms", "max_back_ms", "max_turn_deg", "step_min_mm",
              "step_max_mm", "stop_cm", "margin_cm", "v_max_cm_s", "sonar_a", "sonar_b",
              "sonar_raw_min", "sonar_raw_max", "sonar_stale_ms", "settle_ms", "hold_kp", "hold_max", "ctrl_ms"):
        assert k in core, f"safety parameter {k} not ported"
    # sensor rates while a command runs = dgbridge active rates
    assert int(_define("DGA_GYRO_ACTIVE_MS")) == cfg["loop_ms"]
    assert int(_define("DGA_SONAR_ACTIVE_MS")) == cfg["sonar_ms"]
    assert int(_define("DGA_ACCEL_MS")) == cfg["imu_ms"]
    assert int(_define("DGA_CALIB_MS")) == 1500  # dgbridge.start(calib_ms=1500)


def test_command_names_match_dgmqtt_and_pc_client():
    src = (SK / "dg_cmdcheck.cpp").read_text(encoding="utf-8")
    fw = set(re.findall(r'\{"([A-Z_]+)", Act::', src))
    py = DGMQTT.read_text(encoding="utf-8")
    handled = set(re.findall(r'a == "([A-Z_]+)"', py)) | {"TURN_LEFT", "TURN_RIGHT"}
    assert handled <= fw, handled - fw
    sent = set(re.findall(r'"(FORWARD|BACKWARD|TURN_LEFT|TURN_RIGHT|STOP|EMERGENCY_STOP|CLEAR_ESTOP|CALIBRATE|'
                          r'STATUS|TELEMETRY|PING|HEARTBEAT|GAIT_ON)"', MQTT_LINK.read_text(encoding="utf-8")))
    assert sent and sent <= fw, sent - fw


def test_telemetry_has_every_field_the_pc_reads():
    """MechDogMqttLink.get_status() reads these with [] (KeyError if missing); boot_id / t_ms are echoed."""
    net = (SK / "dg_net.cpp").read_text(encoding="utf-8")
    body = net[net.index("int build_telemetry"):net.index("int build_result")]
    for k in ("state", "estop", "near_lock", "link_ok", "yaw_deg", "sonar_raw", "sonar_valid", "sonar_cm",
              "battery_mv", "t_ms", "boot_id", "ready", "action", "estop_reason", "gyro_z_dps", "roll_deg",
              "pitch_deg", "heap_free", "rssi", "seq", "loop_max_ms", "mqtt_drops", "gait"):
        assert f'\\"{k}\\":' in body, k
    res = net[net.index("int build_result"):net.index("static int build_status")]
    for k in ("command_id", "sequence", "status", "reason", "boot_id", "t_ms", "action", "run_ms", "plan_ms",
              "yaw_deg", "sonar_cm_before", "sonar_cm_after", "budget_ms"):
        assert f'\\"{k}\\":' in res, k
    st = net[net.index("static int build_status"):]
    for k in ("connection", "node", "bridge", "boot_id", "session_id", "estop", "mode"):
        assert f'\\"{k}\\":' in st, k
    # 12-02: battery_mv = GPIO34 x 4 (dg_battery); -1 (no pack seen) is still sent as null, never a made-up value
    assert 'b.add("null")' in body and "n.battery_mv >= 0" in body


def test_battery_matches_factory_formula():
    """Decoded from MechDog_260306 Hiwonder: ADC(34), ATTN_11DB, Battery_power() = int(read_uv() / 1000 * 4) mV."""
    assert (_define("DGA_BATT_PIN"), _define("DGA_BATT_DIVIDER")) == ("34", "4.0f")
    src = re.sub(r"//.*", "", (SK / "dg_battery.cpp").read_text(encoding="utf-8"))
    assert "ADC_11db" in src and "analogReadMilliVolts(DGA_BATT_PIN)" in src
    assert "mv = -1" in src and "> 9999" in src          # unknown -> null; at most 4 digits (payload size)
    net = (SK / "dg_net.cpp").read_text(encoding="utf-8")
    assert "battery_mv()};" in net        # telemetry NetInfo gets the measured value


def test_mqtt_buffer_holds_largest_message():
    """PUBLISH = 1 fixed header + up to 4 remaining-length bytes + 2 topic-length bytes + topic + payload."""
    topic = len("dogistics/robots/") + len("mechdog-01") + len("/command_result")
    assert 1 + 4 + 2 + topic + int(_define("DGA_TEL_MAX")) <= int(_define("DGA_MQTT_BUFFER"))


def test_sensor_bus_matches_factory_firmware():
    """Decoded from MechDog_260306 Hiwonder_IIC.py: IIC(1) = I2C(0, scl=23, sda=22, 100 kHz), QMI8658 0x6A / 0x6B."""
    assert (_define("DGA_I2C_PORT"), _define("DGA_I2C_SDA"), _define("DGA_I2C_SCL")) == ("0", "22", "23")
    assert (_define("DGA_I2C_HZ"), _define("DGA_IMU_ADDR"), _define("DGA_IMU_ADDR_ALT")) == ("100000", "0x6A", "0x6B")
    src = re.sub(r"//.*", "", (SK / "dg_sensor.cpp").read_text(encoding="utf-8"))
    assert "{{0x03, 0x03}, {0x04, 0x43}, {0x05, 0x00}, {0x06, 0x11}, {0x07, 0x00}, {0x08, 0x03}}" in src
    assert src.count("wr(a, ") == 2 and "wr(a, REG_CTRL1, (uint8_t)(c1 | CTRL1_ADDR_AI))" in src
    assert "REG_CTRL1 = 0x02, CTRL1_ADDR_AI = 0x40" in src and "REG_GYRO = 0x3B" in src
    assert _define("DGA_SONAR_ADDR") == "0x77"
    assert "rd(DGA_SONAR_ADDR, SONAR_REG_HI, &hi, 1) && rd(DGA_SONAR_ADDR, SONAR_REG_LO, &lo, 1)" in src
    assert "SONAR_REG_HI = 0x01, SONAR_REG_LO = 0x00" in src and "wr(DGA_SONAR_ADDR" not in src
    # raw value only: the dgbridge calibration (raw - b) / a is applied once, in dg_core
    assert "sonar_true" not in src and "0.9438" not in src


def test_control_task_never_blocks_on_shared_resources():
    """The control tick may only touch atomics, the seqlocks and non-blocking queue calls (0 wait, in dg_cmd)."""
    code = re.sub(r"//.*", "", (SK / "dg_control.cpp").read_text(encoding="utf-8"))
    for banned in ("Serial", "xSemaphore", "xQueue", "Mutex", "malloc", "new ", "printf", "mqtt_", "WiFi", "delay("):
        assert banned not in code, banned
    cmd = (SK / "dg_cmd.cpp").read_text(encoding="utf-8")
    assert "xQueueReceive(q_req, &m, 0)" in cmd and "xQueueSend(q_res, &r, 0)" in cmd  # never wait
    core = (SK / "dg_core.cpp").read_text(encoding="utf-8") + (SK / "dg_core.h").read_text(encoding="utf-8")
    for banned in ("Arduino.h", "Serial", "millis", "delay", "malloc", "new ", "xQueue", "vTask"):
        assert banned not in re.sub(r"//.*", "", core), banned  # pure logic: time and I/O are injected


def test_gait_backend_is_isolated_and_dry_by_default():
    gait = (SK / "dg_gait.cpp").read_text(encoding="utf-8")
    hw = gait[gait.index("#if DGA_GAIT == DGA_GAIT_HIWONDER"):gait.index("#else")]
    assert "#include <quad_kinematics.h>" in hw          # vendor gait engine (MechDog_Arduino library)
    assert "static const bool AUTO_START = false;" in hw  # legs never move at boot: operator `gait on`
    assert "servo_offsets_present()" in hw                # refuses to start without offsets in NVS
    assert "g_kin.set_gait_params(150, 200, 25)" in hw    # vendor MechDog_init() values
    ctrl = (SK / "dg_control.cpp").read_text(encoding="utf-8")
    assert "gait_move(step, turn)" in ctrl and "stop_inflight" in ctrl
    cmd = (SK / "dg_cmd.cpp").read_text(encoding="utf-8")
    i = cmd.index("if (c.act == Act::STOP || c.act == Act::ESTOP)")
    assert cmd.index("gait_stop_now()", i) < cmd.index("g_check.check(", i)  # STOP before any validation
    assert '"rejected", "gait_not_ready"' in cmd


def test_servo_driver_matches_vendor_facts():
    """Hiwonder example pwm_servo.cpp (2026-11-23): pins, clamps, ramp timer, offset store."""
    src = (SK / "dg_servo.cpp").read_text(encoding="utf-8")
    assert "PINS[10] = {25, 26, 27, 14, 16, 17, 15, 2, 0, 4}" in src
    for clamp in ("lo = 500; hi = 2300", "lo = 900; hi = 1900", "lo = 700; hi = 2500", "lo = 1100; hi = 2100"):
        assert clamp in src
    assert "esp_timer_start_periodic(g_timer, 5000)" in src and 'p.begin("mechdog"' in src
    assert '"offset_s%d"' in src and 'a.begin("move_angle"' in src and "in[i] < -125 || in[i] > 125" in src
    assert "if (g_running.load()) return false;" in src  # offsets never change under running servos


def test_no_credentials_in_tracked_sources():
    assert (TOOLS.parent / ".gitignore").read_text().splitlines()[0] == "dg_arduino_bridge/secrets.h"
    ex = (SK / "secrets.example.h").read_text(encoding="utf-8")
    assert '"your-wifi-password"' in ex and 'DGA_MQTT_PASSWORD ""' in ex
    r = subprocess.run(["git", "ls-files", str(SK)], capture_output=True, text=True, cwd=SK)
    assert "secrets.h\n" not in r.stdout.replace("secrets.example.h", "")


# ---------------------------------------------------------------- dga_log summary
LOG = """\
1763800000000 # capture port=COM8
1763800000100 DGA BOOT fw=0.1.0-a1 boot_id=a1b2c3 reset_reason=1 cpu_mhz=240 idf=v5.5.5 tel_ms=400 payload=438 pub_mode=sync wifi_sleep_off=1 tick_ms=20 tick_work_us=0 net_timeout_ms=2000 keepalive_s=5 topic=x SYNTHETIC
1763800000101 DGA HEAP boot t=310 int=250000/110000/249000 d8=250000/110000/249000
1763800001000 DGA EV wifi_up t=1900 connect_ms=1590 ip=192.168.0.50 rssi=-55 ch=6
1763800001200 DGA EV mqtt_up t=2100 connect_ms=150 n=1
1763800001500 DGA EV first_pub t=2400 us=812 len=438
1763800002000 DGA t=3000 up=2 ws=2 rssi=-55 mq=1 tx=2 txe=0 skip=4 late=0 slow=0 to=0 obf=0 ob=0 pn=2 pavg=700 pmax=812 pmaxall=812 fs=0/0 wd=0 wf=0 wr=0 md=0 mc=1 me=0 errno=0 tk=50 tkmax=20100 tklate=150 tkmaxall=20100 tkmiss=0 tkbig=0 int=180000/90000/170000 d8=180000/90000/170000
1763800003000 DGA EV wifi_lost t=3500 reason=8
1763800006000 DGA EV wifi_up t=7000 connect_ms=900 ip=192.168.0.50 rssi=-60 ch=6 (reconnect)
1763800006001 DGA EV wifi_outage_ms=3500
1763800006500 DGA EV mqtt_outage_ms=4100
1763800007000 DGA t=8000 up=7 ws=2 rssi=-60 mq=1 tx=5 txe=1 skip=12 late=1 slow=1 to=1 obf=0 ob=0 pn=1 pavg=900 pmax=2000100 pmaxall=2000100 fs=0/1 wd=1 wf=0 wr=8 md=1 mc=2 me=1 errno=113 tk=50 tkmax=20300 tklate=300 tkmaxall=20300 tkmiss=0 tkbig=0 int=178000/88000/160000 d8=178000/88000/160000
"""


def test_summary_parses_status_events_and_heap():
    s = dga_log.summarize(LOG.splitlines())
    assert s["boot"]["boot_id"] == "a1b2c3" and s["boot"]["payload"] == 438
    assert s["wifi"]["first_connect_ms"] == 1590 and s["wifi"]["connects"] == 2 and s["wifi"]["outage_ms"] == [3500]
    assert s["wifi"]["drops"] == 1 and s["wifi"]["last_reason"] == 8
    assert s["mqtt"]["connects"] == 2 and s["mqtt"]["outage_ms"] == [4100] and s["mqtt"]["last_errno"] == 113
    p = s["publish"]
    assert p["first_us"] == 812 and p["payload_len"] == 438 and p["ok"] == 5 and p["fail"] == 1 and p["timeouts"] == 1
    assert p["max_us"] == 2000100 and p["avg_us"] == 800 and p["fail_streak_max"] == 1
    assert s["tick"]["max_interval_us"] == 20300 and s["tick"]["deadline_miss"] == 0
    assert s["heap_int"]["free_min"] == 178000 and s["heap_int"]["low_water"] == 160000
    assert [h["tag"] for h in s["heap_checkpoints"]] == ["boot"]
    assert s["imu"] is None and s["sonar"] is None  # A1 log: no sensor fields


def test_summary_parses_imu_fields():
    line = ("1763800009000 DGA t=9000 up=9 ws=2 rssi=-40 mq=1 tx=9 txe=0 skip=0 late=0 slow=0 to=0 obf=0 ob=0 pn=5 "
            "pavg=1800 pmax=1900 pmaxall=1900 fs=0/0 wd=0 wf=0 wsp=0 wr=0 md=0 mc=1 me=0 errno=0 tk=50 tkmax=20100 "
            "tklate=0 tkmaxall=20100 tkmiss=0 tkbig=0 int=170000/110000/169000 d8=170000/110000/169000 "
            "imu=44/1 ipn=5 iavg=480 imax=520 imaxall=900")
    ev = "1763800001000 DGA EV imu_init t=600 addr=0x6a config_ok=1"
    s = dga_log.summarize([ev, line])
    assert s["imu"] == {"init": [{"ev": "imu_init", "t": 600, "addr": "0x6a", "config_ok": 1}], "reads": 44,
                        "errors": 1, "per_s_min": 5, "per_s_max": 5, "avg_us": 480, "max_us": 900}
    s2 = dga_log.summarize([line + " son=40/2 spn=5 savg=900 smax=950 smaxall=1200",
                            "1763800001100 DGA EV sonar_first t=700 addr=0x77 hi=1 lo=244 cm=50.0 us=850"])
    assert s2["sonar"]["reads"] == 40 and s2["sonar"]["errors"] == 2 and s2["sonar"]["max_us"] == 1200
    assert s2["sonar"]["first"][0]["cm"] == "50.0"


def test_cli_capture_and_summary_dispatch(tmp_path, monkeypatch):
    got = {}
    monkeypatch.setattr(dga_log, "capture", lambda port, secs, out, cmds, note: got.update(port=port, cmds=cmds))
    assert dga_log.main(["capture", "--port", "COM9", "--secs", "5", "--out", str(tmp_path / "a.log")]) == 0
    assert got == {"port": "COM9", "cmds": []}
    dga_log.main(["capture", "--port", "COM9", "--out", str(tmp_path / "a.log"), "--cmd", "120:wifi drop"])
    assert got["cmds"] == [(120.0, "wifi drop")]
    dga_log.main(["capture", "--port", "COM9", "--out", str(tmp_path / "a.log"), "--cmd", "480:wifi drop\x1b[D"])
    assert got["cmds"] == [(480.0, "wifi drop")]
    p = tmp_path / "b.log"
    p.write_text(LOG, encoding="utf-8")
    assert dga_log.main(["summary", str(p)]) == 0 and p.with_suffix(".summary.json").exists()


def test_summary_uses_last_boot_only():
    two = LOG + LOG.replace("boot_id=a1b2c3", "boot_id=ddeeff")
    s = dga_log.summarize(two.splitlines())
    assert s["boot"]["boot_id"] == "ddeeff" and s["boots_in_file"] == 2


# ---------------------------------------------------------------- dga_monitor accounting
def _m(seq, boot="b1", **kw):
    return json.dumps({"diag": 1, "synthetic": True, "boot_id": boot, "seq": seq, **kw}).encode()


def test_tracker_counts_loss_dups_boots_and_foreign():
    t = dga_monitor.Tracker()
    for i, seq in enumerate([1, 2, 3, 6, 6, 7]):
        t.add(_m(seq), 100 + i * 0.4)
    t.add(b'{"robot_id":"mechdog-01","state":"idle"}', 103)   # production telemetry on the same topic
    t.add(b"not json", 103.1)
    t.add(_m(1, boot="b2"), 104)                               # reboot: seq restarts, not counted as loss
    t.add(_m(2, boot="b2"), 104.4)
    s = t.summary()
    assert s["received"] == 7 and s["lost_by_seq"] == 2 and s["duplicates"] == 1
    assert s["foreign"] == 1 and s["bad_json"] == 1 and s["boot_ids"] == ["b1", "b2"]


def test_tracker_rate_two_and_a_half_hz():
    t = dga_monitor.Tracker()
    for i in range(1501):  # 600 s at 400 ms
        t.add(_m(i + 1), 1000 + i * 0.4)
    s = t.summary()
    assert s["received"] == 1501 and s["lost_by_seq"] == 0 and abs(s["rate_hz"] - 2.5) < 1e-6
    assert s["interarrival_ms"]["max"] == 400.0 and s["gaps_over_1s"] == 0

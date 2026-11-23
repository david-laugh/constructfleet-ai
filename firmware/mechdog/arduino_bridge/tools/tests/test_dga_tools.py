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


# ---------------------------------------------------------------- sketch: static checks
def test_defaults_match_production_micropython_bridge():
    # A1 baseline = dgmqtt 0.2.2 (400 ms, measured 438 B); A-1 (11-23) = C2/E1 dgdiag load (200 ms, 640 B)
    assert (_define("DGA_TEL_MS"), _define("DGA_PAYLOAD_BYTES")) in {("400", "438"), ("200", "640")}
    assert _define("DGA_TICK_MS") == "20"          # dgbridge CFG loop_ms
    assert _define("DGA_MQTT_KEEPALIVE_S") == "5"  # dgmqtt KEEPALIVE_S
    assert _define("DGA_PUB_MODE") == "DGA_PUB_SYNC"


def _payload_format() -> str:
    src = (SK / "dg_net.cpp").read_text(encoding="utf-8")
    body = src[src.index("int build_payload"):]
    fmt_part = body[body.index("snprintf(buf, cap,") + len("snprintf(buf, cap,"):body.index("f.robot_id")]
    return "".join(bytes(s, "utf-8").decode("unicode_escape") for s in re.findall(r'"((?:[^"\\]|\\.)*)"', fmt_part))


def test_payload_head_fits_configured_size_with_worst_case_fields():
    fmt = _payload_format().replace("%lu", "%d")
    # IMU values come from int16 / scale: |a| <= 2 g, |g| <= 512 dps (factory CTRL2/CTRL3 ranges)
    # sonar_cm real range 0..6553.5; the old -9999.9 bound is kept as the worst case
    worst = ("mechdog-01", "0.3.0-a3", "ffffff", 4294967295, 4294967295, 4294967295, 4294967295, -99999.99, -9999.9,
             -128, 4294967295, 4294967295, 4294967295, 107, 4294967295, 4294967295, -2.0, -2.0, -2.0,
             -512.0, -512.0, -512.0, 4294967295, 4294967295)
    head = fmt % worst
    for size in {int(_define("DGA_PAYLOAD_BYTES"))}:
        assert len(head) + 2 <= size, f"head {len(head)} B leaves no room: payload would exceed {size} B"
        full = head + "x" * (size - len(head) - 2) + '"}'
        d = json.loads(full)
        assert len(full) == size and d["diag"] == 1 and d["synthetic"] is True and d["src"] == "arduino"
        assert {"imu_addr", "imu_n", "imu_age_ms", "ax", "ay", "az", "gx", "gy", "gz", "sonar_n",
                "sonar_age_ms"} <= d.keys()


def test_mqtt_buffer_holds_configured_packet():
    """PUBLISH QoS 0 = 1 fixed header + up to 4 remaining-length bytes + 2 topic-length bytes + topic + payload."""
    topic = re.search(r'^#define DGA_TOPIC "([^"]+)"', (SK / "secrets.example.h").read_text(encoding="utf-8"), re.M)
    pkt = 1 + 4 + 2 + len(topic.group(1)) + int(_define("DGA_PAYLOAD_BYTES"))
    assert int(_define("DGA_PAYLOAD_BYTES")) <= int(_define("DGA_PAYLOAD_MAX"))
    assert pkt <= int(_define("DGA_MQTT_BUFFER")), pkt


def test_sensor_bus_matches_factory_firmware():
    """Decoded from MechDog_260306 Hiwonder_IIC.py: IIC(1) = I2C(0, scl=23, sda=22, 100 kHz), QMI8658 0x6A / 0x6B."""
    assert (_define("DGA_I2C_PORT"), _define("DGA_I2C_SDA"), _define("DGA_I2C_SCL")) == ("0", "22", "23")
    assert (_define("DGA_I2C_HZ"), _define("DGA_IMU_ADDR"), _define("DGA_IMU_ADDR_ALT")) == ("100000", "0x6A", "0x6B")
    src = re.sub(r"//.*", "", (SK / "dg_sensor.cpp").read_text(encoding="utf-8"))
    # writes: the factory IMU config (CTRL2..CTRL7) + CTRL1 |= ADDR_AI (A-2 fix); nothing else
    assert "{{0x03, 0x03}, {0x04, 0x43}, {0x05, 0x00}, {0x06, 0x11}, {0x07, 0x00}, {0x08, 0x03}}" in src
    assert src.count("wr(a, ") == 2 and "wr(a, REG_CTRL1, (uint8_t)(c1 | CTRL1_ADDR_AI))" in src
    assert "REG_CTRL1 = 0x02, CTRL1_ADDR_AI = 0x40" in src
    # A-3 sonar: factory getDistance() order, read only (no wr() to the sonar address)
    assert (_define("DGA_SONAR_ADDR"), _define("DGA_SONAR_MS")) == ("0x77", _define("DGA_IMU_MS"))
    assert "rd(DGA_SONAR_ADDR, SONAR_REG_HI, &hi, 1) && rd(DGA_SONAR_ADDR, SONAR_REG_LO, &lo, 1)" in src
    assert "SONAR_REG_HI = 0x01, SONAR_REG_LO = 0x00" in src and "wr(DGA_SONAR_ADDR" not in src


def test_control_task_never_blocks_on_shared_resources():
    """The control tick may only touch atomics and the seqlock snapshot: no Serial, mutex, queue, malloc, network."""
    src = (SK / "dg_control.cpp").read_text(encoding="utf-8")
    code = re.sub(r"//.*", "", src)
    for banned in ("Serial", "xSemaphore", "xQueue", "Mutex", "malloc", "new ", "printf", "mqtt", "WiFi", "delay("):
        assert banned not in code, banned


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

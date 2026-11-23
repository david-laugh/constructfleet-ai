"""M3 (2026-11-23): Arduino A-3 conditions on MicroPython - runner guards, the robot call and the log summary.
No hardware: constructed log lines only."""

import argparse
import ast
from pathlib import Path

import pytest

from localization.common import repo_root
from localization.robot import wifi_diag as wd

DGDIAG = repo_root() / "firmware" / "mechdog" / "diag" / "dgdiag.py"
DGBRIDGE = repo_root() / "firmware" / "mechdog" / "dogistics_bridge" / "dgbridge.py"


def _args(**kw):
    a = argparse.Namespace(exp="M3", port="COM9", robot_id="mechdog-01", servo="off", secs=660.0, tel_bytes=640,
                           no_rejoin=False, idf_log="info", host=None, note="", force=False,
                           test_broker="172.30.1.89:1885", drops=list(wd.M3_DROPS))
    vars(a).update(kw)
    return a


def test_m3_never_uses_the_team_broker():
    assert wd.m3_guard("M3", None)  # no test broker -> refused
    assert wd.m3_guard("M3", ("172.30.1.89", 1883))  # team broker port -> refused
    assert wd.m3_guard("M3", ("172.30.1.89", 1885)) == []
    assert wd.m3_guard("E1", None) == []  # other experiments unchanged
    assert wd.parse_test_broker("10.0.0.5") == ("10.0.0.5", 1885)
    assert wd.parse_test_broker("10.0.0.5:1999") == ("10.0.0.5", 1999)


def test_m3_without_test_broker_aborts_before_opening_the_port(monkeypatch):
    def boom(*a, **k):
        raise AssertionError("serial port opened")

    monkeypatch.setattr(wd, "_bridge", boom)
    out = wd.run(_args(test_broker=None))
    assert out["aborted"] and "test-broker" in out["aborted"][0]


def test_m3_conditions_match_arduino_a3():
    want_servo, use_mqtt, tel_ms = wd.EXPERIMENTS["M3"]
    assert (want_servo, use_mqtt, tel_ms) == (False, True, 200)  # servo OFF, MQTT, 5 Hz
    assert "M3" in wd.BRIDGE_EXPS
    assert wd.M3_BRIDGE_CFG == {"idle_imu_ms": 200, "idle_sonar_ms": 200}
    assert wd.M3_DROPS == (120, 300)
    assert wd.M3_TOPIC.startswith("dogistics/diag/")  # test broker topic, not the team robots/ namespace
    # the overrides are real dgbridge CFG keys (dgbridge.start raises on unknown keys)
    tree = ast.parse(DGBRIDGE.read_text(encoding="utf-8"))
    cfg = next(n.value for n in tree.body if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") == "CFG")
    keys = {k.value for k in cfg.keys}
    assert set(wd.M3_BRIDGE_CFG) <= keys and "idle_slow" in keys


def test_m3_robot_call_is_anonymous_test_broker_with_overrides():
    code = wd.robot_call({"ssid": "S", "password": "P"}, _args(), "M3", 200, "('172.30.1.89', 1885, None, None)")
    assert code.startswith("import dgdiag\n") and code.endswith(")\n")
    assert "mqtt=('172.30.1.89', 1885, None, None)" in code and "tel_ms=200" in code and "tel_bytes=640" in code
    assert "bridge_cfg={'idle_imu_ms': 200, 'idle_sonar_ms': 200}" in code and "drops=(120, 300)" in code
    assert "topic='dogistics/diag/micropython/mechdog-01/telemetry'" in code and "tel_exact=True" in code
    assert "bridge={'sonar': i2csonar" in code
    e1 = wd.robot_call({"ssid": "S", "password": "P"}, _args(exp="E1"), "E1", 200, "None")
    assert "bridge_cfg" not in e1 and "drops" not in e1  # E1 call unchanged


def test_dgdiag_run_accepts_the_m3_parameters():
    tree = ast.parse(DGDIAG.read_text(encoding="utf-8"))
    run = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "run")
    names = [a.arg for a in run.args.args]
    assert {"bridge_cfg", "drops", "topic", "tel_exact"} <= set(names)
    src = DGDIAG.read_text(encoding="utf-8")
    assert "**(bridge_cfg or {})" in src and "w.disconnect()" in src
    assert "HW_MechDog" not in src.split('"""', 1)[1]  # still never imports the motion module


def test_dgdiag_payload_head_fits_640_bytes():
    # worst-case head of the tel_exact payload (dgdiag 0.3.0 format), pad fills the rest up to tel_bytes
    head = ('{"robot_id":"%s","diag":1,"seq":%d,"t_ms":%d,"gz":%s,"angle":[%s],"sonar_cm":%s,"pad":"'
            % ("mechdog-01", 4294967295, 1073741823, "-99999.99", "-99999.99,-99999.99,-99999.99", "6553.5"))
    assert len(head) + 2 < 640


def test_dgdiag_compiles_with_mpy_cross():
    pytest.importorskip("mpy_cross")
    from localization.robot.bridge import compile_mpy

    assert compile_mpy(DGDIAG)[:1] == b"M"


LOG = """\
2026-11-23T10:00:00.000     0.100 ROBOT DGDIAG START v=0.3.0 mode=wifi+mqtt+bridge tel_ms=200 tel_bytes=640 exact=1
2026-11-23T10:00:01.000     1.000 EV EV t=1000 wifi up ip=172.30.1.68 ch=1 rssi=-35 join_ms=900 down_ms=None
2026-11-23T10:00:01.500     1.500 EV EV t=1500 mqtt up ms=40 n=1 idf=60000/30000/50000
2026-11-23T10:00:02.000     2.000 DG DG t=2000 up=2 st=1010 conn=1 rssi=-35 idf=60000/30000/50000 gc=50000 bat=8000 mq=1 lmax=5 lavg=2 n=48 rc=0 wd=0 md=0 mc=1 tx=5 txe=0 rx=1 pq=1 pr=1 lra=100 ptu=1800,1900,1700,1800,1850 pim=201 bl=900 bla=400 bp=21/20 so=5/0/900/0/850/0 gy=5/0/80/0/60 an=5/0/80/0/60 be=0/0/0 cm=13.9 bm=idle mv=0/0 gz=0.12 ang=0.50,-1.20
2026-11-23T10:00:02.100     2.100 RX n=5 gap_max_s=0.21 age_s=0.05 seq=5 lost=0 dup=0
2026-11-23T10:02:00.000   120.000 EV EV t=120000 cmd_wifi_drop n=1 at=120 st=1010
2026-11-23T10:02:00.100   120.100 EV EV t=120100 wifi 1010 -> 1000 idf=60000/30000/50000
2026-11-23T10:02:03.500   123.500 EV EV t=123500 wifi up ip=172.30.1.68 ch=1 rssi=-35 join_ms=400 down_ms=3400
2026-11-23T10:02:07.000   127.000 EV EV t=127000 mqtt up ms=40 n=2 idf=60000/30000/50000
2026-11-23T10:02:08.000   128.000 DG DG t=128000 up=128 st=1010 conn=1 rssi=-35 idf=60000/30000/50000 gc=50000 bat=8000 mq=1 lmax=5 lavg=2 n=48 rc=1 wd=1 md=1 mc=2 tx=600 txe=0 rx=60 pq=60 pr=60 lra=100 ptu=1800 pim=201 bl=900 bla=400 bp=22/19 so=5/0/900/0/850/0 gy=5/0/80/0/60 an=5/0/80/0/60 be=0/0/0 cm=13.9 bm=idle mv=0/0 gz=-0.10 ang=0.50,-1.20
2026-11-23T10:02:08.100   128.100 RX n=5 gap_max_s=0.21 age_s=0.05 seq=600 lost=0 dup=1
"""


def test_summary_reports_drop_recovery_duplicates_and_imu_values(tmp_path: Path):
    p = tmp_path / "m3.log"
    p.write_text(LOG, encoding="utf-8")
    s = wd.summarize(p)
    assert s["drop_recovery"] == [{"n": 1, "t_rel": 120.0, "wifi_up_s": 3.5, "mqtt_up_s": 7.0}]
    assert s["mqtt_rx"]["dup_seq"] == 1 and s["telemetry"]["pc_rx"]["dup_seq"] == 1
    assert s["bridge"]["imu_gz_dps"]["min"] == -0.10 and s["bridge"]["imu_gz_dps"]["max"] == 0.12
    assert s["bridge"]["imu_angle_first_last"] == ["0.50,-1.20", "0.50,-1.20"]
    assert any("cmd_wifi_drop" in e for e in s["wifi_events"])

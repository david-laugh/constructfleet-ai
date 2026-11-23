"""Arduino bridge PC setup (robot/arduino_setup.py) and the follow CLI rehearsal mode. No hardware, no broker."""

import json

import pytest

from localization.nav import follow
from localization.robot import arduino_setup as ar
from localization.robot.bridge import BridgeError


class FakeSerial:
    def __init__(self, lines, reply=True, store_ok=True):
        self.lines = [l.encode() for l in lines]
        self.reply, self.store_ok = reply, store_ok
        self.sent = []

    def readline(self):
        return self.lines.pop(0) if self.lines else b""

    def write(self, b):
        self.sent.append(b.decode())
        s = b.decode().split()[1]
        if self.reply:
            self.lines.append(f"DGA EV session t=900 set={1 if self.store_ok else 0} session={s}\n".encode())


BOOT = "DGA BOOT fw=0.4.0-a4 boot_id=7bfad2 reset_reason=1 cpu_mhz=240 idf=v4.4.7 robot_id=mechdog-01\n"


def test_provision_session_handshake():
    s = FakeSerial(["garbage\n", BOOT])
    out = ar.provision_session(s, "a1b2c3d4e5f6", boot_timeout_s=1, reply_timeout_s=1)
    assert out == {"fw": "0.4.0-a4", "boot_id": "7bfad2", "session_id": "a1b2c3d4e5f6"}
    assert s.sent == ["session a1b2c3d4e5f6\n"]


@pytest.mark.parametrize("lines,reply,store_ok,msg", [([], True, True, "no 'DGA BOOT'"),
                                                     ([BOOT], False, True, "no session confirmation"),
                                                     ([BOOT], True, False, "did not store")])
def test_provision_session_failures(lines, reply, store_ok, msg):
    with pytest.raises(BridgeError, match=msg):
        ar.provision_session(FakeSerial(lines, reply, store_ok), "abcdef", boot_timeout_s=0.2, reply_timeout_s=0.2)


def test_provision_rejects_bad_session():
    with pytest.raises(BridgeError):
        ar.provision_session(FakeSerial([BOOT]), "NOT-HEX")


def test_render_secrets_h_and_refuses_unsafe_chars():
    h = ar.render_secrets_h({"ssid": "lab", "password": "pw1"}, "10.0.0.2", 1885, "mechdog-01")
    assert '#define DGA_MQTT_URI "mqtt://10.0.0.2:1885"' in h and '#define DGA_MQTT_USER ""' in h
    assert '#define DGA_ROBOT_ID "mechdog-01"' in h and "NEVER commit" in h
    with pytest.raises(BridgeError):
        ar.render_secrets_h({"ssid": 'a"b', "password": "x"}, "h", 1, "r")


def test_secrets_h_path_is_git_ignored():
    ign = (ar.SKETCH.parent / ".gitignore").read_text(encoding="utf-8").splitlines()
    assert "dg_arduino_bridge/secrets.h" in ign and ar.SECRETS_H.name == "secrets.h"


def test_firmware_version_read_from_config():
    assert ar.firmware_version() == "0.4.0-a4"


def test_follow_cli_refuses_real_motion_without_confirm(capsys, tmp_path):
    bp = tmp_path / "bp.json"
    bp.write_text(json.dumps({"schema_version": "site-blueprint.v1", "blueprint_id": "b", "map_id": "m",
                              "map_version": 1, "timestamp": "2026-11-23T00:00:00.000Z", "width_m": 1.2,
                              "height_m": 1.8, "zones": [], "obstacles": [], "materials": []}), encoding="utf-8")
    assert follow.main(["--blueprint", str(bp), "--goal", "60,120"]) == 2
    assert "refused" in capsys.readouterr().out


def test_follow_cli_sim_rehearsal(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(follow, "OUT", tmp_path)
    bp = tmp_path / "bp.json"
    bp.write_text(json.dumps({"schema_version": "site-blueprint.v1", "blueprint_id": "b", "map_id": "m",
                              "map_version": 1, "timestamp": "2026-11-23T00:00:00.000Z", "width_m": 1.2,
                              "height_m": 1.8, "zones": [], "obstacles": [], "materials": []}), encoding="utf-8")
    rc = follow.main(["--blueprint", str(bp), "--goal", "60,120", "--sim", "--start", "60,30,90"])
    out = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert rc == 0 and out["status"] == "arrived"
    log = json.loads(next(tmp_path.glob("*_sim.json")).read_text(encoding="utf-8"))
    assert log["mode"] == "sim" and log["pose_source"] == "sim" and log["result"]["steps"]


def test_preflight_refuses_dry_gait_and_estop():
    class L:
        tel = {"ready": 1, "sonar_valid": 1, "gait": "dry", "estop_reason": "link_lost"}

        def get_status(self):
            return {"estop": True}

    p = follow.preflight(L())
    assert any("DRY" in x for x in p) and any("e-stop" in x for x in p)


def test_preflight_refuses_gait_not_started():
    class L:
        tel = {"ready": 1, "sonar_valid": 1, "gait": "hiwonder", "gait_state": "off"}

        def get_status(self):
            return {"estop": False}

    assert any("gait not started" in x for x in follow.preflight(L()))
    L.tel = {**L.tel, "gait_state": "ready"}
    assert follow.preflight(L()) == []

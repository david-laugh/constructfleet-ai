"""Part B motion calibration tool (M0-M2). No robot, no broker: a fake link stands in for MechDogMqttLink and the
real link class is made unusable so a test can never send an MQTT command."""

import math
from types import SimpleNamespace

import pytest

from localization.motioncal import __main__ as cli
from localization.motioncal import schema as S
from localization.motioncal.analyze import analyze
from localization.motioncal.runner import m0_check, preflight, run_trial


@pytest.fixture(autouse=True)
def no_real_robot(monkeypatch):
    def boom(*a, **k):
        raise AssertionError("tests must never build a real robot link")
    monkeypatch.setattr(cli, "_make_link", boom)
    monkeypatch.setattr(cli, "_robot_log", lambda rec: None)
    import localization.robot.mqtt_link as ml
    monkeypatch.setattr(ml, "MechDogMqttLink", boom)


class FakeLink:
    robot_id = "mechdog-01"

    def __init__(self, sonar_cm=72.0, **st):
        self.st = {"version": "0.4.0", "node_version": "0.2.2", "mode": "idle", "ready": True, "estop": False,
                   "estop_reason": None, "near_lock": False, "battery_mv": 7400, "age_s": 0.1, **st}
        self.sonar_cm = sonar_cm
        self.sent = []

    def request_status(self):
        self.sent.append("STATUS")
        return {"bridge": self.st["version"]}

    def get_status(self):
        return dict(self.st)

    def get_ultrasonic_distance(self, n=5):
        cm = self.sonar_cm
        ok = cm is not None
        return {"cm": cm, "valid": ok, "in_verified_range": ok and 10 <= cm <= 76.2, "multi_echo": False,
                "samples_cm": [cm] * n}

    def move_forward(self, step, ms):
        self.sent.append(("FORWARD", step, ms))
        return SimpleNamespace(status="completed", reason="done", run_ms=ms, yaw_deg=1.4, sonar_cm_before=self.sonar_cm,
                               sonar_cm_after=self.sonar_cm - 20, raw={"command_id": "c-x-1", "plan_ms": ms,
                                                                       "budget_ms": 3000})

    def stop(self):
        self.sent.append("STOP")
        return True

    def emergency_stop(self):
        self.sent.append("EMERGENCY_STOP")
        self.st["estop"] = True
        return True

    def clear_estop(self):
        self.sent.append("CLEAR_ESTOP")
        self.st["estop"] = False
        return True


@pytest.fixture
def session(tmp_path):
    out = tmp_path / "s.csv"
    assert cli.main(["init", "--marker-sep-cm", "16", "--operator", "tester", "--out", str(out)]) == 0
    return out


def test_experiments_match_part_b_macro_actions_and_firmware_limits():
    m1, m2 = S.EXPERIMENTS["M1"], S.EXPERIMENTS["M2"]
    assert (m1.step_mm, m1.duration_ms, m2.duration_ms) == (50, 1100, 2200)  # 0.10 / 0.091 m/s, 0.20 / 0.091
    for e in (m1, m2):
        assert S.FW_STEP_MM[0] <= e.step_mm <= S.FW_STEP_MM[1] and S.FW_FORWARD_MS[0] <= e.duration_ms <= S.FW_FORWARD_MS[1]
    assert S.fw_budget_need_cm(2200) == pytest.approx(49.5)


def test_start_frame_geometry_signs():
    assert S.start_frame_motion(0.16, 0.2, 0, 0.2, 0) == pytest.approx((0.2, 0.0, 0.0))
    fwd, lat, yaw = S.start_frame_motion(0.16, 0.20, 0.02, 0.20, 0.02)  # slid 2 cm left, still straight
    assert (fwd, lat, yaw) == pytest.approx((0.2, 0.02, 0.0))
    _, _, yaw = S.start_frame_motion(0.16, 0.2, 0.01, 0.2, -0.01)  # nose left of tail -> turned left -> +
    assert yaw == pytest.approx(math.degrees(math.atan2(0.02, 0.16))) and yaw > 0


def test_run_refuses_without_confirm_motion(session, capsys):
    assert cli.main(["run", "M2", "--csv", str(session)]) == 2
    assert "confirm-motion" in capsys.readouterr().out
    assert S.read_rows(session) == []


def test_trial_needs_go_and_records_pending_robot_data(session):
    link = FakeLink()
    assert run_trial(session, "M2", link, ask=lambda _: "no", say=lambda *_: None) is None
    assert ("FORWARD", 50, 2200) not in link.sent and S.read_rows(session) == []
    row = run_trial(session, "M2", link, ask=lambda _: "go", say=lambda *_: None)
    assert link.sent.count(("FORWARD", 50, 2200)) == 1
    rows = S.read_rows(session)
    assert len(rows) == 1 and rows[0]["trial_id"] == "M2-01" and row["measurement_status"] == "PENDING"
    r = rows[0]
    assert r["data_kind"] == "REAL" and r["firmware_version"] == "dgbridge 0.4.0/dgmqtt 0.2.2"
    assert r["imu_yaw_deg"] == "1.4" and r["battery_voltage"] == "7.4" and r["heading_hold"] == "on"
    for k in ("actual_forward_m", "actual_lateral_m", "actual_yaw_deg", "front_du_m"):
        assert r[k] == ""  # the IMU never fills an external column
    assert '"duration_ms":2200' in r["command_payload"] and '"command_id":"c-x-1"' in r["command_payload"]


@pytest.mark.parametrize("kw,sonar", [({"near_lock": True}, 72.0), ({"estop": True}, 72.0), ({"battery_mv": 6800}, 72.0),
                                      ({"mode": "forward"}, 72.0), ({}, 45.0), ({}, None), ({}, 80.0)])
def test_preflight_blocks_unsafe_or_unmeasurable_trials(session, kw, sonar):
    link = FakeLink(sonar_cm=sonar, **kw)
    assert preflight(link, "M2")["ok"] is False
    assert run_trial(session, "M2", link, ask=lambda _: "go", say=lambda *_: None) is None
    assert not any(isinstance(s, tuple) for s in link.sent)  # nothing moved


def test_preflight_m1_needs_less_room_than_m2():
    assert preflight(FakeLink(sonar_cm=55.0), "M1")["ok"] is True  # 16.5 + 16.5 + 3 = 36 cm; after move 40 > 30
    assert preflight(FakeLink(sonar_cm=55.0), "M2")["ok"] is False  # needs 52.5 cm


def test_measure_fills_external_values_and_analysis(session):
    link = FakeLink()
    for _ in range(3):
        run_trial(session, "M2", link, ask=lambda _: "go", say=lambda *_: None)
    assert analyze(S.read_rows(session))["experiments"]["M2"]["measured_normal_trials"] == 0
    data = [(20.6, -1.0, 20.4, -0.2), (20.0, -1.6, 20.2, -0.4), (21.0, 0.0, 21.0, 0.0)]
    for i, (a, b, c, d) in enumerate(data, 1):
        assert cli.main(["measure", "--csv", str(session), "--trial-id", f"M2-{i:02d}", "--front-du-cm", str(a),
                         "--front-v-cm", str(b), "--rear-du-cm", str(c), "--rear-v-cm", str(d)]) == 0
    e = analyze(S.read_rows(session))["experiments"]["M2"]
    fwd = [(a + c) / 200 for a, _, c, _ in data]
    lat = [(b + d) / 200 for _, b, _, d in data]
    assert e["forward_m"]["mean"] == pytest.approx(sum(fwd) / 3)
    assert e["forward_m"]["std"] > 0 and e["forward_error_m"]["max"] == pytest.approx(max(fwd) - 0.2)
    assert e["lateral_m"]["min"] == pytest.approx(min(lat))
    assert e["lateral_drift_m_per_m"]["mean"] == pytest.approx(sum(la / f for la, f in zip(lat, fwd)) / 3)
    assert e["yaw_imu_deg"]["mean"] == pytest.approx(1.4)
    assert e["abnormal_terminations"] == 0 and e["missing"] == {}


def test_abnormal_end_counted_and_large_yaw_excluded_from_drift(session):
    link = FakeLink()
    run_trial(session, "M2", link, ask=lambda _: "go", say=lambda *_: None)
    link.move_forward = lambda s, ms: SimpleNamespace(status="stopped", reason="budget", run_ms=900, yaw_deg=0.0,
                                                      sonar_cm_before=60, sonar_cm_after=50, raw={})
    run_trial(session, "M2", link, ask=lambda _: "go", say=lambda *_: None)
    cli.main(["measure", "--csv", str(session), "--trial-id", "M2-01", "--front-du-cm", "21", "--front-v-cm", "3",
              "--rear-du-cm", "19", "--rear-v-cm", "-1"])  # yaw ~ 14 deg
    e = analyze(S.read_rows(session))["experiments"]["M2"]
    assert e["abnormal_terminations"] == 1 and e["abnormal_trials"][0]["reason"] == "budget"
    assert e["drift_excluded_trials"] == 1 and e["lateral_drift_m_per_m"] is None
    assert "M2-02" in e["missing"]  # the stopped trial still waits for its external measurement


def test_no_data_produces_no_numbers(session):
    res = analyze(S.read_rows(session))
    assert res["experiments"] == {} and any("nothing to analyse" in w for w in res["warnings"])


def test_sample_rows_are_labelled_and_ignored_by_default(tmp_path):
    assert cli.main(["sample", "--out", str(tmp_path / "demo.csv")]) == 2  # must be named SAMPLE_*
    out = tmp_path / "SAMPLE_demo.csv"
    assert cli.main(["sample", "--out", str(out)]) == 0
    rows = S.read_rows(out)
    assert rows and all(r["data_kind"] == "SAMPLE" and "SAMPLE" in r["notes"] for r in rows)
    res = analyze(rows)
    assert res["experiments"] == {} and res["data_kind"] == "none" and any("SAMPLE" in w for w in res["warnings"])
    res = analyze(rows, include_sample=True)
    assert res["data_kind"] == "SAMPLE" and res["experiments"]["M2"]["measured_normal_trials"] == 3


def test_init_never_overwrites_and_rejects_sample_names(session, tmp_path):
    assert cli.main(["init", "--marker-sep-cm", "16", "--out", str(session)]) == 2
    assert cli.main(["init", "--marker-sep-cm", "16", "--out", str(tmp_path / "SAMPLE_x.csv")]) == 2


def test_measure_invalid_and_overwrite_guard(session):
    link = FakeLink()
    run_trial(session, "M1", link, ask=lambda _: "go", say=lambda *_: None)
    args = ["measure", "--csv", str(session), "--trial-id", "M1-01", "--front-du-cm", "10", "--front-v-cm", "0",
            "--rear-du-cm", "10", "--rear-v-cm", "0"]
    assert cli.main(args) == 0 and cli.main(args) == 2 and cli.main(args + ["--overwrite"]) == 0
    assert cli.main(["measure", "--csv", str(session), "--trial-id", "M1-01", "--invalid", "pushed by cable"]) == 0
    e = analyze(S.read_rows(session))["experiments"]["M1"]
    assert e["measured_normal_trials"] == 0 and e["measurement_status"] == {"INVALID": 1}


def test_m0_check_records_info_row_and_stop_round_trip(session):
    link = FakeLink(sonar_cm=70.4)
    r = m0_check(session, link, tape_cm=70.0, check_stop=True, say=lambda *_: None)
    assert r["ok"] and link.sent[-3:] == ["STOP", "EMERGENCY_STOP", "CLEAR_ESTOP"]
    assert not any(isinstance(s, tuple) for s in link.sent)  # no motion command
    row = S.read_rows(session)[0]
    assert row["experiment"] == "M0" and row["measurement_status"] == "INFO" and row["sonar_tape_cm"] == "70"
    assert analyze(S.read_rows(session))["m0"][0]["sonar_minus_tape_cm"] == pytest.approx(0.4)


def test_plan_is_offline(capsys):
    assert cli.main(["plan"]) == 0
    out = capsys.readouterr().out
    assert "duration_ms=1100" in out and "duration_ms=2200" in out and "49.5" in out

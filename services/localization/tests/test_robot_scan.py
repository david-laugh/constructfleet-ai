"""Robot rotation scan: robot-side rotscan.py logic (run on CPython with a virtual clock) and the
engine's commanded_stepwise mode with a fake controller. No hardware is used."""

import importlib.util
import json
import math
from pathlib import Path

import pytest

from localization.calibration.model import CameraModel
from localization.camera.frame import Frame
from localization.common import mono_ns
from localization.engine import Engine
from localization.orientation.rotation import rot_y
from localization.scan.state import ScanState, ScanStateMachine
from localization.synthetic import make_texture, render_view

ROTSCAN = Path(__file__).resolve().parents[3] / "firmware" / "mechdog" / "localization_rotscan" / "rotscan.py"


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


class SyncThread:
    @staticmethod
    def start_new_thread(fn, args):
        fn(*args)


class FakeDog:
    def __init__(self):
        self.moves = []

    def move(self, step, angle):
        self.moves.append((step, angle))


class FakeSonar:
    def __init__(self):
        self.colors = []

    def setRGB(self, i, r, g, b):
        self.colors.append((r, g, b))


@pytest.fixture
def rotscan():
    if not ROTSCAN.is_file():  # Docker build context = services/localization only
        pytest.skip("firmware/mechdog/localization_rotscan/rotscan.py not in this build context")
    spec = importlib.util.spec_from_file_location("rotscan_under_test", ROTSCAN)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.time = VirtualTime()
    mod._thread = SyncThread()
    return mod


def test_rotscan_runs_planned_steps_and_stops(rotscan):
    dog, sonar = FakeDog(), FakeSonar()
    rotscan.start(dog, sonar=sonar, dist=lambda: 100, steps=3, countdown_s=5)
    st = rotscan.status()
    assert st["phase"] == "done" and st["step"] == 3
    assert dog.moves == [(10, 25), (0, 0)] * 3 + [(0, 0)]
    assert sonar.colors[-1] == (0x00, 0xFF, 0x00)
    assert rotscan.time.now >= 5000 + 3 * (1200 + 1200)


def test_rotscan_obstacle_stop(rotscan):
    dog = FakeDog()
    rotscan.start(dog, dist=lambda: 5, steps=5, countdown_s=5)
    st = rotscan.status()
    assert st["phase"] == "aborted" and st["reason"].startswith("obstacle")
    assert dog.moves[-1] == (0, 0) and dog.moves.count((10, 25)) == 1


def test_rotscan_refuses_low_battery(rotscan):
    dog = FakeDog()
    with pytest.raises(RuntimeError):
        rotscan.start(dog, battery=lambda: 6800, steps=3, countdown_s=5)
    assert dog.moves == [] and rotscan.status()["phase"] == "idle"


def test_rotscan_battery_low_during_scan(rotscan):
    dog = FakeDog()
    readings = iter([8200] * 3 + [7300] * 3 + [6900] * 3)  # start, after step 1, after step 2
    rotscan.start(dog, battery=lambda: next(readings), steps=5, countdown_s=5)
    st = rotscan.status()
    assert st["phase"] == "aborted" and st["reason"] == "battery_low_6900mV"
    assert dog.moves.count((10, 25)) == 2 and dog.moves[-1] == (0, 0)
    assert ["battery_mv", 8200] in [list(e[1:]) for e in st["log"]]


def test_rotscan_rejects_out_of_range(rotscan):
    with pytest.raises(ValueError):
        rotscan.start(FakeDog(), angle_deg=45)
    with pytest.raises(ValueError):
        rotscan.start(FakeDog(), steps=500)
    with pytest.raises(ValueError):
        rotscan.start(FakeDog(), countdown_s=1)


def test_rotscan_stop_during_countdown(rotscan):
    dog = FakeDog()
    rotscan._abort = True  # stop() requested before the countdown finished
    rotscan._run(dog, None, None, {**{k: v[0] for k, v in rotscan.LIMITS.items()}, "min_dist_cm": 0})
    assert rotscan.status()["phase"] == "aborted" and rotscan.status()["reason"] == "operator_stop"
    assert dog.moves == [(0, 0)]  # never moved


class FakeController:
    def __init__(self):
        self.started, self.stopped = [], 0

    def capabilities(self):
        return {"available": True, "controller": "fake", "reason": None}

    def start_scan(self, params):
        p = {"step_mm": 10, "angle_deg": 25, "move_ms": 200, "settle_ms": 0, "steps": 1, "countdown_s": 5,
             "max_total_s": 30, "min_dist_cm": 8, **params}
        self.started.append(p)
        return {"command_id": "rotscan-test", "params": p, "execution_status": "accepted"}

    def stop(self):
        self.stopped += 1
        return True


class FakeLiveSource:
    source_kind = "live_camera"
    state = "connected"

    def status(self):
        return {"kind": "live-mjpeg", "state": "connected", "receive_fps": 8.0}

    def stop(self):
        pass


def test_engine_commanded_scan_measures_step(settings):
    eng = Engine(settings)
    try:
        cam = CameraModel.assumed(320, 240, 60.0)
        tex = make_texture(cam.fx, 520, seed=5, markers=[])
        eng.controller = FakeController()
        eng.source, eng.source_mode = FakeLiveSource(), "live"
        eng.camera_override = cam

        def feed(seq, yaw_deg):
            img = render_view(tex, cam.fx, cam.K, (320, 240), rot_y(math.radians(yaw_deg)))
            t = mono_ns()
            with eng.lock:
                eng.process_frame(Frame(seq, img, "mechdog-01", "live_camera", 0.0, t, t))

        feed(1, 0.0)
        eng.scan_start({"steps": 1})
        assert eng.sm.state == ScanState.SCAN_READY and eng.countdown_end_ns is not None
        assert eng.recorder is not None and eng.scan_autorec  # robot scans are always recorded
        rec_name = eng.scan_recording_name
        feed(2, 20.0)  # robot nudged during the countdown (cable unplugged)
        assert eng.sm.state == ScanState.SCAN_READY  # still counting down: no rotation phase yet
        eng.countdown_end_ns = eng.reference_at_ns = mono_ns()  # skip the 5 s countdown in the test
        # yaw reference is captured right before the robot moves -> 20 deg nudge is not counted
        # robot steps: each standstill view is seen for several frames (stepwise mode uses still frames only)
        seq = 3
        for y in [20.0, 26.0, 32.0]:
            for _ in range(3):
                feed(seq, y)
                seq += 1
        eng.robot_plan["expected_end_ns"] = mono_ns()  # robot plan time is over
        feed(seq, 32.0)
        assert eng.sm.state in (ScanState.SCAN_COMPLETE, ScanState.VISUALIZATION)
        assert eng.sm.session.stop_reason == "commanded_steps_finished"
        cal = eng.step_calibration
        assert cal["measured_total_yaw_deg"] == pytest.approx(12.0, abs=0.5)
        assert cal["measured_deg_per_step"] == pytest.approx(6.0, abs=0.5)  # median of the 2 detected steps
        assert cal["steps_detail"]["accepted_steps"] == 2
        assert eng.sm.session.commands[0]["command_id"] == "rotscan-test"
        eng._watchdog()
        assert eng.recorder is None and eng.last_recording["name"] == rec_name
        saved = json.loads((settings.scans_dir / eng.last_saved_scan / "scan_result.json").read_text(encoding="utf-8"))
        assert saved["recording"] == rec_name
    finally:
        eng.shutdown()


def test_commanded_scan_survives_tracking_loss():
    sm = ScanStateMachine("mechdog-01", lost_timeout_s=10.0)
    sm.on_camera(True)
    sm.start("commanded_stepwise", "live_camera")
    sm.begin_rotation()
    assert not sm.on_frame(None, "lost", 0, 0.0, None)
    assert not sm.on_frame(None, "lost", int(30e9), 0.0, None)
    assert sm.scanning and sm.session.lost_frames == 2  # ends with the robot plan, not on tracking loss

    ext = ScanStateMachine("mechdog-01", lost_timeout_s=10.0)
    ext.on_camera(True)
    ext.start("external_rotation", "live_camera")
    ext.begin_rotation()
    ext.on_frame(None, "lost", 0, 0.0, None)
    ext.on_frame(None, "lost", int(30e9), 0.0, None)
    assert ext.state == ScanState.SAFE_STOP and ext.session.stop_reason == "tracking_lost_timeout"


def test_mechdog_controller_builds_start_code(monkeypatch):
    from localization.scan import mechdog_serial

    c = mechdog_serial.MechDogRotationController("mechdog-01", "COM_TEST")
    sent = []
    monkeypatch.setattr(c, "_with_repl", lambda fn: fn(type("R", (), {"exec": lambda self, code: sent.append(code) or "{'steps': 2, 'angle_deg': 25}"})()))
    c.start_scan({"steps": 2})
    code = sent[0]
    compile(code, "<repl>", "exec")  # valid Python for the robot REPL
    assert "battery=_b" in code and "min_battery_mv=7000" in code and "steps=2" in code and "tag='rotscan-" in code


def test_rotscan_logs_sonar_mid_settle(rotscan):
    dog = FakeDog()
    dists = iter([100, 100, 100] * 2 + [55.0, 54.0, 56.0] + [100] * 200)

    rotscan.start(dog, dist=lambda: next(dists, 100), steps=2, countdown_s=5, tag="rotscan-abc")
    st = rotscan.status(True)
    assert st["tag"] == "rotscan-abc" and st["phase"] == "done"
    samples = [e for e in st["log"] if e[1] == "dist_cm"]
    assert [s[2][0] for s in samples] == [1, 2]
    step_end = {e[2]: e[0] for e in st["log"] if e[1] == "step_end"}
    assert all(s[0] > step_end[s[2][0]] for s in samples)  # sampled while standing still after the step


def test_build_range_map_pairs_time_and_scale():
    from localization.mapping.range_map import build_range_map

    t0 = 1_000_000_000_000
    log = [(5000, "countdown", 15), (21000, "dist_cm", [1, 80.0]), (23500, "dist_cm", [2, 500.0]),
           (26000, "dist_cm", [3, 120.0]), (90000, "dist_cm", [4, 70.0])]
    # PC still frames: robot tick 21000 -> t0 + 16 s, etc. (camera yaw measured 20/40/60 deg)
    samples = [(t0 + int(16.1e9), math.radians(20), (10, 20, 30)), (t0 + int(18.4e9), math.radians(40), (0, 0, 0)),
               (t0 + int(21.0e9), math.radians(60), (5, 5, 5))]
    rm = build_range_map(log, t0, samples, scale=1.25)
    assert rm["n_samples"] == 4 and rm["n_matched"] == 3 and rm["unmatched_samples"] == 1
    p1, p2, p3, p4 = rm["points"]
    assert p4["bearing_deg"] is None and p4["distance_m"] == pytest.approx(0.7)  # kept for step-based bearing
    assert p1["bearing_deg"] == pytest.approx(16.0) and p1["distance_m"] == pytest.approx(0.8)
    assert p1["color_bgr"] == [10, 20, 30]
    assert p2["valid"] is False and p2["distance_m"] is None  # 5 m: outside the sonar range
    assert p3["bearing_deg"] == pytest.approx(48.0) and rm["bearing_scale_corrected"]


def test_engine_fetches_range_log_after_scan(settings):
    eng = Engine(settings)
    try:
        class LogController(FakeController):
            def fetch_log(self):
                return {"tag": self.started_id, "phase": "done", "reason": "completed_steps", "version": "0.3.0",
                        "log": [(0, "countdown", 5), (100, "dist_cm", [1, 42.0])]}

            def start_scan(self, params):
                rec = super().start_scan(params)
                self.started_id = rec["command_id"]
                return rec

        eng.controller = LogController()
        eng.source, eng.source_mode = FakeLiveSource(), "live"
        cam = CameraModel.assumed(320, 240, 60.0)
        eng.camera_override = cam
        tex = make_texture(cam.fx, 520, seed=5, markers=[])
        img = render_view(tex, cam.fx, cam.K, (320, 240), rot_y(0.0))
        t = mono_ns()
        with eng.lock:
            eng.process_frame(Frame(1, img, "mechdog-01", "live_camera", 0.0, t, t))
        eng.scan_start({"steps": 1})
        eng.countdown_end_ns = eng.reference_at_ns = mono_ns()
        for i in range(2, 6):
            t = eng.range_ctx["cmd_mono_ns"] + int(0.1e9)  # still frame right at the sonar sample time
            with eng.lock:
                eng.process_frame(Frame(i, img, "mechdog-01", "live_camera", 0.0, t, t))
        assert eng.still_samples
        eng.robot_plan["expected_end_ns"] = mono_ns()
        with eng.lock:
            eng._check_robot_plan()
        assert eng.range_pending is not None
        out = eng.fetch_range_log()
        assert out["range_map"]["n_valid"] == 1 and out["range_map"]["points"][0]["distance_m"] == pytest.approx(0.42)
        saved = json.loads((settings.scans_dir / eng.last_saved_scan / "scan_result.json").read_text(encoding="utf-8"))
        assert saved["range_map"]["points"][0]["raw_cm"] == 42.0
        assert eng.snapshot()["range_map"]["n_valid"] == 1
    finally:
        eng.shutdown()


def test_apply_true_rotation_uniform_steps():
    from localization.mapping.range_map import apply_true_rotation

    rm = {"planned_steps": 40, "points": [{"step": 10}, {"step": 40}]}
    apply_true_rotation(rm, 340.0)
    assert rm["points"][0]["bearing_step_deg"] == pytest.approx(85.0)
    assert rm["points"][1]["bearing_step_deg"] == pytest.approx(340.0)
    assert rm["bearing_mode"] == "uniform_steps" and rm["deg_per_step_true"] == pytest.approx(8.5)


def test_turn_period_from_sonar_profile():
    from localization.mapping.range_map import apply_true_rotation, estimate_turn_period

    P = 41.5  # steps per true turn
    prof = lambda a: 0.4 + 0.25 * math.sin(a) + 0.1 * math.cos(3 * a)  # room boundary vs direction
    pts = [{"step": k, "valid": True, "distance_m": prof(2 * math.pi * k / P)} for k in range(1, 55)]
    per = estimate_turn_period(pts)
    assert per is not None and per["steps_per_turn"] == pytest.approx(P, abs=0.6)
    rm = apply_true_rotation({"planned_steps": 54, "points": pts}, 54 * 360 / per["steps_per_turn"])
    assert rm["deg_per_step_true"] == pytest.approx(360 / P, rel=0.02)
    assert estimate_turn_period(pts[:30]) is None  # less than one turn: no period

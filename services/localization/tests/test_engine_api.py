"""End-to-end: SYNTHETIC recording -> REPLAY -> engine -> scan result; and the HTTP API."""

import json

import pytest
from fastapi.testclient import TestClient

from localization.engine import Engine
from localization.server import create_app
from localization.synthetic import generate


@pytest.fixture
def synth(settings):
    generate(settings.recordings_dir / "syn", n_frames=230, total_deg=380.0, seed=11)
    return "syn"


def test_replay_scan_end_to_end(settings, synth):
    eng = Engine(settings)
    try:
        eng.start_replay(synth, speed=0, auto_scan=True)
        eng.wait_replay_done(120)
        snap = eng.snapshot()
        assert snap["scan"]["state"] in ("VISUALIZATION", "SCAN_COMPLETE")
        assert snap["scan"]["coverage_percent"] == 100.0
        scan_dir = settings.scans_dir / eng.last_saved_scan
        r = json.loads((scan_dir / "scan_result.json").read_text(encoding="utf-8"))
        assert r["synthetic"] is True and r["image_source"] == "replay:synthetic"
        assert (scan_dir / "panorama.jpg").is_file()
        gt = r["tracking_quality"]["synthetic_ground_truth"]
        assert gt["yaw_error_max_abs_deg"] < 1.5
        bearings = {lm["marker_id"]: lm["bearing_deg"] for lm in r["landmarks"]}
        assert bearings[3] == pytest.approx(40.0, abs=1.5)
        assert bearings[11] == pytest.approx(-95.0, abs=1.5)
        assert all(lm["distance_m"] is None for lm in r["landmarks"])  # no marker size configured
        lines = (scan_dir / "orientation.jsonl").read_text(encoding="utf-8").splitlines()
        first = json.loads(lines[0])
        assert first["capture_timestamp"] is None and first["yaw_reference"] == "scan_start_direction"
    finally:
        eng.shutdown()


def test_api(settings, synth):
    with TestClient(create_app(settings)) as c:
        assert c.get("/healthz").json() == {"status": "ok"}
        s = c.get("/api/state").json()
        assert s["robot_control"]["available"] is False
        assert c.post("/api/robot/rotate", json={"yaw_change_deg": 15}).status_code == 409
        assert c.post("/api/scan/start").status_code == 409  # no input yet
        assert c.post("/api/source/replay", json={"name": "../etc"}).status_code == 409
        assert c.post("/api/source/replay", json={"name": "missing"}).status_code == 404
        assert c.post("/api/record/start", json={}).status_code == 409  # recording is LIVE-only
        names = [r["name"] for r in c.get("/api/recordings").json()]
        assert synth in names
        assert c.get("/").status_code == 200

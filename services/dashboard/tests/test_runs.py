"""Mission run store (SQLite) and control messages."""
import json

import pytest

from dashboard.runs import RunStore, control_message


def test_run_store_persists_events_track_and_summary(tmp_path):
    db = tmp_path / "runs.sqlite"
    s = RunStore(db)
    s.meta({"run_id": "r1", "mode": "real", "mission": "hopper", "started": 1.0})
    s.event({"run_id": "r1", "seq": 1, "t": 1.0, "kind": "stage", "robot_id": None, "safety": False,
             "data": {"stage": "MISSION_STARTED", "status": "ok"}})
    s.event({"run_id": "r1", "seq": 2, "t": 2.0, "kind": "safety_block", "robot_id": "mechdog-01", "safety": True,
             "data": {"why": "teammate region"}})
    s.event({"run_id": "r1", "seq": 2, "t": 9.0, "kind": "overwrite?", "robot_id": None, "safety": False, "data": {}})
    s.track({"run_id": "r1", "t": 1.5, "robot_id": "mechdog-01", "pose": [0.1, 0.2, 0.0]})
    s.meta({"run_id": "r1", "finished": 3.0, "result": "failed"})
    s2 = RunStore(db)                                       # reload from disk
    d = s2.run("r1")
    assert [e["kind"] for e in d["events"]] == ["stage", "safety_block"]     # append-only: seq 2 not overwritten
    assert d["track"][0]["pose"] == [0.1, 0.2, 0.0] and d["result"] == "failed"
    assert s2.runs()[0]["safety_events"] == 1
    assert "safety_block" in s2.events_csv("r1")


def test_control_message_contract():
    assert control_message("start", "observe")["confirm"] is False
    assert control_message("start", "real_nav", confirm=True)["confirm"] is True
    with pytest.raises(ValueError):
        control_message("drive_now")

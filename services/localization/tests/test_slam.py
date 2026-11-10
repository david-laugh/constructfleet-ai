"""Visual SLAM bridge tests. They do NOT run stella_vslam: a fake engine speaks the same TCP protocol.
Real-engine verification is documented in README §14 (TUM RGB-D, MechDog recordings)."""

from __future__ import annotations

import json
import socket
import struct
import threading
import time
from collections import Counter
from pathlib import Path

import cv2
import numpy as np
import pytest

from localization.config import Settings
from localization.slam import adapter, configs, frames
from localization.slam.evaluation import ate, poses_to_tum_rows, rotmat_to_quat, umeyama
from localization.slam.session import RunOptions, SlamRun, _outcome, map_geometry


# ------------------------------------------------------------------------------------------ fake engine
def _pose(x, y=0.0, z=0.0):
    return [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1]


class FakeEngine:
    """Scripted engine: frames 1-2 Initializing, then Tracking; frames in `lost` are Lost.
    Camera moves along x by 0.1 per frame. Map snapshot every 2 frames + final."""

    def __init__(self, lost=()):
        self.lost = set(lost)
        self.srv = socket.socket()
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(1)
        self.port = self.srv.getsockname()[1]
        self.hello = None
        self.frames = []
        threading.Thread(target=self._serve, daemon=True).start()

    @property
    def address(self):
        return f"127.0.0.1:{self.port}"

    def _serve(self):
        conn, _ = self.srv.accept()
        f = conn.makefile("rb")
        send = lambda o: conn.sendall((json.dumps(o) + "\n").encode())  # noqa: E731
        prev = "NotStarted"
        while True:
            hdr = f.read(4)
            if len(hdr) < 4:
                break
            (n,) = struct.unpack(">I", hdr)
            body = f.read(n)
            kind, payload = body[:1], body[1:]
            if kind == b"H":
                self.hello = json.loads(payload)
                send({"type": "ready", "engine": "stella_vslam", "loop_detector": True})
            elif kind == b"F":
                ts, seq = struct.unpack("<dI", payload[:12])
                img = cv2.imdecode(np.frombuffer(payload[12:], np.uint8), cv2.IMREAD_COLOR)
                self.frames.append((ts, seq, None if img is None else img.shape))
                st = "Initializing" if seq <= 2 else ("Lost" if seq in self.lost else "Tracking")
                if st != prev:
                    send({"type": "event", "kind": "state_change", "seq": seq, "from": prev, "to": st})
                    if prev == "Lost" and st == "Tracking":
                        send({"type": "event", "kind": "relocalized", "seq": seq})
                    prev = st
                send({"type": "frame", "seq": seq, "ts": ts, "state": st,
                      "pose_wc": _pose(0.1 * seq) if st == "Tracking" else None,
                      "num_keypoints": 500, "num_tracked_landmarks": 100, "num_keyframes": 3, "num_landmarks": 4,
                      "engine_ms": 5.0, "counters": {"map_resets": 0, "relocalizations": 0, "loop_closures": 0}})
                if seq % 2 == 0:
                    send(self._map(seq, False))
            elif kind == b"E":
                send(self._map(self.frames[-1][1], True))
                send({"type": "done", "frames": len(self.frames)})
                break
        conn.close()

    @staticmethod
    def _map(seq, final):
        kfs = [{"id": i, "ts": float(i), "pose_wc": _pose(0.5 * i), "parent": i - 1 if i else None, "loops": []}
               for i in range(3)]
        return {"type": "map", "seq": seq, "final": final, "keyframes": kfs,
                "landmarks": {"xyz": [0, 0, 5, 1, 0, 5, 0, 1, 5, 1, 1, 5], "count": 4, "local_idx": [0]}}


def _make_recording(root: Path, n: int, step_ns: int = 125_000_000) -> Path:
    rec = root / "recordings" / "rec1"
    (rec / "frames").mkdir(parents=True)
    rng = np.random.default_rng(0)
    with (rec / "frames.jsonl").open("w") as fh:
        for i in range(1, n + 1):
            img = rng.integers(0, 255, (240, 320, 3), dtype=np.uint8)
            ok, buf = cv2.imencode(".jpg", img)
            (rec / f"frames/{i:06d}.jpg").write_bytes(buf.tobytes())
            # frame 3 has the same receive time as frame 2 -> must be bumped, not reordered
            ns = 10_000_000_000 + (i if i != 3 else 2) * step_ns
            fh.write(json.dumps({"seq": i, "file": f"frames/{i:06d}.jpg", "recv_mono_ns": ns, "recv_wall_s": 1.0}) + "\n")
    (rec / "meta.json").write_text(json.dumps({"format": "dogistics-localization-recording.v1", "robot_id": "mechdog-01",
                                               "source_kind": "real_camera", "camera_status": {"framesize": 5}}))
    return rec


def _settings(tmp_path) -> Settings:
    s = Settings()
    s.data_dir = tmp_path
    return s


# ------------------------------------------------------------------------------------------ tests
def test_recording_source_timestamps_are_receive_time_and_strictly_increasing(tmp_path):
    rec = _make_recording(tmp_path, 5)
    info = frames.recording_source_info(rec)
    assert info.image_size == (320, 240) and info.kind == "mechdog_recording"
    assert "receive time" in info.timestamp_source
    ts = [f.timestamp_s for f in frames.iter_recording(rec)]
    assert ts[0] == 0.0
    assert all(b > a for a, b in zip(ts, ts[1:]))
    assert ts[2] == pytest.approx(ts[1] + 1e-6)  # bumped duplicate


def test_config_uses_measured_small_image_defaults_and_overrides():
    intr = configs.Intrinsics(fx=277.0, fy=277.0, cx=160, cy=120, width=320, height=240, fps=8.0)
    cfg = json.loads(configs.build_config_yaml(intr, {"Preprocessing.min_size": 150, "Initializer.num_ransac_iterations": 200}))
    assert cfg["Camera"]["cols"] == 320 and cfg["Camera"]["setup"] == "monocular" and cfg["Camera"]["color_order"] == "BGR"
    assert cfg["Preprocessing"] == {"min_size": 150}  # no keys that stella_vslam ignores
    assert cfg["Feature"]["ini_fast_threshold"] == 7  # profile qvga_v2 (README §17)
    assert cfg["Initializer"]["num_ransac_iterations"] == 200
    with pytest.raises(ValueError):
        configs.build_config_yaml(intr, {"no_section": 1})


def test_tum_intrinsics_scaled_for_derived_copy():
    full = configs.tum_intrinsics("rgbd_dataset_freiburg1_xyz", 30.0)
    half = configs.tum_intrinsics("rgbd_dataset_freiburg1_xyz", 7.5, width=320)
    assert half.fx == pytest.approx(full.fx / 2) and half.cy == pytest.approx(full.cy / 2)
    assert half.k1 == full.k1 and half.source == "tum_fr1_scaled" and (half.width, half.height) == (320, 240)


def test_umeyama_recovers_similarity_and_ate_is_zero():
    rng = np.random.default_rng(1)
    gt = rng.normal(size=(50, 3))
    th = 0.7
    R = np.array([[np.cos(th), -np.sin(th), 0], [np.sin(th), np.cos(th), 0], [0, 0, 1]])
    est = (R.T @ (gt - [1, 2, 3]).T).T / 2.5  # gt = 2.5 R est + t
    s, R2, _ = umeyama(est, gt)
    assert s == pytest.approx(2.5) and np.allclose(R2, R)
    t = np.arange(50, dtype=float)
    rows_e = np.column_stack([t, est, np.tile([0, 0, 0, 1.0], (50, 1))])
    rows_g = np.column_stack([t + 0.001, gt, np.tile([0, 0, 0, 1.0], (50, 1))])
    r = ate(rows_e, rows_g)
    assert r["ok"] and r["ate_rmse_m"] < 1e-9 and r["sim3_scale_gt_m_per_slam_unit"] == pytest.approx(2.5)
    assert not ate(rows_e, rows_g + [100, 0, 0, 0, 0, 0, 0, 0])["ok"]  # no timestamp match -> not ok


def test_quaternion_and_tum_rows():
    assert rotmat_to_quat(np.eye(3)) == pytest.approx([0, 0, 0, 1])
    rows = poses_to_tum_rows([(1.5, _pose(1, 2, 3))])
    assert rows.tolist() == [[1.5, 1, 2, 3, 0, 0, 0, 1]]


def test_outcome_rules_never_report_failure_as_success():
    assert _outcome(Counter({"Initializing": 100}), 0, 0, 0, 0, 0)["label"] == "FAILED"
    # tracked but final map empty (reset) -> FAILED
    assert _outcome(Counter({"Initializing": 50, "Tracking": 50}), 50, 50, 1, 0, 0)["label"] == "FAILED"
    # late initialisation -> PARTIAL even if every frame after init tracked
    assert _outcome(Counter({"Initializing": 183, "Tracking": 17}), 17, 17, 0, 5, 200)["label"] == "PARTIAL"
    good = {"baseline_ratio": 0.6}
    assert _outcome(Counter({"Initializing": 2, "Tracking": 198}), 198, 198, 0, 20, 700, good)["label"] == "OK"
    # map reset -> PARTIAL
    assert _outcome(Counter({"Initializing": 2, "Tracking": 198}), 198, 198, 1, 20, 700, good)["label"] == "PARTIAL"
    # tracking "succeeds" but keyframes did not move (static camera) -> SUSPECT, not OK
    r = _outcome(Counter({"Initializing": 2, "Tracking": 168}), 168, 168, 0, 6, 182, {"baseline_ratio": 0.017})
    assert r["label"] == "SUSPECT" and "degenerate" in r["reason"]


def test_map_geometry_baseline_ratio():
    snap = FakeEngine._map(0, True)  # keyframes at x = 0, 0.5, 1.0; points at depth ~5
    g = map_geometry(snap)
    assert g["keyframe_spread"] == pytest.approx(1.0)
    assert 0.18 < g["baseline_ratio"] < 0.21
    assert map_geometry({"keyframes": [], "landmarks": {"count": 0}}) is None


def test_slam_run_end_to_end_with_fake_engine(tmp_path):
    _make_recording(tmp_path, 8)
    eng = FakeEngine(lost={5, 6})
    run = SlamRun(_settings(tmp_path), eng.address, RunOptions(source="recording:rec1", speed=0, snapshot_every=2))
    run.start()
    run.join(20)
    assert run.status == "finished", run.error
    # every frame sent once, in order, decodable, with the configured camera
    assert [s for _, s, _ in eng.frames] == list(range(1, 9))
    assert all(shape == (240, 320, 3) for _, _, shape in eng.frames)
    cam = json.loads(eng.hello["config_yaml"])["Camera"]
    assert (cam["cols"], cam["rows"]) == (320, 240)
    st = run.status_dict()
    assert st["state_counts"] == {"Initializing": 2, "Tracking": 4, "Lost": 2}
    assert st["intrinsics"]["source"] == "assumed"  # no calibration file -> labelled as assumption
    # only tracked frames have poses; lost frames are NOT interpolated
    assert [seq for (_, seq, _, _) in run.trajectory] == [3, 4, 7, 8]
    kinds = [e["kind"] for e in run.events]
    assert "relocalized" in kinds
    out = Path(st["out_dir"])
    summary = json.loads((out / "run.json").read_text(encoding="utf-8"))
    assert summary["final_map"] == {"keyframes": 3, "landmarks": 4}
    assert summary["outcome"]["label"] == "PARTIAL"  # 4/8 tracked
    assert (out / "keyframe_trajectory_final.txt").is_file() and (out / "engine_config.yaml").is_file()
    assert len((out / "frames.jsonl").read_text(encoding="utf-8").splitlines()) == 8


def test_engine_unreachable_is_reported_as_failure(tmp_path):
    _make_recording(tmp_path, 2)
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()  # nothing listens here
    run = SlamRun(_settings(tmp_path), f"127.0.0.1:{port}", RunOptions(source="recording:rec1", speed=0))
    run.start()
    run.join(10)
    assert run.status == "failed" and run.error


def test_adapter_marks_slam_as_separate_and_non_metric():
    d = adapter.dashboard_summary(None, {"address": "x", "reachable": False})
    assert d["metric_scale"] is False and d["publishes_robot_pose"] is False and d["run"] is None
    d = adapter.dashboard_summary({"status": "running", "current_pose_wc": _pose(1, 2, 3), "source": {"spec": "live"}},
                                  {"address": "x", "reachable": True})
    assert d["run"]["position_slam_units"] == [1, 2, 3]


def test_api_routes(tmp_path):
    from fastapi.testclient import TestClient

    from localization.server import create_app

    _make_recording(tmp_path, 4)
    eng = FakeEngine()
    import os

    os.environ["LOC_SLAM_ENGINE"] = eng.address
    try:
        app = create_app(_settings(tmp_path))
        with TestClient(app) as c:
            assert c.get("/slam/").status_code == 200
            assert any(s["spec"] == "recording:rec1" for s in c.get("/api/slam/sources").json())
            assert c.get("/api/slam/status").json()["status"] == "idle"
            r = c.post("/api/slam/start", json={"source": "recording:rec1", "speed": 0})
            assert r.status_code == 200
            for _ in range(100):
                if c.get("/api/slam/status").json()["status"] == "finished":
                    break
                time.sleep(0.05)
            assert c.get("/api/slam/status").json()["status"] == "finished"
            assert c.get("/api/slam/map").json()["snapshot"]["final"] is True
            runs = c.get("/api/slam/runs").json()
            assert len(runs) == 1
            assert c.get(f"/api/slam/runs/{runs[0]['run_id']}").status_code == 200
            assert c.get("/api/slam/runs/..%2F..%2Fetc").status_code == 404
            assert c.get("/api/slam/summary").json()["metric_scale"] is False
    finally:
        os.environ.pop("LOC_SLAM_ENGINE", None)

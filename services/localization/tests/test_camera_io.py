import time

import cv2
import numpy as np

from localization.camera.frame import Frame
from localization.camera.mjpeg import LiveMjpegSource, MjpegParser
from localization.camera.recorder import Recorder, list_recordings
from localization.camera.replay import ReplaySource


def _jpeg(v: int) -> bytes:
    return cv2.imencode(".jpg", np.full((24, 32, 3), v, np.uint8))[1].tobytes()


def test_mjpeg_parser_handles_split_chunks():
    b = "123456789000000000000987654321"
    parts = [_jpeg(10), _jpeg(200)]
    stream = b""
    for i, p in enumerate(parts):
        stream += (f"\r\n--{b}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(p)}\r\n"
                   f"X-Timestamp: {100 + i}.000000\r\n\r\n").encode() + p
    stream += f"\r\n--{b}\r\n".encode()
    parser = MjpegParser(b)
    out = []
    for k in range(0, len(stream), 7):  # tiny chunks
        out += parser.feed(stream[k:k + 7])
    assert [body for _, body in out] == parts
    assert out[1][0]["x-timestamp"] == "101.000000"


def _frame(seq, v=50):
    img = np.full((24, 32, 3), v, np.uint8)
    return Frame(seq=seq, image=img, robot_id="mechdog-01", source_kind="live_camera", recv_wall_s=1000.0 + seq / 8,
                 recv_mono_ns=seq * 125_000_000, emit_mono_ns=seq * 125_000_000, jpeg=_jpeg(v), board_timestamp_s=7.0)


def test_record_then_replay_roundtrip(tmp_path):
    rec = Recorder(tmp_path, "rec1", {"robot_id": "mechdog-01", "source_kind": "real_camera"})
    for i in range(1, 11):
        rec.write(_frame(i, 10 * i))
    summary = rec.stop()
    assert summary["frames"] == 10
    assert list_recordings(tmp_path)[0]["source_kind"] == "real_camera"

    got = []
    src = ReplaySource("mechdog-01", got.append, tmp_path / "rec1", speed=0)
    src.start()
    for _ in range(50):
        if src.state == "ended":
            break
        time.sleep(0.05)
    assert src.state == "ended"
    assert len(got) == 10
    assert got[0].discontinuity and not got[1].discontinuity
    assert got[0].source_kind == "replay:real_camera" and not got[0].is_synthetic
    assert got[3].recv_wall_s == 1000.0 + 4 / 8  # original receive time is preserved
    assert got[0].capture_timestamp_s is None


def test_live_source_reports_unreachable_camera():
    src = LiveMjpegSource("mechdog-01", lambda f: None, "http://127.0.0.1:9/stream", connect_timeout_s=0.5)
    src.start()
    for _ in range(40):
        if src.last_error:
            break
        time.sleep(0.05)
    src.stop()
    assert src.last_error and src.frames_received == 0

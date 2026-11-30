import time

import cv2
import numpy as np
import pytest

from dg_camera_bridge import packet
from dg_camera_bridge.jpeg import jpeg_size, split_mjpeg
from dg_camera_bridge.metrics import StreamMetrics
from dg_camera_bridge.probe import csi_cameras, parse_v4l2_groups, uvc_candidates
from dg_camera_bridge.publisher import LatestSlot, build_parser, run
from dg_camera_bridge.receiver import Receiver
from dg_camera_bridge.sources import CameraLost, Captured


def real_jpeg(w=320, h=240):
    img = np.zeros((h, w, 3), np.uint8)
    img[:, : w // 2] = (0, 128, 255)
    ok, buf = cv2.imencode(".jpg", img)
    assert ok
    return buf.tobytes()


def hdr(jpg, seq=0, run_id="r1", robot="mechdog-02", w=320, h=240):
    return packet.make_header(robot_id=robot, camera_id="front", run_id=run_id, seq=seq, capture_ts_ns=1,
                              capture_mono_ns=1, width=w, height=h, source="synthetic", jpeg=jpg)


# ---- packet -------------------------------------------------------------------------------------------------
def test_packet_roundtrip_is_binary_and_exact():
    jpg = real_jpeg()
    p = packet.pack(hdr(jpg, seq=7), jpg)
    assert p[:4] == b"DGCJ" and p.endswith(jpg)          # JPEG bytes carried unchanged, no Base64
    h, out = packet.unpack(p)
    assert out == jpg and h.seq == 7 and h.width == 320 and h.encoding == "jpeg"


def test_packet_detects_corruption_and_truncation():
    jpg = real_jpeg()
    p = bytearray(packet.pack(hdr(jpg), jpg))
    p[-100] ^= 0xFF
    with pytest.raises(packet.PacketError) as e:
        packet.unpack(bytes(p))
    assert e.value.kind == "crc_mismatch"
    good = packet.pack(hdr(jpg), jpg)
    with pytest.raises(packet.PacketError) as e:
        packet.unpack(good[:-10])
    assert e.value.kind == "length_mismatch"
    with pytest.raises(packet.PacketError) as e:
        packet.unpack(b"XXXX" + good[4:])
    assert e.value.kind == "bad_magic"


def test_packet_payload_is_bounded():
    jpg = real_jpeg()
    with pytest.raises(packet.PacketError) as e:
        packet.pack(hdr(jpg), jpg, max_payload=1000)
    assert e.value.kind == "payload_too_large"
    with pytest.raises(packet.PacketError):
        packet.unpack(b"DGCJ" + b"\x00" * 2000, max_payload=1000)


# ---- jpeg helpers ---------------------------------------------------------------------------------------------
def test_jpeg_size_matches_opencv_and_rejects_garbage():
    assert jpeg_size(real_jpeg(320, 240)) == (320, 240)
    assert jpeg_size(real_jpeg(640, 480)) == (640, 480)
    assert jpeg_size(b"\x00\x01garbage") is None
    assert jpeg_size(b"") is None


def test_split_mjpeg_handles_chunk_boundaries():
    a, b = real_jpeg(), real_jpeg(160, 120)
    stream = b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + a + b"\r\n--frame\r\n\r\n" + b
    buf, got = bytearray(), []
    for i in range(0, len(stream), 997):
        buf += stream[i:i + 997]
        got += split_mjpeg(buf)
    assert got == [a, b]


# ---- metrics --------------------------------------------------------------------------------------------------
def test_metrics_gaps_duplicates_reorder_and_runs():
    m = StreamMetrics("mechdog-02")
    kw = dict(payload_len=100, decoded_ok=True, dims_ok=True, width=320, height=240, source="synthetic")
    for i, seq in enumerate([0, 1, 3, 3, 2, 5]):
        m.on_frame("runA", seq, recv_mono_ns=i * 1_000_000_000, **kw)
    m.on_frame("runB", 0, recv_mono_ns=10_000_000_000, **kw)       # publisher restarted: new run, no false gap
    r = m.report()
    assert r["duplicates"] == 1
    assert r["out_of_order"] == 1
    assert r["missing_seq"] == 1          # 4 never arrived (2 arrived late and filled its gap)
    assert r["valid"] == 6 and r["runs"] == ["runA", "runB"]


# ---- publisher ------------------------------------------------------------------------------------------------
def test_latest_slot_never_queues_and_drops_stale():
    s = LatestSlot()
    now = time.monotonic_ns()
    s.put(Captured(b"a", 1, 1, 0, now))
    s.put(Captured(b"b", 1, 1, 0, now))
    assert s.overwritten == 1
    assert s.take_fresh(1.0, now).jpeg == b"b"
    assert s.take_fresh(1.0, now) is None                       # a frame is used at most once
    s.put(Captured(b"c", 1, 1, 0, now))
    assert s.take_fresh(1.0, now + 2_000_000_000) is None and s.stale == 1


class FakeInfo:
    rc = 0


class FakeClient:
    def __init__(self, ack=True):
        self.sent, self.ack, self.on_publish = [], ack, None

    def publish(self, topic, payload, qos=0, retain=False):
        assert qos == 0 and retain is False
        self.sent.append((topic, payload))
        if self.ack and self.on_publish:
            self.on_publish(None, None, 0)
        return FakeInfo()

    def is_connected(self):
        return True

    def loop_stop(self):
        pass

    def disconnect(self):
        pass


class FakeSource:
    name = "fake"

    def __init__(self, fail_after=None):
        self.n, self.fail_after, self.jpg = 0, fail_after, real_jpeg()

    def read(self):
        time.sleep(0.02)
        self.n += 1
        if self.fail_after is not None and self.n > self.fail_after:
            raise CameraLost("unplugged")
        return Captured(self.jpg, 320, 240, time.time_ns(), time.monotonic_ns())

    def close(self):
        pass


def args(**kw):
    a = build_parser().parse_args(["--robot-id", "mechdog-02", "--source", "synthetic", "--broker", "127.0.0.1"])
    for k, v in kw.items():
        setattr(a, k, v)
    return a


def test_publisher_sequence_rate_and_topic():
    c = FakeClient()
    code, st = run(args(fps=10, seconds=1.0), client=c, source=FakeSource())
    frames = [p for t, p in c.sent if t.endswith("/frame/jpeg")]
    assert code == 0 and st["result"] == "completed"
    assert all(t.startswith("dogistics/diag/camera/mechdog-02/") for t, _ in c.sent)
    seqs = [packet.unpack(p)[0].seq for p in frames]
    assert seqs == list(range(len(seqs))) and 7 <= len(seqs) <= 11


def test_publisher_stops_on_camera_loss():
    c = FakeClient()
    code, st = run(args(fps=5, seconds=5.0), client=c, source=FakeSource(fail_after=10))
    assert code == 3 and st["result"].startswith("camera_lost")
    assert st["wall_s"] < 2.0
    assert any('"camera_lost"' in p for t, p in c.sent if t.endswith("/status"))


def test_publisher_backpressure_bounds_inflight():
    c = FakeClient(ack=False)                     # socket never drains
    code, st = run(args(fps=10, seconds=1.0, max_inflight=2), client=c, source=FakeSource())
    assert st["published"] == 2 and st["drop_backpressure"] >= 5


def test_production_broker_is_refused():
    from dg_camera_bridge.publisher import main
    assert main(["--robot-id", "x", "--source", "synthetic", "--broker", "172.30.1.70", "--port", "1885"]) == 2


# ---- receiver -------------------------------------------------------------------------------------------------
def test_receiver_validates_decode_dims_and_topic(tmp_path):
    rx = Receiver(tmp_path)
    jpg = real_jpeg()
    t = "dogistics/diag/camera/mechdog-02/frame/jpeg"
    assert rx.on_payload(t, packet.pack(hdr(jpg, 0), jpg), 0) == "valid"
    assert rx.on_payload(t, packet.pack(hdr(jpg, 1, w=640, h=480), jpg), 1) == "dim_mismatch"
    bad = b"\xff\xd8" + b"\x00" * 50 + b"\xff\xd9"
    assert rx.on_payload(t, packet.pack(hdr(bad, 2), bad), 2) == "decode_fail"
    assert rx.on_payload(t, b"junk", 3) == "bad_magic"
    rx.on_payload("dogistics/diag/camera/other/frame/jpeg", packet.pack(hdr(jpg, 3), jpg), 4)
    r = rx.report()
    cam = r["cameras"]["mechdog-02"]
    assert cam["valid"] == 2 and cam["decode_fail"] == 1 and cam["dim_mismatch"] == 1
    assert r["packet_errors"]["mechdog-02"]["bad_magic"] == 1
    assert r["topic_robot_mismatch"] == {"other": 1}
    assert (tmp_path / "mechdog-02_first.jpg").read_bytes() == jpg


# ---- probe parsers --------------------------------------------------------------------------------------------
V4L2_PI5 = """pispbe (platform:1000880000.pisp_be):
\t/dev/video20
\t/dev/video21

rpi-hevc-dec (platform:rpi-hevc-dec):
\t/dev/video19

USB Camera: USB Camera (usb-xhci-hcd.0-1):
\t/dev/video0
\t/dev/video1
\t/dev/media3
"""


def test_probe_ignores_platform_nodes_and_serial():
    g = parse_v4l2_groups(V4L2_PI5)
    assert uvc_candidates(g) == ["/dev/video0", "/dev/video1"]
    assert csi_cameras("Available cameras\n-----------------\n0 : imx708 [4608x2592 10-bit RGGB] (/base/...)\n") == 1
    assert csi_cameras("No cameras available!") == 0

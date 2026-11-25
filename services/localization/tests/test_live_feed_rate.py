"""slam/frames.LiveFeed max_fps (11-26): the engine gets ~max_fps newest frames, not every camera frame."""
import threading
import time
from types import SimpleNamespace

import localization.camera.mjpeg as mjpeg
from localization.slam.frames import LiveFeed


def _run(monkeypatch, max_fps, cam_hz=20.0, seconds=1.5):
    class Src:
        def __init__(self, cb):
            self.cb, self.stop_ev = cb, threading.Event()

        def start(self):
            def loop():
                i = 0
                while not self.stop_ev.is_set():
                    i += 1
                    self.cb(SimpleNamespace(jpeg=b"\xff\xd8x\xff\xd9", recv_mono_ns=time.monotonic_ns(), frame_id=str(i)))
                    time.sleep(1 / cam_hz)
            threading.Thread(target=loop, daemon=True).start()

        def stop(self):
            self.stop_ev.set()

    monkeypatch.setattr(mjpeg, "make_live_source", lambda backend, rid, cb, url: Src(cb))
    feed = LiveFeed("mjpeg", "r", "http://x", max_fps=max_fps)
    stop = threading.Event()
    feed.start()
    t_end, n = time.monotonic() + seconds, 0
    for _ in feed.frames(stop):
        n += 1
        if time.monotonic() >= t_end:
            break
    stop.set()
    feed.stop()
    return n / seconds, feed


def test_max_fps_caps_engine_input(monkeypatch):
    rate, feed = _run(monkeypatch, 5.0)
    assert 3.5 <= rate <= 6.0 and feed.received > feed.yielded


def test_no_cap_passes_camera_rate(monkeypatch):
    rate, _ = _run(monkeypatch, None)
    assert rate >= 12


def test_triggered_mode_sends_one_frame_per_trigger_and_pairs_it(monkeypatch):
    class Src:
        def __init__(self, cb):
            self.cb, self.stop_ev = cb, threading.Event()

        def start(self):
            def loop():
                i = 0
                while not self.stop_ev.is_set():
                    i += 1
                    self.cb(SimpleNamespace(jpeg=b"\xff\xd8x\xff\xd9", recv_mono_ns=time.perf_counter_ns(),
                                            frame_id=str(i)))
                    time.sleep(0.1)  # camera ~10 fps
            threading.Thread(target=loop, daemon=True).start()

        def stop(self):
            self.stop_ev.set()

    monkeypatch.setattr(mjpeg, "make_live_source", lambda backend, rid, cb, url: Src(cb))
    feed = LiveFeed("mjpeg", "r", "http://x", triggered=True)
    stop = threading.Event()
    feed.start()

    def tel():
        for k in range(6):  # sonar telemetry 5 Hz
            time.sleep(0.2)
            feed.trigger({"t_ms": k, "sonar_cm": 50.0 + k})
        time.sleep(0.3)
        stop.set()
    threading.Thread(target=tel, daemon=True).start()
    got = [f.seq for f in feed.frames(stop)]
    feed.stop()
    assert 5 <= len(got) <= 6 and len(feed.pairs) == len(got)
    tags = [p[3]["t_ms"] for p in feed.pairs]
    assert tags == sorted(set(tags))  # each frame carries its own, newer sonar reading
    assert all(abs(p[2]) <= 250 for p in feed.pairs)

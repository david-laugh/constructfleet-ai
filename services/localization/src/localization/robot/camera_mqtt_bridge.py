"""Optional PC-side Camera -> MQTT bridge (the camera's MJPEG never passes through the robot's main ESP32).

Reads the ESP32-S3 MJPEG stream (http://192.168.5.1:81/stream), keeps at most --fps frames per second and publishes
each JPEG unchanged to dogistics/robots/<robot_id>/vision/frame (QoS 0, not retained).
Payload = 8-byte big-endian PC receive time (ms since epoch) + JPEG bytes (no re-encoding, no base64).

    python -m localization.robot.camera_mqtt_bridge --bench 20      direct MJPEG vs MJPEG -> MQTT -> subscriber
    python -m localization.robot.camera_mqtt_bridge                 run the bridge

stella_vslam keeps reading the MJPEG stream directly (existing live source). Use this bridge only for consumers that
need frames over MQTT; --bench measures what the extra hop costs.
"""

from __future__ import annotations

import argparse
import json
import struct
import sys
import threading
import time
import urllib.request
from pathlib import Path

import paho.mqtt.client as mqtt

from localization.robot.mqtt_link import DEFAULT_ROBOT_ID, TOPIC_PREFIX, _q, broker_addr, load_mqtt_secrets

STREAM = "http://192.168.5.1:81/stream"
OUT_DIR = Path(__file__).resolve().parents[3] / "data" / "outputs" / "robot_bridge"


def mjpeg_frames(url: str = STREAM, timeout_s: float = 5.0):
    """Yield (receive_time_s, jpeg_bytes) from a multipart MJPEG stream (SOI/EOI scan, no decoding)."""
    with urllib.request.urlopen(url, timeout=timeout_s) as r:
        buf = b""
        while True:
            chunk = r.read(4096)
            if not chunk:
                return
            buf += chunk
            while True:
                a = buf.find(b"\xff\xd8")
                b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
                if a < 0 or b < 0:
                    if a > 0:
                        buf = buf[a:]
                    break
                yield time.time(), buf[a:b + 2]
                buf = buf[b + 2:]


def _client(name: str) -> mqtt.Client:
    sec = load_mqtt_secrets()["pc"]
    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"dogistics-{name}-{int(time.time()) % 10000}")
    c.username_pw_set(sec["user"], sec["password"])
    host, port = broker_addr()
    c.connect(host, port, keepalive=10)
    c.loop_start()
    return c


def run_bridge(fps: float, robot_id: str, seconds: float | None = None, on_pub=None) -> dict:
    topic = f"{TOPIC_PREFIX}/{robot_id}/vision/frame"
    c = _client("cam-bridge")
    period, t_last, n_in, n_out, t0 = 1.0 / fps, 0.0, 0, 0, time.time()
    try:
        for t, jpg in mjpeg_frames():
            n_in += 1
            if t - t_last >= period:
                t_last = t
                c.publish(topic, struct.pack(">Q", int(t * 1000)) + jpg, qos=0, retain=False)
                n_out += 1
                if on_pub:
                    on_pub(t, len(jpg))
            if seconds and time.time() - t0 >= seconds:
                break
    finally:
        c.loop_stop()
        c.disconnect()
    return {"frames_in": n_in, "frames_published": n_out, "secs": round(time.time() - t0, 1)}


def bench(seconds: float, fps: float, robot_id: str) -> dict:
    # A) direct MJPEG: what stella_vslam gets today
    t0, sizes, ts = time.time(), [], []
    for t, jpg in mjpeg_frames():
        sizes.append(len(jpg))
        ts.append(t)
        if t - t0 >= seconds:
            break
    direct = {"frames": len(ts), "fps": round(len(ts) / (ts[-1] - ts[0]), 2), "jpeg_bytes_p50": _q(sizes, 0.5),
              "kbyte_s": round(sum(sizes) / (ts[-1] - ts[0]) / 1024, 1)}
    # B) MJPEG -> bridge (<= fps) -> broker -> subscriber on the same PC: extra delay of the MQTT hop only
    lat, got = [], []
    sub = _client("cam-sub")
    sub.on_message = lambda c, u, m: (lat.append(time.time() * 1000 - struct.unpack(">Q", m.payload[:8])[0]),
                                      got.append(len(m.payload)))
    sub.subscribe(f"{TOPIC_PREFIX}/{robot_id}/vision/frame", qos=0)
    time.sleep(0.5)
    info = run_bridge(fps, robot_id, seconds)
    time.sleep(1.0)
    sub.loop_stop()
    sub.disconnect()
    via = {**info, "received": len(got), "added_delay_ms": {"p50": _q(lat, 0.5), "p95": _q(lat, 0.95),
                                                            "max": max(lat) if lat else None},
           "kbyte_s_through_broker": round(sum(got) / max(info["secs"], 1e-6) / 1024, 1)}
    return {"direct_mjpeg": direct, "mqtt_relay": via,
            "note": "added_delay = PC receive of the MJPEG frame -> PC receive from the broker (same clock). "
                    "The relay can only ADD delay and copies every frame once more through the broker."}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--bench", type=float, default=None, metavar="SECS")
    ap.add_argument("--fps", type=float, default=5.0)
    ap.add_argument("--robot-id", default=DEFAULT_ROBOT_ID)
    a = ap.parse_args(argv)
    if a.bench:
        rep = bench(a.bench, a.fps, a.robot_id)
        OUT_DIR.mkdir(parents=True, exist_ok=True)
        out = OUT_DIR / f"camera_mqtt_bench_{time.strftime('%Y%m%dT%H%M%S')}.json"
        out.write_text(json.dumps(rep, indent=2), encoding="utf-8")
        print(json.dumps(rep, indent=2))
        print("->", out)
        return 0
    print(run_bridge(a.fps, a.robot_id))
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""PC-side receiver: subscribe to camera packets, verify every frame, write metrics JSON + sample JPEGs.

    python -m dg_camera_bridge.receiver --broker 172.30.1.70 --port 1886 --seconds 40 \
        --expect mechdog-02 --out data/outputs/camera_bridge

Checks per frame: packet magic/version/header, JPEG length + CRC32, full JPEG decode (OpenCV), decoded size ==
header size, topic robot id == header robot id, sequence gaps / duplicates / reordering per run.
Interarrival is measured on THIS machine's monotonic clock only. One-way latency is NOT reported: the publisher
and receiver clocks are not synchronised.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
from collections import Counter, defaultdict
from dataclasses import asdict
from pathlib import Path

from dg_camera_bridge import packet
from dg_camera_bridge.metrics import StreamMetrics
from dg_camera_bridge.mqtt_compat import connect, make_client

SYS_TOPICS = ["$SYS/broker/load/bytes/received/1min", "$SYS/broker/load/bytes/sent/1min",
              "$SYS/broker/load/messages/received/1min", "$SYS/broker/clients/connected"]


def _decode(jpeg: bytes):
    import cv2
    import numpy as np
    img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    return None if img is None else (img.shape[1], img.shape[0])


class Receiver:
    def __init__(self, out_dir: Path, decode=_decode):
        self.out_dir = out_dir
        self.decode = decode
        self.lock = threading.Lock()
        self.streams: dict[str, StreamMetrics] = {}
        self.packet_errors: dict[str, Counter] = defaultdict(Counter)
        self.topic_mismatch: Counter = Counter()
        self.status_events: list[dict] = []
        self.sys_samples: list[dict] = []
        self.samples: dict[str, dict[str, str]] = defaultdict(dict)
        self.first_header: dict[str, dict] = {}

    def on_payload(self, topic: str, payload: bytes, recv_mono_ns: int | None = None) -> str:
        recv = time.monotonic_ns() if recv_mono_ns is None else recv_mono_ns
        if topic.startswith("$SYS/"):
            with self.lock:
                self.sys_samples.append({"t": time.time(), "topic": topic, "value": payload.decode(errors="replace")})
            return "sys"
        parts = topic.split("/")
        topic_robot = parts[3] if len(parts) > 3 else "?"
        if topic.endswith("/status"):
            try:
                ev = json.loads(payload)
            except ValueError:
                ev = {"raw": payload[:200].decode(errors="replace")}
            with self.lock:
                self.status_events.append({"robot_id": topic_robot, "recv_wall": time.time(), **ev})
            return "status"
        try:
            h, jpeg = packet.unpack(payload)
        except packet.PacketError as e:
            with self.lock:
                self.packet_errors[topic_robot][e.kind] += 1
            return e.kind
        size = self.decode(jpeg)
        with self.lock:
            if h.robot_id != topic_robot:
                self.topic_mismatch[topic_robot] += 1
            m = self.streams.setdefault(h.robot_id, StreamMetrics(h.robot_id))
            verdict = m.on_frame(h.run_id, h.seq, recv, len(payload), decoded_ok=size is not None,
                                 dims_ok=size == (h.width, h.height), width=h.width, height=h.height,
                                 source=h.source)
            if verdict == "valid":
                self.out_dir.mkdir(parents=True, exist_ok=True)
                key = "first" if "first" not in self.samples[h.robot_id] else "last"
                p = self.out_dir / f"{h.robot_id}_{key}.jpg"
                p.write_bytes(jpeg)
                self.samples[h.robot_id][key] = str(p)
                if h.robot_id not in self.first_header:
                    self.first_header[h.robot_id] = asdict(h)
        return verdict

    def report(self) -> dict:
        with self.lock:
            return {
                "cameras": {k: v.report() | {"samples": dict(self.samples.get(k, {})),
                                             "first_header": self.first_header.get(k)}
                            for k, v in self.streams.items()},
                "packet_errors": {k: dict(v) for k, v in self.packet_errors.items()},
                "topic_robot_mismatch": dict(self.topic_mismatch),
                "status_events": self.status_events,
                "broker_sys": self.sys_samples,
            }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--broker", required=True)
    ap.add_argument("--port", type=int, default=1886)
    ap.add_argument("--user", default=os.environ.get("DG_CAM_MQTT_USER"))
    ap.add_argument("--password", default=os.environ.get("DG_CAM_MQTT_PASSWORD"))
    ap.add_argument("--seconds", type=float, default=40.0)
    ap.add_argument("--expect", nargs="*", default=[], help="robot ids that must deliver >= 1 valid frame")
    ap.add_argument("--sys", action="store_true", help="also record mosquitto $SYS load topics")
    ap.add_argument("--out", default="data/outputs/camera_bridge")
    ap.add_argument("--label", default="run")
    a = ap.parse_args(argv)

    stamp = time.strftime("%Y%m%dT%H%M%S")
    out_dir = Path(a.out) / f"{stamp}_{a.label}"
    rx = Receiver(out_dir)
    c = make_client(f"dg-cam-rx-{os.getpid()}")
    c.on_message = lambda _c, _u, m: rx.on_payload(m.topic, m.payload)
    connect(c, a.broker, a.port, a.user, a.password)
    t0 = time.monotonic()
    while not c.is_connected() and time.monotonic() - t0 < 5:
        time.sleep(0.05)
    if not c.is_connected():
        print(f"cannot connect to {a.broker}:{a.port}", file=sys.stderr)
        return 4
    c.subscribe([(packet.TOPIC_FILTER, 0), (packet.STATUS_FILTER, 0)] + ([(t, 0) for t in SYS_TOPICS] if a.sys else []))
    cpu0, w0 = time.process_time(), time.monotonic()
    print(f"listening {a.seconds:.0f} s on {a.broker}:{a.port} {packet.TOPIC_FILTER}", flush=True)
    time.sleep(a.seconds)
    c.loop_stop()
    c.disconnect()
    wall = time.monotonic() - w0
    rep = {"broker": f"{a.broker}:{a.port}", "label": a.label, "started": stamp, "listen_s": round(wall, 1),
           "receiver_cpu_pct": round(100 * (time.process_time() - cpu0) / wall, 1),
           "latency_note": "one-way latency not reported: publisher/receiver clocks are not synchronised",
           **rx.report()}
    missing = [r for r in a.expect if rep["cameras"].get(r, {}).get("valid", 0) == 0]
    rep["expect_missing"] = missing
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "metrics.json").write_text(json.dumps(rep, indent=2, default=str), encoding="utf-8")
    print(json.dumps({k: v for k, v in rep.items() if k not in ("status_events", "broker_sys")}, indent=2,
                     default=str))
    print("->", out_dir / "metrics.json")
    return 1 if missing else 0


if __name__ == "__main__":
    sys.exit(main())

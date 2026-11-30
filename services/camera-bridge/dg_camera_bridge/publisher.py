"""Pi-side publisher: camera -> latest-frame slot -> rate-limited JPEG packets on MQTT (QoS 0, retain=false).

Freshness and boundedness:
- A capture thread keeps only the NEWEST frame (one slot). Older frames are overwritten, never queued.
- The publish loop runs at --fps and sends the slot only if it is new and younger than --stale-s.
- At most --max-inflight packets may be handed to paho and not yet written to the socket; beyond that the
  frame is dropped (counted), so a slow network cannot build a backlog.
- Camera loss (read error, or no frame for --camera-timeout-s) stops publishing at once (exit code 3).

    python -m dg_camera_bridge.publisher --robot-id mechdog-02 --source picamera2 \
        --broker 172.30.1.70 --port 1886 --fps 1 --seconds 30
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import sys
import threading
import time
import uuid
from pathlib import Path

from dg_camera_bridge import packet
from dg_camera_bridge.metrics import quantile
from dg_camera_bridge.mqtt_compat import connect, make_client, rc_ok
from dg_camera_bridge.sources import Captured, CameraLost, open_source

PRODUCTION_BROKERS = {("172.30.1.70", 1885)}   # robot command broker (Arduino bridge): never load it by accident
MAX_SECONDS = 600


class LatestSlot:
    """Single-slot mailbox. put() overwrites; take_fresh() returns a frame at most once and only if fresh."""

    def __init__(self):
        self._lock = threading.Lock()
        self._frame: Captured | None = None
        self._index = -1
        self.overwritten = 0          # captured but replaced before anyone took them (normal when capture > fps)
        self.stale = 0                # taken too late -> discarded

    def put(self, f: Captured) -> None:
        with self._lock:
            if self._frame is not None:
                self.overwritten += 1
            self._frame = f
            self._index += 1

    def take_fresh(self, max_age_s: float, now_mono_ns: int | None = None) -> Captured | None:
        now = time.monotonic_ns() if now_mono_ns is None else now_mono_ns
        with self._lock:
            f, self._frame = self._frame, None
        if f is None:
            return None
        if (now - f.capture_mono_ns) / 1e9 > max_age_s:
            self.stale += 1
            return None
        return f


class CaptureThread(threading.Thread):
    def __init__(self, source, slot: LatestSlot, camera_timeout_s: float):
        super().__init__(daemon=True)
        self.source, self.slot, self.timeout = source, slot, camera_timeout_s
        self.stop_evt = threading.Event()
        self.lost: str | None = None
        self.captured = 0
        self.last_ok = time.monotonic()

    def run(self) -> None:
        while not self.stop_evt.is_set():
            try:
                f = self.source.read()
            except CameraLost as e:
                self.lost = str(e)
                return
            except Exception as e:  # noqa: BLE001
                self.lost = f"unexpected: {e!r}"
                return
            self.captured += 1
            self.last_ok = time.monotonic()
            self.slot.put(f)

    def check(self) -> str | None:
        if self.lost:
            return self.lost
        if time.monotonic() - self.last_ok > self.timeout:
            return f"no frame for {self.timeout:.1f} s"
        return None


def _boot_id() -> str:
    try:
        return Path("/proc/sys/kernel/random/boot_id").read_text().strip()[:8]
    except OSError:
        return "noboot"


def _iface_bytes() -> dict[str, int] | None:
    """Linux: total tx bytes per interface (for network impact); None elsewhere."""
    try:
        out = {}
        for line in Path("/proc/net/dev").read_text().splitlines()[2:]:
            name, rest = line.split(":", 1)
            out[name.strip()] = int(rest.split()[8])
        return out
    except (OSError, ValueError, IndexError):
        return None


def run(a: argparse.Namespace, client=None, source=None) -> tuple[int, dict]:
    """Returns (exit_code, stats). `client` / `source` are injectable for tests."""
    run_id = f"{socket.gethostname()}-{_boot_id()}-{uuid.uuid4().hex[:8]}"
    topic = packet.TOPIC_FMT.format(robot_id=a.robot_id)
    status_topic = packet.STATUS_FMT.format(robot_id=a.robot_id)
    stats: dict = {"run_id": run_id, "robot_id": a.robot_id, "camera_id": a.camera_id, "topic": topic,
                   "fps_target": a.fps, "seconds": a.seconds, "published": 0, "drop_backpressure": 0,
                   "drop_not_connected": 0, "drop_oversize": 0, "result": None}

    if source is None:
        try:
            source = open_source(a.source, a.width, a.height, a.quality)
        except CameraLost as e:
            stats["result"] = f"camera_open_failed: {e}"
            return 3, stats
    stats["source"] = source.name

    inflight = {"n": 0}
    lock = threading.Lock()

    def on_publish(*_args):
        with lock:
            inflight["n"] = max(0, inflight["n"] - 1)

    if client is None:
        client = make_client(f"dg-cam-{a.robot_id}-{uuid.uuid4().hex[:6]}")
        client.will_set(status_topic, json.dumps({"event": "offline", "run_id": run_id}), qos=0, retain=False)
        client.max_queued_messages_set(a.max_inflight + 1)
        client.on_publish = on_publish
        try:
            connect(client, a.broker, a.port, a.user, a.password)
        except OSError as e:
            stats["result"] = f"broker_connect_failed: {e}"
            source.close()
            return 4, stats
        t0 = time.monotonic()
        while not client.is_connected() and time.monotonic() - t0 < 5:
            time.sleep(0.05)
        if not client.is_connected():
            stats["result"] = "broker_connect_timeout"
            source.close()
            return 4, stats
    else:
        client.on_publish = on_publish

    def status(event: str, **kw) -> None:
        client.publish(status_topic, json.dumps({"event": event, "run_id": run_id, "t_wall": time.time(), **kw}),
                       qos=0, retain=False)

    slot = LatestSlot()
    cap = CaptureThread(source, slot, a.camera_timeout_s)
    cap.start()
    status("start", source=source.name, fps=a.fps, seconds=a.seconds)

    sizes: list[int] = []
    pub_mono: list[int] = []
    net0, cpu0, wall0 = _iface_bytes(), time.process_time(), time.monotonic()
    period = 1.0 / a.fps
    next_t = time.monotonic()
    seq = 0
    code = 0
    sample_saved = False
    try:
        while time.monotonic() - wall0 < a.seconds:
            lost = cap.check()
            if lost:
                stats["result"] = f"camera_lost: {lost}"
                status("camera_lost", reason=lost)
                code = 3
                break
            next_t += period
            f = slot.take_fresh(a.stale_s)
            if f is not None:
                h = packet.make_header(robot_id=a.robot_id, camera_id=a.camera_id, run_id=run_id, seq=seq,
                                       capture_ts_ns=f.capture_ts_ns, capture_mono_ns=f.capture_mono_ns,
                                       width=f.width, height=f.height, source=source.name, jpeg=f.jpeg)
                try:
                    payload = packet.pack(h, f.jpeg, a.max_payload)
                except packet.PacketError:
                    stats["drop_oversize"] += 1
                    payload = None
                if payload is not None:
                    with lock:
                        busy = inflight["n"] >= a.max_inflight
                    if not client.is_connected():
                        stats["drop_not_connected"] += 1
                    elif busy:
                        stats["drop_backpressure"] += 1
                    else:
                        info = client.publish(topic, payload, qos=0, retain=False)
                        if rc_ok(info.rc):
                            with lock:
                                inflight["n"] += 1
                            stats["published"] += 1
                            sizes.append(len(payload))
                            pub_mono.append(time.monotonic_ns())
                            seq += 1          # seq counts PUBLISHED packets: receiver gaps = transport loss
                            if a.save_sample and not sample_saved:
                                Path(a.save_sample).write_bytes(f.jpeg)
                                sample_saved = True
                        else:
                            stats["drop_not_connected"] += 1
            delay = next_t - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.monotonic()      # never try to "catch up" with a burst
        else:
            stats["result"] = "completed"
    finally:
        cap.stop_evt.set()
        cap.join(timeout=2.0)
        source.close()
        wall = time.monotonic() - wall0
        net1 = _iface_bytes()
        gaps = [(b - a_) / 1e6 for a_, b in zip(pub_mono, pub_mono[1:])]
        stats.update({
            "wall_s": round(wall, 2),
            "captured": cap.captured,
            "slot_overwritten": slot.overwritten,
            "stale_discarded": slot.stale,
            "publish_rate_hz": round(stats["published"] / wall, 3) if wall > 0 else None,
            "publish_interval_ms": {"p50": quantile(gaps, 0.5), "p95": quantile(gaps, 0.95),
                                    "max": max(gaps) if gaps else None},
            "payload_bytes": {"min": min(sizes) if sizes else None, "p50": quantile(sizes, 0.5),
                              "p95": quantile(sizes, 0.95), "max": max(sizes) if sizes else None},
            "payload_kbyte_s": round(sum(sizes) / wall / 1024, 2) if wall > 0 else None,
            "publisher_cpu_pct": round(100 * (time.process_time() - cpu0) / wall, 1) if wall > 0 else None,
        })
        if net0 and net1:
            stats["iface_tx_kbyte_s"] = {k: round((net1[k] - net0.get(k, 0)) / wall / 1024, 2)
                                         for k in net1 if k != "lo" and net1[k] - net0.get(k, 0) > 0}
        try:
            status("stop", result=stats["result"], published=stats["published"])
            time.sleep(0.3)
            client.loop_stop()
            client.disconnect()
        except Exception:  # noqa: BLE001
            pass
    return code, stats


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot-id", required=True)
    ap.add_argument("--camera-id", default="front")
    ap.add_argument("--source", required=True, help="picamera2 | v4l2:/dev/videoN | mjpeg-http:<url> | synthetic")
    ap.add_argument("--broker", required=True)
    ap.add_argument("--port", type=int, default=1886)
    ap.add_argument("--user", default=os.environ.get("DG_CAM_MQTT_USER"))
    ap.add_argument("--password", default=os.environ.get("DG_CAM_MQTT_PASSWORD"))
    ap.add_argument("--fps", type=float, default=1.0)
    ap.add_argument("--seconds", type=float, default=30.0, help=f"bounded run length (max {MAX_SECONDS})")
    ap.add_argument("--width", type=int, default=320)
    ap.add_argument("--height", type=int, default=240)
    ap.add_argument("--quality", type=int, default=80)
    ap.add_argument("--stale-s", type=float, default=1.0)
    ap.add_argument("--camera-timeout-s", type=float, default=3.0)
    ap.add_argument("--max-inflight", type=int, default=2)
    ap.add_argument("--max-payload", type=int, default=packet.MAX_PAYLOAD)
    ap.add_argument("--save-sample", default=None, help="save the first published JPEG here (evidence)")
    ap.add_argument("--stats-out", default=None, help="write the stats JSON here")
    ap.add_argument("--allow-production-broker", action="store_true",
                    help="permit the robot command broker (needs an approved load test)")
    return ap


def main(argv=None) -> int:
    a = build_parser().parse_args(argv)
    if (a.broker, a.port) in PRODUCTION_BROKERS and not a.allow_production_broker:
        print(f"refusing {a.broker}:{a.port}: robot command broker. Use the camera test broker (e.g. port 1886).",
              file=sys.stderr)
        return 2
    if not (0 < a.fps <= 10):
        print("--fps must be in (0, 10]", file=sys.stderr)
        return 2
    if not (0 < a.seconds <= MAX_SECONDS):
        print(f"--seconds must be in (0, {MAX_SECONDS}]", file=sys.stderr)
        return 2
    code, stats = run(a)
    txt = json.dumps(stats, indent=2)
    print(txt)
    if a.stats_out:
        Path(a.stats_out).write_text(txt, encoding="utf-8")
    return code


if __name__ == "__main__":
    sys.exit(main())

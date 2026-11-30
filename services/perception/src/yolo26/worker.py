"""ConstructFleet AI — YOLO inference worker (Central AI Server).

Reads robot camera frames from the AI gateway (relay-compatible MJPEG: /<robot_id>/stream, newest frame only), runs
the trained 6-class model (default models/yolo26n_6cls_box.pt, imgsz 320, conf 0.40 = models/README.txt) and
publishes one object-detection.v1 message per object on dogistics/robots/<robot_id>/detections.

Deployment profiles (same code):
    shared     one process, one model, all robots: the newest frame of every robot goes into ONE batched call
    per-robot  one process per robot (--robots mechdog-01) - N model copies on the GPU
Which one is faster is measured, not assumed: `--bench` runs both shapes on recorded frames (no camera, no MQTT).

Classes come from the model file (ball, doll, robot, material, cone, box). There is NO blade / hopper class: those
are found with AprilTags. A bounding box is an image observation only: map_position stays null here (world position
needs the robot pose + calibration + geometry and is verified by the task controllers).
Metrics on http://<host>:<metrics-port>/metrics : inference ms p50/p95/p99, fps, frame age, drops per robot.
"""

from __future__ import annotations

import argparse
import json
import threading
import time
from collections import deque
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

MODELS = Path(__file__).resolve().parents[2] / "models"
DEFAULT_MODEL = MODELS / "yolo26n_6cls_box.pt"
DEFAULT_CONF = 0.40


def iso(t: float) -> str:
    return datetime.fromtimestamp(t, tz=timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def mjpeg(url: str, stop: threading.Event):
    import requests
    with requests.get(url, stream=True, timeout=5) as r:
        buf = b""
        for chunk in r.iter_content(16384):
            if stop.is_set():
                return
            buf += chunk
            while True:
                h = buf.find(b"\r\n\r\n")
                if h < 0:
                    break
                head = buf[:h].decode("latin-1")
                n, wall = None, None
                for line in head.split("\r\n"):
                    k, _, v = line.partition(":")
                    if k.strip().lower() == "content-length":
                        n = int(v)
                    elif k.strip().lower() == "x-relay-recv-wall":
                        wall = float(v)
                if n is None:
                    buf = buf[h + 4:]
                    continue
                if len(buf) < h + 4 + n:
                    break
                yield buf[h + 4:h + 4 + n], wall or time.time()
                buf = buf[h + 4 + n:]


def pct(v, p):
    s = sorted(v)
    return None if not s else round(s[min(len(s) - 1, int(p * len(s)))], 2)


class Worker:
    def __init__(self, robots, model_path=DEFAULT_MODEL, conf=DEFAULT_CONF, imgsz=320, device=None, publish=None,
                 source=None):
        from ultralytics import YOLO
        self.robots, self.conf, self.imgsz = list(robots), conf, imgsz
        self.model = YOLO(str(model_path))
        self.names = self.model.names
        self.device = device
        self.detector_id = f"{Path(model_path).name}@conf{conf}"
        self.publish = publish
        self.source = source                      # robot_id -> iterator of (jpeg, wall)
        self.slot: dict = {}                      # newest undecoded frame per robot
        self.lock = threading.Lock()
        self.evt = threading.Event()
        self.stop = threading.Event()
        self.seq: dict = {}
        self.m = {r: {"in": 0, "inferred": 0, "dropped": 0, "det": 0, "age_ms": deque(maxlen=300)} for r in robots}
        self.inf_ms: deque = deque(maxlen=500)
        self.batch: deque = deque(maxlen=500)
        self.t0 = time.time()

    def _reader(self, rid):
        while not self.stop.is_set():
            try:
                for jpeg, wall in self.source(rid, self.stop):
                    with self.lock:
                        if rid in self.slot:
                            self.m[rid]["dropped"] += 1   # inference is behind: keep only the newest frame
                        self.seq[rid] = self.seq.get(rid, 0) + 1
                        self.slot[rid] = (jpeg, wall, self.seq[rid])
                        self.m[rid]["in"] += 1
                    self.evt.set()
            except Exception:  # noqa: BLE001
                pass
            self.stop.wait(1.0)

    def step(self) -> int:
        import cv2
        with self.lock:
            take, self.slot = self.slot, {}
        if not take:
            return 0
        rids = list(take)
        imgs = [cv2.imdecode(np.frombuffer(take[r][0], np.uint8), cv2.IMREAD_COLOR) for r in rids]
        t = time.time()
        res = self.model.predict(imgs, imgsz=self.imgsz, conf=self.conf, device=self.device, verbose=False)
        dt = (time.time() - t) * 1000
        self.inf_ms.append(dt)
        self.batch.append(len(rids))
        now = time.time()
        for rid, img, r in zip(rids, imgs, res):
            jpeg, wall, seq = take[rid]
            mm = self.m[rid]
            mm["inferred"] += 1
            mm["age_ms"].append((now - wall) * 1000)
            h, w = img.shape[:2]
            for k, b in enumerate(r.boxes):
                x1, y1, x2, y2 = (float(v) for v in b.xyxy[0].tolist())
                msg = {"schema_version": "object-detection.v1", "detection_id": f"det-{rid}-{seq:06d}-{k}",
                       "robot_id": rid, "frame_id": f"{rid}-frame-{seq:06d}", "timestamp": iso(wall),
                       "timestamp_source": "server_receive", "object_class": self.names[int(b.cls[0])],
                       "bounding_box": {"x_px": round(x1), "y_px": round(y1), "width_px": round(x2 - x1),
                                        "height_px": round(y2 - y1)},
                       "image_size": {"width_px": w, "height_px": h}, "confidence": round(float(b.conf[0]), 3),
                       "map_position": None, "detector_id": self.detector_id}
                mm["det"] += 1
                if self.publish:
                    self.publish(f"dogistics/robots/{rid}/detections", json.dumps(msg))
        return len(rids)

    def run(self):
        for rid in self.robots:
            threading.Thread(target=self._reader, args=(rid,), daemon=True).start()
        while not self.stop.is_set():
            if not self.evt.wait(0.5):
                continue
            self.evt.clear()
            self.step()

    def metrics(self) -> dict:
        el = max(1e-6, time.time() - self.t0)
        return {"detector": self.detector_id, "classes": self.names, "device": self.device,
                "inference_ms": {"p50": pct(self.inf_ms, .5), "p95": pct(self.inf_ms, .95), "p99": pct(self.inf_ms, .99)},
                "batch_mean": round(float(np.mean(self.batch)), 2) if self.batch else None,
                "robots": {r: {"in": v["in"], "inferred": v["inferred"], "dropped": v["dropped"], "detections": v["det"],
                               "fps_inferred": round(v["inferred"] / el, 2),
                               "frame_age_ms_p50": pct(v["age_ms"], .5), "frame_age_ms_p95": pct(v["age_ms"], .95)}
                           for r, v in self.m.items()}}


def serve_metrics(w: Worker, port: int):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            b = json.dumps(w.metrics(), default=str).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)
    srv = ThreadingHTTPServer(("0.0.0.0", port), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()


# ----------------------------------------------------------------------------------------------- benchmark
def bench(frames_dir: Path, n_robots: int, seconds: float, fps: float, model_path, device, conf, imgsz) -> dict:
    """Offline: feed recorded JPEGs as n_robots cameras at `fps` each, (a) one shared batched worker, (b) n_robots
    independent workers (threads, one model each). Reports processed fps, latency, drops, GPU memory."""
    jpgs = sorted(frames_dir.glob("*.jpg"))[:300]
    if not jpgs:
        raise SystemExit(f"no .jpg in {frames_dir}")
    data = [p.read_bytes() for p in jpgs]
    robots = [f"mechdog-{i + 1:02d}" for i in range(n_robots)]

    def src(rid, stop):
        k = robots.index(rid) * 7
        while not stop.is_set():
            yield data[k % len(data)], time.time()
            k += 1
            time.sleep(1.0 / fps)

    def gpu_mb():
        try:
            import torch
            return round(torch.cuda.max_memory_allocated() / 2**20, 1) if torch.cuda.is_available() else None
        except Exception:  # noqa: BLE001
            return None

    out = {}
    for shape in ("shared", "per-robot"):
        try:
            import torch
            if torch.cuda.is_available():
                torch.cuda.reset_peak_memory_stats()
        except Exception:  # noqa: BLE001
            pass
        ws = [Worker(robots, model_path, conf, imgsz, device, None, src)] if shape == "shared" else \
            [Worker([r], model_path, conf, imgsz, device, None, src) for r in robots]
        for w in ws:
            w.step_warm = w.model.predict(np.zeros((240, 320, 3), np.uint8), imgsz=imgsz, device=device, verbose=False)
            w.t0 = time.time()
            threading.Thread(target=w.run, daemon=True).start()
        time.sleep(seconds)
        for w in ws:
            w.stop.set()
        ms = [w.metrics() for w in ws]
        rob = {r: v for m in ms for r, v in m["robots"].items()}
        out[shape] = {"workers": len(ws), "gpu_peak_mb": gpu_mb(),
                      "inferred_fps_total": round(sum(v["fps_inferred"] for v in rob.values()), 2),
                      "inferred_fps_per_robot": {r: v["fps_inferred"] for r, v in rob.items()},
                      "dropped_total": sum(v["dropped"] for v in rob.values()),
                      "frame_age_ms_p95_max": max((v["frame_age_ms_p95"] or 0) for v in rob.values()),
                      "inference_ms_p50": [m["inference_ms"]["p50"] for m in ms],
                      "inference_ms_p95": [m["inference_ms"]["p95"] for m in ms],
                      "batch_mean": [m["batch_mean"] for m in ms]}
        time.sleep(1.0)
    return {"frames": len(data), "robots": n_robots, "camera_fps_each": fps, "seconds": seconds, "device": device,
            "model": str(model_path), **out}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m yolo26.worker")
    ap.add_argument("--robots", default="mechdog-01,mechdog-02,mechdog-03,mechdog-04")
    ap.add_argument("--gateway", default="http://ai-gateway:8180", help="relay-compatible MJPEG source")
    ap.add_argument("--model", default=str(DEFAULT_MODEL))
    ap.add_argument("--conf", type=float, default=DEFAULT_CONF)
    ap.add_argument("--imgsz", type=int, default=320)
    ap.add_argument("--device", default=None, help="cuda:0 | cpu (default: ultralytics auto)")
    ap.add_argument("--mqtt-host", default="ai-mqtt")
    ap.add_argument("--mqtt-port", type=int, default=1883)
    ap.add_argument("--metrics-port", type=int, default=8200)
    ap.add_argument("--bench", default=None, help="directory of recorded .jpg frames: offline shared vs per-robot")
    ap.add_argument("--bench-robots", type=int, default=4)
    ap.add_argument("--bench-seconds", type=float, default=20.0)
    ap.add_argument("--bench-fps", type=float, default=9.0)
    a = ap.parse_args(argv)
    if a.bench:
        print(json.dumps(bench(Path(a.bench), a.bench_robots, a.bench_seconds, a.bench_fps, a.model, a.device,
                               a.conf, a.imgsz), indent=1))
        return 0
    import paho.mqtt.client as mqtt
    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"constructfleet-yolo-{int(time.time())}")
    c.connect(a.mqtt_host, a.mqtt_port, keepalive=10)
    c.loop_start()
    robots = [r.strip() for r in a.robots.split(",") if r.strip()]
    w = Worker(robots, a.model, a.conf, a.imgsz, a.device, lambda t, p: c.publish(t, p, qos=0),
               lambda rid, stop: mjpeg(f"{a.gateway.rstrip('/')}/{rid}/stream", stop))
    serve_metrics(w, a.metrics_port)
    print(json.dumps({"yolo_worker": robots, "model": a.model, "classes": w.names, "metrics": a.metrics_port}), flush=True)
    w.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

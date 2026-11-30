"""Camera manager / relay for 2-4 MechDog ESP32-S3 cameras on the PC hotspot (2026-11-30).

Why: the ESP32 camera serves ONE stream client at a time (nav/slam_pose.py:19). SLAM, the hopper controller and the
spotter all need the same camera, so the PC opens each camera exactly once (LatestFrames: persistent connection,
newest frame only, reconnect with backoff) and re-serves it locally to any number of consumers:

    http://127.0.0.1:8180/<robot_id>/stream   multipart MJPEG, newest frames only (a slow consumer skips frames)
    http://127.0.0.1:8180/<robot_id>/mdns     [{"instance": ...}] (same shape as the camera's own /mdns)
    http://127.0.0.1:8180/status              per-camera fps, interval P50/P95, frame age, reconnects, IP

Cameras are found by MAC (config/fleet/robots.json camera.sta.mac -> ARP IP on the hotspot, IP first, mDNS name as
fallback) and re-resolved when a stream is dead for `stale_s` (hotspot DHCP changes IPs). One camera failing never
blocks another (one reader thread per camera, one handler thread per consumer).

Consumers: set LOC_CAMERA_URL=http://127.0.0.1:8180/<robot>/stream for SLAM, and DG_CAMERA_RELAY=http://127.0.0.1:8180
for hopper_run / hopper_spotter (resolve_camera then returns the relay URL).

    python -m localization.camera.relay --robots mechdog-01,mechdog-02 [--port 8180]
"""
from __future__ import annotations

import argparse
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from localization.camera.latest import LatestFrames
from localization.common import mono_ns

BOUNDARY = "dgrelayframe"


class CameraRelay:
    def __init__(self, robots: list[str], port: int = 8180, stale_s: float = 10.0, bind: str = "127.0.0.1",
                 resolver=None):
        self.robots = list(robots)
        self.port, self.bind, self.stale_s = port, bind, stale_s
        self.resolver = resolver or _direct_resolve
        self.cams: dict[str, LatestFrames] = {}
        self.ident: dict[str, str | None] = {}
        self.events: list[dict] = []
        self._stop = threading.Event()
        self.httpd: ThreadingHTTPServer | None = None
        self.consumers: dict[str, dict] = {}       # "<robot>#<n>" -> {frames, since, robot, open}
        self._cn = 0
        self._cn_lock = threading.Lock()
        self.link: dict[str, dict] = {}            # robot -> ping probe {host, sent, lost, rtt_ms[]}

    # ------------------------------------------------------------------ cameras
    def _resolve(self, rid: str) -> str | None:
        url, inst, _ = self.resolver(rid)
        self.ident[rid] = inst
        self.events.append({"t": time.time(), "robot": rid, "event": "resolve", "url": url, "camera": inst})
        return url

    def start(self) -> "CameraRelay":
        for rid in self.robots:
            url = self._resolve(rid)
            if url:
                self.cams[rid] = LatestFrames(rid, url).start()
        threading.Thread(target=self._watchdog, daemon=True).start()
        threading.Thread(target=self._probe, daemon=True).start()
        self.httpd = ThreadingHTTPServer((self.bind, self.port), self._handler())
        self.httpd.daemon_threads = True
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        return self

    def stop(self) -> None:
        self._stop.set()
        if self.httpd:
            self.httpd.shutdown()
        for c in self.cams.values():
            c.stop()

    def _watchdog(self) -> None:
        """Re-resolve a camera whose newest frame is older than stale_s (IP changed / camera rebooted)."""
        started = {rid: time.time() for rid in self.robots}
        while not self._stop.wait(2.0):
            for rid in self.robots:
                c = self.cams.get(rid)
                if c is not None:
                    age = c.stats().get("newest_age_s")
                    fresh = age is not None and age < self.stale_s
                    waiting = age is None and time.time() - started[rid] < self.stale_s
                    if fresh or waiting:
                        continue
                url = self._resolve(rid)
                started[rid] = time.time()
                if not url:
                    continue
                if c is None:
                    self.cams[rid] = LatestFrames(rid, url).start()
                elif url != c.url:
                    c.set_url(url)

    def _probe(self, every_s: float = 2.0) -> None:
        """Radio-link proxy: one ICMP ping per camera every few seconds (loss / RTT). The ESP32-S3 camera firmware
        exposes no RSSI, so this is the only link measurement available without changing the firmware."""
        import re
        import subprocess
        while not self._stop.wait(every_s):
            for rid in self.robots:
                c = self.cams.get(rid)
                if c is None:
                    continue
                host = c.url.split("//", 1)[1].split("/", 1)[0].split(":")[0]
                st = self.link.setdefault(rid, {"host": host, "sent": 0, "lost": 0, "rtt_ms": []})
                st["host"] = host
                out = subprocess.run(["ping", "-n", "1", "-w", "1000", host], capture_output=True, text=True,
                                     errors="replace").stdout
                st["sent"] += 1
                m = re.search(r"[=<](\d+)\s*ms", out)
                if m and "TTL" in out.upper():
                    st["rtt_ms"] = (st["rtt_ms"] + [int(m.group(1))])[-200:]
                else:
                    st["lost"] += 1

    def status(self) -> dict:
        import statistics as stt
        out = {}
        for rid in self.robots:
            c = self.cams.get(rid)
            out[rid] = {"camera": self.ident.get(rid), **(c.stats() if c else {"state": "not_found"})}
            ln = self.link.get(rid)
            if ln:
                r = ln["rtt_ms"]
                out[rid]["link"] = {"host": ln["host"], "ping_sent": ln["sent"],
                                    "ping_loss": round(ln["lost"] / ln["sent"], 3) if ln["sent"] else None,
                                    "rtt_p50_ms": stt.median(r) if r else None,
                                    "rtt_max_ms": max(r) if r else None}
            cons = {k: v for k, v in self.consumers.items() if v["robot"] == rid}
            out[rid]["consumers"] = {k: {"frames": v["frames"],
                                         "fps": round(v["frames"] / max(1e-3, time.time() - v["since"]), 2),
                                         "open": v["open"]} for k, v in cons.items()}
        return {"relay": f"http://{self.bind}:{self.port}", "cameras": out, "t": time.time()}

    # ------------------------------------------------------------------ http
    def _handler(self):
        relay = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _json(self, obj, code=200):
                b = json.dumps(obj, ensure_ascii=False, default=str).encode()
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(b)))
                self.end_headers()
                self.wfile.write(b)

            def do_GET(self):
                parts = [p for p in self.path.split("?")[0].split("/") if p]
                if parts == ["status"]:
                    return self._json(relay.status())
                if len(parts) == 2 and parts[0] in relay.robots:
                    rid, what = parts
                    if what == "mdns":
                        inst = relay.ident.get(rid)
                        return self._json([{"instance": inst}] if inst else [], 200 if inst else 404)
                    if what == "stream":
                        return self._stream(rid)
                return self._json({"error": "not found", "robots": relay.robots}, 404)

            def _stream(self, rid):
                with relay._cn_lock:
                    relay._cn += 1
                    key = f"{rid}#{relay._cn}"
                relay.consumers[key] = {"robot": rid, "frames": 0, "since": time.time(), "open": True}
                self.send_response(200)
                self.send_header("Content-Type", f"multipart/x-mixed-replace;boundary={BOUNDARY}")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                after = mono_ns()
                try:
                    while not relay._stop.is_set():
                        c = relay.cams.get(rid)
                        if c is None:
                            time.sleep(0.5)
                            continue
                        fs = c.frames_after(after, 1, timeout_s=2.0)
                        if not fs:
                            continue
                        f = fs[0]
                        after = f.recv_mono_ns
                        head = (f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(f.jpeg)}\r\n"
                                f"X-Relay-Recv-Wall: {f.recv_wall_s:.3f}\r\n\r\n").encode()
                        self.wfile.write(head + f.jpeg + b"\r\n")
                        self.wfile.flush()
                        relay.consumers[key]["frames"] += 1
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                    pass
                finally:
                    relay.consumers[key]["open"] = False

        return H


def _direct_resolve(rid: str):
    from localization.robot.hopper_spotter import resolve_camera
    return resolve_camera(rid, use_relay=False)


def run_check(robots: list[str], seconds: float, consumers: int, port: int, label: str, out_dir,
              mqtt: str | None = None, urls: dict | None = None) -> dict:
    """Automatic network / camera check (no robot motion). Same procedure for every network setup, so runs can be
    compared: hotspot, external 2.4 GHz router + PC Ethernet, camera AP direct, 1 or 2 cameras, 1..n consumers.

    Checks: (1) camera found by MAC (subnet), (2) identity via /mdns, (3) robots' MQTT telemetry still arriving,
    (4) frames from all cameras at the same time, (5) source / consumer fps, interval P50/P95, frame age,
    duplicates (stale frame re-sent), reconnects, 5 s stalls, ping loss / RTT."""
    from pathlib import Path
    r = CameraRelay(robots, port, resolver=_override_resolver(urls) if urls else None).start()
    found = {rid: {"camera": r.ident.get(rid), "url": r.cams[rid].url if rid in r.cams else None} for rid in robots}
    cons = [LatestFrames(f"check-{rid}", f"http://127.0.0.1:{port}/{rid}/stream").start()
            for rid in robots if rid in r.cams for _ in range(consumers)]
    tel = _mqtt_probe(mqtt, robots) if mqtt else None
    t0 = time.time()
    samples = []
    while time.time() - t0 < seconds:
        time.sleep(1.0)
        st = r.status()["cameras"]
        samples.append({rid: {k: st[rid].get(k) for k in ("frames", "newest_age_s", "state")} for rid in robots})
    final = r.status()
    for c in cons:
        c.stop()
    r.stop()
    tel = tel() if tel is not None else None
    verdict = {}
    for rid in robots:
        c = final["cameras"][rid]
        fps = c.get("fps")
        stalls = sum(1 for i in range(5, len(samples))
                     if (samples[i][rid]["frames"] or 0) == (samples[i - 5][rid]["frames"] or 0))
        url = found[rid]["url"]
        verdict[rid] = {
            "found_by_mac": url is not None, "camera": found[rid]["camera"],
            "subnet": None if not url else ".".join(url.split("//")[1].split(":")[0].split(".")[:3]),
            "frames": c.get("frames"), "fps": fps, "interval_p05_s": c.get("interval_p05_s"),
            "interval_p50_s": c.get("interval_p50_s"), "board_interval_p50_s": c.get("board_interval_p50_s"),
            "board_interval_p05_s": c.get("board_interval_p05_s"),
            "interval_p95_s": c.get("interval_p95_s"), "newest_age_s": c.get("newest_age_s"),
            "duplicates": c.get("duplicates"), "reconnects": c.get("reconnects"), "stalls_5s": stalls,
            "link": c.get("link"), "consumer_fps": [v["fps"] for v in c.get("consumers", {}).values()],
            "mqtt_telemetry": None if tel is None else tel.get(rid),
            "diag_5fps": bool(fps and fps >= 5.0 and stalls == 0),
        }
    res = {"label": label, "created": time.strftime("%Y%m%dT%H%M%S"), "seconds": seconds, "robots": robots,
           "consumers_per_camera": consumers, "verdict": verdict, "status": final, "samples": samples}
    if out_dir:
        d = Path(out_dir)
        d.mkdir(parents=True, exist_ok=True)
        (d / f"{res['created']}_{label}.json").write_text(json.dumps(res, ensure_ascii=False, indent=1, default=str),
                                                         encoding="utf-8")
    return res


def _override_resolver(urls: dict):
    """--url ROBOT=URL: fixed address (e.g. camera AP direct http://192.168.5.1:81/stream). Identity is NOT
    checked against the STA MAC in this mode (the AP has another MAC) - the result says so."""
    def res(rid):
        if rid in urls:
            return urls[rid], "unchecked (fixed url)", None
        return _direct_resolve(rid)
    return res


def _mqtt_probe(spec: str, robots: list[str]):
    """Count robot telemetry messages during the check (main-board MQTT link stays up?). Read-only subscriber."""
    import paho.mqtt.client as mqtt
    host, port = spec.split(":")
    got = {rid: 0 for rid in robots}

    def on_msg(cl, u, m):
        rid = m.topic.split("/")[2]
        got[rid] = got.get(rid, 0) + 1

    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"dg-relay-check-{int(time.time())}")
    c.on_message = on_msg
    c.connect(host, int(port), keepalive=10)
    for rid in robots:
        c.subscribe(f"dogistics/robots/{rid}/telemetry", 0)
    c.loop_start()
    t0 = time.time()

    def done():
        c.loop_stop()
        c.disconnect()
        dt = max(1e-3, time.time() - t0)
        return {rid: {"msgs": n, "hz": round(n / dt, 2)} for rid, n in got.items()}
    return done


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="camera-relay")
    ap.add_argument("--robots", required=True, help="comma list, e.g. mechdog-01,mechdog-02")
    ap.add_argument("--port", type=int, default=8180)
    ap.add_argument("--bind", default="127.0.0.1")
    ap.add_argument("--report-every", type=float, default=10.0)
    ap.add_argument("--check", type=float, default=None, help="run the automatic check for this many seconds and exit")
    ap.add_argument("--consumers", type=int, default=1, help="check: local consumers per camera")
    ap.add_argument("--label", default="run", help="check: network setup name, e.g. hotspot | router | ap_direct")
    ap.add_argument("--save", default=None, help="check: directory for the JSON result")
    ap.add_argument("--mqtt", default=None, help="check: host:port of the robot broker (read-only telemetry count)")
    ap.add_argument("--url", action="append", default=[], help="ROBOT=URL fixed camera address (AP direct test)")
    a = ap.parse_args(argv)
    urls = dict(u.split("=", 1) for u in a.url)
    if a.check:
        res = run_check([s.strip() for s in a.robots.split(",") if s.strip()], a.check, a.consumers, a.port,
                        a.label, a.save, a.mqtt, urls or None)
        print(json.dumps({"label": res["label"], "verdict": res["verdict"]}, ensure_ascii=False, indent=1))
        return 0
    r = CameraRelay([s.strip() for s in a.robots.split(",") if s.strip()], a.port, bind=a.bind).start()
    print(json.dumps({"relay": f"http://{a.bind}:{a.port}", "robots": r.robots,
                      "found": {k: v for k, v in r.ident.items()}}, ensure_ascii=False), flush=True)
    try:
        while True:
            time.sleep(a.report_every)
            st = r.status()["cameras"]
            print(json.dumps({k: {f: v.get(f) for f in ("state", "fps", "interval_p95_s", "newest_age_s", "reconnects")}
                              for k, v in st.items()}), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        r.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

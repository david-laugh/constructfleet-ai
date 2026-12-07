"""Site Bridge agent (lightweight laptop): the ONLY place where robot commands are issued.

    camera relay (existing, :8180) --JPEG, no re-encode, latest-only per robot--> AI gateway (WSS)
    local MQTT (robots, coordinator FSM) <--white-listed topic relay (remote/protocol.py)--> AI gateway
    AI action_proposal --> ActionGate (nav/bridge_gate.py: stale / duplicate / order / map / FSM / lease / AI link /
                           pose) --> LeasedActuator --> MechDogMqttLink (firmware heartbeat, TTL, sonar stop)
                       <-- command_result (accepted + robot result | rejected + reason)
    AI link lost       --> STOP to every robot that moved recently; nothing is re-sent after a reconnect

Control messages always go before camera frames (separate queues). Local metrics: http://127.0.0.1:<port>/metrics.
Every proposal decision / command / link event goes to a local JSONL event log.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from localization.nav.bridge_gate import ActionGate, GateConfig, RobotCtx
from localization.nav.live_exec import ControlLease, LeasedActuator
from localization.remote.protocol import (BRIDGE_TO_AI, MACRO, Envelopes, allowed, pack_frame, parse_iso,
                                          topic_match)


class LocalBus:
    """Local broker with the retain flag (paho 2.x)."""

    def __init__(self, host, port, client_id="constructfleet-bridge-uplink"):
        import paho.mqtt.client as mqtt
        self.on_message = None
        self._subs = []
        self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
        self.c.on_message = lambda c, u, m: self.on_message and self.on_message(m.topic, m.payload, m.retain)
        self.c.on_connect = lambda c, u, f, rc, p=None: [c.subscribe(t, q) for t, q in self._subs]
        self.c.connect(host, port, keepalive=10)
        self.c.loop_start()

    def subscribe(self, topic, qos=0):
        self._subs.append((topic, qos))
        self.c.subscribe(topic, qos)

    def publish(self, topic, payload, qos=0, retain=False):
        self.c.publish(topic, payload, qos=qos, retain=retain)


def mjpeg_frames(url: str, stop: threading.Event, timeout_s: float = 5.0):
    """(jpeg bytes, relay receive wall time) from the relay's multipart stream."""
    import requests
    with requests.get(url, stream=True, timeout=timeout_s) as r:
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
                n = None
                wall = None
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


class Uplink:
    def __init__(self, ai_url: str, token: str, robots: list, relay: str, bus, map_id: str, map_version: int,
                 link_factory, gate_cfg: GateConfig | None = None, fsm_source: str = "mission",
                 log_path: Path | None = None, clock=time.time, camera_reader=None, ca_file: str | None = None):
        self.ai_url, self.token, self.robots, self.relay, self.bus = ai_url, token, list(robots), relay.rstrip("/"), bus
        self.env = Envelopes("bridge", map_id, map_version)
        self.gate = ActionGate(map_id, map_version, gate_cfg or GateConfig(), clock=clock)
        self.links = {r: link_factory(r) for r in robots}
        self.leases = {r: ControlLease(r, "nav") for r in robots}
        self.acts = {r: LeasedActuator(self.links[r], self.leases[r], "nav") for r in robots}
        for r in robots:
            self.gate.robots[r] = RobotCtx()
        self.fsm_source, self.clock = fsm_source, clock
        self.camera_reader = camera_reader or mjpeg_frames
        self.busy: dict = {}
        self.last_motion: dict = {}
        self.latest: dict = {}                     # rid -> (header, jpeg) newest frame not yet sent
        self.counts = {"frames_sent": 0, "frames_dropped": 0, "mqtt_up": 0, "mqtt_down": 0, "mqtt_refused": 0,
                       "proposals": 0, "accepted": 0, "rejected": 0, "connects": 0, "disconnects": 0,
                       "stops_on_link_loss": 0}
        self.rejections: dict = {}
        self.rtt: deque = deque(maxlen=200)
        self.connected = False
        self.stop_evt = threading.Event()
        self.log_fh = open(log_path, "a", encoding="utf-8") if log_path else None
        self.loop = None
        self.ctl_q: asyncio.Queue | None = None
        self.frame_evt: asyncio.Event | None = None
        self.ws = None
        self.seq: dict = {}
        self.ssl = None
        if ca_file:                                # AI server with its own CA (Caddyfile.internal, no domain)
            import ssl
            self.ssl = ssl.create_default_context(cafile=ca_file)

    def _log(self, kind, **kw):
        if self.log_fh:
            self.log_fh.write(json.dumps({"t": time.time(), "kind": kind, **kw}, default=str) + "\n")
            self.log_fh.flush()

    # ------------------------------------------------------------------ inputs (threads -> loop)
    def _on_bus(self, topic, payload, retain=False):
        data = payload.decode() if isinstance(payload, (bytes, bytearray)) else str(payload)
        if topic == "dogistics/process/state" and self.fsm_source == "process":
            try:
                d = json.loads(data)                 # process-state.v1: state_id (older drafts: state)
                self.gate.fsm_state = d.get("state_id") or d.get("state")
            except ValueError:
                pass
        if not allowed("b2a", topic):
            return
        env = self.env.make("mqtt_relay", {"topic": topic, "retain": bool(retain), "data": data})
        if self.loop is not None:
            self.loop.call_soon_threadsafe(self._put_ctl, env)

    def _put_ctl(self, env):
        if self.ctl_q is not None and not self.ctl_q.full():
            self.ctl_q.put_nowait(env)

    def _camera_thread(self, rid):
        url = f"{self.relay}/{rid}/stream"
        while not self.stop_evt.is_set():
            try:
                for jpeg, wall in self.camera_reader(url, self.stop_evt):
                    self.seq[rid] = self.seq.get(rid, 0) + 1
                    h = {"robot_id": rid, "seq": self.seq[rid], "frame_id": f"{rid}-frame-{self.seq[rid]:07d}",
                         "recv_wall_s": wall}
                    if self.loop is not None:
                        self.loop.call_soon_threadsafe(self._put_frame, rid, h, jpeg)
            except Exception as e:  # noqa: BLE001
                self._log("camera_error", robot_id=rid, error=str(e)[:120])
            self.stop_evt.wait(1.0)

    def _put_frame(self, rid, h, jpeg):
        if rid in self.latest:
            self.counts["frames_dropped"] += 1       # the AI side is behind: keep only the newest frame
        self.latest[rid] = (h, jpeg)
        self.frame_evt.set()

    # ------------------------------------------------------------------ AI -> bridge
    async def _on_ai(self, e: dict):
        self.gate.ai_heartbeat()
        k = e.get("kind")
        if k == "ping":
            self._put_ctl(self.env.make("pong", {"t": (e.get("payload") or {}).get("t")}, reply_to=e.get("request_id")))
        elif k == "pong":
            t = (e.get("payload") or {}).get("t")
            if t:
                self.rtt.append(time.time() - float(t))
        elif k == "mqtt_relay":
            p = e.get("payload") or {}
            t, d = p.get("topic", ""), p.get("data", "")
            if not allowed("a2b", t, d):
                self.counts["mqtt_refused"] += 1
                self._log("mqtt_refused", topic=t)
                return
            self.bus.publish(t, d, 1, bool(p.get("retain")))
            self.counts["mqtt_down"] += 1
            self._feed_gate(t, d)
        elif k == "action_proposal":
            asyncio.create_task(self._proposal(e))

    def _feed_gate(self, topic, data):
        try:
            d = json.loads(data)
        except ValueError:
            return
        if topic_match("dogistics/robots/+/pose", topic):
            rid = topic.split("/")[2]
            if rid in self.gate.robots and d.get("x_m") is not None:
                st = d.get("localization_status")
                self.gate.set_pose(rid, (float(d["x_m"]), float(d["y_m"]), float(d.get("heading_rad") or 0.0)),
                                   parse_iso(d.get("timestamp")) or self.clock(),
                                   (d.get("uncertainty") or {}).get("position_std_m"),
                                   st in ("localized", "degraded"), d.get("tracking_status"))
        elif topic == "dogistics/mission/state" and self.fsm_source == "mission":
            self.gate.fsm_state = d.get("stage")

    async def _proposal(self, e: dict):
        self.counts["proposals"] += 1
        e["_received_at"] = self.clock()
        rid = e.get("robot_id")
        ok, why = self.gate.check(e)
        if ok and self.busy.get(rid):
            ok, why = False, "robot busy with the previous command"
        act = (e.get("payload") or {}).get("action")
        result = {"status": "rejected", "reason": why, "action": act}
        if ok:
            self.counts["accepted"] += 1
            self.busy[rid] = True
            try:
                meth, args = MACRO[act]
                r = await asyncio.to_thread(getattr(self.acts[rid], meth), *args)
                if act != "STOP":
                    self.last_motion[rid] = time.time()
                result = {"status": getattr(r, "status", "completed") if r is not None and r is not True else "completed",
                          "reason": getattr(r, "reason", None), "action": act, "gate": why,
                          "yaw_deg": getattr(r, "yaw_deg", None),
                          "sonar": [getattr(r, "sonar_cm_before", None), getattr(r, "sonar_cm_after", None)]}
            finally:
                self.busy[rid] = False
        else:
            self.counts["rejected"] += 1
            self.rejections[why.split(":")[0][:40]] = self.rejections.get(why.split(":")[0][:40], 0) + 1
        self._log("proposal", robot_id=rid, request_id=e.get("request_id"), action=act, result=result)
        self._put_ctl(self.env.make("command_result", result, rid, reply_to=e.get("request_id")))

    # ------------------------------------------------------------------ link loss
    def on_link_lost(self, why: str):
        self.gate.ai_last = None
        now = time.time()
        for rid in self.robots:
            if self.busy.get(rid) or now - self.last_motion.get(rid, 0.0) < 5.0:
                try:
                    self.links[rid].stop()
                    self.counts["stops_on_link_loss"] += 1
                except Exception:  # noqa: BLE001
                    pass
        self._log("ai_link_lost", why=why)

    # ------------------------------------------------------------------ session
    async def _sender(self, ws):
        while True:
            if not self.ctl_q.empty():
                await ws.send(json.dumps(self.ctl_q.get_nowait(), separators=(",", ":")))
                continue
            if self.latest:
                rid = next(iter(self.latest))
                h, jpeg = self.latest.pop(rid)
                await ws.send(pack_frame(h, jpeg))
                self.counts["frames_sent"] += 1
                continue
            self.frame_evt.clear()
            getter = asyncio.create_task(self.ctl_q.get())
            waiter = asyncio.create_task(self.frame_evt.wait())
            done, pend = await asyncio.wait({getter, waiter}, return_when=asyncio.FIRST_COMPLETED)
            for p in pend:
                p.cancel()
            if getter in done:
                await ws.send(json.dumps(getter.result(), separators=(",", ":")))

    async def _pinger(self):
        while True:
            await asyncio.sleep(1.0)
            self._put_ctl(self.env.make("ping", {"t": time.time()}))

    async def session(self):
        import websockets
        kw = {"ssl": self.ssl} if self.ssl is not None and self.ai_url.startswith("wss://") else {}
        async with websockets.connect(self.ai_url, additional_headers={"Authorization": f"Bearer {self.token}"},
                                      max_size=2 ** 23, ping_interval=5, ping_timeout=5, **kw) as ws:
            self.connected = True
            self.counts["connects"] += 1
            self._log("ai_link_up", url=self.ai_url)
            tasks = [asyncio.create_task(self._sender(ws)), asyncio.create_task(self._pinger())]
            try:
                async for msg in ws:
                    if isinstance(msg, str):
                        await self._on_ai(json.loads(msg))
            finally:
                for t in tasks:
                    t.cancel()
                self.connected = False

    async def run(self):
        self.loop = asyncio.get_running_loop()
        self.ctl_q = asyncio.Queue(maxsize=5000)
        self.frame_evt = asyncio.Event()
        self.bus.on_message = self._on_bus
        for t in BRIDGE_TO_AI:
            self.bus.subscribe(t, 1)
        for rid in self.robots:
            threading.Thread(target=self._camera_thread, args=(rid,), daemon=True).start()
        backoff = 1.0
        while not self.stop_evt.is_set():
            try:
                await self.session()
                backoff = 1.0
            except Exception as e:  # noqa: BLE001
                self._log("ai_link_error", error=str(e)[:160])
            if self.connected is False:
                self.counts["disconnects"] += 1
                self.on_link_lost("websocket closed")
            await asyncio.sleep(backoff)
            backoff = min(backoff * 2, 10.0)

    # ------------------------------------------------------------------ metrics
    def metrics(self) -> dict:
        r = sorted(self.rtt)
        q = (lambda p: round(r[min(len(r) - 1, int(p * len(r)))] * 1000, 1)) if r else (lambda p: None)
        return {"connected": self.connected, "counts": dict(self.counts), "rejections": dict(self.rejections),
                "rtt_ms": {"n": len(r), "p50": q(0.5), "p95": q(0.95), "p99": q(0.99)},
                "fsm_state": self.gate.fsm_state, "leases": {k: v.owner for k, v in self.leases.items()},
                "poses": {k: {"valid": v.pose_valid, "age_s": None if v.pose_t is None else round(time.time() - v.pose_t, 2)}
                          for k, v in self.gate.robots.items()}}

    def serve_metrics(self, port: int):
        up = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                b = json.dumps(up.metrics(), default=str).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(b)))
                self.end_headers()
                self.wfile.write(b)
        srv = ThreadingHTTPServer(("127.0.0.1", port), H)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        return srv


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m localization.remote.uplink")
    ap.add_argument("--ai-url", required=True, help="wss://<home server>/bridge")
    ap.add_argument("--token-env", default="CF_BRIDGE_TOKEN")
    ap.add_argument("--robots", required=True)
    ap.add_argument("--relay", default="http://127.0.0.1:8180")
    ap.add_argument("--mqtt-host", default="127.0.0.1")
    ap.add_argument("--mqtt-port", type=int, default=1885)
    ap.add_argument("--map-id", default="constructfleet-demo-site-v1")
    ap.add_argument("--map-version", type=int, default=0)
    ap.add_argument("--fsm-source", choices=("mission", "process"), default="mission")
    ap.add_argument("--metrics-port", type=int, default=8190)
    ap.add_argument("--log", default="data/outputs/bridge/events.jsonl")
    ap.add_argument("--ca-file", default=None, help="CA certificate of an AI server without a public certificate "
                                                    "(deploy/bridge/caddy-root.crt)")
    a = ap.parse_args(argv)
    token = os.environ.get(a.token_env)
    if not token:
        raise SystemExit(f"set the Bridge token in ${a.token_env} (never on the command line)")
    from localization.robot.mqtt_link import MechDogMqttLink
    Path(a.log).parent.mkdir(parents=True, exist_ok=True)
    up = Uplink(a.ai_url, token, [r.strip() for r in a.robots.split(",") if r.strip()], a.relay,
                LocalBus(a.mqtt_host, a.mqtt_port), a.map_id, a.map_version,
                lambda rid: MechDogMqttLink(host=a.mqtt_host, port=a.mqtt_port, robot_id=rid),
                fsm_source=a.fsm_source, log_path=Path(a.log), ca_file=a.ca_file)
    up.serve_metrics(a.metrics_port)
    print(json.dumps({"bridge_uplink": a.robots, "ai": a.ai_url, "metrics": f"http://127.0.0.1:{a.metrics_port}/"}),
          flush=True)
    try:
        asyncio.run(up.run())
    except KeyboardInterrupt:
        up.on_link_lost("bridge shutdown")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""Central AI Server gateway (FastAPI): the ONLY service that talks to the site Bridge.

    WS   /bridge          one site Bridge (Authorization: Bearer <token>); TLS is terminated in front of it
                          (reverse proxy on 443, or --ssl-certfile/--ssl-keyfile here)
    GET  /<rid>/stream    camera frames from the Bridge, re-served in the camera relay's MJPEG format
                          (boundary dgrelayframe, X-Relay-Recv-Wall) -> SLAM / AprilTag / YOLO consumers unchanged
    GET  /status          relay-compatible camera status (fps, newest_age_s, frames, drops) + link status
    POST /proposal        AI-side producers (live_fleet RemoteActuator) send ONE action proposal; the gateway wraps
                          it in an envelope, sends it to the Bridge and returns the Bridge's command_result
                          (accepted + executed / rejected + reason). It never publishes a robot command itself.
    GET  /metrics /health

MQTT: the gateway subscribes the AI-side broker to the AI->Bridge topics (remote/protocol.py) and publishes what the
Bridge relays in. The robot command topic is forwarded only for STOP / EMERGENCY_STOP.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import os
import statistics
import time
from collections import deque

from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse, StreamingResponse

from localization.remote.protocol import AI_TO_BRIDGE, AI_TO_BRIDGE_COMMAND, Envelopes, allowed, unpack_frame

BOUNDARY = "dgrelayframe"


class CamState:
    def __init__(self):
        self.jpeg: bytes | None = None
        self.header: dict = {}
        self.t_rx = 0.0
        self.frames = 0
        self.times: deque = deque(maxlen=60)
        self.cond = asyncio.Condition()


class Gateway:
    def __init__(self, token: str, mqtt=None, map_id: str = "unknown", map_version: int = 0,
                 proposal_timeout_s: float = 10.0):
        self.token, self.mqtt = token, mqtt
        self.env = Envelopes("ai-server", map_id, map_version)
        self.cams: dict[str, CamState] = {}
        self.ws: WebSocket | None = None
        self.ws_lock = asyncio.Lock()
        self.pending: dict[str, asyncio.Future] = {}
        self.proposal_timeout_s = proposal_timeout_s
        self.rtt: deque = deque(maxlen=200)
        self.counts: dict = {"frames_in": 0, "mqtt_in": 0, "mqtt_out": 0, "mqtt_refused": 0, "proposals": 0,
                             "accepted": 0, "rejected": 0, "timeouts": 0, "connects": 0}
        self.connected_since: float | None = None
        self.last_rx = 0.0
        self.loop: asyncio.AbstractEventLoop | None = None
        self.out_q: asyncio.Queue | None = None

    # ------------------------------------------------------------------ MQTT (paho thread -> event loop)
    def attach_mqtt(self) -> None:
        if self.mqtt is None:
            return
        self.mqtt.on_message = self._on_mqtt
        for t in AI_TO_BRIDGE + (AI_TO_BRIDGE_COMMAND,):
            self.mqtt.subscribe(t, 1)

    def _on_mqtt(self, topic, payload, retain=False):
        if not allowed("a2b", topic, payload):
            self.counts["mqtt_refused"] += 1
            return
        data = payload.decode() if isinstance(payload, (bytes, bytearray)) else str(payload)
        env = self.env.make("mqtt_relay", {"topic": topic, "retain": bool(retain), "data": data})
        if self.loop is not None and self.out_q is not None:
            self.loop.call_soon_threadsafe(self.out_q.put_nowait, env)

    # ------------------------------------------------------------------ bridge link
    async def _send(self, msg: dict) -> bool:
        if self.ws is None:
            return False
        async with self.ws_lock:
            await self.ws.send_text(json.dumps(msg, separators=(",", ":")))
        return True

    async def _sender(self):
        while True:
            m = await self.out_q.get()
            try:
                if await self._send(m):
                    self.counts["mqtt_out"] += 1 if m.get("kind") == "mqtt_relay" else 0
            except Exception:  # noqa: BLE001
                pass

    async def _pinger(self):
        while True:
            await asyncio.sleep(1.0)
            try:
                await self._send(self.env.make("ping", {"t": time.time()}))
            except Exception:  # noqa: BLE001
                pass

    async def handle_ws(self, ws: WebSocket):
        auth = ws.headers.get("authorization", "")
        if auth != f"Bearer {self.token}":
            await ws.close(code=4401)
            return
        await ws.accept()
        if self.ws is not None:                      # one Bridge: the newest connection wins
            try:
                await self.ws.close(code=4409)
            except Exception:  # noqa: BLE001
                pass
        self.ws, self.connected_since = ws, time.time()
        self.counts["connects"] += 1
        try:
            while True:
                msg = await ws.receive()
                if msg.get("type") == "websocket.disconnect":
                    break
                self.last_rx = time.time()
                if msg.get("bytes"):
                    await self._frame(msg["bytes"])
                elif msg.get("text"):
                    await self._text(json.loads(msg["text"]))
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            if self.ws is ws:
                self.ws, self.connected_since = None, None
                for f in self.pending.values():
                    if not f.done():
                        f.set_result({"status": "rejected", "reason": "bridge disconnected"})

    async def _frame(self, b: bytes):
        h, jpeg = unpack_frame(b)
        rid = h.get("robot_id")
        c = self.cams.setdefault(rid, CamState())
        async with c.cond:
            c.jpeg, c.header, c.t_rx = jpeg, h, time.time()
            c.frames += 1
            c.times.append(c.t_rx)
            c.cond.notify_all()
        self.counts["frames_in"] += 1

    async def _text(self, e: dict):
        k = e.get("kind")
        if k == "mqtt_relay":
            p = e.get("payload") or {}
            if allowed("b2a", p.get("topic", "")) and self.mqtt is not None:
                self.mqtt.publish(p["topic"], p.get("data", ""), 1, bool(p.get("retain")))
                self.counts["mqtt_in"] += 1
        elif k == "command_result":
            f = self.pending.get(e.get("reply_to"))
            if f is not None and not f.done():
                f.set_result(e.get("payload") or {})
        elif k == "ping":
            await self._send(self.env.make("pong", {"t": (e.get("payload") or {}).get("t")}, reply_to=e.get("request_id")))
        elif k == "pong":
            t = (e.get("payload") or {}).get("t")
            if t:
                self.rtt.append(time.time() - float(t))

    # ------------------------------------------------------------------ proposals
    async def propose(self, body: dict) -> dict:
        self.counts["proposals"] += 1
        if self.ws is None:
            self.counts["rejected"] += 1
            return {"status": "rejected", "reason": "bridge not connected"}
        rid = body["robot_id"]
        ttl = int(body.get("ttl_ms", 1000))
        payload = {k: body[k] for k in ("action", "controller", "hybrid_mode", "by", "based_on_pose", "pose_stamp",
                                        "goal", "reference_path", "scan") if k in body}
        env = self.env.make("action_proposal", payload, rid, fsm_state=body.get("fsm_state"), ttl_ms=ttl,
                            frame_id=body.get("frame_id"))
        if body.get("map_id"):
            env["map_id"], env["map_version"] = body["map_id"], int(body.get("map_version", 0))
        fut = asyncio.get_running_loop().create_future()
        self.pending[env["request_id"]] = fut
        try:
            await self._send(env)
            res = await asyncio.wait_for(fut, self.proposal_timeout_s)
        except asyncio.TimeoutError:
            self.counts["timeouts"] += 1
            res = {"status": "rejected", "reason": f"no bridge result in {self.proposal_timeout_s} s"}
        finally:
            self.pending.pop(env["request_id"], None)
        self.counts["accepted" if res.get("status") not in ("rejected",) else "rejected"] += 1
        return {**res, "request_id": env["request_id"]}

    # ------------------------------------------------------------------ status / metrics
    def status(self) -> dict:
        now = time.time()
        cams = {}
        for rid, c in self.cams.items():
            ts = [t for t in c.times if now - t < 10.0]
            fps = (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 and ts[-1] > ts[0] else 0.0
            age = now - c.t_rx if c.t_rx else None
            cams[rid] = {"state": "connected" if age is not None and age < 3.0 else "disconnected",
                         "fps": round(fps, 2), "frames": c.frames, "newest_age_s": None if age is None else round(age, 3),
                         "bridge_frame_seq": c.header.get("seq"),
                         "bridge_to_ai_s": None if not c.header.get("recv_wall_s") else round(c.t_rx - float(c.header["recv_wall_s"]), 3)}
        r = sorted(self.rtt)
        q = (lambda p: round(r[min(len(r) - 1, int(p * len(r)))] * 1000, 1)) if r else (lambda p: None)
        return {"relay": "constructfleet-ai-gateway", "cameras": cams,
                "bridge": {"connected": self.ws is not None, "since": self.connected_since,
                           "last_rx_age_s": None if not self.last_rx else round(now - self.last_rx, 2),
                           "rtt_ms": {"n": len(r), "p50": q(0.5), "p95": q(0.95), "p99": q(0.99),
                                      "jitter": round(statistics.pstdev(r) * 1000, 1) if len(r) > 1 else None}},
                "counts": dict(self.counts)}


def create_app(gw: Gateway) -> FastAPI:
    from contextlib import asynccontextmanager

    @asynccontextmanager
    async def lifespan(_app):
        gw.loop = asyncio.get_running_loop()
        gw.out_q = asyncio.Queue(maxsize=2000)
        gw.attach_mqtt()
        tasks = [asyncio.create_task(gw._sender()), asyncio.create_task(gw._pinger())]
        yield
        for t in tasks:
            t.cancel()

    app = FastAPI(title="ConstructFleet AI gateway", lifespan=lifespan)

    @app.websocket("/bridge")
    async def bridge(ws: WebSocket):
        await gw.handle_ws(ws)

    @app.get("/status")
    async def status():
        return JSONResponse(gw.status())

    @app.get("/health")
    async def health():
        st = gw.status()
        return JSONResponse({"ok": True, "bridge_connected": st["bridge"]["connected"]})

    @app.get("/metrics")
    async def metrics():
        return JSONResponse(gw.status())

    @app.post("/proposal")
    async def proposal(req: Request):
        return JSONResponse(await gw.propose(await req.json()))

    @app.get("/{rid}/stream")
    async def stream(rid: str):
        c = gw.cams.setdefault(rid, CamState())

        async def gen():
            last = 0
            while True:
                async with c.cond:
                    await c.cond.wait_for(lambda: c.frames > last)
                    jpeg, h, last = c.jpeg, c.header, c.frames
                head = (f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg)}\r\n"
                        f"X-Relay-Recv-Wall: {float(h.get('recv_wall_s') or 0):.3f}\r\n\r\n").encode()
                yield head + jpeg + b"\r\n"
        return StreamingResponse(gen(), media_type=f"multipart/x-mixed-replace;boundary={BOUNDARY}")

    return app


class PahoBus:
    """AI-side broker connection that keeps the retain flag (topic relay needs it)."""

    def __init__(self, host: str, port: int, client_id: str):
        import paho.mqtt.client as mqtt
        self.on_message = None
        self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
        self.c.on_message = lambda c, u, m: self.on_message and self.on_message(m.topic, m.payload, m.retain)
        self._subs = []
        self.c.on_connect = lambda c, u, f, rc, p=None: [c.subscribe(t, q) for t, q in self._subs]
        self.c.connect(host, port, keepalive=10)
        self.c.loop_start()

    def subscribe(self, topic, qos=0):
        self._subs.append((topic, qos))
        self.c.subscribe(topic, qos)

    def publish(self, topic, payload, qos=0, retain=False):
        self.c.publish(topic, payload, qos=qos, retain=retain)


def main(argv=None) -> int:
    import uvicorn
    ap = argparse.ArgumentParser(prog="python -m localization.remote.gateway")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8180, help="relay-compatible port inside the AI network")
    ap.add_argument("--token-env", default="CF_BRIDGE_TOKEN", help="env var holding the Bridge token (never argv)")
    ap.add_argument("--mqtt-host", default=None)
    ap.add_argument("--mqtt-port", type=int, default=1883)
    ap.add_argument("--map-id", default="constructfleet-demo-site-v1")
    ap.add_argument("--map-version", type=int, default=0)
    ap.add_argument("--ssl-certfile", default=None)
    ap.add_argument("--ssl-keyfile", default=None)
    a = ap.parse_args(argv)
    token = os.environ.get(a.token_env)
    if not token:
        raise SystemExit(f"set the Bridge token in ${a.token_env} (never on the command line)")
    bus = PahoBus(a.mqtt_host, a.mqtt_port, "constructfleet-ai-gateway") if a.mqtt_host else None
    gw = Gateway(token, bus, a.map_id, a.map_version)
    uvicorn.run(create_app(gw), host=a.host, port=a.port, log_level="warning",
                ssl_certfile=a.ssl_certfile, ssl_keyfile=a.ssl_keyfile)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

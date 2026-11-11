"""Read-only MQTT monitor for the dashboard: subscribes to telemetry / status / command_result of one robot.

It never publishes (no heartbeat, no command), so an open dashboard cannot keep a robot moving or send motion.
Started lazily by GET /api/robot/mqtt.
"""

from __future__ import annotations

import json
import threading
import time
from collections import deque

from localization.robot.mqtt_link import (DEFAULT_ROBOT_ID, SECRETS_FILE, SESSION_FILE, TOPIC_PREFIX, broker_addr,
                                          load_mqtt_secrets)


class TelemetryMonitor:
    def __init__(self, robot_id: str | None = None):
        self.robot_id = robot_id
        self.lock = threading.Lock()
        self.client = None
        self.error: str | None = None
        self.tel: dict | None = None
        self.tel_rx = None
        self.status: dict | None = None
        self.results: deque = deque(maxlen=10)
        self.arrivals: deque = deque(maxlen=50)

    def start(self) -> None:
        if self.client is not None:
            return
        import paho.mqtt.client as mqtt

        try:
            sess = json.loads(SESSION_FILE.read_text(encoding="utf-8")) if SESSION_FILE.is_file() else {}
            self.robot_id = self.robot_id or sess.get("robot_id") or DEFAULT_ROBOT_ID
            sec = load_mqtt_secrets()["pc"]
            host, port = broker_addr(sess.get("host"), sess.get("port"))
            c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"dogistics-dashboard-{int(time.time()) % 10000}")
            c.username_pw_set(sec["user"], sec["password"])
            base = f"{TOPIC_PREFIX}/{self.robot_id}"
            c.on_connect = lambda cl, u, f, rc, p=None: [cl.subscribe(f"{base}/{t}") for t in
                                                          ("telemetry", "status", "command_result")]
            c.on_message = self._on_message
            c.connect_async(host, port, keepalive=10)
            c.loop_start()
            self.client = c
            self.broker = f"{host}:{port}"
        except Exception as e:  # noqa
            self.error = str(e)

    def _on_message(self, c, u, m):
        try:
            d = json.loads(m.payload)
        except Exception:
            return
        now = time.monotonic()
        with self.lock:
            if m.topic.endswith("/telemetry"):
                self.tel, self.tel_rx = d, now
                self.arrivals.append(now)
            elif m.topic.endswith("/status"):
                self.status = d
            elif m.topic.endswith("/command_result"):
                self.results.append(d)

    def snapshot(self) -> dict:
        if not SECRETS_FILE.is_file():
            return {"available": False, "reason": "no MQTT credentials (python -m localization.robot mqtt-secrets)"}
        self.start()
        with self.lock:
            age = None if self.tel_rx is None else round(time.monotonic() - self.tel_rx, 2)
            a = list(self.arrivals)
            hz = round((len(a) - 1) / (a[-1] - a[0]), 2) if len(a) > 2 and a[-1] > a[0] else None
            return {"available": self.error is None, "error": self.error, "robot_id": self.robot_id,
                    "broker": getattr(self, "broker", None), "connected": bool(self.client and self.client.is_connected()),
                    "telemetry": self.tel, "telemetry_age_s": age, "telemetry_hz": hz,
                    "stale": age is None or age > 1.0, "status": self.status, "last_results": list(self.results)[-5:],
                    "note": "read-only monitor: the dashboard never publishes commands or heartbeats"}

"""MQTT node for the Part B navigation foundation.

    subscribes   dogistics/site/blueprint (retained)      -> NavigationFoundation.handle_blueprint
                 dogistics/robots/+/detections            -> handle_detection (doll with map_position -> obstacle)
                 dogistics/robots/+/nav/request           -> check_navigation (reachability only, no motion)
    publishes    dogistics/site/blueprint/status (retained), dogistics/nav/map (retained),
                 dogistics/robots/<id>/pose (QoS 0, pose_rate_hz), dogistics/robots/<id>/nav/status

Two transports with the same tiny interface (publish / subscribe / on_message):
    PahoTransport    real broker (paho-mqtt 2.x). Credentials as for the robot link (data/secrets/mqtt.json, user
                     dogistics-pc) or anonymous for the internal 1883 listener.
    LoopbackBroker   IN-PROCESS FAKE for tests and demos only: topic wildcards, retained messages, no network.
"""

from __future__ import annotations

import json
import threading
import time
from typing import Callable

from . import messages as M
from .service import NavigationFoundation


def topic_matches(sub: str, topic: str) -> bool:
    s, t = sub.split("/"), topic.split("/")
    for i, p in enumerate(s):
        if p == "#":
            return True
        if i >= len(t) or (p != "+" and p != t[i]):
            return False
    return len(s) == len(t)


class LoopbackBroker:
    """TEST ONLY. Synchronous in-process pub/sub with retained messages (no QoS semantics, no network)."""

    def __init__(self):
        self.subs: list[tuple[str, Callable[[str, bytes], None]]] = []
        self.retained: dict[str, bytes] = {}
        self.log: list[tuple[str, dict]] = []
        self._lock = threading.RLock()

    def client(self) -> "LoopbackClient":
        return LoopbackClient(self)

    def _publish(self, topic: str, payload: bytes, retain: bool):
        with self._lock:
            if retain:
                self.retained[topic] = payload
            try:
                self.log.append((topic, json.loads(payload)))
            except ValueError:
                self.log.append((topic, {"_raw": True}))
            targets = [cb for s, cb in self.subs if topic_matches(s, topic)]
        for cb in targets:
            cb(topic, payload)

    def messages(self, sub: str) -> list[dict]:
        return [m for t, m in self.log if topic_matches(sub, t)]


class LoopbackClient:
    def __init__(self, broker: LoopbackBroker):
        self.b = broker
        self.on_message: Callable[[str, bytes], None] | None = None

    def subscribe(self, topic: str, qos: int = 0):
        cb = lambda t, p: self.on_message and self.on_message(t, p)  # noqa: E731
        with self.b._lock:
            self.b.subs.append((topic, cb))
            retained = [(t, p) for t, p in self.b.retained.items() if topic_matches(topic, t)]
        for t, p in retained:
            cb(t, p)

    def publish(self, topic: str, payload: str | bytes, qos: int = 0, retain: bool = False):
        self.b._publish(topic, payload.encode() if isinstance(payload, str) else payload, retain)

    def close(self):
        pass


class PahoTransport:
    """Real broker connection (paho-mqtt 2.x)."""

    def __init__(self, host: str, port: int = 1883, username: str | None = None, password: str | None = None,
                 client_id: str = "dogistics-nav", timeout_s: float = 5.0):
        import paho.mqtt.client as mqtt

        self.on_message: Callable[[str, bytes], None] | None = None
        self._subs: list[tuple[str, int]] = []
        self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id, clean_session=True)
        if username:
            self.c.username_pw_set(username, password)
        self._ok = threading.Event()

        def on_connect(c, u, f, rc, p=None):
            for t, q in self._subs:
                c.subscribe(t, q)
            self._ok.set()

        self.c.on_connect = on_connect
        self.c.on_message = lambda c, u, m: self.on_message and self.on_message(m.topic, m.payload)
        self.c.connect(host, port, keepalive=10)
        self.c.loop_start()
        if not self._ok.wait(timeout_s):
            self.close()
            raise ConnectionError(f"MQTT broker {host}:{port} not reachable")

    def subscribe(self, topic: str, qos: int = 0):
        self._subs.append((topic, qos))
        self.c.subscribe(topic, qos)

    def publish(self, topic: str, payload: str | bytes, qos: int = 0, retain: bool = False):
        self.c.publish(topic, payload, qos=qos, retain=retain)

    def close(self):
        self.c.loop_stop()
        self.c.disconnect()


class NavMqttNode:
    def __init__(self, nav: NavigationFoundation, transport, pose_rate_hz: float = 5.0):
        self.nav = nav
        self.t = transport
        self.pose_rate_hz = pose_rate_hz
        self.errors: list[str] = []
        nav.publisher = self._publish
        transport.on_message = self._on_message
        transport.subscribe(M.T_BLUEPRINT, 1)
        transport.subscribe(M.SUB_DETECTIONS, 1)
        transport.subscribe(M.SUB_NAV_REQUEST, 1)
        self._stop = threading.Event()
        self._th: threading.Thread | None = None

    def _publish(self, topic: str, payload: dict, qos: int, retain: bool):
        self.t.publish(topic, json.dumps(payload, ensure_ascii=False, allow_nan=False), qos=qos, retain=retain)

    def _on_message(self, topic: str, payload: bytes):
        try:
            msg = json.loads(payload)
        except ValueError:
            self.errors.append(f"{topic}: not JSON")
            return
        try:
            if topic == M.T_BLUEPRINT:
                self.nav.handle_blueprint(msg)
            elif topic.endswith("/detections"):
                self.nav.handle_detection(msg)
            elif topic.endswith("/nav/request"):
                rid = M.robot_from_topic(topic)
                if rid:
                    self.nav.check_navigation(rid, msg)
        except Exception as e:  # a bad message must never kill the node
            self.errors.append(f"{topic}: {type(e).__name__}: {e}")

    def start(self, robot_ids: list[str] | None = None):
        def loop():
            period = 1.0 / self.pose_rate_hz
            while not self._stop.is_set():
                t0 = time.monotonic()
                try:
                    self.nav.tick(robot_ids)
                except Exception as e:
                    self.errors.append(f"tick: {type(e).__name__}: {e}")
                self._stop.wait(max(0.0, period - (time.monotonic() - t0)))

        self._th = threading.Thread(target=loop, daemon=True, name="nav-pose-publisher")
        self._th.start()

    def stop(self):
        self._stop.set()
        if self._th:
            self._th.join(2.0)

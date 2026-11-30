"""paho-mqtt 1.x (Raspberry Pi OS apt python3-paho-mqtt) and 2.x (pip) behind one constructor."""

from __future__ import annotations

import paho.mqtt.client as mqtt


def make_client(client_id: str) -> mqtt.Client:
    if hasattr(mqtt, "CallbackAPIVersion"):
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
    return mqtt.Client(client_id=client_id)


def connect(c: mqtt.Client, host: str, port: int, user: str | None = None, password: str | None = None,
            keepalive: int = 10) -> None:
    if user:
        c.username_pw_set(user, password)
    c.connect(host, port, keepalive=keepalive)
    c.loop_start()


def rc_ok(rc) -> bool:
    """CONNACK / publish reason code -> success (int in 1.x, ReasonCode in 2.x)."""
    return getattr(rc, "value", rc) == 0

"""ConstructFleet AI Bridge <-> Central AI Server protocol (one TLS WebSocket per site Bridge).

Text frames  = JSON envelopes (contracts/schemas/bridge-ai-envelope.v1)
Binary frames = camera JPEG, never re-encoded:  b"CF1" | uint32 header length (big endian) | header JSON | JPEG bytes
                header: {robot_id, frame_id, seq, recv_wall_s (Bridge receive time), captured_at}

MQTT relay (kind "mqtt_relay"): the existing services keep talking MQTT; only white-listed topics cross the WAN and
each topic flows in ONE direction (no echo loops):
    Bridge -> AI   robot telemetry / status / command_result, coordinator FSM (process/state), nav requests and
                   tasks from the FSM
    AI -> Bridge   robot pose (world pose for the Bridge gate and the FSM), nav / task status, mission state, runs,
                   site/blueprint and site/order from the dashboard (operator)
    AI -> Bridge   robot COMMAND topic only for STOP / EMERGENCY_STOP (remote E-STOP); every motion command is refused
"""

from __future__ import annotations

import itertools
import json
import struct
import time
from datetime import datetime, timezone

SCHEMA = "bridge-ai-envelope.v1"
MAGIC = b"CF1"

# MQTT topic patterns (MQTT wildcards) per direction
BRIDGE_TO_AI = (
    "dogistics/robots/+/telemetry", "dogistics/robots/+/status", "dogistics/robots/+/command_result",
    "dogistics/process/state", "dogistics/robots/+/nav/request", "dogistics/robots/+/task",
    "dogistics/sim/world", "dogistics/sim/truth",      # SIMULATION only (virtual site state, never a command)
)
AI_TO_BRIDGE = (
    "dogistics/robots/+/pose", "dogistics/robots/+/nav/status", "dogistics/robots/+/task/status",
    "dogistics/mission/state", "dogistics/mission/preflight", "dogistics/site/blueprint",
    "dogistics/runs/+/meta", "dogistics/runs/+/event",
    "dogistics/site/order",                             # 12-02: the operator's start / approve / pause buttons are on
                                                        # the AI dashboard -> to the coordinator FSM on the Bridge
    "dogistics/sim/control",                            # SIMULATION only: reset the virtual robots to the map starts
)
AI_TO_BRIDGE_COMMAND = "dogistics/robots/+/command"
REMOTE_COMMANDS_ALLOWED = ("STOP", "EMERGENCY_STOP")

# MAPPO macro-action <-> robot link call (nav/live_policy.STEP_MS, FollowerConfig nominal steps)
MACRO = {"FORWARD_10CM": ("move_forward", (50, 1100)), "FORWARD_20CM": ("move_forward", (50, 2200)),
         "BACKWARD_10CM": ("move_backward", (50, 1000)), "TURN_LEFT_15DEG": ("turn_left", (15.0,)),
         "TURN_LEFT_30DEG": ("turn_left", (30.0,)), "TURN_RIGHT_15DEG": ("turn_right", (15.0,)),
         "TURN_RIGHT_30DEG": ("turn_right", (30.0,)), "STOP": ("stop", ())}


def macro_of(method: str, args: tuple) -> str | None:
    """Robot link call (as LivePolicy issues it) -> macro-action name, or None when it is not a macro action."""
    if method == "stop":
        return "STOP"
    if method in ("move_forward", "move_backward"):
        ms = int(args[1])
        if method == "move_backward":
            return "BACKWARD_10CM"
        return "FORWARD_20CM" if ms >= 1650 else "FORWARD_10CM"
    if method in ("turn_left", "turn_right"):
        deg = abs(float(args[0]))
        side = "LEFT" if method == "turn_left" else "RIGHT"
        return f"TURN_{side}_{'30' if deg >= 22.5 else '15'}DEG"
    return None


def iso(t: float | None = None) -> str:
    return datetime.fromtimestamp(time.time() if t is None else t, tz=timezone.utc).isoformat(
        timespec="milliseconds").replace("+00:00", "Z")


def parse_iso(s) -> float | None:
    return None if not s else datetime.fromisoformat(str(s).replace("Z", "+00:00")).timestamp()


def topic_match(pattern: str, topic: str) -> bool:
    p, t = pattern.split("/"), topic.split("/")
    for i, seg in enumerate(p):
        if seg == "#":
            return True
        if i >= len(t) or (seg != "+" and seg != t[i]):
            return False
    return len(p) == len(t)


def allowed(direction: str, topic: str, payload: bytes | str | None = None) -> bool:
    """Is this MQTT message allowed to cross the WAN in this direction ("b2a" | "a2b")?"""
    if direction == "b2a":
        return any(topic_match(p, topic) for p in BRIDGE_TO_AI)
    if any(topic_match(p, topic) for p in AI_TO_BRIDGE):
        return True
    if topic_match(AI_TO_BRIDGE_COMMAND, topic):
        try:
            d = json.loads(payload if isinstance(payload, str) else (payload or b"{}").decode())
        except (ValueError, UnicodeDecodeError):
            return False
        return d.get("action") in REMOTE_COMMANDS_ALLOWED
    return False


class Envelopes:
    """Builds envelopes with a monotonic sequence per (robot, kind) and unique request ids."""

    def __init__(self, source: str, map_id: str = "unknown", map_version: int = 0, run_id: str | None = None):
        self.source, self.map_id, self.map_version, self.run_id = source, map_id, map_version, run_id
        self._seq: dict = {}
        self._n = itertools.count(1)

    def make(self, kind: str, payload: dict, robot_id: str | None = None, **kw) -> dict:
        key = (robot_id, kind)
        self._seq[key] = self._seq.get(key, 0) + 1
        e = {"schema_version": SCHEMA, "run_id": self.run_id,
             "request_id": f"{self.source[:2]}-{robot_id or 'fleet'}-{kind}-{next(self._n):07d}-{time.time_ns() % 10**6}",
             "robot_id": robot_id, "map_id": self.map_id, "map_version": self.map_version,
             "sequence": self._seq[key], "source": self.source, "kind": kind, "sent_at": iso(), "payload": payload}
        e.update({k: v for k, v in kw.items() if v is not None})
        return e


def pack_frame(header: dict, jpeg: bytes) -> bytes:
    h = json.dumps(header, separators=(",", ":")).encode()
    return MAGIC + struct.pack(">I", len(h)) + h + jpeg


def unpack_frame(b: bytes) -> tuple[dict, bytes]:
    if b[:3] != MAGIC:
        raise ValueError("not a ConstructFleet frame")
    (n,) = struct.unpack(">I", b[3:7])
    return json.loads(b[7:7 + n]), b[7 + n:]


__all__ = ["SCHEMA", "BRIDGE_TO_AI", "AI_TO_BRIDGE", "MACRO", "macro_of", "allowed", "topic_match", "Envelopes",
           "pack_frame", "unpack_frame", "iso", "parse_iso"]

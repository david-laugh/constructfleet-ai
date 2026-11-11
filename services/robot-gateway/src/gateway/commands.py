"""RobotCommand v1 → MechDog 명령 실행 → CommandResult v1 (v0.1).

contracts/schemas/robot-command.v1.schema.json, command-result.v1.schema.json 기준.
지원 action: move, turn, stop, emergency_stop. 나머지는 rejected(unsupported_action).
"""

from __future__ import annotations

import math
from datetime import datetime, timezone
from typing import Iterator

from .link import MechDogLink, Reply

SUPPORTED = {"move", "turn", "stop", "emergency_stop"}
MAX_DISTANCE_M = 2.0
MAX_ANGLE_RAD = 2 * math.pi


def utc_now(t: float | None = None) -> str:
    dt = datetime.fromtimestamp(t, timezone.utc) if t else datetime.now(timezone.utc)
    return dt.isoformat(timespec="milliseconds").replace("+00:00", "Z")


def _parse_ts(s: str) -> datetime:
    return datetime.fromisoformat(s.replace("Z", "+00:00"))


def result(cmd: dict, status: str, t: float | None = None, code: str | None = None,
           message: str = "") -> dict:
    return {
        "schema_version": "command-result.v1",
        "command_id": cmd.get("command_id", "unknown"),
        "robot_id": cmd.get("robot_id", "mechdog-00"),
        "status": status,
        "timestamp": utc_now(t),
        "timestamp_source": "gateway_observed",
        "error": None if code is None else {"code": code, "message": message},
        "trace_id": cmd.get("trace_id"),
    }


def _check(cmd: dict, robot_id: str) -> tuple[str, str] | None:
    """거부 사유 (code, message) 또는 None."""
    if cmd.get("schema_version") != "robot-command.v1":
        return "invalid_parameters", "schema_version must be robot-command.v1"
    if cmd.get("robot_id") != robot_id:
        return "invalid_parameters", f"robot_id {cmd.get('robot_id')} != {robot_id}"
    action = cmd.get("action")
    if action not in SUPPORTED:
        return "unsupported_action", f"action {action!r} not supported in v0.1"
    p = cmd.get("parameters") or {}
    if action == "move":
        d = p.get("distance_m")
        if not isinstance(d, (int, float)) or abs(d) > MAX_DISTANCE_M:
            return "invalid_parameters", f"distance_m must be a number within ±{MAX_DISTANCE_M}"
    if action == "turn":
        a = p.get("angle_rad")
        if not isinstance(a, (int, float)) or abs(a) > MAX_ANGLE_RAD:
            return "invalid_parameters", "angle_rad must be a number within ±2π"
    return None


def _expired(cmd: dict) -> bool:
    try:
        ts = _parse_ts(cmd["timestamp"])
    except (KeyError, ValueError):
        return False
    age_ms = (datetime.now(timezone.utc) - ts).total_seconds() * 1000
    return age_ms > int(cmd.get("ttl_ms", 0))


def _final(cmd: dict, r: Reply | None) -> dict:
    if r is None:
        return result(cmd, "failed", code="timeout", message="no final reply from robot")
    if r.status in ("completed", "ok"):
        return result(cmd, "completed", r.t_recv)
    if r.status in ("cancelled", "superseded"):
        return result(cmd, r.status, r.t_recv)
    code = r.fields.get("error", "sdk_error")
    allowed = {"safety_stop", "timeout", "invalid_parameters", "unsupported_action", "sdk_error"}
    code = code if code in allowed else "sdk_error"
    status = "rejected" if r.status == "rejected" else "failed"
    return result(cmd, status, r.t_recv, code, " ".join(f"{k}={v}" for k, v in r.fields.items()))


def execute(link: MechDogLink, cmd: dict) -> Iterator[dict]:
    """RobotCommand 하나를 실행하며 CommandResult 를 순서대로 내보낸다.

    실행이 끝날 때까지 블록한다 (v0.1: 로봇 1대, 명령 1개씩).
    """
    bad = _check(cmd, link.robot_id)
    if bad:
        yield result(cmd, "rejected", code=bad[0], message=bad[1])
        return
    if _expired(cmd):
        yield result(cmd, "expired", code="ttl_expired",
                     message="Command received after timestamp + ttl_ms; not executed.")
        return

    action = cmd["action"]
    p = cmd.get("parameters") or {}
    if action in ("stop", "emergency_stop"):
        seq = link.send("stop")
    elif action == "move":
        d = float(p["distance_m"])
        step = 100 if d >= 0 else 50
        seq = link.send("move", "%.4f" % d, "step=%d" % step, "hold=%d" % int(d >= 0))
    else:
        seq = link.send("turn", "%.4f" % float(p["angle_rad"]))

    first = link.wait(seq, 2.0, statuses={"accepted", "completed", "ok", "rejected"})
    if first is None:
        yield result(cmd, "failed", code="robot_unreachable", message="no reply within 2 s")
        return
    if first.status == "rejected":
        yield _final(cmd, first)
        return
    if first.status == "accepted":
        yield result(cmd, "accepted", first.t_recv)
        yield result(cmd, "executing", first.t_recv)
        timeout = 5 + (abs(float(p.get("distance_m", 0))) * 100 / 6.0
                       + abs(math.degrees(float(p.get("angle_rad", 0)))) / 5.0)
        yield _final(cmd, link.wait(seq, timeout))
    else:
        yield _final(cmd, first)

"""MQTT topics and message builders for Part B (bridge topic form, 2026-11-15 team decision: no `v1` in the topic).

Topic                                        Direction            Payload                QoS  retain
dogistics/site/blueprint                     dashboard -> all     site-blueprint.v1      1    yes
dogistics/site/blueprint/status              Part B -> all        blueprint accept/reject 1    yes
dogistics/nav/map                            Part B -> all        nav map (grid + version) 1   yes
dogistics/robots/{id}/pose                   Part B -> all        robot-pose.v1          0    no
dogistics/robots/{id}/nav/request            Part D -> Part B     navigation-request     1    no
dogistics/robots/{id}/nav/status             Part B -> D, A       navigation-status.v1   1    no
dogistics/robots/{id}/detections             Part C -> all        object-detection.v1    1    no   (consumed)
dogistics/robots/{id}/nav/observation        robot/sim -> Part B  local-observation.v1   1    no   (2026-11-18)
dogistics/nav/world                          Part B -> all        shared-world.v1        1    yes  (2026-11-18)
dogistics/nav/world/events                   Part B -> all        shared-world-event.v1  1    no   (2026-11-18)

Message rules follow contracts/README.md: UTC ISO-8601 'Z' timestamps, *_m / *_rad units, unknown -> null.
"""

from __future__ import annotations

import itertools
import math
import time
import uuid

from localization.common import utc_iso

from .localization import PoseEstimate

PREFIX = "dogistics"
T_BLUEPRINT = f"{PREFIX}/site/blueprint"
T_BLUEPRINT_STATUS = f"{PREFIX}/site/blueprint/status"
T_NAV_MAP = f"{PREFIX}/nav/map"
T_POSE = PREFIX + "/robots/{robot_id}/pose"
T_NAV_REQUEST = PREFIX + "/robots/{robot_id}/nav/request"
T_NAV_STATUS = PREFIX + "/robots/{robot_id}/nav/status"
T_DETECTIONS = PREFIX + "/robots/{robot_id}/detections"

T_OBSERVATION = PREFIX + "/robots/{robot_id}/nav/observation"
T_WORLD = f"{PREFIX}/nav/world"
T_WORLD_EVENTS = f"{PREFIX}/nav/world/events"

SUB_NAV_REQUEST = f"{PREFIX}/robots/+/nav/request"
SUB_DETECTIONS = f"{PREFIX}/robots/+/detections"
SUB_OBSERVATION = f"{PREFIX}/robots/+/nav/observation"
SUB_POSE = f"{PREFIX}/robots/+/pose"
SUB_NAV_STATUS = f"{PREFIX}/robots/+/nav/status"

QOS = {T_BLUEPRINT: 1, T_BLUEPRINT_STATUS: 1, T_NAV_MAP: 1, "pose": 0, "nav/status": 1}

NAV_STATUSES = ("idle", "planned", "moving", "arrived", "blocked", "failed", "rejected")
NAV_ERRORS = ("UNLOCALIZED", "POSE_STALE", "NO_MAP", "MAP_MISMATCH", "OUT_OF_MAP", "START_BLOCKED", "GOAL_BLOCKED",
              "NO_PATH", "BAD_REQUEST", "EXECUTION_NOT_IMPLEMENTED")

_seq = itertools.count(1)


def robot_from_topic(topic: str) -> str | None:
    p = topic.split("/")
    return p[2] if len(p) >= 4 and p[0] == PREFIX and p[1] == "robots" else None


def message_id(kind: str) -> str:
    return f"{kind}-{uuid.uuid4().hex[:8]}-{next(_seq)}"


def _r(v, n=4):
    return None if v is None or (isinstance(v, float) and math.isnan(v)) else round(float(v), n)


def robot_pose_message(e: PoseEstimate) -> dict:
    """PoseEstimate -> robot-pose.v1 (with the optional fields added on 2026-11-17).

    `timestamp` = the time the estimate refers to (see timestamp_basis); when no estimate exists yet the publish time
    is used and timestamp_basis says 'publish_time'."""
    pos_ok = e.has_position and e.tracking_status != "lost"
    msg = {
        "schema_version": "robot-pose.v1",
        "robot_id": e.robot_id,
        "map_id": e.map_id or "unknown",
        "timestamp": utc_iso(e.stamp if e.stamp is not None else time.time()),
        "x_m": _r(e.x) if pos_ok else None,
        "y_m": _r(e.y) if pos_ok else None,
        "heading_rad": _r(e.yaw, 5),
        "uncertainty": {"position_std_m": _r(e.position_std_m), "heading_std_rad": _r(e.heading_std_rad, 5)},
        "tracking_status": e.tracking_status,
        "scale_status": e.scale_status,
        "localization_status": e.status.value,
        "confidence": round(e.confidence, 3),
        "alignment": e.alignment,
        "timestamp_basis": e.timestamp_basis if e.stamp is not None else "publish_time",
        "status_reason": e.reason,
    }
    if e.map_version is not None:
        msg["map_version"] = e.map_version
    if e.source:
        msg["source"] = e.source
    if e.frame_id:
        msg["frame_id"] = e.frame_id
    if msg["tracking_status"] == "tracking" and msg["x_m"] is None:  # contract: tracking requires numbers
        msg["tracking_status"] = "degraded"
    return msg


def nav_status_message(robot_id: str, status: str, map_id: str | None, map_version: int | None,
                       request_id: str | None = None, task_id: str | None = None, current: PoseEstimate | None = None,
                       goal: dict | None = None, error_code: str | None = None, reason: str | None = None,
                       plan: dict | None = None, execution: str = "not_implemented") -> dict:
    if status not in NAV_STATUSES:
        raise ValueError(status)
    if error_code is not None and error_code not in NAV_ERRORS:
        raise ValueError(error_code)
    cur = None
    if current is not None:
        cur = {"x_m": _r(current.x) if current.has_position else None,
               "y_m": _r(current.y) if current.has_position else None,
               "heading_rad": _r(current.yaw, 5), "localization_status": current.status.value}
    return {"schema_version": "navigation-status.v1", "message_id": message_id("nav"),
            "timestamp": utc_iso(time.time()), "robot_id": robot_id, "request_id": request_id, "task_id": task_id,
            "status": status, "map_id": map_id, "map_version": map_version, "current_pose": cur,
            "goal_pose": goal, "error_code": error_code, "reason": reason, "plan": plan, "execution": execution}


def blueprint_status_message(ok: bool, blueprint_id: str | None, map_id: str | None, map_version: int | None,
                             errors: list[str] | None = None, warnings: list[str] | None = None,
                             grid: dict | None = None, input_format: str | None = None) -> dict:
    """`input_format`: part_b | dashboard_message | dashboard_doc (nav/blueprint_compat.py), None if unknown."""
    return {"schema_version": "blueprint-status.v1", "message_id": message_id("bps"), "timestamp": utc_iso(time.time()),
            "status": "accepted" if ok else "rejected", "blueprint_id": blueprint_id, "map_id": map_id,
            "map_version": map_version, "input_format": input_format, "errors": errors or [],
            "warnings": warnings or [], "grid": grid}

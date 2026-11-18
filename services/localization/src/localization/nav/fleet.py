"""Fleet configuration: one shared template (common.json) + per-robot identity / sensor settings (robots.json).

Rules enforced by `load_fleet` (violations are errors, not warnings):
    * identity is never shared: robot_id, mqtt.user, mqtt.client_id, camera.pc_interface (when set) are unique
    * identity fields (robot_id, mqtt.user / client_id / secret_ref, network, camera.url ...) may not appear in
      common.json
    * no credential VALUES anywhere (keys like password / secret / token / psk must not hold a value; use secret_ref)
    * safety-related dgbridge keys cannot be overridden from common.json (firmware owns them)
Readiness (per robot, reported, not an error): camera endpoint known, camera reachable without clashing with
another robot's identical AP address, own camera intrinsics, own (not copied) sensor calibration.

Copying the reference robot's motion / sonar values to other robots is allowed but flagged `copied_not_measured`:
same settings != same behaviour (see the 2026-11-17 Part B report).
"""

from __future__ import annotations

import copy
import json
import re
from dataclasses import dataclass, field
from pathlib import Path

CONFIG_DIR = Path(__file__).resolve().parents[3] / "config" / "fleet"
# identity fields (dotted paths): per robot only, never in the shared template
IDENTITY_PATHS = ("robot_id", "mqtt.user", "mqtt.client_id", "mqtt.secret_ref", "network", "camera.url",
                  "camera.pc_interface", "camera.ap_bssid")
SAFETY_LOCKED = ("stop_cm", "margin_cm", "near_cm", "near_clear_deg", "hb_timeout_ms", "v_max_cm_s", "max_move_ms",
                 "max_turn_ms", "max_back_ms", "max_turn_deg", "jump_cm", "sonar_a", "sonar_b", "sonar_stale_ms")
_SECRET_KEY = re.compile(r"(pass(word)?|secret|token|psk|api_?key)$", re.I)


@dataclass
class RobotConfig:
    robot_id: str
    common: dict
    own: dict
    ready: bool = False
    readiness: dict = field(default_factory=dict)

    @property
    def camera_url(self) -> str | None:
        return (self.own.get("camera") or {}).get("url")

    def bridge_kwargs(self) -> dict:
        """Keyword arguments for dgbridge.start(**cfg) / dgmqtt.run(**cfg): only the shared non-safety overrides."""
        return dict(self.common.get("bridge_cfg_overrides") or {})

    def to_dict(self) -> dict:
        return {"robot_id": self.robot_id, "ready": self.ready, "readiness": self.readiness,
                "camera_url": self.camera_url, "mqtt": self.own.get("mqtt"),
                "calibration": self.own.get("calibration")}


@dataclass
class Fleet:
    common: dict
    robots: dict[str, RobotConfig]
    errors: list[str]
    warnings: list[str]

    def get(self, robot_id: str) -> RobotConfig:
        if robot_id not in self.robots:
            raise KeyError(f"{robot_id} not in the fleet config")
        return self.robots[robot_id]

    def report(self) -> dict:
        return {"reference_robot_id": self.common.get("reference_robot_id"), "errors": self.errors,
                "warnings": self.warnings, "robots": {k: v.to_dict() for k, v in self.robots.items()}}


def _secret_values(d, path="") -> list[str]:
    out = []
    if isinstance(d, dict):
        for k, v in d.items():
            p = f"{path}.{k}" if path else k
            if _SECRET_KEY.search(k) and v not in (None, "", {}):
                out.append(p)
            out += _secret_values(v, p)
    elif isinstance(d, list):
        for i, v in enumerate(d):
            out += _secret_values(v, f"{path}[{i}]")
    return out


def validate_fleet(common: dict, robots: list[dict]) -> tuple[list[str], list[str]]:
    errors, warnings = [], []
    for path in IDENTITY_PATHS:
        node = common
        for part in path.split("."):
            node = node.get(part) if isinstance(node, dict) else None
        if node is not None:
            errors.append(f"common.json must not contain identity field {path!r}")
    for p in _secret_values(common) + _secret_values({"robots": robots}):
        errors.append(f"credential value stored in config: {p} (use secret_ref)")
    for k in common.get("bridge_cfg_overrides") or {}:
        if k in SAFETY_LOCKED:
            errors.append(f"bridge_cfg_overrides.{k} is a safety setting and cannot be overridden here")
    seen: dict[str, dict[str, str]] = {"robot_id": {}, "mqtt.user": {}, "mqtt.client_id": {}, "camera.pc_interface": {}}
    for r in robots:
        rid = r.get("robot_id")
        if not isinstance(rid, str) or not re.fullmatch(r"mechdog-[0-9]{2}", rid or ""):
            errors.append(f"bad robot_id {rid!r}")
            continue
        vals = {"robot_id": rid, "mqtt.user": (r.get("mqtt") or {}).get("user"),
                "mqtt.client_id": (r.get("mqtt") or {}).get("client_id"),
                "camera.pc_interface": (r.get("camera") or {}).get("pc_interface")}
        for key, v in vals.items():
            if v is None:
                if key in ("mqtt.user", "mqtt.client_id"):
                    errors.append(f"{rid}: {key} missing")
                continue
            if v in seen[key]:
                errors.append(f"{rid}: {key} {v!r} duplicates {seen[key][v]} (identity must not be copied)")
            seen[key][v] = rid
    # identical camera endpoints only work if the PC reaches each through its own interface (or one at a time)
    by_url: dict[str, list[str]] = {}
    for r in robots:
        u = (r.get("camera") or {}).get("url")
        if u:
            by_url.setdefault(u, []).append(r["robot_id"])
    for u, rids in by_url.items():
        if len(rids) > 1:
            warnings.append(f"camera url {u} shared by {rids}: only sequential access or one PC interface per "
                            "camera (pc_interface) can tell them apart")
    return errors, warnings


def load_fleet(config_dir: str | Path | None = None, repo_data_dir: Path | None = None) -> Fleet:
    d = Path(config_dir) if config_dir else CONFIG_DIR
    common = json.loads((d / "common.json").read_text(encoding="utf-8"))
    robots = json.loads((d / "robots.json").read_text(encoding="utf-8")).get("robots", [])
    errors, warnings = validate_fleet(common, robots)
    shared_urls = {w.split()[2] for w in warnings if w.startswith("camera url")}
    out: dict[str, RobotConfig] = {}
    for r in robots:
        rid = r.get("robot_id")
        if not isinstance(rid, str):
            continue
        cal = r.get("calibration") or {}
        cam = r.get("camera") or {}
        intr = cal.get("camera_intrinsics") or {}
        intr_file = intr.get("file")
        intr_ok = bool(intr_file) and (repo_data_dir is None or (repo_data_dir.parent / intr_file).is_file())
        rd = {
            "camera_endpoint_known": bool(cam.get("url")),
            "camera_endpoint_unique": bool(cam.get("url")) and (cam.get("url") not in shared_urls
                                                                or bool(cam.get("pc_interface"))),
            "camera_intrinsics": intr_ok,
            "sonar_calibration": (cal.get("sonar") or {}).get("provenance") == "measured",
            "motion_calibration": (cal.get("motion") or {}).get("provenance") == "measured",
        }
        rc = RobotConfig(rid, copy.deepcopy(common), copy.deepcopy(r), readiness=rd)
        rc.ready = rd["camera_endpoint_known"] and rd["camera_intrinsics"]
        out[rid] = rc
    return Fleet(common, out, errors, warnings)

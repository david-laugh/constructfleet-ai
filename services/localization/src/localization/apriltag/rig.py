"""Per-robot camera rig = intrinsics (existing chessboard calibration) + camera -> base_link mount.

Every robot has its OWN calibration file and its OWN mount entry (config/apriltag/robots.yaml); nothing is shared
between robots except the marker layout. An uncalibrated camera is refused for metric pose (no invented focal
length): CameraModel.source must be ``calibrated`` (or ``synthetic`` in simulations / tests).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

from localization.apriltag.geometry import make_T, rot_y, rot_z, rot_x
from localization.calibration.model import CameraModel
from localization.spatial.frames import R_BC

ROBOTS_SCHEMA = "dogistics-apriltag-robots.v1"
SERVICE_DIR = Path(__file__).resolve().parents[3]  # services/localization
DEFAULT_ROBOTS_FILE = SERVICE_DIR / "config" / "apriltag" / "robots.yaml"
DEFAULT_LAYOUT_FILE = SERVICE_DIR / "markers" / "marker_layout.yaml"


@dataclass
class Mount:
    """Camera pose in base_link. ``t_base_cam_m[2]`` (height) may be None = not measured (only the height
    consistency check needs it). Angles: pitch > 0 = camera looks down; yaw > 0 = camera turned left."""

    t_base_cam_m: list = field(default_factory=lambda: [0.0, 0.0, None])
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0
    roll_deg: float = 0.0
    status: dict = field(default_factory=lambda: {"x": "assumed", "y": "assumed", "z": "unmeasured",
                                                  "pitch": "assumed", "yaw": "assumed", "roll": "assumed"})
    note: str | None = None

    def R_base_cam(self) -> np.ndarray:
        return (rot_z(math.radians(self.yaw_deg)) @ rot_y(math.radians(self.pitch_deg))
                @ rot_x(math.radians(self.roll_deg)) @ R_BC)

    def T_base_cam(self) -> np.ndarray:
        x, y, z = self.t_base_cam_m
        return make_T(self.R_base_cam(), [x or 0.0, y or 0.0, z or 0.0])

    @property
    def height_m(self) -> float | None:
        return self.t_base_cam_m[2]

    @property
    def lever_xy(self) -> tuple[float, float]:
        return float(self.t_base_cam_m[0] or 0.0), float(self.t_base_cam_m[1] or 0.0)

    @property
    def measured_fraction(self) -> float:
        return sum(1 for v in self.status.values() if v == "measured") / max(1, len(self.status))

    def to_dict(self) -> dict:
        return {"t_base_cam_m": list(self.t_base_cam_m), "pitch_deg": self.pitch_deg, "yaw_deg": self.yaw_deg,
                "roll_deg": self.roll_deg, "status": dict(self.status), "note": self.note}

    @classmethod
    def from_dict(cls, d: dict) -> "Mount":
        st = {"x": "assumed", "y": "assumed", "z": "unmeasured", "pitch": "assumed", "yaw": "assumed",
              "roll": "assumed", **(d.get("status") or {})}
        t = list(d.get("t_base_cam_m") or [0.0, 0.0, None])
        return cls(t_base_cam_m=t, pitch_deg=float(d.get("pitch_deg") or 0.0), yaw_deg=float(d.get("yaw_deg") or 0.0),
                   roll_deg=float(d.get("roll_deg") or 0.0), status=st, note=d.get("note"))


@dataclass
class RobotRig:
    robot_id: str
    camera: CameraModel
    mount: Mount
    calibration_file: str | None = None
    warnings: list = field(default_factory=list)

    def for_image(self, width: int, height: int) -> "RobotRig":
        if tuple(self.camera.image_size) == (width, height):
            return self
        return RobotRig(self.robot_id, self.camera.scaled_to(width, height), self.mount, self.calibration_file,
                        self.warnings + [f"intrinsics rescaled to {width}x{height}"])

    def summary(self) -> dict:
        return {"robot_id": self.robot_id, "calibration_file": self.calibration_file,
                "camera": self.camera.summary(), "mount": self.mount.to_dict(), "warnings": list(self.warnings)}


def check_camera(cam: CameraModel) -> list[str]:
    """Problems that forbid metric pose (empty = ok) - an assumed focal length is never accepted."""
    if cam.source not in ("calibrated", "synthetic"):
        return [f"camera intrinsics are '{cam.source}' (not calibrated): metric marker pose refused - run the "
                "chessboard calibration (README section 7)"]
    return []


def camera_warnings(cam: CameraModel) -> list[str]:
    w = []
    note = (cam.note or "").lower()
    if "principal point" in note and ("fixed" in note or "assumed" in note):
        w.append("principal point fixed at the image centre (assumed, not measured): small bias in bearing")
    if cam.rms_reprojection_px is not None and cam.rms_reprojection_px > 1.0:
        w.append(f"calibration RMS {cam.rms_reprojection_px:.2f} px > 1.0")
    return w


def load_robots(path: str | Path | None = None) -> dict:
    p = Path(path or DEFAULT_ROBOTS_FILE)
    d = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
    if d.get("schema") != ROBOTS_SCHEMA:
        raise ValueError(f"{p}: unknown schema {d.get('schema')!r}")
    return d.get("robots") or {}


def load_rig(robot_id: str, robots_file: str | Path | None = None, service_dir: Path = SERVICE_DIR) -> RobotRig:
    robots = load_robots(robots_file)
    if robot_id not in robots:
        raise KeyError(f"robot {robot_id} has no entry in {robots_file or DEFAULT_ROBOTS_FILE}")
    r = robots[robot_id] or {}
    cf = r.get("calibration_file")
    if not cf:
        raise FileNotFoundError(f"{robot_id}: no calibration_file configured")
    cpath = Path(cf) if Path(cf).is_absolute() else service_dir / cf
    if not cpath.is_file():
        raise FileNotFoundError(f"{robot_id}: calibration file not found: {cpath} (run the chessboard calibration)")
    cam = CameraModel.load(cpath)
    bad = check_camera(cam)
    if bad:
        raise ValueError(f"{robot_id}: " + "; ".join(bad))
    mount = Mount.from_dict(r.get("camera_mount") or {})
    w = camera_warnings(cam)
    for k, v in mount.status.items():
        if v != "measured":
            w.append(f"camera mount {k} is {v}")
    return RobotRig(robot_id, cam, mount, str(cf), w)


__all__ = ["Mount", "RobotRig", "check_camera", "camera_warnings", "load_robots", "load_rig", "DEFAULT_ROBOTS_FILE",
           "DEFAULT_LAYOUT_FILE", "SERVICE_DIR", "ROBOTS_SCHEMA"]

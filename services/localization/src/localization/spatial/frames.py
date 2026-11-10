"""Coordinate systems shared by the 3D SLAM map and the 2D spatial map.

    C   camera (OpenCV): x right, y down, z forward. stella_vslam reports T_WC (camera -> SLAM world).
    W   SLAM world: camera frame of the keyframe that initialised the current map epoch. Units are ARBITRARY
        (monocular scale, differs per run and per map epoch).
    B   MechDog body: x forward, y left, z up (REP-103). Camera -> body rotation R_BC maps
        x_B = z_C, y_B = -x_C, z_B = -y_C; translation t_BC (camera position in the body frame).
    U   ultrasonic sensor: looks along its own +x. Pose in the body frame T_BU.
    M   2D map frame (the frame of `RobotPose`): origin = body origin at map initialisation, x forward,
        y left, heading counter-clockwise from +x. Ground plane = body x-y plane at initialisation.

Assumptions (stated in every API answer, not hidden):
    * No IMU: gravity is unknown. The ground plane is the body x-y plane at initialisation, i.e. the camera optical
      axis is assumed horizontal (camera pitch 0) and the robot is assumed to move on a plane.
    * Extrinsics are NOT calibrated: camera pitch/roll 0, t_BC = 0, ultrasonic co-located with the camera and
      facing the same direction (the same assumption as the existing range map, mapping/range_map.py).
    * M has metric units only when a metric scale source exists (scale_status "metric"); otherwise x/y are
      SLAM units and the map is labelled "unscaled".
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field

import numpy as np

R_BC = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])  # camera axes -> body axes


@dataclass
class Extrinsics:
    t_bc_m: list = field(default_factory=lambda: [0.0, 0.0, 0.0])  # camera position in the body frame
    camera_pitch_deg: float = 0.0  # positive = camera looks down
    t_bu_m: list = field(default_factory=lambda: [0.0, 0.0, 0.0])  # ultrasonic position in the body frame
    u_yaw_deg: float = 0.0  # ultrasonic heading relative to body +x
    status: str = "assumed"  # assumed | calibrated
    note: str = ("not calibrated: camera optical axis = body +x (pitch 0), camera and ultrasonic at the body origin "
                 "and facing forward")

    def r_bc(self) -> np.ndarray:
        p = math.radians(self.camera_pitch_deg)
        # pitch about body y (positive pitch = looking down -> optical axis gets a -z component)
        Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
        return Ry @ R_BC

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass
class Scale:
    status: str = "unscaled"  # unscaled | estimated | metric  (RobotPose.scale_status)
    m_per_unit: float | None = None
    source: str | None = None

    @property
    def unit(self) -> str:
        return "m" if self.status in ("metric", "estimated") and self.m_per_unit else "SLAM unit"

    def to_dict(self) -> dict:
        return {"status": self.status, "m_per_unit": self.m_per_unit, "source": self.source, "unit": self.unit}


def pose16(p) -> np.ndarray:
    return np.asarray(p, float).reshape(4, 4)


def camera_to_map(T_wc: np.ndarray, ex: Extrinsics, scale: Scale) -> tuple[np.ndarray, np.ndarray]:
    """Camera pose in W -> (body position in M (3,), body rotation R_MB (3x3)).
    M is the body frame at initialisation: p_M = R_BC0 * p_W (the init camera sits at the W origin and t_BC is
    applied as a lever arm)."""
    R_bc = ex.r_bc()
    R_wc, t_wc = T_wc[:3, :3], T_wc[:3, 3]
    s = scale.m_per_unit if scale.unit == "m" else 1.0
    # body origin in W: camera centre minus the lever arm (expressed in W). The lever arm is metric, so it is only
    # applied when the map is metric; with an arbitrary scale it cannot be converted and is ignored (t_BC = 0 now).
    lever_w = R_wc @ (R_bc.T @ -np.asarray(ex.t_bc_m)) / s if scale.unit == "m" else np.zeros(3)
    p_w = t_wc + lever_w
    p_m = R_bc @ p_w * s
    R_mb = R_bc @ R_wc @ R_bc.T
    return p_m, R_mb


def heading(R_mb: np.ndarray) -> float:
    return math.atan2(R_mb[1, 0], R_mb[0, 0])


def points_to_map(xyz: np.ndarray, ex: Extrinsics, scale: Scale) -> np.ndarray:
    s = scale.m_per_unit if scale.unit == "m" else 1.0
    return (ex.r_bc() @ np.asarray(xyz, float).reshape(-1, 3).T).T * s


def frames_doc(ex: Extrinsics, scale: Scale) -> dict:
    return {
        "camera": "C: x right, y down, z forward (OpenCV); stella_vslam pose T_WC",
        "slam_world": "W: camera frame of the keyframe that initialised the current map epoch; arbitrary units",
        "body": "B: x forward, y left, z up; R_BC maps x_B=z_C, y_B=-x_C, z_B=-y_C",
        "ultrasonic": "U: +x along the beam; pose in B = extrinsics.t_bu_m / u_yaw_deg",
        "map": "M: body frame at map initialisation (x forward, y left, heading CCW) = RobotPose map plane",
        "ground_plane": "assumed = body x-y plane at initialisation (no IMU, camera pitch from extrinsics)",
        "extrinsics": ex.to_dict(),
        "scale": scale.to_dict(),
    }

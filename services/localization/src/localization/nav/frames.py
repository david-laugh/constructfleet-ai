"""Common coordinate frames for Part B navigation (map / slam / robot_base / camera) and the transforms between them.

Frame names (the strings are used in messages and logs):

    map         Site map = the dashboard blueprint plane (= RobotPose contract plane, = Part D process_flow world).
                origin  : bottom-left corner of the field as drawn on the dashboard
                x       : to the right along the bottom edge [m]
                y       : "up" on the dashboard (towards zones A/B/C in the Part D demo layout) [m]
                yaw     : counter-clockwise from +x [rad], wrapped to (-pi, pi]
                The field is [0, width_m] x [0, height_m].
    slam        2D projection of the stella_vslam world W (= "M" in spatial/frames.py, kept for compatibility):
                body frame of the robot when the current SLAM map epoch was initialised. Units are ARBITRARY for a
                monocular map (no metric scale) and the frame changes at every map reset (epoch).
    robot_base  MechDog body: x forward, y left, z up  (= "B" in spatial/frames.py)
    camera      OpenCV camera: x right, y down, z forward (= "C" in spatial/frames.py)

Transforms:

    camera -> robot_base     spatial.frames.Extrinsics (R_BC, camera pitch, lever arm). NOT calibrated (assumed).
    robot_base -> slam       spatial.frames.camera_to_map(T_WC, extrinsics, Scale()) projected to (x, y, yaw).
    slam -> map              Sim2 below: p_map = s * R(theta) * p_slam + t,  yaw_map = yaw_slam + theta.
                             s is the metric scale [m per SLAM unit]; it is UNKNOWN for monocular SLAM unless a scale
                             source exists (scale_status). theta / t come from an anchor (known map pose at one SLAM
                             pose) or from a least-squares fit of >= 2 correspondences.
    drawing -> map           DrawingFrame: dashboard canvas / any blueprint unit (px, cm, m; origin top-left or
                             bottom-left; y up or down) -> map.

Nothing here invents a value: an unknown scale stays None and every consumer must check it.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field

import numpy as np

from localization.spatial.frames import Extrinsics, Scale, camera_to_map, heading, pose16

FRAME_MAP = "map"
FRAME_SLAM = "slam"
FRAME_BASE = "robot_base"
FRAME_CAMERA = "camera"
FRAMES = (FRAME_MAP, FRAME_SLAM, FRAME_BASE, FRAME_CAMERA)

MAP_FRAME_DEF = {
    "frame_id": FRAME_MAP,
    "origin": "bottom_left",
    "x_axis": "right",
    "y_axis": "up",
    "units": "m",
    "yaw": "ccw_from_+x_rad",
}


def wrap(a: float) -> float:
    """Angle to (-pi, pi]."""
    a = math.fmod(a + math.pi, 2.0 * math.pi)
    if a <= 0.0:
        a += 2.0 * math.pi
    return a - math.pi


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float
    frame: str = FRAME_MAP

    def as_tuple(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.yaw)

    def to_dict(self) -> dict:
        return asdict(self)


# ---------------------------------------------------------------------------------------------- slam -> map
@dataclass
class Sim2:
    """Similarity transform slam -> map. `scale` is None when the metric scale is unknown: then only the rotation is
    usable (yaw), never the position."""

    theta: float = 0.0
    tx: float = 0.0
    ty: float = 0.0
    scale: float | None = None  # [m per SLAM unit]
    scale_status: str = "unscaled"  # unscaled | estimated | metric  (RobotPose.scale_status)
    scale_source: str | None = None
    method: str = "none"  # operator_anchor | fitted | external | none
    rms_residual_m: float | None = None  # fit residual (only for `fitted`)

    @property
    def has_scale(self) -> bool:
        return self.scale is not None and self.scale > 0 and self.scale_status in ("metric", "estimated")

    def apply_yaw(self, yaw_slam: float) -> float:
        return wrap(yaw_slam + self.theta)

    def apply_xy(self, x: float, y: float) -> tuple[float, float]:
        if not self.has_scale:
            raise ValueError("slam->map scale unknown: SLAM positions cannot be expressed in metres")
        c, s = math.cos(self.theta), math.sin(self.theta)
        return (self.scale * (c * x - s * y) + self.tx, self.scale * (s * x + c * y) + self.ty)

    def apply(self, p: Pose2D) -> Pose2D:
        if p.frame != FRAME_SLAM:
            raise ValueError(f"expected a {FRAME_SLAM} pose, got {p.frame}")
        x, y = self.apply_xy(p.x, p.y)
        return Pose2D(x, y, self.apply_yaw(p.yaw), FRAME_MAP)

    def inverse_xy(self, x: float, y: float) -> tuple[float, float]:
        if not self.has_scale:
            raise ValueError("slam->map scale unknown")
        c, s = math.cos(self.theta), math.sin(self.theta)
        dx, dy = (x - self.tx) / self.scale, (y - self.ty) / self.scale
        return (c * dx + s * dy, -s * dx + c * dy)

    @classmethod
    def from_anchor(cls, slam_pose: Pose2D, map_pose: Pose2D, scale: float | None, scale_status: str = "unscaled",
                    scale_source: str | None = None, method: str = "operator_anchor") -> "Sim2":
        """The robot is at `map_pose` (known) while SLAM reports `slam_pose`. Rotation and translation follow; the
        scale must come from elsewhere (pass None if unknown -> translation is left undefined, heading still works)."""
        theta = wrap(map_pose.yaw - slam_pose.yaw)
        sim = cls(theta=theta, scale=scale, scale_status=scale_status if scale else "unscaled",
                  scale_source=scale_source if scale else None, method=method)
        if sim.has_scale:
            c, s = math.cos(theta), math.sin(theta)
            sim.tx = map_pose.x - scale * (c * slam_pose.x - s * slam_pose.y)
            sim.ty = map_pose.y - scale * (s * slam_pose.x + c * slam_pose.y)
        return sim

    @classmethod
    def fit(cls, slam_xy: list[tuple[float, float]], map_xy: list[tuple[float, float]], min_spread_m: float = 0.2,
            scale_source: str = "fitted correspondences") -> "Sim2":
        """Least-squares 2D similarity (Umeyama 1991) from >= 2 point correspondences. The scale is an ESTIMATE
        (scale_status 'estimated'), never ground truth. Raises ValueError when the geometry is degenerate."""
        a, b = np.asarray(slam_xy, float), np.asarray(map_xy, float)
        if a.shape != b.shape or a.ndim != 2 or a.shape[1] != 2 or len(a) < 2:
            raise ValueError("need >= 2 matching (x, y) pairs")
        ma, mb = a.mean(0), b.mean(0)
        da, db = a - ma, b - mb
        spread_map = float(np.sqrt((db ** 2).sum(1).max()))
        var_a = float((da ** 2).sum() / len(a))
        if spread_map < min_spread_m or var_a <= 1e-12:
            raise ValueError(f"correspondences too close together (map spread {spread_map:.3f} m < {min_spread_m} m)")
        cov = db.T @ da / len(a)
        u, d, vt = np.linalg.svd(cov)
        sgn = np.eye(2)
        if np.linalg.det(u) * np.linalg.det(vt) < 0:
            sgn[1, 1] = -1.0  # a mirror is not a valid slam -> map transform
        r = u @ sgn @ vt
        s = float(np.trace(np.diag(d) @ sgn) / var_a)
        t = mb - s * r @ ma
        res = b - (s * (r @ a.T).T + t)
        return cls(theta=math.atan2(r[1, 0], r[0, 0]), tx=float(t[0]), ty=float(t[1]), scale=s,
                   scale_status="estimated", scale_source=scale_source, method="fitted",
                   rms_residual_m=float(np.sqrt((res ** 2).sum(1).mean())))

    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, d: dict) -> "Sim2":
        keys = ("theta", "tx", "ty", "scale", "scale_status", "scale_source", "method", "rms_residual_m")
        return cls(**{k: d[k] for k in keys if k in d})


# ---------------------------------------------------------------------------- camera / robot_base / slam
def base_pose_in_slam(T_wc, extrinsics: Extrinsics | None = None) -> Pose2D:
    """stella_vslam camera pose T_WC (16 numbers, camera -> SLAM world) -> robot_base pose in the `slam` plane.
    Reuses spatial.frames.camera_to_map with an UNSCALED Scale, so x/y are SLAM units (never metres)."""
    ex = extrinsics or Extrinsics()
    p, R = camera_to_map(pose16(T_wc), ex, Scale())
    return Pose2D(float(p[0]), float(p[1]), wrap(heading(R)), FRAME_SLAM)


def camera_point_to_base(p_c, extrinsics: Extrinsics | None = None) -> np.ndarray:
    """A 3D point in the camera frame -> robot_base frame (metric, extrinsics are ASSUMED unless calibrated)."""
    ex = extrinsics or Extrinsics()
    return ex.r_bc() @ np.asarray(p_c, float).reshape(3) + np.asarray(ex.t_bc_m, float)


def base_point_to_map(pose: Pose2D, p_b) -> tuple[float, float]:
    """A point in robot_base (x forward, y left; z ignored) -> map, given the robot pose in map."""
    if pose.frame != FRAME_MAP:
        raise ValueError("robot pose must be in the map frame")
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    bx, by = float(p_b[0]), float(p_b[1])
    return (pose.x + c * bx - s * by, pose.y + s * bx + c * by)


# ------------------------------------------------------------------------------------- drawing -> map
@dataclass
class DrawingFrame:
    """How a blueprint / dashboard drawing expresses coordinates.

    units       m | cm | mm | px   (px needs px_per_m)
    origin      bottom_left | top_left   (corner of the field the drawing origin sits on)
    y_axis      up | down
    The field size (width_m, height_m) is always in metres (needed to flip a top-left origin)."""

    units: str = "m"
    origin: str = "bottom_left"
    y_axis: str = "up"
    px_per_m: float | None = None
    width_m: float = 3.0
    height_m: float = 3.0

    _UNIT = {"m": 1.0, "cm": 0.01, "mm": 0.001}

    def __post_init__(self):
        if self.units not in (*self._UNIT, "px"):
            raise ValueError(f"unknown units {self.units!r}")
        if self.units == "px" and not (self.px_per_m and self.px_per_m > 0):
            raise ValueError("units 'px' needs px_per_m > 0")
        if self.origin not in ("bottom_left", "top_left"):
            raise ValueError(f"unknown origin {self.origin!r}")
        if self.y_axis not in ("up", "down"):
            raise ValueError(f"unknown y_axis {self.y_axis!r}")

    @property
    def m_per_unit(self) -> float:
        return 1.0 / self.px_per_m if self.units == "px" else self._UNIT[self.units]

    @property
    def flips_y(self) -> bool:
        # a drawing whose y grows downward mirrors the map: angles change sign
        return self.y_axis == "down"

    def length_to_m(self, v: float) -> float:
        return float(v) * self.m_per_unit

    def point_to_map(self, x: float, y: float) -> tuple[float, float]:
        mx, my = float(x) * self.m_per_unit, float(y) * self.m_per_unit
        if self.y_axis == "down":
            my = -my
        if self.origin == "top_left":
            my = self.height_m + my
        return (mx, my)

    def point_from_map(self, x: float, y: float) -> tuple[float, float]:
        my = y
        if self.origin == "top_left":
            my = my - self.height_m
        if self.y_axis == "down":
            my = -my
        return (x / self.m_per_unit, my / self.m_per_unit)

    def yaw_to_map(self, yaw: float) -> float:
        return wrap(-yaw if self.flips_y else yaw)

    def is_canonical(self) -> bool:
        return self.units == "m" and self.origin == "bottom_left" and self.y_axis == "up"

    @classmethod
    def from_dict(cls, d: dict | None, width_m: float, height_m: float) -> "DrawingFrame":
        d = d or {}
        return cls(units=d.get("units", "m"), origin=d.get("origin", "bottom_left"), y_axis=d.get("y_axis", "up"),
                   px_per_m=d.get("px_per_m"), width_m=width_m, height_m=height_m)


@dataclass
class FrameRegistry:
    """Documented frames + the per-robot slam->map alignments currently in use (for API answers / debugging)."""

    extrinsics: Extrinsics = field(default_factory=Extrinsics)

    def describe(self) -> dict:
        return {
            "map": dict(MAP_FRAME_DEF, note="blueprint field plane; same plane as contracts RobotPose"),
            "slam": "2D projection of the stella_vslam world (spatial/frames.py 'M'); arbitrary units per map epoch",
            "robot_base": "x forward, y left, z up (spatial/frames.py 'B')",
            "camera": "OpenCV x right, y down, z forward (spatial/frames.py 'C')",
            "camera_to_base": self.extrinsics.to_dict(),
            "slam_to_map": "Sim2 per robot and SLAM epoch; scale unknown unless a scale source exists",
        }

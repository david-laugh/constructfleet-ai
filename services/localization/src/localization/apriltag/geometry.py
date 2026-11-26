"""Frames and rigid transforms for AprilTag localization.

Notation: ``T_a_b`` is the pose of frame b expressed in frame a (4x4 homogeneous), so ``p_a = T_a_b @ p_b``.
Chaining: ``T_a_c = T_a_b @ T_b_c``. Inverse: ``T_b_a = inv(T_a_b)``.

Frames (all right-handed, metres, radians):

    map        Mission-map absolute frame = nav/frames.py MAP_FRAME_DEF (dashboard blueprint, A*, RobotPose):
               origin bottom-left corner of the field, x right, y "up" on the drawing, z = height above the floor.
               2D yaw: counter-clockwise from +x.
    slam       stella_vslam world projected to 2D (nav/frames.py FRAME_SLAM): arbitrary units, new frame per map
               epoch. Reached from map only through a Sim2 (nav/frames.Sim2 / apriltag/alignment.py).
    odom       Dead-reckoned frame (gyro yaw + commanded time x speed). Metres, but its scale is only nominal.
    base_link  Robot body: x forward, y left, z up (= nav FRAME_BASE = spatial/frames.py "B").
    camera     OpenCV camera: x right, y down, z forward (optical axis) (= spatial/frames.py "C").
    tag_<id>   Marker frame as used by OpenCV ``SOLVEPNP_IPPE_SQUARE``: origin at the tag centre, x to the right
               and y up as seen by a viewer standing in front of the printed tag, z out of the tag towards that
               viewer (= into the field for a wall tag). Corner order TL, TR, BR, BL.

Chain used for an absolute robot pose from one marker observation::

    T_cam_tag   = solvePnP(corners, tag size, K, dist)                  (camera <- tag)
    T_map_tag   = layout (measured position, height, facing, roll)      (map    <- tag)
    T_map_cam   = T_map_tag @ inv(T_cam_tag)                            (map    <- camera)
    T_base_cam  = mount (camera position + rotation in base_link)       (base   <- camera)
    T_map_base  = T_map_cam @ inv(T_base_cam)                           (map    <- base)
    (x, y, yaw) = T_map_base[0, 3], T_map_base[1, 3], atan2(R[1, 0], R[0, 0])

A wall tag whose outward normal points along map heading ``facing`` (radians, the direction a robot looking AT the
tag would have its back to) has, for roll 0 (printed upright):
    x_tag = (-sin(facing),  cos(facing), 0)     viewer's right
    y_tag = (0, 0, 1)                           up
    z_tag = ( cos(facing),  sin(facing), 0)     out of the wall, into the field
"""
from __future__ import annotations

import math

import numpy as np

from localization.nav.frames import wrap

# OpenCV aruco corner order (TL, TR, BR, BL) in the tag frame for a tag of side s: x right, y up, z out.
def tag_object_points(size_m: float) -> np.ndarray:
    s = size_m / 2.0
    return np.array([[-s, s, 0.0], [s, s, 0.0], [s, -s, 0.0], [-s, -s, 0.0]], np.float64)


def make_T(R: np.ndarray, t) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t, float).reshape(3)
    return T


def inv_T(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    return make_T(R.T, -R.T @ t)


def rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rot_x(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1.0, 0], [-s, 0, c]])


def wall_tag_rotation(facing_rad: float, roll_rad: float = 0.0) -> np.ndarray:
    """R_map_tag for a vertical wall tag (see module doc). ``roll`` = rotation of the print about its own normal
    (counter-clockwise as seen by the viewer); 0 = upright."""
    c, s = math.cos(facing_rad), math.sin(facing_rad)
    x = np.array([-s, c, 0.0])
    y = np.array([0.0, 0.0, 1.0])
    z = np.array([c, s, 0.0])
    R = np.column_stack([x, y, z])
    return R @ rot_z(roll_rad)


def rvec_tvec_to_T(rvec, tvec) -> np.ndarray:
    import cv2

    R, _ = cv2.Rodrigues(np.asarray(rvec, float).reshape(3, 1))
    return make_T(R, np.asarray(tvec, float).reshape(3))


def T_to_rvec_tvec(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    import cv2

    rvec, _ = cv2.Rodrigues(T[:3, :3])
    return rvec.reshape(3, 1), T[:3, 3].reshape(3, 1).copy()


def planar(T_map_x: np.ndarray) -> tuple[float, float, float]:
    """(x, y, yaw) of a frame whose x axis is "forward" (base_link)."""
    R = T_map_x[:3, :3]
    return float(T_map_x[0, 3]), float(T_map_x[1, 3]), wrap(math.atan2(R[1, 0], R[0, 0]))


def tilt_deg(T_map_base: np.ndarray) -> float:
    """Angle between the body z axis and the map vertical [deg] (0 = level robot)."""
    z = T_map_base[:3, 2]
    return math.degrees(math.acos(max(-1.0, min(1.0, float(z[2])))))


def se2_compose(a, b) -> tuple[float, float, float]:
    """a (+) b for 2D poses (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])


def se2_inv(a) -> tuple[float, float, float]:
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2])


def se2_between(a, b) -> tuple[float, float, float]:
    """Relative pose a^-1 (+) b (b expressed in a)."""
    return se2_compose(se2_inv(a), b)


def ang_diff(a: float, b: float) -> float:
    return abs(wrap(a - b))


__all__ = ["tag_object_points", "make_T", "inv_T", "rot_x", "rot_y", "rot_z", "wall_tag_rotation",
           "rvec_tvec_to_T", "T_to_rvec_tvec", "planar", "tilt_deg", "se2_compose", "se2_inv", "se2_between",
           "ang_diff", "wrap"]

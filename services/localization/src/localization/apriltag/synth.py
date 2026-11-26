"""SIMULATION ONLY: render camera images of wall tags from a known robot pose (tests, `apriltag simulate`).

Everything produced here is synthetic and labelled so. The layout returned by ``synthetic_layout`` copies the
PROPOSED positions into ``measured`` for the simulation - it must never be saved as the real layout.
"""
from __future__ import annotations

import copy
import math

import cv2
import numpy as np

from localization.apriltag.geometry import inv_T, make_T, rot_z, tag_object_points
from localization.apriltag.layout import MarkerLayout, propose
from localization.apriltag.rig import Mount, RobotRig
from localization.apriltag.tags import tag_bits
from localization.calibration.model import CameraModel

# the real mechdog-01 calibration (data/calibrations/mechdog-01.json, 2026-11-09) used as a realistic simulated lens
MECHDOG_K = [[551.017, 0.0, 160.0], [0.0, 555.185, 120.0], [0.0, 0.0, 1.0]]
MECHDOG_DIST = [-0.12186, 0.58824, 0.00472, -0.00607, 0.0]


def synthetic_camera(distortion: bool = True) -> CameraModel:
    return CameraModel(K=np.array(MECHDOG_K), dist=np.array(MECHDOG_DIST if distortion else [0.0] * 5),
                       image_size=(320, 240), source="synthetic", rms_reprojection_px=0.0,
                       note="SYNTHETIC copy of the mechdog-01 calibration")


def synthetic_rig(robot_id: str = "sim-01", cam_x: float = 0.12, cam_z: float = 0.10, pitch_deg: float = 0.0,
                  distortion: bool = True) -> RobotRig:
    mount = Mount(t_base_cam_m=[cam_x, 0.0, cam_z], pitch_deg=pitch_deg,
                  status={k: "measured" for k in ("x", "y", "z", "pitch", "yaw", "roll")}, note="SYNTHETIC")
    return RobotRig(robot_id, synthetic_camera(distortion), mount, None, ["SYNTHETIC rig"])


def synthetic_layout(width_m: float = 1.2, height_m: float = 1.8, size_m: float = 0.07, tag_z_m: float = 0.10,
                     overrides: dict | None = None) -> MarkerLayout:
    """Proposal positions used AS IF measured (simulation). overrides: id -> {"x_m":..., "facing_deg":...}."""
    lay = propose(width_m, height_m, "SYNTHETIC", size_m)
    for m in lay.markers:
        m.measured = {"x_m": m.proposed["x_m"], "y_m": m.proposed["y_m"], "z_m": tag_z_m}
        m.measured_size_m = size_m
        m.status = "measured"
        m.note = "SYNTHETIC: proposal copied as measured for simulation"
        for k, v in ((overrides or {}).get(m.id) or {}).items():
            if k in ("x_m", "y_m", "z_m"):
                m.measured[k] = v
            else:
                setattr(m, k, v)
    return lay


def base_T(x: float, y: float, yaw: float) -> np.ndarray:
    return make_T(rot_z(yaw), [x, y, 0.0])


class Renderer:
    def __init__(self, layout: MarkerLayout, rig: RobotRig, supersample: int = 3, background: int = 140,
                 seed: int = 0):
        self.layout, self.rig, self.ss, self.bg = layout, rig, supersample, background
        self.rng = np.random.default_rng(seed)
        cam = rig.camera
        w, h = cam.image_size
        self.w, self.h = w, h
        # distorted pixel -> undistorted pixel (same K): remap the ideal (pinhole) rendering through the lens
        uu, vv = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
        pts = np.stack([uu.ravel(), vv.ravel()], 1).reshape(-1, 1, 2)
        und = cv2.undistortPoints(pts, cam.K, cam.dist, P=cam.K).reshape(h, w, 2)
        self.map_x = (und[..., 0] * self.ss).astype(np.float32)
        self.map_y = (und[..., 1] * self.ss).astype(np.float32)
        self.tex = {}

    def _texture(self, mid: int, module_px: int = 24, quiet: int = 2) -> np.ndarray:
        if mid not in self.tex:
            core = np.where(np.kron(tag_bits(mid), np.ones((module_px, module_px), np.uint8)) > 0, 0, 255)
            q = quiet * module_px
            t = np.full((core.shape[0] + 2 * q, core.shape[1] + 2 * q), 255, np.uint8)
            t[q:-q, q:-q] = core
            self.tex[mid] = t
        return self.tex[mid]

    def render(self, T_map_base: np.ndarray, noise_px: float = 1.5, blur: float = 0.0,
               occlude: dict | None = None, extra_markers: list | None = None) -> np.ndarray:
        """Gray image seen by the rig's camera. occlude: marker id -> fraction of the tag (from the left, in the
        tag's own x) painted over. extra_markers: [(id, T_map_tag, size)] tags that are NOT in the layout."""
        ss = self.ss
        K = self.rig.camera.K.copy()
        K[:2] *= ss
        K[0, 2] += (ss - 1) / 2.0
        K[1, 2] += (ss - 1) / 2.0
        W, H = self.w * ss, self.h * ss
        img = np.full((H, W), self.bg, np.uint8)
        T_cam_map = inv_T(T_map_base @ self.rig.mount.T_base_cam())
        tags = [(m.id, m.T_map_tag(), m.size(True)[0]) for m in self.layout.markers
                if m.measured.get("x_m") is not None and m.status != "disabled"]
        tags += extra_markers or []
        for mid, T_map_tag, size in tags:
            T_cam_tag = T_cam_map @ T_map_tag
            to_cam = -T_cam_tag[:3, 3]
            if T_cam_tag[:3, 2] @ to_cam <= 0:
                continue  # seen from behind
            tex = self._texture(mid)
            quiet = 2.0 / 8.0 * size
            half = size / 2 + quiet
            obj = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]])
            pc = (T_cam_tag[:3, :3] @ obj.T).T + T_cam_tag[:3, 3]
            if (pc[:, 2] <= 0.02).any():
                continue
            uv = (K @ (pc / pc[:, 2:3]).T).T[:, :2].astype(np.float32)
            if (uv[:, 0].max() < 0 or uv[:, 1].max() < 0 or uv[:, 0].min() > W or uv[:, 1].min() > H):
                continue
            tw = tex.shape[1]
            src = np.array([[0, 0], [tw, 0], [tw, tw], [0, tw]], np.float32)
            Hm = cv2.getPerspectiveTransform(src, uv)
            warped = cv2.warpPerspective(tex, Hm, (W, H), flags=cv2.INTER_LINEAR, borderValue=0)
            mask = cv2.warpPerspective(np.full_like(tex, 255), Hm, (W, H), flags=cv2.INTER_LINEAR, borderValue=0)
            if occlude and mid in occlude:
                f = occlude[mid]
                cut = np.zeros_like(tex)
                cut[:, : int(tw * f)] = 255
                cm = cv2.warpPerspective(cut, Hm, (W, H), flags=cv2.INTER_LINEAR, borderValue=0)
                warped = np.where(cm > 127, 90, warped).astype(np.uint8)
            a = mask.astype(np.float32) / 255.0
            img = (img * (1 - a) + warped * a).astype(np.uint8)
        out = cv2.remap(img, self.map_x, self.map_y, cv2.INTER_LINEAR, borderValue=self.bg)
        out = cv2.resize(out, (self.w, self.h), interpolation=cv2.INTER_AREA) if out.shape[1] != self.w else out
        if blur > 0:
            out = cv2.GaussianBlur(out, (0, 0), blur)
        if noise_px > 0:
            out = np.clip(out + self.rng.normal(0, noise_px, out.shape), 0, 255).astype(np.uint8)
        return out


def corrupt_layout(layout: MarkerLayout, marker_id: int, dx: float = 0.0, dy: float = 0.0) -> MarkerLayout:
    """A copy with one marker registered at a WRONG position (Test F)."""
    lay = copy.deepcopy(layout)
    m = lay.get(marker_id)
    m.measured = {**m.measured, "x_m": m.measured["x_m"] + dx, "y_m": m.measured["y_m"] + dy}
    return lay


def view_pose_towards(x: float, y: float, tx: float, ty: float) -> tuple[float, float, float]:
    return x, y, math.atan2(ty - y, tx - x)


__all__ = ["synthetic_camera", "synthetic_rig", "synthetic_layout", "base_T", "Renderer", "corrupt_layout",
           "view_pose_towards", "MECHDOG_K", "MECHDOG_DIST"]

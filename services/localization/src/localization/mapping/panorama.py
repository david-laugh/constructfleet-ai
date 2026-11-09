"""Orientation-based cylindrical 360-degree panorama (Phase B).

Each frame is warped onto a unit cylinder around the camera centre and placed at the column given by
its ESTIMATED yaw (no additional image-to-image alignment). Pitch/roll and the small translation of the
walking robot are ignored, so seams/ghosting indicate where the rotation-only model breaks down.

Panorama column <-> bearing (CCW positive, 0 = scan start direction):
    col = W/2 - bearing * f        (left edge = +180 deg, centre = start direction, right edge = -180 deg)
"""

from __future__ import annotations

import math

import cv2
import numpy as np

from localization.calibration.model import CameraModel
from localization.common import wrap_pi


class CylindricalPanorama:
    def __init__(self, camera: CameraModel):
        self.camera = camera
        self.f = camera.fx
        w, h = camera.image_size
        self.W = int(round(2 * math.pi * self.f))
        self.H = h
        self.half = math.atan2(w / 2.0, self.f)  # half HFOV
        self.cw = int(2 * self.half * self.f)
        self._build_maps()
        self.reset()

    def reset(self) -> None:
        self.acc = np.zeros((self.H, self.W, 3), np.float32)
        self.wsum = np.zeros((self.H, self.W), np.float32)
        self.coverage = np.zeros(360, bool)  # 1-degree bins over bearing [-180, 180)
        self.frames_added = 0
        self.features: list[tuple[float, float]] = []  # (bearing_rad, row_px) of strong features

    def _build_maps(self) -> None:
        cols = np.arange(self.cw, dtype=np.float64)
        rows = np.arange(self.H, dtype=np.float64)
        theta = (cols - self.cw / 2.0) / self.f
        hgt = (rows - self.H / 2.0) / self.f
        T, Hh = np.meshgrid(theta, hgt)
        pts = np.stack([np.sin(T), Hh, np.cos(T)], axis=-1).reshape(-1, 1, 3)
        proj, _ = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), self.camera.K, self.camera.dist)
        proj = proj.reshape(self.H, self.cw, 2).astype(np.float32)
        self.map_x, self.map_y = proj[..., 0].copy(), proj[..., 1].copy()
        w, h = self.camera.image_size
        valid = (self.map_x >= 0) & (self.map_x <= w - 1) & (self.map_y >= 0) & (self.map_y <= h - 1)
        feather = np.clip(1.0 - np.abs(T) / self.half, 0.0, 1.0) ** 1.5
        self.weight = (valid * (0.05 + feather)).astype(np.float32)

    def col_of(self, bearing_rad: float) -> float:
        return (self.W / 2.0 - wrap_pi(bearing_rad) * self.f) % self.W

    def add(self, image: np.ndarray, yaw_rad: float, feature_pts: np.ndarray | None = None,
            bearings: np.ndarray | None = None) -> None:
        warped = cv2.remap(image, self.map_x, self.map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
        col0 = int(round(self.W / 2.0 - wrap_pi(yaw_rad) * self.f - self.cw / 2.0))
        cols = (col0 + np.arange(self.cw)) % self.W
        self.acc[:, cols] += warped.astype(np.float32) * self.weight[..., None]
        self.wsum[:, cols] += self.weight
        lo = math.degrees(yaw_rad - self.half)
        hi = math.degrees(yaw_rad + self.half)
        for d in range(int(math.floor(lo)), int(math.ceil(hi))):
            self.coverage[(d + 180) % 360] = True
        self.frames_added += 1
        if bearings is not None and len(bearings):
            # strongest features only (caller passes them sorted / subsampled)
            theta = np.arctan2(bearings[:, 0], bearings[:, 2])
            elev = bearings[:, 1] / np.hypot(bearings[:, 0], bearings[:, 2])
            for t, e in zip(theta, elev):
                self.features.append((yaw_rad - float(t), float(e * self.f + self.H / 2.0)))
            if len(self.features) > 6000:
                self.features = self.features[-6000:]

    @property
    def coverage_percent(self) -> float:
        return float(self.coverage.mean() * 100.0)

    def coverage_segments(self) -> list[list[int]]:
        """Observed bearing intervals in degrees, e.g. [[-180, -30], [10, 90]]."""
        segs, start = [], None
        for i, c in enumerate(list(self.coverage) + [False]):
            if c and start is None:
                start = i
            elif not c and start is not None:
                segs.append([start - 180, i - 180])
                start = None
        return segs

    def render(self, current_yaw: float | None = None, draw_features: bool = True,
               max_width: int | None = None) -> np.ndarray:
        img = np.zeros((self.H, self.W, 3), np.uint8)
        m = self.wsum > 1e-6
        img[m] = np.clip(self.acc[m] / self.wsum[m][:, None], 0, 255).astype(np.uint8)
        # unobserved columns: hatched dark overlay
        unobs = ~m.any(axis=0)
        if unobs.any():
            hatch = np.full((self.H, self.W, 3), 40, np.uint8)
            yy, xx = np.mgrid[0:self.H, 0:self.W]
            hatch[((xx + yy) // 6) % 2 == 0] = 60
            img[:, unobs] = hatch[:, unobs]
        if draw_features:
            for b, r in self.features[-3000:]:
                c = int(self.col_of(b))
                if 0 <= r < self.H:
                    cv2.circle(img, (c, int(r)), 1, (0, 255, 120), -1)
        # bearing grid (every 30 deg)
        for deg in range(-180, 180, 30):
            c = int(self.col_of(math.radians(deg)))
            cv2.line(img, (c, 0), (c, 8), (255, 255, 255), 1)
            cv2.putText(img, f"{deg:+d}", (c + 2, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1,
                        cv2.LINE_AA)
        c0 = int(self.col_of(0.0))
        cv2.line(img, (c0, 0), (c0, self.H - 1), (0, 200, 255), 1)
        cv2.putText(img, "START", (c0 + 3, self.H - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 200, 255), 1, cv2.LINE_AA)
        if current_yaw is not None:
            cc = int(self.col_of(current_yaw))
            cv2.line(img, (cc, 0), (cc, self.H - 1), (60, 60, 255), 2)
        if max_width and self.W > max_width:
            s = max_width / self.W
            img = cv2.resize(img, (max_width, int(self.H * s)), interpolation=cv2.INTER_AREA)
        return img

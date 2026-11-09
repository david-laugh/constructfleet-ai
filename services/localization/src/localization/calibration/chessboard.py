"""Chessboard intrinsic calibration (OpenCV).

Usage is via CLI: `python -m localization calibrate --source live|<recording> --cols 9 --rows 6 --square-m 0.025`
`cols`/`rows` are the number of INNER corners.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np

from localization.calibration.model import CameraModel


@dataclass
class ChessboardCalibrator:
    cols: int
    rows: int
    square_m: float
    min_views: int = 12
    min_motion_px: float = 15.0  # a new view must differ from the last accepted one
    image_size: tuple[int, int] | None = None
    obj_points: list = field(default_factory=list)
    img_points: list = field(default_factory=list)

    def __post_init__(self):
        objp = np.zeros((self.rows * self.cols, 3), np.float32)
        objp[:, :2] = np.mgrid[0:self.cols, 0:self.rows].T.reshape(-1, 2) * self.square_m
        self._objp = objp

    def detect(self, image: np.ndarray) -> np.ndarray | None:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        ok, corners = cv2.findChessboardCorners(
            gray, (self.cols, self.rows),
            cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK)
        if not ok:
            return None
        crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3)
        refined = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), crit)
        return np.asarray(refined, np.float32).reshape(-1, 1, 2)  # shape differs between OpenCV versions

    def add(self, image: np.ndarray) -> bool:
        """Detect and keep the view if it is sufficiently different from the previous one."""
        corners = self.detect(image)
        if corners is None:
            return False
        h, w = image.shape[:2]
        if self.image_size is None:
            self.image_size = (w, h)
        elif self.image_size != (w, h):
            raise ValueError("all calibration images must have the same size")
        if self.img_points:
            motion = float(np.mean(np.linalg.norm(self.img_points[-1] - corners, axis=2)))
            if motion < self.min_motion_px:
                return False
        self.obj_points.append(self._objp.copy())
        self.img_points.append(corners)
        return True

    @property
    def views(self) -> int:
        return len(self.img_points)

    def calibrate(self) -> CameraModel:
        if self.views < self.min_views:
            raise RuntimeError(f"need at least {self.min_views} views, have {self.views}")
        rms, K, dist, _, _ = cv2.calibrateCamera(self.obj_points, self.img_points, self.image_size, None, None)
        return CameraModel(K=K, dist=dist.ravel(), image_size=self.image_size, source="calibrated",
                           rms_reprojection_px=float(rms),
                           note=f"chessboard {self.cols}x{self.rows} inner corners, square {self.square_m} m, "
                                f"{self.views} views")

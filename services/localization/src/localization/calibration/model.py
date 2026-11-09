"""Pinhole camera model.

`source` tells how trustworthy the intrinsics are:
- calibrated  : from a chessboard calibration of this camera (CameraCalibration file)
- synthetic   : exact intrinsics of a synthetic (simulation) recording
- assumed     : NOT measured. fx = fy derived from an assumed horizontal FOV. Yaw estimates are
                usable for relative visualisation only and metric ranging is disabled.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from localization.common import read_json, utc_iso, wall_time, write_json

CALIBRATION_FORMAT = "dogistics-camera-calibration.v1"


@dataclass
class CameraModel:
    K: np.ndarray
    dist: np.ndarray
    image_size: tuple[int, int]  # (width, height)
    source: str  # calibrated | synthetic | assumed
    rms_reprojection_px: float | None = None
    mount: dict = field(default_factory=dict)  # camera_mount_parameters (height_m, pitch_rad ...) if measured
    note: str | None = None

    @property
    def fx(self) -> float:
        return float(self.K[0, 0])

    @property
    def fy(self) -> float:
        return float(self.K[1, 1])

    @property
    def cx(self) -> float:
        return float(self.K[0, 2])

    @property
    def cy(self) -> float:
        return float(self.K[1, 2])

    @property
    def hfov_rad(self) -> float:
        return 2.0 * math.atan2(self.image_size[0] / 2.0, self.fx)

    @property
    def is_metric(self) -> bool:
        """True if intrinsics are measured (or exact synthetic ones) -> metric PnP ranging allowed."""
        return self.source in ("calibrated", "synthetic")

    @classmethod
    def assumed(cls, width: int, height: int, hfov_deg: float) -> "CameraModel":
        f = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
        K = np.array([[f, 0, width / 2.0], [0, f, height / 2.0], [0, 0, 1.0]])
        return cls(K=K, dist=np.zeros(5), image_size=(width, height), source="assumed",
                   note=f"assumed HFOV {hfov_deg:.1f} deg (not calibrated)")

    def scaled_to(self, width: int, height: int) -> "CameraModel":
        """Rescale intrinsics if the stream resolution differs from the calibration resolution."""
        w0, h0 = self.image_size
        if (w0, h0) == (width, height):
            return self
        sx, sy = width / w0, height / h0
        K = self.K.copy()
        K[0, :] *= sx
        K[1, :] *= sy
        return CameraModel(K=K, dist=self.dist.copy(), image_size=(width, height), source=self.source,
                           rms_reprojection_px=self.rms_reprojection_px, mount=dict(self.mount),
                           note=(self.note or "") + f" (rescaled from {w0}x{h0})")

    def to_dict(self) -> dict:
        return {
            "format": CALIBRATION_FORMAT,
            "camera_matrix": self.K.tolist(),
            "distortion_coefficients": self.dist.ravel().tolist(),
            "image_size": list(self.image_size),
            "source": self.source,
            "rms_reprojection_px": self.rms_reprojection_px,
            "camera_mount_parameters": self.mount or None,
            "hfov_deg": math.degrees(self.hfov_rad),
            "note": self.note,
        }

    def summary(self) -> dict:
        return {
            "source": self.source,
            "fx": round(self.fx, 2), "fy": round(self.fy, 2), "cx": round(self.cx, 2), "cy": round(self.cy, 2),
            "image_size": list(self.image_size),
            "hfov_deg": round(math.degrees(self.hfov_rad), 2),
            "rms_reprojection_px": self.rms_reprojection_px,
            "metric_ranging_allowed": self.is_metric,
            "note": self.note,
        }

    def save(self, path: Path, extra: dict | None = None) -> None:
        d = self.to_dict()
        d["created_utc"] = utc_iso(wall_time())
        if extra:
            d.update(extra)
        write_json(Path(path), d)

    @classmethod
    def load(cls, path: Path) -> "CameraModel":
        d = read_json(Path(path))
        if d.get("format") != CALIBRATION_FORMAT:
            raise ValueError(f"{path}: unknown calibration format {d.get('format')!r}")
        return cls.from_dict(d)

    @classmethod
    def from_dict(cls, d: dict) -> "CameraModel":
        return cls(
            K=np.array(d["camera_matrix"], dtype=float),
            dist=np.array(d.get("distortion_coefficients") or [0, 0, 0, 0, 0], dtype=float),
            image_size=tuple(d["image_size"]),
            source=d.get("source", "calibrated"),
            rms_reprojection_px=d.get("rms_reprojection_px"),
            mount=d.get("camera_mount_parameters") or {},
            note=d.get("note"),
        )

"""Runtime settings, read from environment variables (see services/localization/.env.example)."""

from __future__ import annotations

import os
from dataclasses import dataclass, field
from pathlib import Path
from urllib.parse import urlparse

SERVICE_ROOT = Path(__file__).resolve().parents[2]  # services/localization  (container: /app)


def _env(name: str, default: str | None = None) -> str | None:
    v = os.environ.get(name)
    return v if v not in (None, "") else default


def _float_or_none(v: str | None) -> float | None:
    return float(v) if v not in (None, "") else None


@dataclass
class Settings:
    robot_id: str = "mechdog-01"
    camera_url: str = "http://192.168.5.1:81/stream"
    camera_backend: str = "mjpeg"  # mjpeg (requests parser) | opencv (cv2.VideoCapture/FFMPEG)
    host: str = "127.0.0.1"
    port: int = 8090
    autostart: str = "none"  # none | live | replay:<recording name>
    data_dir: Path = field(default_factory=lambda: SERVICE_ROOT / "data")
    calibration_file: Path | None = None
    assumed_hfov_deg: float = 60.0
    orb_features: int = 1000
    aruco_dict: str = "DICT_4X4_50"
    aruco_marker_size_m: float | None = None
    map_id: str = "map-001"
    robot_serial_port: str | None = None  # e.g. COM8 (host run only). None -> robot control disabled

    @property
    def camera_status_url(self) -> str | None:
        """Read-only `/status` endpoint of the ESP32 CameraWebServer (port 80 of the stream host)."""
        p = urlparse(self.camera_url)
        if p.scheme not in ("http", "https") or not p.hostname:
            return None
        return f"{p.scheme}://{p.hostname}/status"

    @property
    def recordings_dir(self) -> Path:
        return self.data_dir / "recordings"

    @property
    def calibrations_dir(self) -> Path:
        return self.data_dir / "calibrations"

    @property
    def outputs_dir(self) -> Path:
        return self.data_dir / "outputs"

    @property
    def scans_dir(self) -> Path:
        return self.outputs_dir / "scans"

    def resolved_calibration_file(self) -> Path | None:
        if self.calibration_file is not None:
            return self.calibration_file
        default = self.calibrations_dir / f"{self.robot_id}.json"
        return default if default.is_file() else None

    @classmethod
    def from_env(cls) -> "Settings":
        s = cls()
        s.robot_id = _env("LOC_ROBOT_ID", s.robot_id)
        s.camera_url = _env("LOC_CAMERA_URL", s.camera_url)
        s.camera_backend = _env("LOC_CAMERA_BACKEND", s.camera_backend)
        s.host = _env("LOC_HOST", s.host)
        s.port = int(_env("LOC_PORT", str(s.port)))
        s.autostart = _env("LOC_AUTOSTART", s.autostart)
        data_dir = _env("LOC_DATA_DIR")
        if data_dir:
            s.data_dir = Path(data_dir)
        calib = _env("LOC_CALIBRATION_FILE")
        s.calibration_file = Path(calib) if calib else None
        s.assumed_hfov_deg = float(_env("LOC_ASSUMED_HFOV_DEG", str(s.assumed_hfov_deg)))
        s.orb_features = int(_env("LOC_ORB_FEATURES", str(s.orb_features)))
        s.aruco_dict = _env("LOC_ARUCO_DICT", s.aruco_dict)
        s.aruco_marker_size_m = _float_or_none(_env("LOC_ARUCO_MARKER_SIZE_M"))
        s.map_id = _env("DOGISTICS_MAP_ID", s.map_id)
        s.robot_serial_port = _env("LOC_ROBOT_SERIAL_PORT")
        return s

    def ensure_dirs(self) -> None:
        for d in (self.recordings_dir, self.calibrations_dir, self.scans_dir):
            d.mkdir(parents=True, exist_ok=True)

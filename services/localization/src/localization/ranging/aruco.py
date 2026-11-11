"""ArUco marker based bearing / range observations (Method A).

- bearing  : always available once the marker is detected (needs only the yaw estimate + intrinsics).
- distance : only with MEASURED intrinsics (chessboard calibration) AND a configured physical marker size.
             Otherwise `distance_m = None` and `distance_source = "bearing_only"`. No distance is invented.

Bearing convention: CCW positive, 0 = scan start direction (same as yaw).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from localization.calibration.model import CameraModel
from localization.common import wrap_pi


@dataclass
class MarkerObservation:
    marker_id: int
    corners_px: np.ndarray  # (4,2)
    camera_bearing_rad: float  # relative to the optical axis (CCW positive = left of centre)
    bearing_rad: float | None  # camera_bearing + yaw (scan frame); None if yaw unknown
    distance_m: float | None  # euclidean camera->marker centre
    horizontal_range_m: float | None  # range projected on the horizontal plane
    distance_source: str  # aruco_pnp | bearing_only
    distance_unavailable_reason: str | None
    reprojection_error_px: float | None
    side_px: float
    confidence: float


class ArucoRanger:
    def __init__(self, camera: CameraModel, dict_name: str = "DICT_4X4_50", marker_size_m: float | None = None):
        self.camera = camera
        self.dict_name = dict_name
        self.marker_size_m = marker_size_m
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(dictionary, params)

    @property
    def metric_enabled(self) -> bool:
        return self.camera.is_metric and self.marker_size_m is not None

    def unavailable_reason(self) -> str | None:
        if not self.camera.is_metric:
            return "camera_not_calibrated"
        if self.marker_size_m is None:
            return "marker_size_unknown"
        return None

    def detect(self, image: np.ndarray, yaw_rad: float | None) -> list[MarkerObservation]:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        corners, ids, _ = self.detector.detectMarkers(gray)
        out: list[MarkerObservation] = []
        if ids is None:
            return out
        for c, mid in zip(corners, ids.ravel()):
            pts = c.reshape(4, 2).astype(np.float64)
            side = float(np.mean(np.linalg.norm(pts - np.roll(pts, 1, axis=0), axis=1)))
            center = pts.mean(axis=0).reshape(1, 1, 2)
            nx, _ = cv2.undistortPoints(center, self.camera.K, self.camera.dist).reshape(2)
            cam_bearing = -math.atan(nx)  # right of centre -> negative (CW)
            bearing = wrap_pi(yaw_rad + cam_bearing) if yaw_rad is not None else None
            dist = hr = err = None
            source, reason = "bearing_only", self.unavailable_reason()
            conf = 0.5 * min(1.0, side / 30.0)  # bearing confidence: grows with marker size in pixels
            if self.metric_enabled:
                s = self.marker_size_m / 2.0
                obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float64)
                ok, rvec, tvec = cv2.solvePnP(obj, pts, self.camera.K, self.camera.dist,
                                              flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if ok:
                    proj, _ = cv2.projectPoints(obj, rvec, tvec, self.camera.K, self.camera.dist)
                    err = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - pts) ** 2, axis=1))))
                    t = tvec.ravel()
                    dist = float(np.linalg.norm(t))
                    hr = float(math.hypot(t[0], t[2]))
                    source, reason = "aruco_pnp", None
                    # small markers / high reprojection error -> low confidence
                    conf = float(min(1.0, side / 40.0) * math.exp(-err / 1.5))
            out.append(MarkerObservation(int(mid), pts.astype(np.float32), cam_bearing, bearing, dist, hr,
                                         source, reason, err, side, round(conf, 3)))
        return out


REVISIT_GAP_FRAMES = 16  # ~2 s at 8 fps


@dataclass
class LandmarkTrack:
    landmark_id: str
    marker_id: int
    bearings: list[float] = field(default_factory=list)
    distances: list[float] = field(default_factory=list)
    confidences: list[float] = field(default_factory=list)
    last_seen_seq: int = 0
    visits: int = 0  # separate sightings (gap > REVISIT_GAP_FRAMES): >= 2 means re-observed later
    ground_truth_distance_m: float | None = None  # entered by the operator (tape measure)

    def add(self, obs: MarkerObservation, seq: int) -> None:
        if obs.bearing_rad is not None:
            self.bearings.append(obs.bearing_rad)
        if obs.distance_m is not None:
            self.distances.append(obs.distance_m)
        self.confidences.append(obs.confidence)
        if self.visits == 0 or seq - self.last_seen_seq > REVISIT_GAP_FRAMES:
            self.visits += 1
        self.last_seen_seq = seq

    def summary(self) -> dict:
        b = None
        if self.bearings:
            b = math.atan2(np.mean(np.sin(self.bearings)), np.mean(np.cos(self.bearings)))
        d = float(np.median(self.distances)) if self.distances else None
        d_std = float(np.std(self.distances)) if len(self.distances) > 1 else None
        err = (d - self.ground_truth_distance_m) if (d is not None and self.ground_truth_distance_m) else None
        return {
            "landmark_id": self.landmark_id,
            "marker_id": self.marker_id,
            "observations": len(self.confidences),
            "visits": self.visits,
            # spread of the bearing over all sightings: large when the yaw drifted between visits (or two
            # physical markers share an id - ids are assumed unique)
            "bearing_spread_deg": (math.degrees(float(np.ptp(np.unwrap(self.bearings))))
                                   if len(self.bearings) > 1 else None),
            "bearing_rad": b,
            "bearing_deg": math.degrees(b) if b is not None else None,
            "distance_m": d,
            "distance_std_m": d_std,
            "distance_source": "aruco_pnp" if d is not None else "bearing_only",
            "confidence": float(np.mean(self.confidences)) if self.confidences else None,
            "ground_truth_distance_m": self.ground_truth_distance_m,
            "distance_error_m": err,
            "last_seen_seq": self.last_seen_seq,
        }


class LandmarkMap:
    def __init__(self):
        self.tracks: dict[int, LandmarkTrack] = {}

    def add(self, observations: list[MarkerObservation], seq: int) -> None:
        for o in observations:
            t = self.tracks.get(o.marker_id)
            if t is None:
                t = self.tracks[o.marker_id] = LandmarkTrack(f"aruco-{o.marker_id}", o.marker_id)
            t.add(o, seq)

    def set_ground_truth(self, marker_id: int, distance_m: float | None) -> None:
        t = self.tracks.get(marker_id)
        if t is None:
            raise KeyError(marker_id)
        t.ground_truth_distance_m = distance_m

    def summaries(self) -> list[dict]:
        return [t.summary() for t in sorted(self.tracks.values(), key=lambda t: t.marker_id)]

    def clear(self) -> None:
        self.tracks.clear()

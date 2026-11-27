"""tag36h11 detection on robot camera frames (reuses the existing frame pipeline: any BGR / gray / JPEG image).

Only real detections are returned: nothing is interpolated, predicted or generated. IDs that are not in the layout
are reported separately (``unregistered``) and never used for pose.
"""
from __future__ import annotations

import time
from dataclasses import asdict, dataclass, field

import cv2
import numpy as np

from localization.apriltag import FAMILY
from localization.apriltag.tags import dictionary


@dataclass
class TagDetection:
    marker_id: int
    corners: np.ndarray  # (4, 2) px, order TL, TR, BR, BL of the black square as printed
    registered: bool
    side_px: float
    min_edge_px: float
    edge_ratio: float     # longest / shortest edge (perspective + irregularity)
    border_margin_px: float
    quality: float        # heuristic 0..1 (not a probability)
    flags: list = field(default_factory=list)

    def to_dict(self) -> dict:
        d = asdict(self)
        d["corners"] = np.round(self.corners, 2).tolist()
        d["family"] = FAMILY
        return d


@dataclass
class FrameDetections:
    robot_id: str
    frame_id: str
    seq: int
    stamp: float           # PC receive time of the frame [s since epoch] (the ESP32 camera has no capture time)
    width: int
    height: int
    detections: list       # registered TagDetection
    unregistered: list     # TagDetection whose id is not in the layout
    rejected_candidates: int
    detect_ms: float
    timestamp_basis: str = "pc_receive"

    @property
    def ids(self) -> list[int]:
        return [d.marker_id for d in self.detections]

    def to_dict(self) -> dict:
        return {"robot_id": self.robot_id, "frame_id": self.frame_id, "seq": self.seq, "stamp": self.stamp,
                "width": self.width, "height": self.height, "detections": [d.to_dict() for d in self.detections],
                "unregistered": [d.marker_id for d in self.unregistered],
                "rejected_candidates": self.rejected_candidates, "detect_ms": round(self.detect_ms, 2),
                "timestamp_basis": self.timestamp_basis}


def decode(image) -> np.ndarray:
    """JPEG bytes / BGR / gray -> gray uint8."""
    if isinstance(image, (bytes, bytearray, memoryview)):
        img = cv2.imdecode(np.frombuffer(bytes(image), np.uint8), cv2.IMREAD_GRAYSCALE)
        if img is None:
            raise ValueError("cannot decode JPEG")
        return img
    img = np.asarray(image)
    return img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


class TagDetector:
    def __init__(self, registered_ids=None, min_side_px: float = 10.0, border_margin_px: float = 2.0,
                 refine: str = "apriltag"):
        self.registered = None if registered_ids is None else {int(i) for i in registered_ids}
        self.min_side_px = min_side_px
        self.border_margin_px = border_margin_px
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = {"apriltag": cv2.aruco.CORNER_REFINE_APRILTAG,
                                    "subpix": cv2.aruco.CORNER_REFINE_SUBPIX,
                                    "none": cv2.aruco.CORNER_REFINE_NONE}[refine]
        # small images (320 x 240): allow small markers; the pose stage applies its own minimum size
        p.minMarkerPerimeterRate = 0.02
        self.detector = cv2.aruco.ArucoDetector(dictionary(), p)

    def detect(self, image, robot_id: str = "robot", seq: int = 0, stamp: float | None = None) -> FrameDetections:
        t0 = time.perf_counter()
        gray = decode(image)
        h, w = gray.shape[:2]
        corners, ids, rejected = self.detector.detectMarkers(gray)
        reg, unreg = [], []
        if ids is not None:
            for c, mid in zip(corners, ids.ravel()):
                d = self._describe(int(mid), c.reshape(4, 2).astype(np.float64), w, h)
                d.registered = self.registered is None or d.marker_id in self.registered
                (reg if d.registered else unreg).append(d)
        reg.sort(key=lambda d: d.marker_id)
        return FrameDetections(robot_id, f"{robot_id}-frame-{int(seq):06d}", int(seq),
                               time.time() if stamp is None else float(stamp), w, h, reg, unreg,
                               0 if rejected is None else len(rejected), (time.perf_counter() - t0) * 1000)

    def _describe(self, mid: int, pts: np.ndarray, w: int, h: int) -> TagDetection:
        edges = np.linalg.norm(pts - np.roll(pts, 1, axis=0), axis=1)
        side = float(edges.mean())
        ratio = float(edges.max() / max(edges.min(), 1e-6))
        margin = float(min(pts[:, 0].min(), pts[:, 1].min(), w - 1 - pts[:, 0].max(), h - 1 - pts[:, 1].max()))
        flags = []
        if side < self.min_side_px:
            flags.append("small")
        if margin < self.border_margin_px:
            flags.append("near_image_border")  # may be truncated / partly occluded by the frame edge
        if ratio > 2.5:
            flags.append("strong_perspective")
        cross = []
        for i in range(4):
            a, b = pts[(i + 1) % 4] - pts[i], pts[(i + 2) % 4] - pts[(i + 1) % 4]
            cross.append(float(a[0] * b[1] - a[1] * b[0]))
        if not (all(c > 0 for c in cross) or all(c < 0 for c in cross)):
            flags.append("not_convex")
        q = min(1.0, side / 40.0) * min(1.0, 2.0 / ratio) * (0.5 if "near_image_border" in flags else 1.0)
        if "not_convex" in flags:
            q = 0.0
        return TagDetection(mid, pts, True, side, float(edges.min()), ratio, margin, round(q, 3), flags)


__all__ = ["TagDetection", "FrameDetections", "TagDetector", "decode"]

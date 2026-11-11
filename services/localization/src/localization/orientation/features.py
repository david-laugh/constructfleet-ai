"""ORB feature detection / matching tuned for the 320x240 MechDog stream."""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Features:
    pts: np.ndarray  # (N, 2) float32 pixel coordinates
    des: np.ndarray | None  # (N, 32) uint8 ORB descriptors
    responses: np.ndarray  # (N,)

    def __len__(self) -> int:
        return int(self.pts.shape[0])


class FeatureExtractor:
    def __init__(self, nfeatures: int = 1000, fast_threshold: int = 12, use_clahe: bool = True):
        self.orb = cv2.ORB_create(nfeatures=nfeatures, scaleFactor=1.2, nlevels=6, edgeThreshold=15,
                                  patchSize=15, fastThreshold=fast_threshold)
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(4, 4)) if use_clahe else None

    def gray(self, image: np.ndarray) -> np.ndarray:
        g = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        return self.clahe.apply(g) if self.clahe is not None else g

    def detect(self, gray: np.ndarray) -> Features:
        kps, des = self.orb.detectAndCompute(gray, None)
        if not kps:
            return Features(np.zeros((0, 2), np.float32), None, np.zeros(0, np.float32))
        pts = np.array([k.pt for k in kps], np.float32)
        resp = np.array([k.response for k in kps], np.float32)
        return Features(pts, des, resp)


class FeatureMatcher:
    def __init__(self, ratio: float = 0.8):
        self.ratio = ratio
        self.bf = cv2.BFMatcher(cv2.NORM_HAMMING)

    def match(self, a: Features, b: Features) -> np.ndarray:
        """Returns (M, 2) int index pairs (ia, ib), ratio test + mutual-uniqueness on b."""
        if a.des is None or b.des is None or len(a) < 2 or len(b) < 2:
            return np.zeros((0, 2), np.int32)
        knn = self.bf.knnMatch(a.des, b.des, k=2)
        pairs = {}
        for m in knn:
            if len(m) < 2:
                continue
            best, second = m
            if best.distance < self.ratio * second.distance:
                prev = pairs.get(best.trainIdx)
                if prev is None or best.distance < prev[1]:
                    pairs[best.trainIdx] = (best.queryIdx, best.distance)
        if not pairs:
            return np.zeros((0, 2), np.int32)
        return np.array([(qa, tb) for tb, (qa, _) in pairs.items()], np.int32)

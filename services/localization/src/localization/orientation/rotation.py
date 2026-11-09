"""Rotation-only orientation estimation (Phase A).

Model: the camera only rotates (in-place yaw scan). For a pure rotation, unit bearing vectors of the
same scene point in two frames satisfy b = R a, independent of scene depth. R is estimated with a
2-point RANSAC + Kabsch (SVD) on bearing vectors, yaw is extracted about the camera vertical axis.

Conventions
- camera frame: x right, y down, z forward (OpenCV)
- yaw: rotation about the vertical axis, CCW seen from above = positive (turning left), matching the
  contract convention (heading CCW positive). b = R_y(yaw) a  ->  yaw = atan2(R[0,2], R[2,2]).
- yaw is relative to the first keyframe of the session (scan start direction = 0). It is NOT a heading
  in the shared map frame.

This is NOT Visual Odometry: translation is not estimated. Translation (walking sway) shows up as a larger
residual of the rotation model and lower inlier ratio.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

from localization.calibration.model import CameraModel
from localization.common import TWO_PI, wrap_pi
from localization.orientation.features import FeatureExtractor, FeatureMatcher, Features


def kabsch(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Rotation R minimising sum ||b_i - R a_i||^2 (a, b: (N,3))."""
    H = a.T @ b
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T)) or 1.0
    return Vt.T @ np.diag([1.0, 1.0, d]) @ U.T


def yaw_of(R: np.ndarray) -> float:
    return math.atan2(R[0, 2], R[2, 2])


def rot_y(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rotation_angle(R: np.ndarray) -> float:
    return math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0)))


@dataclass
class RotationFit:
    R: np.ndarray
    yaw: float
    inliers: np.ndarray  # bool mask over the matches
    n_inliers: int
    residual_rms_rad: float
    off_axis_rad: float  # rotation not explained by yaw (pitch/roll: shake, tilt)


def estimate_rotation(a: np.ndarray, b: np.ndarray, thr_rad: float, iters: int = 200,
                      rng: np.random.Generator | None = None) -> RotationFit | None:
    """a, b: (N,3) unit bearing vectors of matched features (keyframe, current)."""
    n = a.shape[0]
    if n < 5:
        return None
    rng = rng or np.random.default_rng(0)
    cos_thr = math.cos(thr_rad)
    best_mask, best_cnt = None, 0
    for _ in range(iters):
        i, j = rng.choice(n, 2, replace=False)
        if abs(float(a[i] @ a[j])) > 0.99995:  # (nearly) identical bearings -> degenerate
            continue
        R = kabsch(a[[i, j]], b[[i, j]])
        cosang = np.einsum("ij,ij->i", (R @ a.T).T, b)
        mask = cosang > cos_thr
        cnt = int(mask.sum())
        if cnt > best_cnt:
            best_cnt, best_mask = cnt, mask
            if cnt > 0.9 * n:
                break
    if best_mask is None or best_cnt < 5:
        return None
    # refine on inliers (twice: re-select inliers with refined model)
    mask = best_mask
    for _ in range(2):
        R = kabsch(a[mask], b[mask])
        cosang = np.einsum("ij,ij->i", (R @ a.T).T, b)
        new_mask = cosang > cos_thr
        if new_mask.sum() < 5:
            break
        mask = new_mask
    R = kabsch(a[mask], b[mask])
    ang = np.arccos(np.clip(np.einsum("ij,ij->i", (R @ a[mask].T).T, b[mask]), -1.0, 1.0))
    yaw = yaw_of(R)
    return RotationFit(R=R, yaw=yaw, inliers=mask, n_inliers=int(mask.sum()),
                       residual_rms_rad=float(np.sqrt(np.mean(ang ** 2))),
                       off_axis_rad=rotation_angle(rot_y(yaw).T @ R))


@dataclass
class Keyframe:
    kf_id: int
    frame_seq: int
    yaw: float  # unwrapped yaw at the keyframe (relative to session start)
    feats: Features
    bearings: np.ndarray  # (N,3)
    image_small: np.ndarray | None = None  # BGR copy (for the panorama), set by the engine


@dataclass
class OrientationResult:
    frame_seq: int
    yaw_rad: float | None  # unwrapped (cumulative) yaw since scan start; None while lost
    yaw_wrapped_rad: float | None
    rel_yaw_rad: float | None  # yaw change since the previous successfully tracked frame
    tracking_status: str  # initializing | tracking | degraded | lost | relocalizing
    confidence: float | None
    n_keypoints: int
    n_matches: int
    n_inliers: int
    inlier_ratio: float | None
    residual_px: float | None
    off_axis_deg: float | None
    keyframe_id: int | None
    keyframe_created: bool = False
    relocalized: bool = False
    timings_ms: dict = field(default_factory=dict)
    flow: tuple[np.ndarray, np.ndarray] | None = None  # (kf pts, cur pts) of inliers, for drawing
    loop_closure: dict | None = None
    gt_yaw_rad: float | None = None
    motion: str | None = None  # stepwise estimator only: still | moving (moving frames are not estimated)
    motion_diff: float | None = None
    method: str | None = None  # stepwise estimator only: init | orb | orb+pc | pc | reloc


@dataclass
class RotationParams:
    ransac_thr_px: float = 2.5
    min_init_keypoints: int = 40
    tracking_min_inliers: int = 40
    tracking_min_ratio: float = 0.35
    degraded_min_inliers: int = 15
    keyframe_yaw_step_deg: float = 6.0
    keyframe_min_inliers: int = 80
    reloc_min_inliers: int = 25
    loop_check_after_deg: float = 300.0
    max_keyframes: int = 400


class RotationEstimator:
    def __init__(self, camera: CameraModel, extractor: FeatureExtractor | None = None,
                 matcher: FeatureMatcher | None = None, params: RotationParams | None = None):
        self.camera = camera
        self.extractor = extractor or FeatureExtractor()
        self.matcher = matcher or FeatureMatcher()
        self.p = params or RotationParams()
        self.rng = np.random.default_rng(1234)
        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self) -> None:
        self.keyframes: list[Keyframe] = []
        self.kf: Keyframe | None = None
        self.last_yaw: float | None = None
        self.lost = False
        self.loop_closure: dict | None = None
        self._next_kf_id = 0

    def mark_gap(self) -> None:
        """Stream discontinuity (reconnect): rotation during the gap is unknown -> relocalize."""
        if self.keyframes:
            self.lost = True

    def set_camera(self, camera: CameraModel) -> None:
        self.camera = camera
        self.reset()

    # ---------------------------------------------------------------- helpers
    def bearings(self, pts: np.ndarray) -> np.ndarray:
        if len(pts) == 0:
            return np.zeros((0, 3))
        und = cv2.undistortPoints(pts.reshape(-1, 1, 2).astype(np.float64), self.camera.K, self.camera.dist)
        xy = und.reshape(-1, 2)
        v = np.column_stack([xy, np.ones(len(xy))])
        return v / np.linalg.norm(v, axis=1, keepdims=True)

    def _fit(self, kf: Keyframe, feats: Features, bear: np.ndarray):
        pairs = self.matcher.match(kf.feats, feats)
        if len(pairs) < 5:
            return pairs, None
        thr = self.p.ransac_thr_px / self.camera.fx
        fit = estimate_rotation(kf.bearings[pairs[:, 0]], bear[pairs[:, 1]], thr, rng=self.rng)
        return pairs, fit

    def _new_keyframe(self, frame_seq: int, yaw: float, feats: Features, bear: np.ndarray) -> Keyframe:
        kf = Keyframe(kf_id=self._next_kf_id, frame_seq=frame_seq, yaw=yaw, feats=feats, bearings=bear)
        self._next_kf_id += 1
        self.keyframes.append(kf)
        if len(self.keyframes) > self.p.max_keyframes:
            self.keyframes.pop(1)  # keep the first keyframe (loop-closure reference)
        self.kf = kf
        return kf

    @staticmethod
    def _nearest_turn(yaw_rel_wrapped: float, reference: float) -> float:
        """Add k*2pi so that the value is closest to `reference` (resolves 360-degree ambiguity)."""
        k = round((reference - yaw_rel_wrapped) / TWO_PI)
        return yaw_rel_wrapped + k * TWO_PI

    def _status(self, n_inl: int, ratio: float) -> str:
        if n_inl >= self.p.tracking_min_inliers and ratio >= self.p.tracking_min_ratio:
            return "tracking"
        if n_inl >= self.p.degraded_min_inliers:
            return "degraded"
        return "lost"

    # ------------------------------------------------------------------- main
    def process(self, image: np.ndarray, frame_seq: int, gt_yaw_rad: float | None = None) -> OrientationResult:
        t0 = time.perf_counter()
        gray = self.extractor.gray(image)
        feats = self.extractor.detect(gray)
        t1 = time.perf_counter()
        bear = self.bearings(feats.pts)
        self.last_feats, self.last_bearings = feats, bear
        timings = {"features_ms": (t1 - t0) * 1e3}

        def result(**kw) -> OrientationResult:
            timings["total_ms"] = (time.perf_counter() - t0) * 1e3
            base = dict(frame_seq=frame_seq, n_keypoints=len(feats), timings_ms=timings, gt_yaw_rad=gt_yaw_rad,
                        loop_closure=self.loop_closure)
            base.update(kw)
            y = base.get("yaw_rad")
            base.setdefault("yaw_wrapped_rad", wrap_pi(y) if y is not None else None)
            return OrientationResult(**base)

        # ---- initialisation
        if self.kf is None:
            if len(feats) < self.p.min_init_keypoints:
                return result(yaw_rad=None, rel_yaw_rad=None, tracking_status="initializing", confidence=None,
                              n_matches=0, n_inliers=0, inlier_ratio=None, residual_px=None, off_axis_deg=None,
                              keyframe_id=None)
            kf = self._new_keyframe(frame_seq, 0.0, feats, bear)
            self.last_yaw = 0.0
            return result(yaw_rad=0.0, rel_yaw_rad=0.0, tracking_status="initializing", confidence=None,
                          n_matches=0, n_inliers=0, inlier_ratio=None, residual_px=None, off_axis_deg=None,
                          keyframe_id=kf.kf_id, keyframe_created=True)

        relocalized = False
        pairs, fit = (np.zeros((0, 2), np.int32), None)
        ref = self.kf
        if not self.lost:
            pairs, fit = self._fit(ref, feats, bear)
        t2 = time.perf_counter()
        timings["match_estimate_ms"] = (t2 - t1) * 1e3

        ok = fit is not None and self._status(fit.n_inliers, fit.n_inliers / max(1, len(pairs))) != "lost"
        if not ok:
            # ---- relocalisation against the keyframe database
            best = None
            for kf in reversed(self.keyframes):
                if kf is ref and not self.lost:
                    continue
                p2, f2 = self._fit(kf, feats, bear)
                if f2 is not None and f2.n_inliers >= self.p.reloc_min_inliers and (
                        best is None or f2.n_inliers > best[2].n_inliers):
                    best = (kf, p2, f2)
            timings["reloc_ms"] = (time.perf_counter() - t2) * 1e3
            if best is None:
                self.lost = True
                return result(yaw_rad=None, rel_yaw_rad=None, tracking_status="lost", confidence=0.0,
                              n_matches=int(len(pairs)), n_inliers=int(fit.n_inliers) if fit else 0,
                              inlier_ratio=(fit.n_inliers / len(pairs)) if (fit and len(pairs)) else None,
                              residual_px=None, off_axis_deg=None, keyframe_id=ref.kf_id)
            ref, pairs, fit = best
            relocalized = True
            self.lost = False

        n_m = len(pairs)
        ratio = fit.n_inliers / max(1, n_m)
        status = self._status(fit.n_inliers, ratio)
        yaw = ref.yaw + fit.yaw
        if relocalized and self.last_yaw is not None:
            yaw = self._nearest_turn(yaw, self.last_yaw)
        rel = (yaw - self.last_yaw) if (self.last_yaw is not None) else None
        self.last_yaw = yaw
        self.kf = ref
        conf = float(min(1.0, ratio) * min(1.0, fit.n_inliers / 80.0))
        flow = (ref.feats.pts[pairs[fit.inliers, 0]], feats.pts[pairs[fit.inliers, 1]])

        # ---- keyframe management
        created = False
        if status == "tracking" and (abs(fit.yaw) > math.radians(self.p.keyframe_yaw_step_deg)
                                     or fit.n_inliers < self.p.keyframe_min_inliers):
            self._new_keyframe(frame_seq, yaw, feats, bear)
            created = True

        # ---- loop closure check against the first keyframe (after a near-full turn)
        first = self.keyframes[0]
        if (self.loop_closure is None and status == "tracking"
                and abs(yaw - first.yaw) >= math.radians(self.p.loop_check_after_deg)):
            p3, f3 = self._fit(first, feats, bear)
            if f3 is not None and f3.n_inliers >= self.p.reloc_min_inliers:
                closure_yaw = self._nearest_turn(first.yaw + f3.yaw, yaw)
                self.loop_closure = {
                    "detected": True,
                    "frame_seq": frame_seq,
                    "estimated_total_yaw_deg": math.degrees(yaw - first.yaw),
                    "closure_total_yaw_deg": math.degrees(closure_yaw - first.yaw),
                    "closure_error_deg": math.degrees(yaw - closure_yaw),
                    "inliers": f3.n_inliers,
                }

        return result(yaw_rad=yaw, rel_yaw_rad=rel, tracking_status=status, confidence=conf, n_matches=int(n_m),
                      n_inliers=fit.n_inliers, inlier_ratio=ratio,
                      residual_px=fit.residual_rms_rad * self.camera.fx,
                      off_axis_deg=math.degrees(fit.off_axis_rad), keyframe_id=self.kf.kf_id,
                      keyframe_created=created, relocalized=relocalized, flow=flow)

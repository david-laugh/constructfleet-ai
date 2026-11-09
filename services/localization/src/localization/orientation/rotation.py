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
    yaw: float  # unwrapped yaw at the keyframe (relative to session start); loop-corrected in place
    feats: Features
    bearings: np.ndarray  # (N,3)
    image_small: np.ndarray | None = None  # BGR copy (for the panorama), set by the engine
    yaw_raw: float | None = None  # yaw when the keyframe was created (never corrected)
    observations: int = 1  # 1 = creation; +1 for every geometrically verified re-observation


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
    # yaw_rad above is the CORRECTED yaw (loop-closure correction applied, if any). yaw_raw_rad is pure
    # dead reckoning along the keyframe chain (no loop correction, no re-observation snap).
    yaw_raw_rad: float | None = None
    reobserved: bool = False  # this frame was matched to an existing keyframe instead of creating one
    ref_rel_rad: float | None = None  # yaw relative to keyframe_id in the estimator frame (re-rendering)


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
    # --- improvements (set the `legacy()` profile to reproduce the original behaviour) ---
    # A "low inlier" keyframe is only created once the view actually rotated. Without this guard a
    # stationary camera in a weak-texture scene (40..80 inliers) created a keyframe EVERY frame and the yaw
    # random-walked (real static recording, 120 ORB features: 170 keyframes, 0.37 deg in 20 s).
    rest_keyframe_min_yaw_deg: float = 1.0
    # Before creating a keyframe, try existing keyframes near the current yaw (same turn, or any turn
    # after a loop correction). Accepted only with enough rotation inliers AND a yaw that agrees with the
    # current estimate (repeated structures with a different yaw are not merged).
    reobserve: bool = True
    reobserve_window_deg: float = 10.0
    reobserve_min_inliers: int = 40
    reobserve_max_disagree_deg: float = 2.0
    reobserve_candidates: int = 3
    # Loop closure CORRECTION (detection is always on): distribute the closure error over the keyframe chain
    # proportionally to the accumulated |yaw| (a focal-length / scale error grows with the rotation).
    loop_correction: bool = True

    @classmethod
    def legacy(cls, **kw) -> "RotationParams":
        return cls(rest_keyframe_min_yaw_deg=0.0, reobserve=False, loop_correction=False, **kw)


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
        self.last_raw_yaw: float | None = None
        self.lost = False
        self.loop_closure: dict | None = None
        self.loop_correction: dict | None = None
        self._next_kf_id = 0
        self.kf_yaw: dict[int, float] = {}  # all keyframe yaws (also evicted ones), updated by corrections
        self.reobservations = 0
        self.reobserved_kf_ids: set[int] = set()
        self.reobserve_rejected = 0  # candidates that matched but disagreed in yaw (not merged)
        self.reobserve_snap_deg: list[float] = []  # |chain prediction - re-observed yaw| at each merge

    def yaw_for_ref(self, kf_id: int, rel_rad: float) -> float | None:
        """Current best (corrected) yaw of a view stored as (keyframe id, yaw relative to it)."""
        y = self.kf_yaw.get(kf_id)
        return None if y is None else self._output_yaw(y + rel_rad)

    def _output_yaw(self, internal_yaw: float) -> float:
        return internal_yaw

    def stats(self) -> dict:
        return {
            "keyframes": len(self.keyframes),
            "keyframes_created": self._next_kf_id,
            "reobservations": self.reobservations,
            "reobserved_keyframes": len(self.reobserved_kf_ids),
            "reobserve_rejected_yaw_disagree": self.reobserve_rejected,
            "reobserve_snap_median_deg": float(np.median(self.reobserve_snap_deg)) if self.reobserve_snap_deg else None,
            "loop_closure_detected": bool(self.loop_closure),
            "loop_correction": self.loop_correction,
        }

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
        kf = Keyframe(kf_id=self._next_kf_id, frame_seq=frame_seq, yaw=yaw, feats=feats, bearings=bear,
                      yaw_raw=yaw)
        self.kf_yaw[kf.kf_id] = yaw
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
            self.last_raw_yaw = 0.0
            return result(yaw_rad=0.0, rel_yaw_rad=0.0, tracking_status="initializing", confidence=None,
                          n_matches=0, n_inliers=0, inlier_ratio=None, residual_px=None, off_axis_deg=None,
                          keyframe_id=kf.kf_id, keyframe_created=True, yaw_raw_rad=0.0, ref_rel_rad=0.0)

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
        if self.last_yaw is not None:
            # the reference may be a keyframe of another turn (relocalisation, cross-turn re-observation):
            # frame-to-frame change is far below 180 deg, so take the turn closest to the previous yaw
            yaw = self._nearest_turn(yaw, self.last_yaw)
        # dead reckoning: raw yaw only integrates the frame-to-frame change (corrections excluded)
        raw = yaw if self.last_raw_yaw is None or self.last_yaw is None else self.last_raw_yaw + (yaw - self.last_yaw)
        self.kf = ref
        conf = float(min(1.0, ratio) * min(1.0, fit.n_inliers / 80.0))
        flow = (ref.feats.pts[pairs[fit.inliers, 0]], feats.pts[pairs[fit.inliers, 1]])

        # ---- keyframe management
        created = reobserved = False
        rotated = abs(fit.yaw) > math.radians(self.p.keyframe_yaw_step_deg)
        weak = (fit.n_inliers < self.p.keyframe_min_inliers
                and abs(fit.yaw) >= math.radians(self.p.rest_keyframe_min_yaw_deg))
        if status == "tracking" and (rotated or weak):
            hit = self._reobserve(ref, feats, bear, yaw) if self.p.reobserve else None
            if hit is not None:
                kf2, f2, y2 = hit
                self.reobserve_snap_deg.append(abs(math.degrees(y2 - yaw)))
                ref, fit, yaw = kf2, f2, y2
                pairs = self._last_reobs_pairs
                n_m = len(pairs)
                ratio = fit.n_inliers / max(1, n_m)
                flow = (ref.feats.pts[pairs[fit.inliers, 0]], feats.pts[pairs[fit.inliers, 1]])
                self.kf = ref
                reobserved = True
            else:
                self._new_keyframe(frame_seq, yaw, feats, bear)
                created = True

        # ---- loop closure check against the first keyframe (after a near-full turn)
        first = self.keyframes[0]
        if (self.loop_closure is None and status == "tracking"
                and abs(yaw - first.yaw) >= math.radians(self.p.loop_check_after_deg)):
            p3, f3 = self._fit(first, feats, bear)
            if f3 is not None and f3.n_inliers >= self.p.reloc_min_inliers:
                closure_yaw = self._nearest_turn(first.yaw + f3.yaw, yaw)
                err = yaw - closure_yaw
                self.loop_closure = {
                    "detected": True,
                    "frame_seq": frame_seq,
                    "estimated_total_yaw_deg": math.degrees(yaw - first.yaw),
                    "closure_total_yaw_deg": math.degrees(closure_yaw - first.yaw),
                    "closure_error_deg": math.degrees(err),
                    "inliers": f3.n_inliers,
                    "correction_applied": False,
                }
                if self.p.loop_correction:
                    yaw = self._apply_loop_correction(err, frame_seq, yaw)
                    self.loop_closure["correction_applied"] = True
                    self.loop_closure["corrected_total_yaw_deg"] = math.degrees(yaw - first.yaw)

        rel = (yaw - self.last_yaw) if (self.last_yaw is not None) else None
        self.last_yaw = yaw
        self.last_raw_yaw = raw
        return result(yaw_rad=yaw, rel_yaw_rad=rel, tracking_status=status, confidence=conf, n_matches=int(n_m),
                      n_inliers=fit.n_inliers, inlier_ratio=ratio,
                      residual_px=fit.residual_rms_rad * self.camera.fx,
                      off_axis_deg=math.degrees(fit.off_axis_rad), keyframe_id=self.kf.kf_id,
                      keyframe_created=created, relocalized=relocalized, flow=flow, yaw_raw_rad=raw,
                      reobserved=reobserved, ref_rel_rad=yaw - self.kf.yaw)

    # ------------------------------------------------------- re-observation
    def _reobserve(self, ref: Keyframe, feats: Features, bear: np.ndarray, yaw: float):
        """Link the current view to an EXISTING keyframe showing the same direction instead of creating a
        new one. Candidates: keyframes within `reobserve_window_deg` of the current yaw - unwrapped (same
        turn) before a loop correction, modulo 360 after it (the turns are then consistent). Acceptance needs
        the rotation-model inliers AND a yaw that agrees with the chain prediction: a repeated structure seen
        in another direction gives a different yaw and is NOT merged."""
        win = math.radians(self.p.reobserve_window_deg)
        corrected = self.loop_correction is not None

        def dist(k: Keyframe) -> float:
            d = k.yaw - yaw
            return abs(wrap_pi(d)) if corrected else abs(d)

        cands = sorted((k for k in self.keyframes if k is not ref and dist(k) <= win), key=dist)
        best = None
        for k in cands[: self.p.reobserve_candidates]:
            pairs, f = self._fit(k, feats, bear)
            if f is None or f.n_inliers < self.p.reobserve_min_inliers:
                continue
            y2 = self._nearest_turn(k.yaw + f.yaw, yaw)
            if abs(math.degrees(y2 - yaw)) > self.p.reobserve_max_disagree_deg:
                self.reobserve_rejected += 1
                continue
            if abs(f.yaw) > math.radians(self.p.keyframe_yaw_step_deg):
                continue  # too far from that keyframe as well -> a new keyframe is the better anchor
            if best is None or f.n_inliers > best[1].n_inliers:
                best = (k, f, y2, pairs)
        if best is None:
            return None
        k, f, y2, pairs = best
        k.observations += 1
        self.reobservations += 1
        self.reobserved_kf_ids.add(k.kf_id)
        self._last_reobs_pairs = pairs
        return k, f, y2

    # ------------------------------------------------------ loop correction
    def _apply_loop_correction(self, err: float, frame_seq: int, cur: float) -> float:
        """Loop closure CORRECTION. The closure says the current view (yaw `cur`) is `err` too far along. The
        error is spread over the keyframe chain proportionally to the accumulated |yaw| up to each keyframe
        (one loop constraint on a 1-DOF chain; equals a scale correction for a monotonic turn). The current
        frame is the end of the chain (weight 1). Returns the corrected current yaw."""
        kfs = sorted(self.keyframes, key=lambda k: k.kf_id)
        path, acc, prev = [], 0.0, None
        for k in kfs:
            acc += 0.0 if prev is None else abs(k.yaw - prev)
            path.append(acc)
            prev = k.yaw
        total = acc + abs(cur - kfs[-1].yaw)
        if total <= 1e-9:
            return cur
        # evicted keyframes (only their yaw is kept): same rule, position on the chain ~ |yaw - start|
        kept = {k.kf_id for k in kfs}
        y0 = kfs[0].yaw
        for kid, y in list(self.kf_yaw.items()):
            if kid not in kept:
                self.kf_yaw[kid] = y - err * min(1.0, abs(y - y0) / total)
        for k, s in zip(kfs, path):
            k.yaw -= err * (s / total)
            self.kf_yaw[k.kf_id] = k.yaw
        self.loop_correction = {
            "applied": True,
            "frame_seq": frame_seq,
            "error_deg": math.degrees(err),
            "scale_measured_over_true": (total / (total - err)) if abs(total - err) > 1e-9 else None,
            "keyframes_adjusted": len(self.kf_yaw),
            "method": "closure error distributed over the keyframe chain by accumulated |yaw|",
        }
        return cur - err

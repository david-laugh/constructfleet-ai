"""Stepwise rotation tracking for commanded (open-loop) robot scans.

Why: the MechDog turns by walking. During a step (~1.2 s) the camera shakes and blurs (Laplacian
variance drops ~5x, image shift jumps +-20 px between frames), and the generic per-frame estimator loses
its keyframe chain. Between steps the robot stands still and frames are sharp. Measured on the real
recording mechdog-01_rotscan_20261109T034605Z: still-to-still matching worked for all 16 steps
(ORB inliers 12..184, ~17-20 deg per step) while the per-frame estimator tracked only 20 % of frames.

Method
- Motion gate: mean abs difference of consecutive 80x60 gray thumbnails. A frame is "still" after
  `still_frames` consecutive differences < `still_diff`. Moving frames are not estimated: yaw is held,
  `motion="moving"`, and the scan does not integrate them.
- Still frame: rotation vs the current anchor keyframe with ORB + rotation-only RANSAC (as the generic
  estimator) AND phase correlation of cylindrically warped gradient images (dense, works on weak texture).
  Accept ORB when it has enough inliers, or when it agrees with phase correlation; accept phase
  correlation alone (status degraded) when its peak is clear. Otherwise relocalize against older keyframes.
- Gap bridging: if one standstill view cannot be matched (e.g. a white wall), it is kept as an "orphan".
  The next standstill view is matched against the orphan, and the unmeasured step(s) between the anchor
  and the orphan are filled with the median measured step (marked method="bridge", status degraded,
  counted in `bridged_steps`). Without this, one failed step ended tracking for the rest of the scan.
- Loop closure / scale: with ASSUMED intrinsics the yaw magnitude scales with the focal-length error
  (real robot: measured 361 deg while the robot visibly did not complete a turn). After >= 270 deg
  measured, late views are matched against early keyframes; a match means the start direction was seen
  again, i.e. TRUE 360 deg. scale = measured / true = ((yaw_late - yaw_early) - residual) / 360, from which
  the effective HFOV and corrected yaw values are reported.
- A new anchor keyframe is created after each accepted step (|delta| >= `anchor_step_deg`), so every step
  is matched against the previous standstill view (~18 deg overlap distance instead of growing).
"""

from __future__ import annotations

import math
import statistics
import time

import cv2
import numpy as np

from localization.calibration.model import CameraModel
from localization.common import wrap_pi
from localization.orientation.features import FeatureExtractor, FeatureMatcher, Features
from localization.orientation.rotation import (Keyframe, OrientationResult, RotationEstimator, RotationParams,
                                               estimate_rotation)


class StepwiseParams:
    still_diff = 3.0  # mean abs diff of 80x60 thumbnails (noise floor measured ~1.1-1.6)
    still_frames = 2
    ransac_thr_px = 3.5
    orb_strong_inliers = 25
    orb_min_inliers = 10
    orb_alone_min_inliers = 15  # accepted without phase-correlation support if geometry is clean
    orb_alone_min_ratio = 0.15
    max_off_axis_deg = 6.0
    max_step_deg = 45.0
    loop_check_after_deg = 270.0
    loop_early_window_deg = 150.0
    loop_min_inliers = 20
    loop_scale_range = (0.5, 3.0)  # walking turn: parallax of near objects inflated yaw ~2x (real run)
    pc_min_response = 0.05
    pc_alone_min_response = 0.15
    pc_max_dy_px = 20.0
    agree_deg = 3.0
    anchor_step_deg = 3.0
    reloc_min_inliers = 15
    # Loop closure CORRECTION: once views one true turn apart were matched, report yaw / median scale as the
    # corrected yaw (raw yaw stays available). False reproduces the original "report only" behaviour.
    loop_correction = True

    @classmethod
    def legacy(cls) -> "StepwiseParams":
        p = cls()
        p.loop_correction = False
        return p


class StepwiseRotationEstimator(RotationEstimator):
    mode = "stepwise_still_frames"

    def __init__(self, camera: CameraModel, extractor: FeatureExtractor | None = None,
                 matcher: FeatureMatcher | None = None, params: StepwiseParams | None = None):
        self.sp = params or StepwiseParams()
        super().__init__(camera, extractor, matcher,
                         RotationParams(ransac_thr_px=self.sp.ransac_thr_px, reloc_min_inliers=self.sp.reloc_min_inliers,
                                        reobserve=False, loop_correction=self.sp.loop_correction))
        self._prev_small: np.ndarray | None = None
        self._still_run = 0
        self._segment = 0  # standstill segment counter (one robot step between consecutive segments)

    # ------------------------------------------------------------------ state
    def reset(self) -> None:
        super().reset()
        self._cyl: dict[int, np.ndarray] = {}
        self.step_deltas_deg: list[float] = []  # accepted anchor-to-anchor yaw changes
        self.method_counts = {"orb": 0, "orb+pc": 0, "pc": 0, "reloc": 0, "bridge": 0}
        self.bridged_steps = 0
        self._kf_seg: dict[int, int] = {}
        self._orphan: dict | None = None
        self.loop_pairs: list[dict] = []
        self._method = None
        self.last_feats = Features(np.zeros((0, 2), np.float32), None, np.zeros(0, np.float32))
        self.last_bearings = np.zeros((0, 3))
        # the motion gate (_prev_small / _still_run) is kept: the reference must be a still frame

    def set_camera(self, camera: CameraModel) -> None:
        self.camera = camera
        self._maps = None
        self.reset()

    def _output_yaw(self, internal_yaw: float) -> float:
        """Keyframes keep the measured (raw) yaw; the reported yaw is divided by the loop scale once a view
        one TRUE turn apart was matched (correction), so later loop pairs are still measured consistently."""
        lc = self.loop_correction
        if lc and lc.get("scale_measured_over_true"):
            return internal_yaw / lc["scale_measured_over_true"]
        return internal_yaw

    def _out(self, internal_yaw: float | None) -> float | None:
        return None if internal_yaw is None else self._output_yaw(internal_yaw)

    # ---------------------------------------------------------------- helpers
    def _cyl_maps(self, w: int, h: int):
        maps = getattr(self, "_maps", None)
        if maps is None or maps[0] != (w, h):
            fx, cx, cy = self.camera.fx, self.camera.K[0, 2], self.camera.K[1, 2]
            u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
            th = (u - cx) / fx
            mx = (np.tan(th) * fx + cx).astype(np.float32)
            my = ((v - cy) / np.cos(th) + cy).astype(np.float32)
            self._maps = ((w, h), mx, my, cv2.createHanningWindow((w, h), cv2.CV_32F))
        return self._maps

    def _cyl_grad(self, gray: np.ndarray) -> np.ndarray:
        h, w = gray.shape[:2]
        _, mx, my, _ = self._cyl_maps(w, h)
        g = cv2.remap(gray.astype(np.float32), mx, my, cv2.INTER_LINEAR)
        g = cv2.GaussianBlur(g, (0, 0), 1.0)
        return cv2.magnitude(cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1))

    def _phase(self, a: np.ndarray, b: np.ndarray):
        h, w = a.shape[:2]
        win = self._cyl_maps(w, h)[3]
        (dx, dy), resp = cv2.phaseCorrelate(a, b, win)
        # cylindrical columns: dx pixels = dx / fx rad; content moves right when turning left (CCW +)
        return dx / self.camera.fx, dy, resp

    def _motion(self, gray: np.ndarray) -> tuple[bool, float | None]:
        small = cv2.resize(gray, (80, 60), interpolation=cv2.INTER_AREA).astype(np.float32)
        diff = None if self._prev_small is None else float(np.mean(np.abs(small - self._prev_small)))
        self._prev_small = small
        self._still_run = self._still_run + 1 if (diff is not None and diff < self.sp.still_diff) else 0
        still = self._still_run >= self.sp.still_frames
        if still and self._still_run == self.sp.still_frames:
            self._segment += 1
        return still, diff

    # ------------------------------------------------------------------- main
    def process(self, image: np.ndarray, frame_seq: int, gt_yaw_rad: float | None = None) -> OrientationResult:
        t0 = time.perf_counter()
        raw = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        still, diff = self._motion(raw)  # raw gray: CLAHE amplifies sensor noise
        timings: dict = {}

        def result(**kw) -> OrientationResult:
            timings["total_ms"] = (time.perf_counter() - t0) * 1e3
            base = dict(frame_seq=frame_seq, timings_ms=timings, gt_yaw_rad=gt_yaw_rad, loop_closure=self.loop_closure,
                        n_keypoints=0, n_matches=0, n_inliers=0, inlier_ratio=None, residual_px=None,
                        off_axis_deg=None, keyframe_id=self.kf.kf_id if self.kf else None, confidence=None,
                        rel_yaw_rad=None)
            base.update(kw)
            internal = base.get("yaw_rad")
            base["yaw_raw_rad"] = internal
            base["yaw_rad"] = y = self._out(internal)
            if base.get("rel_yaw_rad") is not None and self._out(1.0) != 1.0:
                base["rel_yaw_rad"] = self._out(base["rel_yaw_rad"])
            if internal is not None and self.kf is not None and base.get("ref_rel_rad") is None:
                base["ref_rel_rad"] = internal - self.kf.yaw
            base.setdefault("yaw_wrapped_rad", wrap_pi(y) if y is not None else None)
            base.update(motion="still" if still else "moving", motion_diff=diff, method=self._method)
            return OrientationResult(**base)

        if not still:
            # robot stepping: blurred / shaking frames are not used; hold the last yaw
            self._method = None
            st = "initializing" if self.kf is None else ("lost" if self.lost else "degraded")
            return result(yaw_rad=None if self.lost else self.last_yaw, tracking_status=st, confidence=0.0)

        gray = self.extractor.gray(image)
        feats = self.extractor.detect(gray)
        bear = self.bearings(feats.pts)
        self.last_feats, self.last_bearings = feats, bear
        cyl = self._cyl_grad(raw)
        timings["features_ms"] = (time.perf_counter() - t0) * 1e3

        if self.kf is None:
            if len(feats) < self.p.min_init_keypoints:
                self._method = None
                return result(yaw_rad=None, tracking_status="initializing", n_keypoints=len(feats))
            kf = self._new_keyframe(frame_seq, 0.0, feats, bear)
            self._cyl[kf.kf_id] = cyl
            self._kf_seg[kf.kf_id] = self._segment
            self.last_yaw = 0.0
            self._method = "init"
            return result(yaw_rad=0.0, rel_yaw_rad=0.0, tracking_status="initializing", n_keypoints=len(feats),
                          keyframe_id=kf.kf_id, keyframe_created=True)

        ref = self.kf
        accepted = self._estimate(ref, feats, bear, cyl)
        relocalized = False
        if accepted is None:
            best = None
            for kf in reversed(self.keyframes):
                if kf is ref:
                    continue
                pairs, fit = self._fit(kf, feats, bear)
                if fit is not None and fit.n_inliers >= self.sp.reloc_min_inliers and (
                        best is None or fit.n_inliers > best[2].n_inliers):
                    best = (kf, pairs, fit)
            if best is not None:
                ref, pairs, fit = best
                accepted = (fit.yaw, "reloc", "degraded", pairs, fit, None)
                relocalized = True
        bridged = 0
        if accepted is None and self._orphan is not None and self._orphan["seg"] != self._segment:
            accepted, bridged = self._bridge(ref, feats, bear, cyl)
        timings["match_estimate_ms"] = (time.perf_counter() - t0) * 1e3 - timings["features_ms"]

        if accepted is None:
            self.lost = True
            self._method = None
            self._orphan = {"seq": frame_seq, "seg": self._segment, "feats": feats, "bear": bear, "cyl": cyl}
            return result(yaw_rad=None, tracking_status="lost", confidence=0.0, n_keypoints=len(feats))

        delta, method, status, pairs, fit, pc = accepted
        self._method = method
        self.method_counts[method] += 1
        yaw = ref.yaw + delta
        if relocalized and self.last_yaw is not None:
            yaw = self._nearest_turn(yaw, self.last_yaw)
        rel = yaw - self.last_yaw if self.last_yaw is not None else None
        self.last_yaw = yaw
        self.lost = False
        self._orphan = None
        self.kf = ref
        self.bridged_steps += bridged

        created = False
        if abs(yaw - ref.yaw) >= math.radians(self.sp.anchor_step_deg):
            if not relocalized and not bridged:
                self.step_deltas_deg.append(math.degrees(yaw - ref.yaw))
            kf = self._new_keyframe(frame_seq, yaw, feats, bear)
            self._cyl[kf.kf_id] = cyl
            self._kf_seg[kf.kf_id] = self._segment
            created = True

        self._check_loop(frame_seq, yaw, feats, bear, created)
        n_m = len(pairs) if pairs is not None else 0
        n_inl = fit.n_inliers if fit is not None else 0
        ratio = (n_inl / n_m) if n_m else None
        conf = float(min(1.0, (ratio or 0.0) * 2.0) * min(1.0, n_inl / 60.0)) if fit is not None else \
            float(min(1.0, (pc or 0.0) / 0.5))
        flow = None
        if fit is not None and n_m and not bridged:
            flow = (ref.feats.pts[pairs[fit.inliers, 0]], feats.pts[pairs[fit.inliers, 1]])
        return result(yaw_rad=yaw, rel_yaw_rad=rel, tracking_status=status, confidence=conf, n_keypoints=len(feats),
                      n_matches=n_m, n_inliers=n_inl, inlier_ratio=ratio,
                      residual_px=(fit.residual_rms_rad * self.camera.fx) if fit is not None else None,
                      off_axis_deg=math.degrees(fit.off_axis_rad) if fit is not None else None,
                      keyframe_id=self.kf.kf_id, keyframe_created=created, relocalized=relocalized, flow=flow)

    def _estimate(self, ref, feats, bear, cyl):
        """Returns (delta_yaw_rad, method, status, pairs, fit, pc_response) or None."""
        pairs = self.matcher.match(ref.feats, feats) if len(feats) else np.zeros((0, 2), np.int32)
        fit = None
        if len(pairs) >= 5:
            fit = estimate_rotation(ref.bearings[pairs[:, 0]], bear[pairs[:, 1]],
                                    self.sp.ransac_thr_px / self.camera.fx, rng=self.rng)
        pc_yaw, pc_dy, pc_resp = self._phase(self._cyl[ref.kf_id], cyl)
        pc_ok = pc_resp >= self.sp.pc_min_response and abs(pc_dy) <= self.sp.pc_max_dy_px
        if fit is not None and (math.degrees(fit.off_axis_rad) > self.sp.max_off_axis_deg
                                or abs(math.degrees(fit.yaw)) > self.sp.max_step_deg):
            fit = None  # implausible for an in-place step (large pitch/roll or turn)
        orb_n = fit.n_inliers if fit is not None else 0
        ratio = orb_n / max(1, len(pairs))
        agree = fit is not None and pc_ok and abs(math.degrees(fit.yaw - pc_yaw)) <= self.sp.agree_deg
        contradicted = pc_ok and pc_resp >= self.sp.pc_alone_min_response and not agree
        if orb_n >= self.sp.orb_strong_inliers:
            return fit.yaw, "orb", ("tracking" if (agree or not pc_ok) else "degraded"), pairs, fit, pc_resp
        if orb_n >= self.sp.orb_min_inliers and agree:
            return fit.yaw, "orb+pc", "tracking", pairs, fit, pc_resp
        if orb_n >= self.sp.orb_alone_min_inliers and ratio >= self.sp.orb_alone_min_ratio and not contradicted:
            # weak texture: phase correlation is inconclusive (low peak) but does not contradict ORB
            return fit.yaw, "orb", "tracking", pairs, fit, pc_resp
        if pc_ok and pc_resp >= self.sp.pc_alone_min_response and (fit is None or orb_n < self.sp.orb_min_inliers):
            return pc_yaw, "pc", "degraded", None, None, pc_resp
        return None

    def _bridge(self, ref, feats, bear, cyl):
        """Match against the orphan (last unmatched standstill view) and fill the gap with the median step."""
        measured = [x for x in self.step_deltas_deg if abs(x) >= 5.0]
        if len(measured) < 2:
            return None, 0
        o = self._orphan
        tmp = Keyframe(kf_id=-1, frame_seq=o["seq"], yaw=0.0, feats=o["feats"], bearings=o["bear"])
        self._cyl[-1] = o["cyl"]
        try:
            acc = self._estimate(tmp, feats, bear, cyl)
        finally:
            del self._cyl[-1]
        if acc is None:
            return None, 0
        missed = max(1, o["seg"] - self._kf_seg.get(ref.kf_id, o["seg"] - 1))
        prior = math.radians(statistics.median(measured))
        delta, _, _, pairs, fit, pc = acc
        return (missed * prior + delta, "bridge", "degraded", pairs, fit, pc), missed

    def _check_loop(self, frame_seq, yaw, feats, bear, created) -> None:
        """For every new standstill keyframe >= 270 deg (measured) after the start: find the first-turn
        keyframe showing the same direction. Each match gives scale = measured / true (that pair is exactly
        one true turn apart). Overshooting past 360 deg yields one estimate per step; the median is used."""
        if not created or len(self.keyframes) < 3:
            return
        lo, hi = self.sp.loop_scale_range
        cur = self.keyframes[-1]
        best = None
        for kf in self.keyframes[:-1]:
            d = yaw - kf.yaw
            if not (math.radians(self.sp.loop_check_after_deg) <= d <= 2 * math.pi * hi):
                continue
            pairs, fit = self._fit(kf, feats, bear)
            if fit is None or fit.n_inliers < self.sp.loop_min_inliers or                     math.degrees(fit.off_axis_rad) > self.sp.max_off_axis_deg:
                continue
            scale = (d - fit.yaw) / (2 * math.pi)  # measured / true
            if lo <= scale <= hi and (best is None or fit.n_inliers > best[1].n_inliers):
                best = (kf, fit, scale)
        if best is None:
            return
        kf, fit, scale = best
        kf.observations += 1  # the early keyframe was re-observed one true turn later
        self.reobservations += 1
        self.reobserved_kf_ids.add(kf.kf_id)
        self.loop_pairs.append({"frame_seq": frame_seq, "keyframe_seq": cur.frame_seq, "matched_frame_seq": kf.frame_seq,
                                "yaw_deg": math.degrees(yaw), "matched_yaw_deg": math.degrees(kf.yaw),
                                "residual_yaw_deg": math.degrees(fit.yaw), "inliers": fit.n_inliers, "scale": scale})
        scales = [x["scale"] for x in self.loop_pairs]
        med = statistics.median(scales)
        first = self.keyframes[0]
        total_meas = math.degrees(yaw - first.yaw)
        fx_eff = self.camera.fx * med  # yaw ~ pixel shift / fx  ->  too small an assumed fx inflates yaw
        self.loop_closure = {
            "detected": True,
            "first_frame_seq": self.loop_pairs[0]["frame_seq"],
            "pairs": len(self.loop_pairs),
            "scale_measured_over_true": med,
            "scale_min": min(scales), "scale_max": max(scales),
            "implied_hfov_deg": math.degrees(2 * math.atan2(self.camera.image_size[0] / 2.0, fx_eff)),
            "assumed_hfov_deg": math.degrees(self.camera.hfov_rad),
            "estimated_total_yaw_deg": total_meas,
            "corrected_total_yaw_deg": total_meas / med,
            "overshoot_deg": total_meas / med - 360.0,
            "closure_error_deg": total_meas - total_meas / med,  # measured minus corrected (scale error)
            "note": "views one true turn apart matched; corrected yaw = measured / median scale",
            "correction_applied": bool(self.sp.loop_correction),
        }
        if self.sp.loop_correction:
            self.loop_correction = {
                "applied": True,
                "frame_seq": frame_seq,
                "scale_measured_over_true": med,
                "error_deg": total_meas - total_meas / med,
                "pairs": len(self.loop_pairs),
                "method": "reported yaw = measured yaw / median loop scale (views one true turn apart)",
            }

    def step_summary(self) -> dict:
        d = [x for x in self.step_deltas_deg if abs(x) >= 5.0]
        return {
            "accepted_steps": len(d),
            "median_deg_per_step": statistics.median(d) if d else None,
            "step_deltas_deg": [round(x, 2) for x in self.step_deltas_deg],
            "methods": dict(self.method_counts),
            "bridged_steps": self.bridged_steps,  # filled with the median step (not measured)
            "loop_scale_measured_over_true": (self.loop_closure or {}).get("scale_measured_over_true"),
            "loop_pairs": len(self.loop_pairs),
        }

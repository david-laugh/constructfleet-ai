"""Engine-independent diagnostics of a SLAM input sequence (OpenCV only, no stella_vslam involved).

Why: when stella_vslam fails on a sequence we must be able to tell *why* from evidence that does not come from the
engine itself. Two groups of measurements:

image_quality(...)
    per-frame sharpness (variance of the Laplacian), brightness / contrast, clipped pixels, FAST/ORB keypoint count,
    duplicate frames and frame-interval statistics (input FPS, gaps).

parallax(...)
    two-view geometry on frame pairs (i, i+gap) with the given intrinsics: ORB matching, RANSAC essential matrix,
    recoverPose, triangulation. For every pair we report the number of triangulated points and the median
    triangulation angle ("parallax"). stella_vslam's monocular initialiser needs >= `min_triangulated` (50) points
    with a parallax above `parallax_deg_thr` (1.0 deg) - the same thresholds are applied here, so `init_feasible`
    tells whether *any* two-view initialiser could have started from that pair.
    A purely rotating or static camera gives ~0 deg parallax regardless of image quality; this separates
    "too little camera translation" from "bad images / bad features".

    The essential-matrix triangulation angle is NOT reliable when the camera only rotates (verified on synthetic
    pure rotation: 4.4 deg median "parallax" at gap 8). The primary parallax measure is therefore the
    rotation-only residual: the angle left between matched bearing vectors after the best pure rotation is removed
    (synthetic: rotation 0.09-0.15 deg, translation 1.0-2.2 deg).

    The rotation angle of each pair is reported too (from the essential matrix; with ~0 parallax it is still
    meaningful as homography-like motion). Nothing here is metric.

Numbers are only as good as the intrinsics passed in: with an *assumed* HFOV, parallax angles scale roughly with the
error of the focal length (an x1.3 focal error changes angles by ~x1.3, not by orders of magnitude).
"""

from __future__ import annotations

import hashlib
import math
from typing import Iterable

import cv2
import numpy as np

from localization.slam.frames import SlamFrame

# stella_vslam module/initializer.cc defaults at the pinned commit (e445b54)
STELLA_PARALLAX_DEG_THR = 1.0
STELLA_MIN_TRIANGULATED = 50
# A pair whose median feature flow is below this is treated as "no camera motion": the essential matrix of a static
# pair is fitted to noise and its triangulation angles are meaningless (verified: static MechDog recordings gave
# 0.2-0.4 deg "parallax" and spurious feasible pairs without this guard).
MIN_FLOW_PX = 2.0


def _decode_gray(f: SlamFrame) -> np.ndarray | None:
    img = cv2.imdecode(np.frombuffer(f.image_bytes, np.uint8), cv2.IMREAD_GRAYSCALE)
    return img


def _pct(a, q):
    return float(np.percentile(a, q)) if len(a) else None


def image_quality(frames: Iterable[SlamFrame], fast_threshold: int = 12, max_frames: int | None = None) -> dict:
    """One pass over the sequence. `fast_threshold` = ini_fast_threshold used for 320x240 in configs.py."""
    fast = cv2.FastFeatureDetector_create(threshold=fast_threshold, nonmaxSuppression=True)
    lap, mean, std, clip_lo, clip_hi, kps, ts, sizes = [], [], [], [], [], [], [], []
    dup = 0
    prev_hash = None
    prev_small = None
    near_dup = 0
    size = None
    for i, f in enumerate(frames):
        if max_frames and i >= max_frames:
            break
        h = hashlib.sha1(f.image_bytes).hexdigest()
        if h == prev_hash:
            dup += 1
        prev_hash = h
        g = _decode_gray(f)
        if g is None:
            continue
        size = (g.shape[1], g.shape[0])
        ts.append(f.timestamp_s)
        sizes.append(len(f.image_bytes))
        lap.append(float(cv2.Laplacian(g, cv2.CV_64F).var()))
        mean.append(float(g.mean()))
        std.append(float(g.std()))
        clip_lo.append(float((g <= 5).mean()))
        clip_hi.append(float((g >= 250).mean()))
        kps.append(len(fast.detect(g, None)))
        small = cv2.resize(g, (80, 60), interpolation=cv2.INTER_AREA).astype(np.float32)
        if prev_small is not None and float(np.abs(small - prev_small).mean()) < 0.5:
            near_dup += 1
        prev_small = small
    n = len(ts)
    dt = np.diff(np.array(ts)) if n > 1 else np.array([])
    out = {
        "frames": n,
        "image_size": list(size) if size else None,
        "duration_s": float(ts[-1] - ts[0]) if n > 1 else None,
        "input_fps": float((n - 1) / (ts[-1] - ts[0])) if n > 1 and ts[-1] > ts[0] else None,
        "frame_interval_ms": {"median": _pct(dt * 1e3, 50), "p95": _pct(dt * 1e3, 95), "max": _pct(dt * 1e3, 100)}
        if len(dt) else None,
        "gaps_over_300ms": int((dt > 0.3).sum()) if len(dt) else 0,
        "identical_frames": dup,
        "near_identical_frames": near_dup,
        "sharpness_laplacian_var": {"median": _pct(lap, 50), "p10": _pct(lap, 10)},
        "brightness_mean": {"median": _pct(mean, 50), "min": _pct(mean, 0), "max": _pct(mean, 100)},
        "contrast_std": {"median": _pct(std, 50), "p10": _pct(std, 10)},
        "clipped_dark_frac_median": _pct(clip_lo, 50),
        "clipped_bright_frac_median": _pct(clip_hi, 50),
        "fast_keypoints": {"median": _pct(kps, 50), "p10": _pct(kps, 10), "threshold": fast_threshold},
        "jpeg_bytes_median": _pct(sizes, 50),
    }
    return out


def _undistort(pts: np.ndarray, K: np.ndarray, dist: np.ndarray) -> np.ndarray:
    """Pixel -> normalised image coordinates."""
    return cv2.undistortPoints(pts.reshape(-1, 1, 2).astype(np.float64), K, dist).reshape(-1, 2)


def rotation_only_residual_deg(n0: np.ndarray, n1: np.ndarray, iters: int = 3) -> np.ndarray:
    """Best pure rotation R aligning bearing vectors b1 ~ R b0 (Wahba/Kabsch, trimmed), returns per-point residual
    angles. A camera that only rotates leaves ~0 residual for every point (no parallax at all), however the
    essential matrix happens to be decomposed; translation leaves residuals of the order of the parallax."""
    b0 = np.hstack([n0, np.ones((len(n0), 1))])
    b1 = np.hstack([n1, np.ones((len(n1), 1))])
    b0 /= np.linalg.norm(b0, axis=1, keepdims=True)
    b1 /= np.linalg.norm(b1, axis=1, keepdims=True)
    use = np.ones(len(b0), bool)
    for _ in range(iters):
        U, _, Vt = np.linalg.svd(b1[use].T @ b0[use])
        R = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
        res = np.degrees(np.arccos(np.clip(((R @ b0.T).T * b1).sum(axis=1), -1, 1)))
        use = res <= np.percentile(res, 80)
    return res


def two_view(g0: np.ndarray, g1: np.ndarray, K: np.ndarray, dist: np.ndarray, orb, matcher,
             parallax_deg_thr: float = STELLA_PARALLAX_DEG_THR) -> dict:
    k0, d0 = orb.detectAndCompute(g0, None)
    k1, d1 = orb.detectAndCompute(g1, None)
    res = {"kp0": len(k0), "kp1": len(k1), "matches": 0, "inliers": 0, "triangulated": 0,
           "triangulated_above_thr": 0, "median_parallax_deg": None, "rotation_deg": None,
           "median_flow_px": None, "homography_inlier_ratio": None}
    if d0 is None or d1 is None or len(k0) < 8 or len(k1) < 8:
        return res
    knn = matcher.knnMatch(d0, d1, k=2)
    good = [m[0] for m in knn if len(m) == 2 and m[0].distance < 0.8 * m[1].distance]
    res["matches"] = len(good)
    if len(good) < 15:
        return res
    p0 = np.float64([k0[m.queryIdx].pt for m in good])
    p1 = np.float64([k1[m.trainIdx].pt for m in good])
    res["median_flow_px"] = float(np.median(np.linalg.norm(p1 - p0, axis=1)))
    Hm, hmask = cv2.findHomography(p0, p1, cv2.RANSAC, 2.0)
    if hmask is not None:
        res["homography_inlier_ratio"] = float(hmask.mean())
    n0 = _undistort(p0, K, dist)
    n1 = _undistort(p1, K, dist)
    f = float(K[0, 0])
    E, emask = cv2.findEssentialMat(n0, n1, np.eye(3), cv2.RANSAC, 0.999, 1.0 / f)
    if E is None or E.shape != (3, 3):
        return res
    inl, R, t, pmask = cv2.recoverPose(E, n0, n1, np.eye(3), mask=emask.copy())
    res["inliers"] = int(emask.sum())
    em = emask.ravel() > 0
    if em.sum() >= 8:
        rr = rotation_only_residual_deg(n0[em], n1[em])
        res["rotation_only_residual_deg_median"] = float(np.median(rr))
        res["rotation_only_above_thr"] = int((rr >= parallax_deg_thr).sum())
    res["rotation_deg"] = float(np.degrees(np.linalg.norm(cv2.Rodrigues(R)[0])))
    sel = (pmask.ravel() > 0)
    if sel.sum() < 5:
        return res
    P0 = np.hstack([np.eye(3), np.zeros((3, 1))])
    P1 = np.hstack([R, t.reshape(3, 1)])
    X = cv2.triangulatePoints(P0, P1, n0[sel].T, n1[sel].T)
    X = (X[:3] / X[3]).T
    C1 = (-R.T @ t).ravel()  # second camera centre in frame-0 coordinates
    z0 = X[:, 2]
    z1 = (R @ X.T + t.reshape(3, 1))[2]
    ok = (z0 > 0) & (z1 > 0) & np.isfinite(X).all(axis=1)
    X = X[ok]
    if len(X) == 0:
        return res
    r0 = X / np.linalg.norm(X, axis=1, keepdims=True)
    r1 = X - C1
    r1 /= np.linalg.norm(r1, axis=1, keepdims=True)
    ang = np.degrees(np.arccos(np.clip((r0 * r1).sum(axis=1), -1, 1)))
    res["triangulated"] = int(len(ang))
    res["triangulated_above_thr"] = int((ang >= parallax_deg_thr).sum())
    res["median_parallax_deg"] = float(np.median(ang))
    res["p90_parallax_deg"] = float(np.percentile(ang, 90))
    return res


def parallax(frames: Iterable[SlamFrame], K: np.ndarray, dist: np.ndarray, gaps=(4, 8, 16), stride: int = 4,
             max_frames: int | None = None, nfeatures: int = 1000,
             parallax_deg_thr: float = STELLA_PARALLAX_DEG_THR,
             min_triangulated: int = STELLA_MIN_TRIANGULATED) -> dict:
    """Pairs (i, i+gap) for i in range(0, n, stride). gap is in frames (at ~8 fps: 4 frames ~ 0.5 s)."""
    gray = []
    for i, f in enumerate(frames):
        if max_frames and i >= max_frames:
            break
        g = _decode_gray(f)
        if g is not None:
            gray.append(g)
    orb = cv2.ORB_create(nfeatures=nfeatures, scaleFactor=1.2, nlevels=6, fastThreshold=12)
    matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
    K = np.asarray(K, float)
    dist = np.asarray(dist, float).ravel()
    out = {"frames": len(gray), "thresholds": {"parallax_deg": parallax_deg_thr, "min_triangulated": min_triangulated,
                                                "source": "stella_vslam Initializer defaults"},
           "gaps": {}}
    for gap in gaps:
        pairs = []
        for i in range(0, len(gray) - gap, stride):
            r = two_view(gray[i], gray[i + gap], K, dist, orb, matcher, parallax_deg_thr)
            r["i"] = i
            pairs.append(r)
        if not pairs:
            continue
        static = [p for p in pairs if p["median_flow_px"] is None or p["median_flow_px"] < MIN_FLOW_PX]
        # feasible = enough triangulated points above the parallax threshold AND enough correspondences that a
        # pure rotation cannot explain (guards against essential-matrix fits on rotation-only pairs)
        feas = [p for p in pairs if p["triangulated_above_thr"] >= min_triangulated
                and p.get("rotation_only_above_thr", 0) >= min_triangulated
                and (p["median_flow_px"] or 0) >= MIN_FLOW_PX]
        moving = [p for p in pairs if (p["median_flow_px"] or 0) >= MIN_FLOW_PX]
        med_par = [p["median_parallax_deg"] for p in moving if p["median_parallax_deg"] is not None]
        rot = [p["rotation_deg"] for p in moving if p["rotation_deg"] is not None]
        out["gaps"][str(gap)] = {
            "pairs": len(pairs),
            "init_feasible_pairs": len(feas),
            "init_feasible_fraction": len(feas) / len(pairs),
            "static_fraction": len(static) / len(pairs),
            "first_feasible_frame": feas[0]["i"] if feas else None,
            "median_parallax_deg": _pct(med_par, 50),  # over moving pairs only
            "p90_parallax_deg": _pct(med_par, 90),
            "median_triangulated_above_thr": _pct([p["triangulated_above_thr"] for p in pairs], 50),
            "median_matches": _pct([p["matches"] for p in pairs], 50),
            "median_essential_inliers": _pct([p["inliers"] for p in pairs], 50),
            "median_homography_inlier_ratio": _pct([p["homography_inlier_ratio"] for p in moving
                                                    if p["homography_inlier_ratio"] is not None], 50),
            "median_rotation_deg": _pct(rot, 50),
            "median_rotation_only_residual_deg": _pct([p["rotation_only_residual_deg_median"] for p in moving
                                                       if p.get("rotation_only_residual_deg_median") is not None], 50),
            "median_flow_px": _pct([p["median_flow_px"] for p in pairs if p["median_flow_px"] is not None], 50),
        }
    return out


# --------------------------------------------------------------------------------------------- classification
# Reference thresholds are derived from sequences where stella_vslam is known to work (README §15 table);
# they are deliberately conservative and only used to *label* evidence, never to change a SLAM result.
MIN_FEASIBLE_FRACTION = 0.10  # at least 10 % of frame pairs (gap 8) must allow a two-view initialisation
MIN_SHARPNESS = 60.0  # median Laplacian variance at 320x240 (TUM QVGA control: see README)
MIN_KEYPOINTS = 150  # median FAST keypoints (threshold 12) per frame
MIN_MATCHES = 60  # median ORB matches on gap-4 pairs


def classify(quality: dict, par: dict, camera_source: str) -> dict:
    """Evidence labels per cause. Each entry: status in {ok, problem, unknown} + the numbers it is based on.

    LIMITATION (measured, README §15.3/15.4): on the MechDog camera (HFOV 32 deg) the parallax label did NOT predict
    the engine result - a hand-translated recording that stella_vslam mapped OK 2/2 was labelled "problem"
    (feasible 1 %, residual 0.23 deg). With a narrow field of view a sideways translation is almost
    indistinguishable from a yaw rotation over 4-16 frame gaps. Treat the parallax label as a comparison against
    reference data only, not as a verdict; the decisive evidence is the A/B engine comparison."""
    g4 = par["gaps"].get("4") or {}
    g8 = par["gaps"].get("8") or next(iter(par["gaps"].values()), {})
    feas = max((v["init_feasible_fraction"] for v in par["gaps"].values()), default=0.0)
    causes = {}
    causes["parallax"] = {
        "status": "problem" if feas < MIN_FEASIBLE_FRACTION else "ok",
        "caveat": "not predictive on narrow-FOV cameras (MechDog 32 deg): see README 15.4",
        "evidence": {"best_init_feasible_fraction": feas, "static_fraction_gap8": g8.get("static_fraction"),
                     "rotation_only_residual_deg_gap8": g8.get("median_rotation_only_residual_deg"),
                     "homography_inlier_ratio_gap8": g8.get("median_homography_inlier_ratio"), "median_parallax_deg_gap8": g8.get("median_parallax_deg"),
                     "median_rotation_deg_gap8": g8.get("median_rotation_deg"),
                     "threshold_feasible_fraction": MIN_FEASIBLE_FRACTION},
    }
    sharp = (quality.get("sharpness_laplacian_var") or {}).get("median")
    kp = (quality.get("fast_keypoints") or {}).get("median")
    m4 = g4.get("median_matches")
    iq_problem = [k for k, bad in (("sharpness", sharp is not None and sharp < MIN_SHARPNESS),
                                   ("keypoints", kp is not None and kp < MIN_KEYPOINTS),
                                   ("matches", m4 is not None and m4 < MIN_MATCHES)) if bad]
    causes["image_quality"] = {
        "status": "problem" if iq_problem else "ok",
        "failed_checks": iq_problem,
        "evidence": {"median_sharpness": sharp, "median_fast_keypoints": kp, "median_matches_gap4": m4,
                     "gaps_over_300ms": quality.get("gaps_over_300ms"), "input_fps": quality.get("input_fps"),
                     "near_identical_frames": quality.get("near_identical_frames")},
    }
    causes["calibration"] = {
        "status": "ok" if camera_source in ("calibrated", "tum_published", "synthetic") else "unknown",
        "evidence": {"camera_model_source": camera_source},
        "note": None if camera_source != "assumed" else "intrinsics are an ASSUMED HFOV; compare with a calibrated run",
    }
    return causes

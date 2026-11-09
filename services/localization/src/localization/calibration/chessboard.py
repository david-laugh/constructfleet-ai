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

    def calibrate(self, fix_k3: bool = True, prune_factor: float = 3.0, fix_principal_point: bool = False,
                  validation: list | None = None) -> CameraModel:
        """cv2.calibrateCameraExtended. Views whose RMS error exceeds `prune_factor` x the median view error are
        dropped once (blurred / mis-detected boards) and the calibration is repeated. Diagnostics -> self.report.

        fix_principal_point: cx, cy are fixed at the image centre (an ASSUMPTION, reported as such). Use when the
        principal point is not repeatable between halves of the data but fixing it does not worsen the error on
        independent sessions (MechDog GC2145, README §15.1).
        validation: [(name, obj_points, img_points)] from OTHER capture sessions -> hold-out reprojection error
        (board pose solved with solvePnP using the calibrated intrinsics, nothing else re-fitted)."""
        if self.views < self.min_views:
            raise RuntimeError(f"need at least {self.min_views} views, have {self.views}")
        flags = cv2.CALIB_FIX_K3 if fix_k3 else 0
        w, h = self.image_size
        K0 = None
        if fix_principal_point:
            flags |= cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_PRINCIPAL_POINT
            K0 = np.array([[float(w), 0, w / 2.0], [0, float(w), h / 2.0], [0, 0, 1.0]])
        obj, img = list(self.obj_points), list(self.img_points)

        def k0():
            return None if K0 is None else K0.copy()

        res = cv2.calibrateCameraExtended(obj, img, self.image_size, k0(), None, flags=flags)
        per_view = res[7].ravel()
        dropped = []
        med = float(np.median(per_view))
        keep = [i for i, e in enumerate(per_view) if e <= prune_factor * med]
        if len(keep) < len(obj) and len(keep) >= self.min_views:
            dropped = [{"view": i, "rms_px": float(per_view[i])} for i in range(len(obj)) if i not in keep]
            obj, img = [obj[i] for i in keep], [img[i] for i in keep]
            res = cv2.calibrateCameraExtended(obj, img, self.image_size, k0(), None, flags=flags)
            per_view = res[7].ravel()
        rms, K, dist, rvecs, tvecs, std_in = res[0], res[1], res[2], res[3], res[4], res[5].ravel()
        # board pose diversity (for the report): distance and tilt of the board w.r.t. the optical axis
        dists = [float(np.linalg.norm(t)) for t in tvecs]
        tilts = [float(np.degrees(np.arccos(abs(cv2.Rodrigues(r)[0][2, 2])))) for r in rvecs]
        pts = np.concatenate([p.reshape(-1, 2) for p in img])
        gx = np.clip((pts[:, 0] / w * 4).astype(int), 0, 3)
        gy = np.clip((pts[:, 1] / h * 3).astype(int), 0, 2)
        cover = np.zeros((3, 4), bool)
        cover[gy, gx] = True
        names = ["fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2", "k3"]
        self.report = {
            "rms_reprojection_px": float(rms),
            "views_used": len(obj), "views_dropped": dropped,
            "per_view_rms_px": {"median": float(np.median(per_view)), "max": float(per_view.max())},
            "std_dev": {n: float(v) for n, v in zip(names, std_in[:9])},
            "fx_rel_std": float(std_in[0] / K[0, 0]),
            "board_distance_m": {"min": min(dists), "max": max(dists)},
            "board_tilt_deg": {"min": min(tilts), "max": max(tilts), "median": float(np.median(tilts))},
            "image_coverage_4x3": float(cover.mean()),
            "flags": {"fix_k3": fix_k3, "fix_principal_point": fix_principal_point},
            "split_half": split_half(obj, img, self.image_size, flags, K0),
            "holdout": [dict(session=n, **holdout_error(K, dist, o, i)) for n, o, i in (validation or [])],
        }
        self.report["quality"] = grade(self.report)
        note = (f"chessboard {self.cols}x{self.rows} inner corners, square {self.square_m} m, "
                f"{len(obj)} views (of {self.views})")
        if fix_principal_point:
            note += "; principal point FIXED at the image centre (assumed, not measured)"
        return CameraModel(K=K, dist=dist.ravel(), image_size=self.image_size, source="calibrated",
                           rms_reprojection_px=float(rms), note=note)


def holdout_error(K, dist, obj, img) -> dict:
    errs = []
    for ob, im in zip(obj, img):
        ok, rv, tv = cv2.solvePnP(ob, im, K, dist)
        if not ok:
            continue
        pr, _ = cv2.projectPoints(ob, rv, tv, K, dist)
        errs.append(float(np.sqrt(np.mean(np.sum((pr.reshape(-1, 2) - im.reshape(-1, 2)) ** 2, axis=1)))))
    return {"views": len(errs), "median_px": float(np.median(errs)) if errs else None,
            "rms_px": float(np.sqrt(np.mean(np.square(errs)))) if errs else None}


def split_half(obj, img, image_size, flags, K0=None) -> dict:
    """Repeatability: calibrate even and odd views separately. OpenCV's std-devs assume a perfect model and
    independent errors; on a MechDog capture with mostly fronto-parallel far boards they reported 0.6 % fx
    uncertainty while the two halves differed by 10 % in fx and 20 px in cx (README §15.1)."""
    out = {}
    for name, sl in (("even", slice(0, None, 2)), ("odd", slice(1, None, 2))):
        o, i = obj[sl], img[sl]
        if len(o) < 6:
            return {"available": False}
        r = cv2.calibrateCamera(o, i, image_size, None if K0 is None else K0.copy(), None, flags=flags)
        K = r[1]
        out[name] = {"views": len(o), "rms_px": float(r[0]), "fx": float(K[0, 0]), "fy": float(K[1, 1]),
                     "cx": float(K[0, 2]), "cy": float(K[1, 2])}
    e, o = out["even"], out["odd"]
    out["available"] = True
    out["fx_rel_diff"] = abs(e["fx"] - o["fx"]) / ((e["fx"] + o["fx"]) / 2)
    out["pp_diff_px"] = float(np.hypot(e["cx"] - o["cx"], e["cy"] - o["cy"]))
    return out


def grade(r: dict) -> dict:
    """Acceptance rules for this PoC (stated, not tuned to a result)."""
    sh = r.get("split_half") or {}
    fixed_pp = (r.get("flags") or {}).get("fix_principal_point")
    checks = {
        "rms_below_1px": r["rms_reprojection_px"] < 1.0,
        "views_ge_15": r["views_used"] >= 15,
        "coverage_ge_0.75": r["image_coverage_4x3"] >= 0.75,
        "tilt_range_ge_20deg": r["board_tilt_deg"]["max"] - r["board_tilt_deg"]["min"] >= 20.0,
        "fx_std_below_2pct": r["fx_rel_std"] < 0.02,
        # repeatability between the even / odd halves of the views
        "split_half_fx_within_3pct": bool(sh.get("available")) and sh["fx_rel_diff"] < 0.03,
    }
    if fixed_pp:
        # the principal point is not estimated; instead the model must generalise to independent sessions
        ho = [x for x in r.get("holdout") or [] if x.get("median_px") is not None]
        checks["holdout_session_available"] = len(ho) > 0
        checks["holdout_median_below_0.5px"] = bool(ho) and all(x["median_px"] < 0.5 for x in ho)
    else:
        checks["split_half_principal_point_within_8px"] = bool(sh.get("available")) and sh["pp_diff_px"] < 8.0
    return {"accepted": all(checks.values()), "checks": checks,
            "assumptions": ["principal point fixed at image centre"] if fixed_pp else []}

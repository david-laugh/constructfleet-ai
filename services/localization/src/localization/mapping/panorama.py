"""Orientation-based cylindrical 360-degree panorama (Phase B).

Each frame is warped onto a unit cylinder around the camera centre and placed at the column given by
its ESTIMATED yaw (no additional image-to-image alignment). Pitch/roll and the small translation of the
walking robot are ignored, so seams/ghosting indicate where the rotation-only model breaks down.

Panorama column <-> bearing (CCW positive, 0 = scan start direction):
    col = W/2 - bearing * f        (left edge = +180 deg, centre = start direction, right edge = -180 deg)

Alignment error (diagnostic): when a frame is inserted, its warped strip is phase-correlated with the
panorama already accumulated in the overlapping columns. The column offset (deg) is the alignment error
of the yaw used for placement. Note: a focal-length (scale) error is self-consistent between neighbouring
frames (warp and yaw use the same f) and does NOT show up locally - it shows up when a bearing is observed
again one (estimated) turn later ("cross_turn" overlap). Cross-turn overlaps that do not verify are not
blended: the first observation is kept and the duplicate is counted (conflicting / unverified).

Entries (original JPEG + keyframe reference) are kept so the panorama can be re-rendered after a loop
closure correction with the corrected yaws.
"""

from __future__ import annotations

import math

import cv2
import numpy as np

from localization.calibration.model import CameraModel
from localization.common import wrap_pi


ALIGN_MIN_OVERLAP_PX = 40
ALIGN_MIN_RESPONSE = 0.08
CROSS_TURN_MAX_ERR_DEG = 3.0
MAX_ENTRIES = 600


class CylindricalPanorama:
    def __init__(self, camera: CameraModel, check_duplicates: bool = True, keep_entries: bool = True,
                 dedupe_features: bool = True):
        self.camera = camera
        self.f = camera.fx
        w, h = camera.image_size
        self.W = int(round(2 * math.pi * self.f))
        self.H = h
        self.half = math.atan2(w / 2.0, self.f)  # half HFOV
        self.cw = int(2 * self.half * self.f)
        self.check_duplicates = check_duplicates
        self.keep_entries = keep_entries
        self.dedupe_features = dedupe_features
        self._build_maps()
        self.reset()

    def reset(self) -> None:
        self.acc = np.zeros((self.H, self.W, 3), np.float32)
        self.wsum = np.zeros((self.H, self.W), np.float32)
        self.coverage = np.zeros(360, bool)  # 1-degree bins over bearing [-180, 180)
        self.frames_added = 0
        self.features: list[tuple[float, float]] = []  # (bearing_rad, row_px) of strong features
        self._feat_bins: set[tuple[int, int]] = set()
        self.col_first_yaw = np.full(self.W, np.nan)  # unwrapped yaw of the frame that first wrote a column
        self.alignment: list[dict] = []  # one record per insertion with an overlap
        self.entries: list[dict] = []
        self.rerendered_with: str | None = None

    def _build_maps(self) -> None:
        cols = np.arange(self.cw, dtype=np.float64)
        rows = np.arange(self.H, dtype=np.float64)
        theta = (cols - self.cw / 2.0) / self.f
        hgt = (rows - self.H / 2.0) / self.f
        T, Hh = np.meshgrid(theta, hgt)
        pts = np.stack([np.sin(T), Hh, np.cos(T)], axis=-1).reshape(-1, 1, 3)
        proj, _ = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), self.camera.K, self.camera.dist)
        proj = proj.reshape(self.H, self.cw, 2).astype(np.float32)
        self.map_x, self.map_y = proj[..., 0].copy(), proj[..., 1].copy()
        w, h = self.camera.image_size
        valid = (self.map_x >= 0) & (self.map_x <= w - 1) & (self.map_y >= 0) & (self.map_y <= h - 1)
        feather = np.clip(1.0 - np.abs(T) / self.half, 0.0, 1.0) ** 1.5
        self.weight = (valid * (0.05 + feather)).astype(np.float32)

    def col_of(self, bearing_rad: float) -> float:
        return (self.W / 2.0 - wrap_pi(bearing_rad) * self.f) % self.W

    def add(self, image: np.ndarray, yaw_rad: float, feature_pts: np.ndarray | None = None,
            bearings: np.ndarray | None = None, kf_id: int | None = None, rel_rad: float | None = None,
            seq: int | None = None, _store: bool = True) -> dict:
        """Insert a frame at `yaw_rad`. Returns the alignment record ({} if there was no overlap)."""
        if _store and self.keep_entries:
            ok, enc = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 90])
            if ok:
                self.entries.append({"jpeg": enc.tobytes(), "yaw": yaw_rad, "kf_id": kf_id, "rel": rel_rad,
                                     "seq": seq, "bearings": None if bearings is None else np.array(bearings)})
                if len(self.entries) > MAX_ENTRIES:
                    self.entries.pop(0)
        warped = cv2.remap(image, self.map_x, self.map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
        col0 = int(round(self.W / 2.0 - wrap_pi(yaw_rad) * self.f - self.cw / 2.0))
        cols = (col0 + np.arange(self.cw)) % self.W
        rec = self._alignment(warped, cols, yaw_rad, seq)
        blend = not (self.check_duplicates and rec.get("kind") == "cross_turn" and rec.get("verdict") != "consistent")
        rec["blended"] = blend if rec else True
        if blend:
            self.acc[:, cols] += warped.astype(np.float32) * self.weight[..., None]
            self.wsum[:, cols] += self.weight
            first = np.isnan(self.col_first_yaw[cols]) & (self.weight.max(axis=0) > 0.06)
            self.col_first_yaw[cols[first]] = yaw_rad
        else:
            # duplicate not verified: keep the first observation, paint only never-observed columns
            empty = self.wsum[:, cols].max(axis=0) <= 1e-6
            if empty.any():
                c = cols[empty]
                self.acc[:, c] += warped[:, empty].astype(np.float32) * self.weight[:, empty][..., None]
                self.wsum[:, c] += self.weight[:, empty]
                first = np.isnan(self.col_first_yaw[c]) & (self.weight[:, empty].max(axis=0) > 0.06)
                self.col_first_yaw[c[first]] = yaw_rad
        lo = math.degrees(yaw_rad - self.half)
        hi = math.degrees(yaw_rad + self.half)
        for d in range(int(math.floor(lo)), int(math.ceil(hi))):
            self.coverage[(d + 180) % 360] = True
        self.frames_added += 1
        if blend and bearings is not None and len(bearings):
            # strongest features only (caller passes them sorted / subsampled)
            theta = np.arctan2(bearings[:, 0], bearings[:, 2])
            elev = bearings[:, 1] / np.hypot(bearings[:, 0], bearings[:, 2])
            for t, e in zip(theta, elev):
                b, r = yaw_rad - float(t), float(e * self.f + self.H / 2.0)
                if self.dedupe_features:
                    key = (int(round(math.degrees(wrap_pi(b)) * 2)), int(round(r / 3)))
                    if key in self._feat_bins:
                        continue  # same bearing/row already shown: re-observation, not a new feature
                    self._feat_bins.add(key)
                self.features.append((b, r))
            if len(self.features) > 6000:
                self.features = self.features[-6000:]
        if rec:
            self.alignment.append(rec)
            self.alignment = self.alignment[-2000:]
        return rec

    # ------------------------------------------------------------ alignment
    def _alignment(self, warped: np.ndarray, cols: np.ndarray, yaw_rad: float, seq) -> dict:
        have = self.wsum[:, cols].max(axis=0) > 1e-6
        valid = self.weight.max(axis=0) > 0.06
        ov = have & valid
        if ov.sum() < ALIGN_MIN_OVERLAP_PX:
            return {}
        # largest contiguous overlap run (strip-local columns)
        idx = np.flatnonzero(ov)
        splits = np.flatnonzero(np.diff(idx) > 1)
        runs = np.split(idx, splits + 1)
        run = max(runs, key=len)
        if len(run) < ALIGN_MIN_OVERLAP_PX:
            return {}
        pc = cols[run]
        first = self.col_first_yaw[pc]
        first = first[~np.isnan(first)]
        kind = "cross_turn" if (len(first) and np.median(np.abs(first - yaw_rad)) > math.pi) else "same_turn"
        pano = (self.acc[:, pc] / np.maximum(self.wsum[:, pc], 1e-6)[..., None]).astype(np.float32)
        cur = warped[:, run].astype(np.float32)
        a = _grad(pano)
        b = _grad(cur)
        rows = slice(int(self.H * 0.1), int(self.H * 0.9))
        a, b = a[rows], b[rows]
        win = cv2.createHanningWindow((a.shape[1], a.shape[0]), cv2.CV_32F)
        (dx, dy), resp = cv2.phaseCorrelate(a, b, win)
        err = -dx / self.f  # error = placement yaw - yaw supported by the image content (tested)
        rec = {"seq": seq, "kind": kind, "overlap_px": int(len(run)), "response": float(resp),
               "error_deg": float(math.degrees(err)), "dy_px": float(dy)}
        if resp < ALIGN_MIN_RESPONSE:
            rec["verdict"] = "unverified"  # too little texture / too different to measure
        elif abs(rec["error_deg"]) <= CROSS_TURN_MAX_ERR_DEG:
            rec["verdict"] = "consistent"
        else:
            rec["verdict"] = "conflicting"
        return rec

    def alignment_summary(self) -> dict:
        out = {}
        for kind in ("same_turn", "cross_turn"):
            rs = [r for r in self.alignment if r.get("kind") == kind]
            ok = [abs(r["error_deg"]) for r in rs if r["verdict"] != "unverified"]
            out[kind] = {
                "insertions": len(rs),
                "measured": len(ok),
                "median_abs_error_deg": float(np.median(ok)) if ok else None,
                "p90_abs_error_deg": float(np.percentile(ok, 90)) if ok else None,
                "consistent": sum(r["verdict"] == "consistent" for r in rs),
                "conflicting": sum(r["verdict"] == "conflicting" for r in rs),
                "unverified": sum(r["verdict"] == "unverified" for r in rs),
                "not_blended": sum(not r.get("blended", True) for r in rs),
            }
        out["rerendered_with"] = self.rerendered_with
        out["yaw_scale_check"] = yaw_scale_check(out["cross_turn"])
        return out

    def with_camera(self, camera: CameraModel) -> "CylindricalPanorama":
        """New (empty) panorama with another projection camera that keeps this panorama's entries."""
        p = CylindricalPanorama(camera, check_duplicates=self.check_duplicates, keep_entries=self.keep_entries,
                                dedupe_features=self.dedupe_features)
        p.entries = list(self.entries)
        return p

    def rerender(self, yaw_of_entry, label: str) -> dict:
        """Rebuild from the stored entries with new yaws (e.g. after a loop-closure correction).
        yaw_of_entry(entry) -> yaw_rad or None (None keeps the stored yaw)."""
        entries = list(self.entries)
        self.reset()
        for e in entries:
            img = cv2.imdecode(np.frombuffer(e["jpeg"], np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                continue
            y = yaw_of_entry(e)
            e2 = dict(e, yaw=e["yaw"] if y is None else y)
            self.add(img, e2["yaw"], bearings=e["bearings"], kf_id=e["kf_id"], rel_rad=e["rel"], seq=e["seq"],
                     _store=False)
            self.entries.append(e2)
        self.rerendered_with = label
        return self.alignment_summary()

    @property
    def coverage_percent(self) -> float:
        return float(self.coverage.mean() * 100.0)

    def coverage_segments(self) -> list[list[int]]:
        """Observed bearing intervals in degrees, e.g. [[-180, -30], [10, 90]]."""
        segs, start = [], None
        for i, c in enumerate(list(self.coverage) + [False]):
            if c and start is None:
                start = i
            elif not c and start is not None:
                segs.append([start - 180, i - 180])
                start = None
        return segs

    def render(self, current_yaw: float | None = None, draw_features: bool = True,
               max_width: int | None = None) -> np.ndarray:
        img = np.zeros((self.H, self.W, 3), np.uint8)
        m = self.wsum > 1e-6
        img[m] = np.clip(self.acc[m] / self.wsum[m][:, None], 0, 255).astype(np.uint8)
        # unobserved columns: hatched dark overlay
        unobs = ~m.any(axis=0)
        if unobs.any():
            hatch = np.full((self.H, self.W, 3), 40, np.uint8)
            yy, xx = np.mgrid[0:self.H, 0:self.W]
            hatch[((xx + yy) // 6) % 2 == 0] = 60
            img[:, unobs] = hatch[:, unobs]
        if draw_features:
            for b, r in self.features[-3000:]:
                c = int(self.col_of(b))
                if 0 <= r < self.H:
                    cv2.circle(img, (c, int(r)), 1, (0, 255, 120), -1)
        # bearing grid (every 30 deg)
        for deg in range(-180, 180, 30):
            c = int(self.col_of(math.radians(deg)))
            cv2.line(img, (c, 0), (c, 8), (255, 255, 255), 1)
            cv2.putText(img, f"{deg:+d}", (c + 2, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1,
                        cv2.LINE_AA)
        c0 = int(self.col_of(0.0))
        cv2.line(img, (c0, 0), (c0, self.H - 1), (0, 200, 255), 1)
        cv2.putText(img, "START", (c0 + 3, self.H - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 200, 255), 1, cv2.LINE_AA)
        if current_yaw is not None:
            cc = int(self.col_of(current_yaw))
            cv2.line(img, (cc, 0), (cc, self.H - 1), (60, 60, 255), 2)
        if max_width and self.W > max_width:
            s = max_width / self.W
            img = cv2.resize(img, (max_width, int(self.H * s)), interpolation=cv2.INTER_AREA)
        return img


def loop_scaled_camera(camera: CameraModel, scale: float) -> CameraModel:
    """Projection camera for a panorama drawn with loop-scale-corrected yaw. Yaw measured with fx is `scale`
    times too large -> the yaw-consistent focal length is fx * scale. NOT a calibration (source label says so);
    used only so that warp and corrected placement agree (real robot run: 9.4 deg -> 0.21 deg alignment)."""
    K = camera.K.copy()
    K[0, 0] *= scale
    K[1, 1] *= scale
    return CameraModel(K=K, dist=camera.dist.copy(), image_size=tuple(camera.image_size),
                       source="loop_scale_implied")


def yaw_scale_check(cross: dict, min_insertions: int = 5) -> dict:
    """Views placed one ESTIMATED turn after the first view should show the same scene. If they mostly do
    not verify, the estimated yaw magnitude is wrong (e.g. assumed HFOV too wide, walking parallax)."""
    n = cross.get("insertions", 0)
    if n < min_insertions:
        return {"verdict": None, "reason": f"fewer than {min_insertions} views beyond one estimated turn"}
    measured = cross.get("consistent", 0) + cross.get("conflicting", 0)  # unverified = no evidence either way
    if measured < 3:
        return {"verdict": None, "reason": "fewer than 3 verifiable overlaps (weak texture)", "insertions": n}
    ok = cross.get("consistent", 0) / measured
    if ok >= 0.7:
        v = "consistent"
    elif ok <= 0.3:
        v = "inconsistent"
    else:
        v = "inconclusive"
    return {"verdict": v, "consistent_fraction": ok, "insertions": n, "verifiable": measured,
            "meaning": {"consistent": "the scene repeats after one estimated turn: yaw magnitude plausible",
                        "inconsistent": "the scene does NOT repeat after one estimated turn: yaw magnitude likely "
                                        "wrong (scale error), no loop closure possible",
                        "inconclusive": "mixed evidence"}[v]}


def _grad(img: np.ndarray) -> np.ndarray:
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    g = cv2.GaussianBlur(g.astype(np.float32), (0, 0), 1.0)
    return cv2.magnitude(cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1))

"""Marker observation -> absolute robot pose in the map frame (frame chain: geometry.py).

Pose model (default ``planar``): a MechDog stands on a flat floor, so its body has 3 degrees of freedom in the map
(x, y, yaw); camera height / pitch / roll come from the mount. The 4 corners of a small tag constrain a free 6-DoF
pose badly: the two IPPE solutions of a frontal, far tag differ by a +-tilt "flip" and BOTH are wrong in height
(seen in simulation: +-7 deg at 1.2 m, camera 14 cm too high). The planar model fixes this:

    1. solvePnPGeneric(SOLVEPNP_IPPE_SQUARE) -> up to 2 six-DoF solutions (initial guesses + diagnostics)
    2. Levenberg-Marquardt over (x, y, yaw) of base_link [+ z when the camera or tag height is not measured],
       minimising the corner reprojection error with T_map_cam = T_map_base @ T_base_cam (mount)
    3. the planar fit with the lowest error wins; two different minima with similar error = ambiguity (reject)
    4. a planar fit error much larger than the free 6-DoF error means the level/mount/marker assumptions are
       violated (wrong marker pose, tilted print ...) -> reject

``free6dof`` keeps the raw IPPE solution (tilt-based disambiguation) for comparison.

Several markers in one frame: per-marker poses must agree; only the largest consistent group (strict majority) is
used, in one joint planar fit over all its corners. Conflicting markers are rejected and reported, never averaged.

Uncertainty: covariance of the LM fit (sigma^2 (J^T J)^-1, sigma = max(fit RMS, pixel floor)) plus mount / size
terms. It is an estimate from the image geometry, not a validated error model (M1 in the experiment guide).
"""
from __future__ import annotations

import os

import math
from dataclasses import asdict, dataclass, field

import cv2
import numpy as np

from localization.apriltag.detector import FrameDetections, TagDetection
from localization.apriltag.geometry import (ang_diff, inv_T, make_T, planar, rot_z, rvec_tvec_to_T,
                                            tag_object_points, tilt_deg, wrap)
from localization.apriltag.layout import MarkerLayout
from localization.apriltag.rig import RobotRig


@dataclass
class PoseConfig:
    pose_model: str = "planar"            # planar | free6dof
    max_reproj_px: float = field(default_factory=lambda: float(os.environ.get("DG_MAX_REPROJ_PX", "2.0")))  # 12-02: 현장 조정 가능
    min_side_px: float = 12.0
    max_range_m: float = 3.0
    max_view_angle_deg: float = 65.0      # angle between the tag normal and the line of sight
    max_tilt_deg: float = 15.0            # free6dof only: body tilt implied by the solution
    planar_vs_free_px: float = field(default_factory=lambda: float(os.environ.get("DG_PLANAR_VS_FREE_PX", "1.5")))  # planar error may exceed the free 6-DoF error by this much (12-02: 현장 조정 가능)
    height_tol_m: float = 0.06            # z-free planar fit: |camera height - mount height| (both known)
    ambiguity_ratio: float = 1.3          # two planar minima with error ratio below this ...
    ambiguity_same_m: float = 0.03        # ... and farther apart than this / ambiguity_same_deg = ambiguous
    ambiguity_same_deg: float = 3.0
    consistency_m: float = 0.10           # markers in one frame must agree within this ...
    consistency_deg: float = 10.0         # ... and this
    prior_gate_m: float = 0.25            # pick-by-prior tolerance (ambiguity / conflict resolution only)
    px_sigma_floor: float = 0.5
    reject_flags: tuple = ("not_convex",)
    field_margin_m: float = 0.04          # body centre at least this far inside the field walls
    max_pos_std_m: float = field(default_factory=lambda: float(os.environ.get("DG_MAX_POS_STD_M", "0.20")))  # weaker geometry than this is not a fix (12-02: 현장 조정 가능)


@dataclass
class TagPoseCandidate:
    marker_id: int
    T_map_cam: np.ndarray
    T_map_base: np.ndarray
    reproj_px: float
    free_reproj_px: float     # best free 6-DoF IPPE error (diagnostic)
    free_tilt_deg: float      # body tilt implied by that 6-DoF solution (diagnostic)
    ambiguity: str            # unique | converged | resolved_by_prior | unresolved
    range_m: float
    view_angle_deg: float
    cam_height_m: float
    side_px: float
    size_source: str
    pos_std_m: float
    yaw_std_rad: float
    z_free: bool = False
    accepted: bool = True
    reason: str | None = None
    corners: np.ndarray | None = None
    alternatives: list = field(default_factory=list)  # feasible planar minima (params), best first

    @property
    def base2d(self) -> tuple[float, float, float]:
        return planar(self.T_map_base)

    @property
    def cam2d(self) -> tuple[float, float, float]:
        """Camera position with the BODY heading (the point SLAM tracks; see fusion.py)."""
        return float(self.T_map_cam[0, 3]), float(self.T_map_cam[1, 3]), self.base2d[2]

    def to_dict(self) -> dict:
        x, y, yaw = self.base2d
        return {"marker_id": self.marker_id, "x_m": round(x, 4), "y_m": round(y, 4),
                "yaw_deg": round(math.degrees(yaw), 2), "reproj_px": round(self.reproj_px, 3),
                "free_reproj_px": round(self.free_reproj_px, 3), "free_tilt_deg": round(self.free_tilt_deg, 2),
                "ambiguity": self.ambiguity, "range_m": round(self.range_m, 3),
                "view_angle_deg": round(self.view_angle_deg, 1), "cam_height_m": round(self.cam_height_m, 3),
                "side_px": round(self.side_px, 1), "size_source": self.size_source,
                "pos_std_m": round(self.pos_std_m, 4), "yaw_std_deg": round(math.degrees(self.yaw_std_rad), 2),
                "z_free": self.z_free, "accepted": self.accepted, "reason": self.reason}


@dataclass
class TagFix:
    """One absolute pose measurement of a robot from the markers of ONE camera frame."""

    robot_id: str
    stamp: float
    seq: int
    frame_id: str
    base: tuple                # (x, y, yaw) of base_link in map
    cam: tuple                 # (x, y, yaw_body) camera point in map
    pos_std_m: float
    yaw_std_rad: float
    marker_ids: list
    method: str                # single | joint
    reproj_px: float
    candidates: list = field(default_factory=list)   # dicts of every candidate incl. rejected ones
    size_source: str = "measured"
    timestamp_basis: str = "pc_receive"
    source: str = "apriltag"

    def to_dict(self) -> dict:
        d = asdict(self)
        d["base"] = [round(self.base[0], 4), round(self.base[1], 4), round(self.base[2], 5)]
        d["cam"] = [round(self.cam[0], 4), round(self.cam[1], 4), round(self.cam[2], 5)]
        d["yaw_deg"] = round(math.degrees(self.base[2]), 2)
        return d

    @classmethod
    def from_dict(cls, d: dict) -> "TagFix":
        keys = ("robot_id", "stamp", "seq", "frame_id", "base", "cam", "pos_std_m", "yaw_std_rad", "marker_ids",
                "method", "reproj_px", "candidates", "size_source", "timestamp_basis", "source")
        kw = {k: d[k] for k in keys if k in d}
        kw["base"], kw["cam"] = tuple(kw["base"]), tuple(kw["cam"])
        return cls(**kw)


@dataclass
class SolveResult:
    fix: TagFix | None
    candidates: list
    status: str                 # fix | no_markers | all_rejected | conflict
    reason: str | None = None

    def to_dict(self) -> dict:
        return {"status": self.status, "reason": self.reason, "fix": self.fix.to_dict() if self.fix else None,
                "candidates": [c.to_dict() for c in self.candidates]}


# ------------------------------------------------------------------------------------------ planar fit
def _project(p, obj_map, K, dist, T_base_cam, z_fixed):
    x, y, yaw = p[0], p[1], p[2]
    z = p[3] if len(p) > 3 else z_fixed
    T_cam_map = inv_T(make_T(rot_z(yaw), [x, y, z]) @ T_base_cam)
    rvec, _ = cv2.Rodrigues(T_cam_map[:3, :3])
    proj, _ = cv2.projectPoints(obj_map, rvec, T_cam_map[:3, 3], K, dist)
    return proj.reshape(-1)


def refine_planar(obj_map: np.ndarray, img: np.ndarray, K, dist, T_base_cam, init, z_free: bool,
                  iters: int = 30):
    """LM over base (x, y, yaw[, z]). Returns (params, rms_px, covariance of params (unit pixel variance))."""
    obs = img.reshape(-1).astype(np.float64)
    p = np.array(init[:4] if z_free else init[:3], float)
    z0 = 0.0

    def res(q):
        return _project(q, obj_map, K, dist, T_base_cam, z0) - obs

    r = res(p)
    lam = 1e-3
    for _ in range(iters):
        J = np.empty((r.size, p.size))
        for j in range(p.size):
            dp = np.zeros_like(p)
            dp[j] = 1e-6
            J[:, j] = (res(p + dp) - r) / 1e-6
        A, g = J.T @ J, J.T @ r
        improved = False
        for _ in range(8):
            step = -np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-9), g)
            q = p + step
            q[2] = wrap(q[2])
            rq = res(q)
            if rq @ rq < r @ r:
                p, r, lam, improved = q, rq, max(lam / 5, 1e-7), True
                break
            lam *= 10
        if not improved or np.abs(step).max() < 1e-7:
            break
    J = np.empty((r.size, p.size))
    for j in range(p.size):
        dp = np.zeros_like(p)
        dp[j] = 1e-6
        J[:, j] = (res(p + dp) - r) / 1e-6
    try:
        cov = np.linalg.inv(J.T @ J)
    except np.linalg.LinAlgError:
        cov = np.full((p.size, p.size), np.inf)
    rms = float(np.sqrt(np.mean(r.reshape(-1, 2) ** 2) * 2))
    return p, rms, cov


class TagPoseEstimator:
    def __init__(self, layout: MarkerLayout, rig: RobotRig, cfg: PoseConfig | None = None):
        self.layout, self.rig, self.cfg = layout, rig, cfg or PoseConfig()
        self.markers = layout.usable_markers()
        self.T_base_cam = rig.mount.T_base_cam()
        self.T_cam_base = inv_T(self.T_base_cam)

    def _z_free(self, marker_ids) -> bool:
        """Heights unknown -> z is fitted (base_link origin = body centre on the floor, so z = 0 when known)."""
        if self.rig.mount.height_m is None:
            return True
        return any(self.markers[i].measured.get("z_m") is None for i in marker_ids)

    def _map_corners(self, marker_id: int) -> np.ndarray:
        m = self.markers[marker_id]
        size, _ = m.size(self.layout.allow_nominal_size)
        return (m.T_map_tag() @ np.c_[tag_object_points(size), np.ones(4)].T).T[:, :3]

    def _std(self, cov, rms, z_free, size_src, rng):
        sigma = max(rms, self.cfg.px_sigma_floor)
        c = cov * sigma ** 2
        pos = math.sqrt(max(np.linalg.eigvalsh(c[:2, :2]).max(), 0.0)) if np.isfinite(c[:2, :2]).all() else math.inf
        yaw = math.sqrt(max(c[2, 2], 0.0)) if np.isfinite(c[2, 2]) else math.inf
        st = self.rig.mount.status
        pos += 0.004 if st.get("x") == "measured" and st.get("y") == "measured" else 0.01
        if st.get("pitch") != "measured":
            pos += 0.005 * rng  # an assumed pitch biases the range a little
        if size_src == "nominal":
            pos += 0.03 * rng
        return pos, yaw + math.radians(0.3)

    # ---------------------------------------------------------------- per marker
    def candidate(self, det: TagDetection, rig: RobotRig, prior=None) -> TagPoseCandidate | None:
        m = self.markers.get(det.marker_id)
        if m is None:
            return None
        size, size_src = m.size(self.layout.allow_nominal_size)
        K, dist = rig.camera.K, rig.camera.dist
        img = det.corners.reshape(4, 1, 2).astype(np.float64)
        n, rvecs, tvecs, errs = cv2.solvePnPGeneric(tag_object_points(size), img, K, dist,
                                                    flags=cv2.SOLVEPNP_IPPE_SQUARE)
        T_map_tag = m.T_map_tag()
        free = []
        for i in range(n):
            T_cam_tag = rvec_tvec_to_T(rvecs[i], tvecs[i])
            if T_cam_tag[2, 3] > 0:
                T_map_cam = T_map_tag @ inv_T(T_cam_tag)
                free.append((float(np.ravel(errs)[i]), T_map_cam, T_map_cam @ self.T_cam_base))
        if not free:
            return None
        free.sort(key=lambda s: s[0])
        z_free = self._z_free([m.id])
        if self.cfg.pose_model == "free6dof":
            err, T_map_cam, T_map_base, amb = self._pick_free(free, prior)
            cov = None
        else:
            obj_map = self._map_corners(m.id)
            fits = []
            for _, _, T_mb in free:
                x, y, yaw = planar(T_mb)
                p, rms, cov_i = refine_planar(obj_map, det.corners, K, dist, self.T_base_cam,
                                              (x, y, yaw, float(T_mb[2, 3])), z_free)
                fits.append((rms, p, cov_i))
            fits, amb = self._choose(fits, prior)
            if not fits:
                return self._infeasible(m, det, free, size_src)
            err, p, cov = fits[0]
            T_map_base = make_T(rot_z(p[2]), [p[0], p[1], p[3] if z_free else 0.0])
            T_map_cam = T_map_base @ self.T_base_cam
        T_cam_tag = inv_T(T_map_cam) @ T_map_tag
        t = T_cam_tag[:3, 3]
        rng = float(np.linalg.norm(t))
        view = math.degrees(math.acos(max(-1.0, min(1.0, float(-T_cam_tag[:3, 2] @ (t / rng))))))
        if cov is None:  # free6dof: geometric heuristic
            sigma_px = max(err, self.cfg.px_sigma_floor)
            pos_std = 2.0 * rng * sigma_px / max(det.side_px, 1.0) * (1.0 + view / 45.0) + 0.02
            yaw_std = math.radians(1.0) + 4.0 * sigma_px / max(det.side_px, 1.0) * (1.0 + view / 30.0)
        else:
            pos_std, yaw_std = self._std(cov, err, z_free, size_src, rng)
        c = TagPoseCandidate(m.id, T_map_cam, T_map_base, err, free[0][0], tilt_deg(free[0][2]), amb, rng, view,
                             float(T_map_cam[2, 3]), det.side_px, size_src, pos_std, yaw_std, z_free,
                             corners=det.corners,
                             alternatives=[] if cov is None else [list(f[1]) for f in fits])
        self._gate(c, det, m)
        return c

    def _feasible(self, p) -> bool:
        """The body centre must be inside the field (a mirror solution often puts it in / behind a wall)."""
        W, H, mg = self.layout.site.width_m, self.layout.site.height_m, self.cfg.field_margin_m
        return mg <= p[0] <= W - mg and mg <= p[1] <= H - mg

    def _choose(self, fits, prior):
        """Feasible fits sorted by error; ambiguity = a second, different feasible minimum fitting as well."""
        fits = sorted((f for f in fits if self._feasible(f[1])), key=lambda f: f[0])
        uniq = []
        for f in fits:
            if all(math.hypot(f[1][0] - u[1][0], f[1][1] - u[1][1]) > self.cfg.ambiguity_same_m
                   or math.degrees(ang_diff(f[1][2], u[1][2])) > self.cfg.ambiguity_same_deg for u in uniq):
                uniq.append(f)
        if len(uniq) <= 1:
            return uniq, "unique" if len(fits) <= 1 else "converged"
        (r0, p0, _), (r1, p1, _) = uniq[0], uniq[1]
        if r1 >= self.cfg.ambiguity_ratio * r0 + 0.1:
            return uniq, "resolved_by_error"
        if prior is not None:
            d0 = math.hypot(p0[0] - prior[0], p0[1] - prior[1])
            d1 = math.hypot(p1[0] - prior[0], p1[1] - prior[1])
            if min(d0, d1) <= self.cfg.prior_gate_m:
                return (uniq if d0 <= d1 else [uniq[1], uniq[0]] + uniq[2:]), "resolved_by_prior"
        return uniq, "unresolved"

    def _infeasible(self, m, det, free, size_src):
        T_map_cam, T_map_base = free[0][1], free[0][2]
        c = TagPoseCandidate(m.id, T_map_cam, T_map_base, free[0][0], free[0][0], tilt_deg(T_map_base),
                             "infeasible", float(np.linalg.norm(T_map_cam[:3, 3] - m.T_map_tag()[:3, 3])), 0.0,
                             float(T_map_cam[2, 3]), det.side_px, size_src, math.inf, math.inf, corners=det.corners)
        c.accepted, c.reason = False, "every solution puts the robot outside the field (marker pose wrong?)"
        return c

    def _pick_free(self, free, prior):
        best = free[0]
        amb = "unique"
        if len(free) > 1 and free[1][0] < 1.5 * max(best[0], 1e-3):
            amb = "unresolved"
            tb, ta = tilt_deg(free[0][2]), tilt_deg(free[1][2])
            if abs(tb - ta) > 1.0:
                amb = "resolved_by_tilt"
                best = free[0] if tb <= ta else free[1]
        return best[0], best[1], best[2], amb

    def _gate(self, c: TagPoseCandidate, det: TagDetection, m) -> None:
        cf = self.cfg
        why = None
        if any(f in cf.reject_flags for f in det.flags):
            why = f"detection flags {det.flags}"
        elif det.side_px < cf.min_side_px:
            why = f"marker too small ({det.side_px:.1f} px < {cf.min_side_px})"
        elif c.reproj_px > cf.max_reproj_px:
            why = f"reprojection {c.reproj_px:.2f} px > {cf.max_reproj_px} (marker pose / size / mount wrong?)"
        elif cf.pose_model == "planar" and c.reproj_px > c.free_reproj_px + cf.planar_vs_free_px:
            why = (f"level-robot model does not fit ({c.reproj_px:.2f} px vs free {c.free_reproj_px:.2f} px): "
                   "marker height / facing / mount pitch wrong?")
        elif c.ambiguity == "unresolved":
            why = "pose ambiguity unresolved (two solutions fit equally)"
        elif c.pos_std_m > cf.max_pos_std_m:
            why = f"weak geometry (position std {c.pos_std_m * 100:.0f} cm > {cf.max_pos_std_m * 100:.0f} cm)"
        elif c.range_m > cf.max_range_m:
            why = f"range {c.range_m:.2f} m > {cf.max_range_m}"
        elif c.view_angle_deg > cf.max_view_angle_deg:
            why = f"viewing angle {c.view_angle_deg:.0f} deg > {cf.max_view_angle_deg}"
        elif cf.pose_model == "free6dof" and c.free_tilt_deg > cf.max_tilt_deg:
            why = f"implied body tilt {c.free_tilt_deg:.1f} deg > {cf.max_tilt_deg}"
        elif c.z_free and self.rig.mount.height_m is not None and m.measured.get("z_m") is not None and \
                abs(c.cam_height_m - self.rig.mount.height_m) > cf.height_tol_m:
            why = f"camera height {c.cam_height_m:.3f} m vs mount {self.rig.mount.height_m:.3f} m"
        if why:
            c.accepted, c.reason = False, why

    # ---------------------------------------------------------------- frame
    def solve(self, fd: FrameDetections, prior=None) -> SolveResult:
        """prior = (x, y, yaw) of base_link in map (or None). Used ONLY to resolve ambiguity / conflicts."""
        rig = self.rig.for_image(fd.width, fd.height)
        cands = [c for c in (self.candidate(d, rig, prior) for d in fd.detections) if c is not None]
        if not cands:
            return SolveResult(None, [], "no_markers", "no registered + usable marker in the frame")
        good = [c for c in cands if c.accepted]
        if not good:
            fix = self._joint_ambiguous(cands, fd, rig, prior)
            if fix is not None:
                fix.candidates = [c.to_dict() for c in cands]
                return SolveResult(fix, cands, "fix", "joint fit resolved single-marker ambiguity")
            return SolveResult(None, cands, "all_rejected", "; ".join(f"{c.marker_id}: {c.reason}" for c in cands))
        group = self._consistent_group(good, prior)
        if group is None:
            for c in good:
                c.accepted, c.reason = False, "conflicting markers in one frame (no majority, no prior)"
            return SolveResult(None, cands, "conflict", "markers disagree and nothing tells which one is right")
        for c in good:
            if c not in group:
                c.accepted, c.reason = False, "inconsistent with the other markers in the frame"
        fix = self._joint(group, fd, rig) if len(group) > 1 else self._single(group[0], fd)
        fix.candidates = [c.to_dict() for c in cands]
        return SolveResult(fix, cands, "fix")

    def _agree(self, a: TagPoseCandidate, b: TagPoseCandidate) -> bool:
        pa, pb = a.base2d, b.base2d
        return (math.hypot(pa[0] - pb[0], pa[1] - pb[1]) <= max(self.cfg.consistency_m,
                                                                  2.0 * math.hypot(a.pos_std_m, b.pos_std_m))
                and math.degrees(ang_diff(pa[2], pb[2])) <= self.cfg.consistency_deg)

    def _consistent_group(self, good: list, prior) -> list | None:
        if len(good) == 1:
            return good
        groups = [[b for b in good if b is a or self._agree(a, b)] for a in good]
        groups.sort(key=lambda g: (len(g), sum(1.0 / c.pos_std_m for c in g)), reverse=True)
        if len(groups[0]) > len(good) / 2:  # strict majority of the accepted markers agree
            return groups[0]
        if prior is not None:  # no majority: the marker(s) consistent with the prior pose
            near = [g for g in groups if math.hypot(g[0].base2d[0] - prior[0], g[0].base2d[1] - prior[1])
                    <= self.cfg.prior_gate_m]
            if near:
                return near[0]
        return None

    def _joint_ambiguous(self, cands, fd, rig, prior) -> TagFix | None:
        """Markers rejected ONLY for single-marker ambiguity / weak geometry: one joint planar fit over all of them,
        started from every alternative minimum. Accepted only when the joint minimum is unique and good."""
        amb = [c for c in cands if not c.accepted and c.alternatives and c.reason and
               (c.reason.startswith("pose ambiguity") or c.reason.startswith("weak geometry"))]
        if len(amb) < 2 or self.cfg.pose_model != "planar":
            return None
        ids = [c.marker_id for c in amb]
        obj = np.vstack([self._map_corners(i) for i in ids])
        img = np.vstack([c.corners for c in amb])
        z_free = self._z_free(ids)
        fits = []
        for c in amb:
            for p0 in c.alternatives:
                init = (p0[0], p0[1], p0[2], p0[3] if len(p0) > 3 else 0.0)
                q, rms, cov = refine_planar(obj, img, rig.camera.K, rig.camera.dist, self.T_base_cam, init, z_free)
                fits.append((rms, q, cov))
        fits, how = self._choose(fits, prior)
        if not fits or how == "unresolved" or fits[0][0] > self.cfg.max_reproj_px:
            return None
        rms, p, cov = fits[0]
        pos_std, yaw_std = self._std(cov, rms, z_free, "measured", min(c.range_m for c in amb))
        if pos_std > self.cfg.max_pos_std_m:
            return None
        T_map_base = make_T(rot_z(p[2]), [p[0], p[1], p[3] if z_free else 0.0])
        T_map_cam = T_map_base @ self.T_base_cam
        base = planar(T_map_base)
        srcs = {c.size_source for c in amb}
        return TagFix(fd.robot_id, fd.stamp, fd.seq, fd.frame_id, base,
                      (float(T_map_cam[0, 3]), float(T_map_cam[1, 3]), base[2]), pos_std, yaw_std, sorted(ids),
                      "joint", rms, size_source="measured" if srcs == {"measured"} else "nominal",
                      timestamp_basis=fd.timestamp_basis)

    def _single(self, c: TagPoseCandidate, fd: FrameDetections) -> TagFix:
        return TagFix(fd.robot_id, fd.stamp, fd.seq, fd.frame_id, c.base2d, c.cam2d, c.pos_std_m, c.yaw_std_rad,
                      [c.marker_id], "single", c.reproj_px, size_source=c.size_source,
                      timestamp_basis=fd.timestamp_basis)

    def _joint(self, group: list, fd: FrameDetections, rig: RobotRig) -> TagFix:
        """One planar fit over every corner of the consistent markers (map frame)."""
        ids = [c.marker_id for c in group]
        obj = np.vstack([self._map_corners(i) for i in ids])
        img = np.vstack([c.corners for c in group])
        best = min(group, key=lambda c: c.pos_std_m)
        z_free = self._z_free(ids)
        x, y, yaw = best.base2d
        p, rms, cov = refine_planar(obj, img, rig.camera.K, rig.camera.dist, self.T_base_cam,
                                    (x, y, yaw, float(best.T_map_base[2, 3])), z_free)
        T_map_base = make_T(rot_z(p[2]), [p[0], p[1], p[3] if z_free else 0.0])
        T_map_cam = T_map_base @ self.T_base_cam
        srcs = {c.size_source for c in group}
        size_src = "measured" if srcs == {"measured"} else "nominal"
        pos_std, yaw_std = self._std(cov, rms, z_free, size_src, min(c.range_m for c in group))
        base = planar(T_map_base)
        return TagFix(fd.robot_id, fd.stamp, fd.seq, fd.frame_id, base,
                      (float(T_map_cam[0, 3]), float(T_map_cam[1, 3]), base[2]), pos_std, yaw_std, sorted(ids),
                      "joint", rms, size_source=size_src, timestamp_basis=fd.timestamp_basis)


__all__ = ["PoseConfig", "TagPoseCandidate", "TagFix", "SolveResult", "TagPoseEstimator", "refine_planar"]

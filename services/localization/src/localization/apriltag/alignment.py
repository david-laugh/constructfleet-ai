"""SLAM (or odometry) frame -> map frame registration from marker fixes.

A correspondence = the reference pose (SLAM camera point / odometry pose, in its own frame) and the marker pose
(map frame) of the SAME instant. From a set of them:

    1. rotation only       1 correspondence, scale unknown       -> heading usable, positions not
    2. SE2 (rot + transl)  scale known (twin sonar scale, previous estimate, odometry = 1)
    3. Sim2 (+ scale)      only with >= min_scale_points correspondences that are spread out in SPACE
                           (>= min_scale_spread_m) and TIME (distinct instants), and a leave-one-out scale spread
                           below max_scale_rel_std. Otherwise the scale is HELD (previous / known) - one marker
                           sighting never sets the scale.

Robust: RANSAC (1-point for SE2 using the heading, 2-point for Sim2) with a gate of max(inlier_m, 3 sigma); the
outliers are reported (marker ids) so a wrongly registered marker can be found. Everything is per robot and per
SLAM frame key (a SLAM map reset = a new frame = a new registration).
"""
from __future__ import annotations

import math
import random
from dataclasses import asdict, dataclass, field

import numpy as np

from localization.apriltag.geometry import ang_diff, wrap
from localization.nav.frames import Sim2


@dataclass
class Correspondence:
    stamp: float
    ref: tuple            # (x, y, yaw) reference frame (slam units / odom metres)
    map: tuple            # (x, y, yaw) map frame, from markers
    pos_std_m: float
    yaw_std_rad: float
    marker_ids: list
    key: str = "ref"      # reference frame identity (slam map + epoch)

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass
class AlignConfig:
    min_scale_points: int = 3
    min_scale_spread_m: float = 0.30
    min_scale_dt_s: float = 1.0          # correspondences closer in time than this count as one place
    max_scale_rel_std: float = 0.05      # leave-one-out scale spread / scale
    inlier_m: float = 0.08
    inlier_deg: float = 8.0
    ransac_iters: int = 200
    seed: int = 0
    max_points: int = 200                # oldest correspondences are dropped beyond this (per key)
    window_s: float | None = None        # only correspondences this recent (drift is smooth in time; a global
                                         # fit cannot explain bending drift). None = all
    window_min_points: int = 6           # ... but always at least this many of the newest
    window_min_spread_m: float = 0.6     # ... and extended back until they span at least this much


@dataclass
class AlignResult:
    sim: Sim2 | None
    mode: str                 # none | rotation_only | se2 | sim2
    scale_status: str         # unknown | known | held | estimated
    n: int = 0
    inliers: list = field(default_factory=list)      # indices
    outliers: list = field(default_factory=list)     # indices
    outlier_markers: list = field(default_factory=list)
    rms_m: float | None = None
    yaw_rms_deg: float | None = None
    scale_rel_std: float | None = None
    spread_m: float = 0.0
    reason: str | None = None
    used: list = field(default_factory=list)          # the correspondences (after windowing) indices refer to

    @property
    def has_position(self) -> bool:
        return self.sim is not None and self.sim.has_scale

    def to_dict(self) -> dict:
        d = asdict(self)
        d.pop("used", None)
        d["sim"] = self.sim.to_dict() if self.sim else None
        if self.sim:
            d["theta_deg"] = round(math.degrees(self.sim.theta), 3)
        return d


def _sim_apply(sim: Sim2, p) -> tuple[float, float, float]:
    x, y = sim.apply_xy(p[0], p[1])
    return x, y, sim.apply_yaw(p[2])


def _circ_mean(angles, weights=None) -> float:
    w = np.ones(len(angles)) if weights is None else np.asarray(weights, float)
    return math.atan2(float((w * np.sin(angles)).sum()), float((w * np.cos(angles)).sum()))


def fit_se2(corrs: list[Correspondence], scale: float) -> Sim2:
    """Weighted LS rotation + translation with a fixed scale (positions and headings)."""
    a = np.array([c.ref[:2] for c in corrs], float) * scale
    b = np.array([c.map[:2] for c in corrs], float)
    w = np.array([1.0 / max(c.pos_std_m, 1e-3) ** 2 for c in corrs])
    dyaw = np.array([wrap(c.map[2] - c.ref[2]) for c in corrs])
    if len(corrs) == 1 or np.ptp(b, axis=0).max() < 0.05:
        theta = _circ_mean(dyaw, [1.0 / max(c.yaw_std_rad, 1e-3) ** 2 for c in corrs])
    else:
        ma, mb = (w[:, None] * a).sum(0) / w.sum(), (w[:, None] * b).sum(0) / w.sum()
        da, db = a - ma, b - mb
        H = (w[:, None] * da).T @ db
        th_pos = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        th_yaw = _circ_mean(dyaw)
        # positions dominate when spread out; headings help when the points are close together
        spread = float(np.sqrt((db ** 2).sum(1).max()))
        k = min(1.0, spread / 0.3)
        theta = _circ_mean(np.array([th_pos, th_yaw]), [k, 1.0 - k + 1e-6])
    c_, s_ = math.cos(theta), math.sin(theta)
    R = np.array([[c_, -s_], [s_, c_]])
    t = ((w[:, None] * (b - (R @ a.T).T)).sum(0)) / w.sum()
    return Sim2(theta=theta, tx=float(t[0]), ty=float(t[1]), scale=scale, scale_status="metric",
                scale_source="given", method="fitted")


def local_outliers(corrs: list[Correspondence], known_scale: float | None, window_s: float = 20.0,
                   cfg: "AlignConfig | None" = None) -> list[int]:
    """Indices of correspondences that disagree with the OTHER fixes around them in time (leave-one-out fit on a
    +-window_s neighbourhood). Smooth drift passes; a wrongly registered marker / gross outlier does not."""
    cfg = cfg or AlignConfig()
    est = AlignmentEstimator(AlignConfig(**{**asdict(cfg), "window_s": None}))
    out = []
    for i, c in enumerate(corrs):
        nb = [o for j, o in enumerate(corrs) if j != i and abs(o.stamp - c.stamp) <= window_s]
        if len(nb) < 3:
            continue
        r = est.fit(nb, known_scale)
        if not r.has_position or len(r.inliers) < 3:
            continue
        sim = r.sim
        x, y = sim.apply_xy(c.ref[0], c.ref[1])
        d = math.hypot(x - c.map[0], y - c.map[1])
        a = ang_diff(sim.apply_yaw(c.ref[2]), c.map[2])
        gate = max(cfg.inlier_m, 3 * math.hypot(c.pos_std_m, r.rms_m or 0.0))
        if d > gate or math.degrees(a) > max(cfg.inlier_deg, 3 * math.degrees(c.yaw_std_rad)):
            out.append(i)
    return out


def fit_sim2(corrs: list[Correspondence]) -> Sim2:
    sim = Sim2.fit([c.ref[:2] for c in corrs], [c.map[:2] for c in corrs], min_spread_m=0.0,
                   scale_source="marker correspondences")
    return sim


class AlignmentEstimator:
    def __init__(self, cfg: AlignConfig | None = None):
        self.cfg = cfg or AlignConfig()
        self.rng = random.Random(self.cfg.seed)

    def window(self, corrs: list[Correspondence]) -> list[Correspondence]:
        corrs = corrs[-self.cfg.max_points:]
        if self.cfg.window_s is None or not corrs:
            return corrs
        t_end = corrs[-1].stamp
        k = sum(1 for c in corrs if c.stamp >= t_end - self.cfg.window_s)
        k = max(k, min(len(corrs), self.cfg.window_min_points))
        # extend back in time until the window is spread out enough to constrain rotation / scale.
        # spread(corrs[-k:]) never decreases with k -> binary search for the smallest k that is spread enough
        # (same result as stepping k by one; that was O(n^3) per fix for a standing robot -> 4 s/frame live).
        need = self.cfg.window_min_spread_m
        if k < len(corrs) and self.spread(corrs[-k:]) < need:
            lo, hi = k, len(corrs)                      # spread(lo) < need; answer in (lo, hi]
            while hi - lo > 1:
                mid = (lo + hi) // 2
                if self.spread(corrs[-mid:]) < need:
                    lo = mid
                else:
                    hi = mid
            k = hi
        return corrs[-k:]

    def _residuals(self, sim: Sim2, corrs):
        out = []
        for c in corrs:
            p = _sim_apply(sim, c.ref)
            out.append((math.hypot(p[0] - c.map[0], p[1] - c.map[1]), ang_diff(p[2], c.map[2])))
        return out

    def _inliers(self, sim, corrs):
        res = self._residuals(sim, corrs)
        return [i for i, (d, a) in enumerate(res) if d <= max(self.cfg.inlier_m, 3 * corrs[i].pos_std_m)
                and math.degrees(a) <= max(self.cfg.inlier_deg, 3 * math.degrees(corrs[i].yaw_std_rad))]

    @staticmethod
    def spread(corrs) -> float:
        b = np.array([c.map[:2] for c in corrs], float)
        if len(b) < 2:
            return 0.0
        d = b[:, None, :] - b[None, :, :]
        return float(np.sqrt((d * d).sum(-1)).max())

    def _places(self, corrs) -> int:
        """Number of distinct (time-separated) instants."""
        t = sorted(c.stamp for c in corrs)
        return 1 + sum(1 for a, b in zip(t, t[1:]) if b - a >= self.cfg.min_scale_dt_s) if t else 0

    def fit(self, corrs: list[Correspondence], known_scale: float | None = None,
            prev: AlignResult | None = None) -> AlignResult:
        corrs = self.window(corrs)
        n = len(corrs)
        if n == 0:
            return AlignResult(None, "none", "unknown", reason="no correspondences")
        spread = self.spread(corrs)
        res = None
        if n >= self.cfg.min_scale_points and spread >= self.cfg.min_scale_spread_m and \
                self._places(corrs) >= self.cfg.min_scale_points:
            res = self._try_sim2(corrs, spread)
            if res is not None and res.mode == "sim2":
                return res
        scale, sstat = None, "unknown"
        if known_scale:
            scale, sstat = known_scale, "known"
        elif prev is not None and prev.sim is not None and prev.sim.has_scale:
            scale, sstat = prev.sim.scale, "held"
        if scale is None:
            theta = _circ_mean(np.array([wrap(c.map[2] - c.ref[2]) for c in corrs]))
            why = res.reason if res is not None else (
                f"scale not estimable yet ({n} correspondences, spread {spread:.2f} m, {self._places(corrs)} "
                f"distinct instants; need {self.cfg.min_scale_points}, {self.cfg.min_scale_spread_m} m)")
            return AlignResult(Sim2(theta=theta, method="fitted"), "rotation_only", "unknown", n,
                               list(range(n)), [], [], None, None, None, spread, why)
        best = []
        for _ in range(min(self.cfg.ransac_iters, 4 * n)):
            c = corrs[self.rng.randrange(n)]
            inl = self._inliers(fit_se2([c], scale), corrs)
            if len(inl) > len(best):
                best = inl
        if not best:
            best = list(range(n))
        sim = fit_se2([corrs[i] for i in best], scale)
        inl = self._inliers(sim, corrs) or best
        sim = fit_se2([corrs[i] for i in inl], scale)
        sim.scale_status = "estimated" if sstat == "held" else "metric"
        sim.scale_source = f"{sstat} scale"
        return self._result(sim, "se2", sstat, corrs, inl, spread,
                            None if res is None else f"scale held: {res.reason}")

    def _try_sim2(self, corrs, spread) -> AlignResult | None:
        n = len(corrs)
        best = []
        pairs = [(i, j) for i in range(n) for j in range(i + 1, n)
                 if math.dist(corrs[i].map[:2], corrs[j].map[:2]) >= 0.1]
        self.rng.shuffle(pairs)
        for i, j in pairs[: self.cfg.ransac_iters]:
            try:
                sim = fit_sim2([corrs[i], corrs[j]])
            except ValueError:
                continue
            if not sim.scale or sim.scale <= 0:
                continue
            inl = self._inliers(sim, corrs)
            if len(inl) > len(best):
                best = inl
        if len(best) < self.cfg.min_scale_points:
            return AlignResult(None, "none", "unknown", n, reason="no consistent scale (RANSAC)")
        sub = [corrs[i] for i in best]
        if self.spread(sub) < self.cfg.min_scale_spread_m or self._places(sub) < self.cfg.min_scale_points:
            return AlignResult(None, "none", "unknown", n, reason="inliers not spread enough for a scale")
        sim = fit_sim2(sub)
        inl = self._inliers(sim, corrs)
        sub = [corrs[i] for i in inl]
        try:
            sim = fit_sim2(sub)
        except ValueError as e:
            return AlignResult(None, "none", "unknown", n, reason=str(e))
        loo = []
        for k in range(len(sub)):
            rest = sub[:k] + sub[k + 1:]
            try:
                loo.append(fit_sim2(rest).scale)
            except ValueError:
                pass
        rel = float(np.std(loo) / sim.scale) if len(loo) >= 2 else math.inf
        if rel > self.cfg.max_scale_rel_std:
            return AlignResult(None, "none", "unknown", n, reason=f"scale too uncertain (leave-one-out spread "
                                                                  f"{rel * 100:.1f} % > "
                                                                  f"{self.cfg.max_scale_rel_std * 100:.0f} %)")
        r = self._result(sim, "sim2", "estimated", corrs, inl, spread)
        r.scale_rel_std = rel
        return r

    def _result(self, sim, mode, sstat, corrs, inl, spread, reason=None) -> AlignResult:
        res = self._residuals(sim, corrs)
        out = [i for i in range(len(corrs)) if i not in inl]
        rms = math.sqrt(sum(res[i][0] ** 2 for i in inl) / len(inl)) if inl else None
        yrms = math.degrees(math.sqrt(sum(res[i][1] ** 2 for i in inl) / len(inl))) if inl else None
        sim.rms_residual_m = rms
        bad = sorted({m for i in out for m in corrs[i].marker_ids})
        return AlignResult(sim, mode, sstat, len(corrs), inl, out, bad, rms, yrms, None, spread, reason, list(corrs))


__all__ = ["Correspondence", "AlignConfig", "AlignResult", "AlignmentEstimator", "fit_se2", "fit_sim2",
           "local_outliers"]

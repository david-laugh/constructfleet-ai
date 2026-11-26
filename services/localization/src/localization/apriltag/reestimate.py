"""SLAM MAP CORRECTION (B): re-estimate the robot trajectory with marker constraints and rebuild the map from the
recorded sensor observations. The occupancy grid is NEVER resized or warped as an image.

Why on the PC side: stella_vslam keeps its own pose graph, but the engine API used here (slam_engine/, TCP) has no
way to add absolute (marker) constraints or to re-optimise with them. The repo already logs what is needed to redo
the map outside the engine: time-stamped reference poses (SLAM camera point / odometry), marker fixes and range
readings (front sonar) - the session log written by apriltag/live.py (or converted from a twin run record).

    1. registration      AlignmentEstimator (robust Sim2 / SE2) from fix <-> reference correspondences
                         -> fixes global offset (Test A), rotation (B) and scale (C, only with enough spread fixes)
    2. pose graph        2D Gauss-Newton: nodes = reference poses (sub-sampled) + one node per fix time;
                         odometry edges = scaled reference increments (sigma grows with the step);
                         absolute priors = marker fixes (sigma = fix std); priors failing a chi^2 test after the
                         first solve are removed and the graph is solved again (outliers, Test F)
                         -> bends the trajectory where the drift accumulated (Test D)
    3. map rebuild       every range reading re-projected from the corrected pose at its time stamp into a
                         field-sized log-odds grid (spatial/occupancy.py inverse sonar model, reused)
    4. metrics           wall-point distance to the known field boundary (before / after), registration residuals,
                         rejected fixes; trajectory error when a simulation truth is attached

"before" = the map the original pipeline would draw (the original registration, e.g. the twin run's Sim2, or the
first fix only). Nothing here sends a robot command.
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from localization.apriltag.alignment import AlignConfig, AlignmentEstimator, Correspondence, local_outliers
from localization.apriltag.geometry import se2_between, se2_compose, wrap
from localization.apriltag.pose import TagFix
from localization.nav.frames import Sim2
from localization.spatial.occupancy import OccupancyGrid

SESSION_SCHEMA = "dogistics-apriltag-session.v1"


@dataclass
class RangeObs:
    t: float
    range_m: float
    sensor: tuple = (0.10, 0.0, 0.0)  # sonar pose in base_link (x, y, yaw) - open_loop.SONAR_OFF_M = 0.10
    sigma_m: float = 0.03
    beam_half_deg: float = 12.5


@dataclass
class SessionData:
    robot_id: str
    refs: list                       # (t, x, y, yaw, key)
    fixes: list                      # TagFix
    ranges: list                     # RangeObs
    track: str = "camera"
    lever_xy: tuple = (0.12, 0.0)
    known_scale: float | None = None
    initial_sim: dict | None = None  # registration the ORIGINAL map used (Sim2 dict), if any
    truth: list | None = None        # SIMULATION ONLY: (t, x, y, yaw) of base_link
    meta: dict = field(default_factory=dict)


def save_session(path: Path, d: SessionData) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as fh:
        fh.write(json.dumps({"type": "header", "schema": SESSION_SCHEMA, "robot_id": d.robot_id, "track": d.track,
                             "lever_xy": list(d.lever_xy), "known_scale": d.known_scale,
                             "initial_sim": d.initial_sim, "meta": d.meta}) + "\n")
        for r in d.refs:
            fh.write(json.dumps({"type": "ref", "t": r[0], "x": r[1], "y": r[2], "yaw": r[3], "key": r[4]}) + "\n")
        for f in d.fixes:
            fh.write(json.dumps({"type": "fix", **f.to_dict()}) + "\n")
        for o in d.ranges:
            fh.write(json.dumps({"type": "range", **asdict(o)}) + "\n")
        for tr in d.truth or []:
            fh.write(json.dumps({"type": "truth", "t": tr[0], "x": tr[1], "y": tr[2], "yaw": tr[3]}) + "\n")
    return path


def load_session(path: Path) -> SessionData:
    head, refs, fixes, ranges, truth = {}, [], [], [], []
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        d = json.loads(line)
        t = d.pop("type")
        if t == "header":
            head = d
        elif t == "ref":
            refs.append((d["t"], d["x"], d["y"], d["yaw"], d.get("key", "ref")))
        elif t == "fix":
            fixes.append(TagFix.from_dict(d))
        elif t == "range":
            ranges.append(RangeObs(d["t"], d["range_m"], tuple(d.get("sensor", (0.10, 0.0, 0.0))),
                                   d.get("sigma_m", 0.03), d.get("beam_half_deg", 12.5)))
        elif t == "truth":
            truth.append((d["t"], d["x"], d["y"], d["yaw"]))
    if head.get("schema") != SESSION_SCHEMA:
        raise ValueError(f"{path}: not a {SESSION_SCHEMA} log")
    return SessionData(head["robot_id"], refs, fixes, ranges, head.get("track", "camera"),
                       tuple(head.get("lever_xy", (0.12, 0.0))), head.get("known_scale"), head.get("initial_sim"),
                       truth or None, head.get("meta") or {})


# ------------------------------------------------------------------------------------------- pose graph
def _rot(th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s], [s, c]])


def optimize_pose_graph(x0: np.ndarray, edges: list, priors: list, iters: int = 15) -> np.ndarray:
    """x0 (N, 3); edges [(i, j, z(3), info(3x3))] z = pose j in frame i; priors [(i, z(3), info(3x3))]."""
    x = x0.copy()
    n = len(x)
    for _ in range(iters):
        H = np.zeros((3 * n, 3 * n))
        b = np.zeros(3 * n)
        for i, j, z, om in edges:
            Ri = _rot(x[i, 2])
            dt = x[j, :2] - x[i, :2]
            e = np.r_[Ri.T @ dt - z[:2], wrap(x[j, 2] - x[i, 2] - z[2])]
            dRt = np.array([[-math.sin(x[i, 2]), math.cos(x[i, 2])], [-math.cos(x[i, 2]), -math.sin(x[i, 2])]])
            A = np.zeros((3, 3))
            A[:2, :2] = -Ri.T
            A[:2, 2] = dRt @ dt
            A[2, 2] = -1.0
            B = np.eye(3)
            B[:2, :2] = Ri.T
            si, sj = slice(3 * i, 3 * i + 3), slice(3 * j, 3 * j + 3)
            H[si, si] += A.T @ om @ A
            H[si, sj] += A.T @ om @ B
            H[sj, si] += B.T @ om @ A
            H[sj, sj] += B.T @ om @ B
            b[si] += A.T @ om @ e
            b[sj] += B.T @ om @ e
        for i, z, om in priors:
            e = np.r_[x[i, :2] - z[:2], wrap(x[i, 2] - z[2])]
            si = slice(3 * i, 3 * i + 3)
            H[si, si] += om
            b[si] += om @ e
        H += np.eye(3 * n) * 1e-9
        dx = np.linalg.solve(H, -b).reshape(n, 3)
        x += dx
        x[:, 2] = [wrap(v) for v in x[:, 2]]
        if np.abs(dx).max() < 1e-6:
            break
    return x


# ------------------------------------------------------------------------------------------- map grid
class FieldGrid:
    """Field-sized log-odds grid in the map frame ([-margin, W + margin] x [-margin, H + margin])."""

    def __init__(self, width_m: float, height_m: float, resolution_m: float = 0.05, margin_m: float = 0.3):
        self.W, self.H, self.res, self.margin = width_m, height_m, resolution_m, margin_m
        half = max(width_m, height_m) / 2 + margin_m
        self.cx, self.cy = width_m / 2, height_m / 2
        self.g = OccupancyGrid(resolution_m=resolution_m, half_size_m=half)

    def integrate(self, x, y, heading, o: RangeObs, pos_sigma=0.0, heading_sigma=0.0) -> None:
        self.g.integrate(x - self.cx, y - self.cy, heading, o.range_m, o.sigma_m, math.radians(o.beam_half_deg),
                         pos_sigma_m=pos_sigma, heading_sigma_rad=heading_sigma, max_range_m=2.0,
                         stop_at_occupied=True)

    def classes(self) -> np.ndarray:
        return self.g.classes()

    def cell_centers(self):
        return self.g._cx + self.cx, self.g._cy + self.cy

    def occupied_xy(self) -> np.ndarray:
        c = self.classes()
        X, Y = self.cell_centers()
        return np.c_[X[c == 2], Y[c == 2]]


def boundary_distance(pts: np.ndarray, W: float, H: float) -> np.ndarray:
    """Distance of each point to the nearest field wall line segment (rectangle boundary)."""
    if len(pts) == 0:
        return np.zeros(0)
    x, y = pts[:, 0], pts[:, 1]
    cx, cy = np.clip(x, 0, W), np.clip(y, 0, H)
    inside = (x >= 0) & (x <= W) & (y >= 0) & (y <= H)
    d_in = np.minimum.reduce([x, W - x, y, H - y])
    d_out = np.hypot(x - cx, y - cy)
    return np.where(inside, d_in, d_out)


# ------------------------------------------------------------------------------------------- re-estimation
@dataclass
class ReestimateConfig:
    node_step_m: float = 0.02
    node_step_rad: float = math.radians(3.0)
    max_nodes: int = 500
    sync_tol_s: float = 0.15
    odo_sigma_m: float = 0.01
    odo_sigma_per_m: float = 0.05
    odo_sigma_rad: float = math.radians(1.0)
    odo_sigma_per_rad: float = 0.05
    chi2_gate: float = 11.34        # 3 dof, 99 %
    outlier_window_s: float = 20.0
    max_sonar_m: float = 0.8        # sonar readings used for the map (twin: wall_max_cm 80)
    resolution_m: float = 0.05
    align: AlignConfig = field(default_factory=AlignConfig)


@dataclass
class ReestimateResult:
    ok: bool
    reason: str | None
    alignment: dict | None
    nodes: int = 0
    fixes_used: list = field(default_factory=list)
    fixes_rejected: list = field(default_factory=list)
    metrics: dict = field(default_factory=dict)
    before_traj: list = field(default_factory=list)   # (t, x, y, yaw) base
    after_traj: list = field(default_factory=list)
    before_grid: np.ndarray | None = None
    after_grid: np.ndarray | None = None

    def to_dict(self) -> dict:
        d = {k: v for k, v in asdict(self).items() if k not in ("before_grid", "after_grid")}
        return d


class MapReestimator:
    def __init__(self, width_m: float, height_m: float, cfg: ReestimateConfig | None = None):
        self.W, self.H = width_m, height_m
        self.cfg = cfg or ReestimateConfig()

    # ---------------------------------------------------------------- helpers
    @staticmethod
    def _interp(refs, t):
        ts = [r[0] for r in refs]
        k = int(np.searchsorted(ts, t))
        if k == 0:
            return refs[0], abs(ts[0] - t)
        if k >= len(refs):
            return refs[-1], abs(ts[-1] - t)
        a, b = refs[k - 1], refs[k]
        f = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
        return (t, a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), wrap(a[3] + f * wrap(b[3] - a[3])), a[4]), 0.0

    def _to_base(self, p, d: SessionData):
        if d.track != "camera":
            return tuple(p)
        lx, ly = d.lever_xy
        c, s = math.cos(p[2]), math.sin(p[2])
        return p[0] - (c * lx - s * ly), p[1] - (s * lx + c * ly), p[2]

    def _to_point(self, base, d: SessionData):
        if d.track != "camera":
            return tuple(base)
        lx, ly = d.lever_xy
        c, s = math.cos(base[2]), math.sin(base[2])
        return base[0] + c * lx - s * ly, base[1] + s * lx + c * ly, base[2]

    def _grid(self, traj_base, d: SessionData, pos_sigma=0.0) -> FieldGrid:
        g = FieldGrid(self.W, self.H, self.cfg.resolution_m)
        ts = [p[0] for p in traj_base]
        for o in d.ranges:
            if not (0 < o.range_m <= self.cfg.max_sonar_m) or not traj_base:
                continue
            k = int(np.clip(np.searchsorted(ts, o.t), 1, len(ts) - 1)) if len(ts) > 1 else 0
            if len(ts) > 1:
                a, b = traj_base[k - 1], traj_base[k]
                if not (a[0] - self.cfg.sync_tol_s <= o.t <= b[0] + self.cfg.sync_tol_s):
                    continue
                f = 0.0 if b[0] == a[0] else min(1.0, max(0.0, (o.t - a[0]) / (b[0] - a[0])))
                p = (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), wrap(a[3] + f * wrap(b[3] - a[3])))
            else:
                p = traj_base[0][1:]
            sp = se2_compose(p, o.sensor)
            g.integrate(sp[0], sp[1], sp[2], o, pos_sigma)
        return g

    def _hits(self, traj_base, d: SessionData) -> np.ndarray:
        """Range end points (wall points) from a trajectory."""
        ts = [p[0] for p in traj_base]
        out = []
        for o in d.ranges:
            if not (0 < o.range_m <= self.cfg.max_sonar_m) or len(ts) < 2:
                continue
            k = int(np.clip(np.searchsorted(ts, o.t), 1, len(ts) - 1))
            a, b = traj_base[k - 1], traj_base[k]
            f = 0.0 if b[0] == a[0] else min(1.0, max(0.0, (o.t - a[0]) / (b[0] - a[0])))
            p = (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), wrap(a[3] + f * wrap(b[3] - a[3])))
            sp = se2_compose(p, o.sensor)
            out.append((sp[0] + o.range_m * math.cos(sp[2]), sp[1] + o.range_m * math.sin(sp[2])))
        return np.array(out).reshape(-1, 2)

    def _metrics(self, traj, d: SessionData, grid: FieldGrid, label: str) -> dict:
        hits = self._hits(traj, d)
        bd = boundary_distance(hits, self.W, self.H)
        occ = grid.occupied_xy()
        od = boundary_distance(occ, self.W, self.H)
        m = {f"{label}_wall_points": int(len(hits)),
             f"{label}_wall_err_mean_cm": None if not len(bd) else round(float(bd.mean()) * 100, 2),
             f"{label}_wall_err_median_cm": None if not len(bd) else round(float(np.median(bd)) * 100, 2),
             f"{label}_wall_err_max_cm": None if not len(bd) else round(float(bd.max()) * 100, 2),
             f"{label}_occupied_cells": int(len(occ)),
             f"{label}_occupied_boundary_err_mean_cm": None if not len(od) else round(float(od.mean()) * 100, 2)}
        if d.truth:
            tt = [p[0] for p in traj]
            errs = []
            for t, x, y, yaw in d.truth:
                if not (tt[0] <= t <= tt[-1]):
                    continue
                k = int(np.clip(np.searchsorted(tt, t), 1, len(tt) - 1))
                a, b = traj[k - 1], traj[k]
                f = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
                errs.append(math.hypot(a[1] + f * (b[1] - a[1]) - x, a[2] + f * (b[2] - a[2]) - y))
            if errs:
                m[f"{label}_traj_err_mean_cm"] = round(float(np.mean(errs)) * 100, 2)
                m[f"{label}_traj_err_max_cm"] = round(float(np.max(errs)) * 100, 2)
        return m

    # ---------------------------------------------------------------- main
    def run(self, d: SessionData) -> ReestimateResult:
        cfg = self.cfg
        if not d.refs:
            return ReestimateResult(False, "no reference poses in the session", None)
        keys = {}
        for r in d.refs:
            keys[r[4]] = keys.get(r[4], 0) + 1
        key = max(keys, key=keys.get)  # the dominant SLAM frame (a reset splits the run)
        refs = sorted((r for r in d.refs if r[4] == key), key=lambda r: r[0])
        corrs, fix_nodes = [], []
        for f in d.fixes:
            if f.robot_id != d.robot_id:
                continue
            r, gap = self._interp(refs, f.stamp)
            if gap > cfg.sync_tol_s:
                continue
            corrs.append(Correspondence(f.stamp, (r[1], r[2], r[3]), self._to_point(f.base, d), f.pos_std_m,
                                        f.yaw_std_rad, list(f.marker_ids), key))
            fix_nodes.append((f, r))
        al = AlignmentEstimator(cfg.align).fit(corrs, d.known_scale)
        # "before": what the original pipeline drew
        if d.initial_sim:
            sim0 = Sim2.from_dict(d.initial_sim)
            before_src = "original registration (initial_sim)"
        elif corrs:
            c0 = corrs[0]
            sim0 = Sim2.from_anchor(_p2(c0.ref), _p2(c0.map, "map"), d.known_scale or 1.0, "estimated", "assumed")
            before_src = "first fix only, scale " + ("known" if d.known_scale else "assumed 1")
        else:
            return ReestimateResult(False, "no fix synchronised with the reference poses", al.to_dict())
        before = [(r[0], *self._to_base(_apply(sim0, r), d)) for r in refs]
        g0 = self._grid(before, d)
        res = ReestimateResult(False, None, al.to_dict(), before_traj=before, before_grid=g0.classes())
        res.metrics.update(self._metrics(before, d, g0, "before"), before_source=before_src)
        if not al.has_position:
            res.reason = f"registration without metric position ({al.mode}): {al.reason} - map correction not done"
            return res
        sim = al.sim
        # nodes: sub-sampled refs + the fix instants
        nodes = []
        last = None
        for r in refs:
            if last is None or math.hypot(r[1] - last[1], r[2] - last[2]) * sim.scale >= cfg.node_step_m or \
                    abs(wrap(r[3] - last[3])) >= cfg.node_step_rad:
                nodes.append(r)
                last = r
        if nodes[-1] is not refs[-1]:
            nodes.append(refs[-1])
        fix_idx = []
        for f, r in fix_nodes:
            nodes.append(r)
        nodes.sort(key=lambda r: r[0])
        if len(nodes) > cfg.max_nodes:
            keep = set(np.linspace(0, len(nodes) - 1, cfg.max_nodes).astype(int))
            fix_t = {r[0] for _, r in fix_nodes}
            nodes = [n for k, n in enumerate(nodes) if k in keep or n[0] in fix_t]
        tpos = {n[0]: k for k, n in enumerate(nodes)}
        rejected_reg = []
        x0 = np.array([_apply(sim, n) for n in nodes])
        edges = []
        for k in range(len(nodes) - 1):
            a, b = nodes[k], nodes[k + 1]
            z = np.array(se2_between(_apply(sim, a), _apply(sim, b)))
            st = cfg.odo_sigma_m + cfg.odo_sigma_per_m * math.hypot(z[0], z[1])
            sr = cfg.odo_sigma_rad + cfg.odo_sigma_per_rad * abs(z[2])
            edges.append((k, k + 1, z, np.diag([1 / st ** 2, 1 / st ** 2, 1 / sr ** 2])))
        priors = []
        # outliers = fixes that disagree with the fixes AROUND them in time (smooth drift is not an outlier: the
        # pose graph absorbs it; a global-fit outlier test would wrongly drop drift-affected fixes)
        reg_out = set(local_outliers(corrs, d.known_scale, cfg.outlier_window_s, cfg.align))
        for i, (f, r) in enumerate(fix_nodes):
            if i in reg_out:  # outlier of the robust registration: never a pose-graph constraint
                rejected_reg.append({"stamp": f.stamp, "markers": f.marker_ids, "why": "local consensus outlier"})
                continue
            k = tpos[r[0]]
            pt = self._to_point(f.base, d)
            priors.append((k, np.array(pt), np.diag([1 / f.pos_std_m ** 2] * 2 + [1 / f.yaw_std_rad ** 2]), f))
        x = optimize_pose_graph(x0, edges, [(k, z, om) for k, z, om, _ in priors])
        rejected = list(rejected_reg)
        for _ in range(2):
            keep = []
            for k, z, om, f in priors:
                e = np.r_[x[k, :2] - z[:2], wrap(x[k, 2] - z[2])]
                if float(e @ om @ e) > cfg.chi2_gate:
                    rejected.append({"stamp": f.stamp, "markers": f.marker_ids,
                                     "error_cm": round(float(np.hypot(*e[:2])) * 100, 1)})
                else:
                    keep.append((k, z, om, f))
            if len(keep) == len(priors):
                break
            priors = keep
            x = optimize_pose_graph(x0, edges, [(k, z, om) for k, z, om, _ in priors])
        after = [(n[0], *self._to_base(tuple(x[k]), d)) for k, n in enumerate(nodes)]
        g1 = self._grid(after, d)
        res.ok, res.nodes = True, len(nodes)
        res.after_traj, res.after_grid = after, g1.classes()
        res.fixes_used = [{"stamp": f.stamp, "markers": f.marker_ids} for _, _, _, f in priors]
        res.fixes_rejected = rejected
        res.metrics.update(self._metrics(after, d, g1, "after"))
        res.metrics["scale_m_per_unit"] = round(sim.scale, 5)
        res.metrics["registration_mode"] = al.mode
        return res


def _p2(t, frame="slam"):
    from localization.nav.frames import Pose2D

    return Pose2D(t[0], t[1], t[2], frame)


def _apply(sim: Sim2, r) -> tuple:
    x, y = sim.apply_xy(r[1], r[2])
    return x, y, sim.apply_yaw(r[3])


def render_comparison(res: ReestimateResult, width_m: float, height_m: float, layout=None,
                      px_per_m: int = 250) -> np.ndarray:
    """Before | after image (BGR): field outline, occupancy, trajectory, markers. For reports / the debug view."""
    import cv2

    panels = []
    for label, grid, traj in (("before", res.before_grid, res.before_traj), ("after", res.after_grid,
                                                                             res.after_traj)):
        m = 0.3
        Wp, Hp = int((width_m + 2 * m) * px_per_m), int((height_m + 2 * m) * px_per_m)
        img = np.full((Hp, Wp, 3), 255, np.uint8)

        def px(x, y):
            return int((x + m) * px_per_m), int((height_m + m - y) * px_per_m)

        if grid is not None:
            n = grid.shape[0]
            half = max(width_m, height_m) / 2 + m
            res_m = 2 * half / n
            for iy, ix in zip(*np.nonzero(grid)):
                x = (ix + 0.5) * res_m - half + width_m / 2
                y = (iy + 0.5) * res_m - half + height_m / 2
                col = (60, 60, 60) if grid[iy, ix] == 2 else (225, 240, 225)
                a, b = px(x - res_m / 2, y + res_m / 2), px(x + res_m / 2, y - res_m / 2)
                cv2.rectangle(img, a, b, col, -1)
        cv2.rectangle(img, px(0, height_m), px(width_m, 0), (0, 0, 220), 2)
        for k in range(1, len(traj)):
            cv2.line(img, px(*traj[k - 1][1:3]), px(*traj[k][1:3]), (220, 120, 0), 2)
        if layout is not None:
            for mk in layout.markers:
                p = mk.measured if mk.measured.get("x_m") is not None else mk.proposed
                if p.get("x_m") is not None:
                    cv2.circle(img, px(p["x_m"], p["y_m"]), 7, (0, 160, 255), -1)
                    cv2.putText(img, str(mk.id), px(p["x_m"] + 0.03, p["y_m"] + 0.03), cv2.FONT_HERSHEY_SIMPLEX,
                                0.5, (0, 100, 200), 1)
        cv2.putText(img, label, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2)
        panels.append(img)
    return np.hstack(panels)


__all__ = ["RangeObs", "SessionData", "save_session", "load_session", "optimize_pose_graph", "FieldGrid",
           "boundary_distance", "ReestimateConfig", "ReestimateResult", "MapReestimator", "render_comparison",
           "SESSION_SCHEMA"]

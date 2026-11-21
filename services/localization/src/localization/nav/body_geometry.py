"""Exact robot-body geometry: the MechDog body as an oriented RECTANGLE against the EXACT blueprint shapes.

Why this exists (2026-11-21 footprint-safety review). The navigation stack used three different body models:

    planner (grid.py)          disc of radius width/2 + 0.02 = 0.083 m around the centre, measured between 5 cm CELLS
                               (dilate on the grid): a continuous path may pass ~0.048 m from a real shape.
    collision.Footprint        two discs of radius width/2 on the body axis: covers the nose / tail, but at the body
                               centre it is only +-0.030 m wide (the true body is +-0.063 m) and the four corners of
                               the 237 x 126 mm box are outside it.
    simulator truth            the same two discs against occupied 5 cm cells (not the exact shapes).

This module gives ONE body model (`BodyModel`, the 237 x 126 mm box of explore.config.RobotSpec, MEASURED) and ONE
obstacle model (`ExactObstacles`: blueprint polygons / rects / circles, keep-out zones, extra shapes, optional cell
squares for map cells that have no exact shape). Distances are exact (segment geometry), not sampled on a grid.
Body sweeps of macro-actions are sampled densely (1 cm / 1 deg) by the callers.

Nothing here decides what is "safe enough": callers pass the clearance they require.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from localization.explore.config import RobotSpec


# ---------------------------------------------------------------------------------------------- body
@dataclass(frozen=True)
class BodyModel:
    """Oriented rectangle centred on the pose (RobotSpec: centre_to_nose 0.12 m ~ length/2, so centred is used)."""

    length_m: float = RobotSpec.length_m  # 0.237, measured incl. camera
    width_m: float = RobotSpec.width_m  # 0.126, official
    margin_m: float = 0.0  # added on every side

    @property
    def half_length(self) -> float:
        return self.length_m / 2 + self.margin_m

    @property
    def half_width(self) -> float:
        return self.width_m / 2 + self.margin_m

    @property
    def circumradius(self) -> float:
        """Radius swept by the corners in an in-place turn about the centre."""
        return math.hypot(self.half_length, self.half_width)

    def grown(self, extra_m: float) -> "BodyModel":
        return BodyModel(self.length_m, self.width_m, self.margin_m + extra_m)

    def corners(self, poses) -> np.ndarray:
        """poses (n, 3) [x, y, yaw] -> corners (n, 4, 2), counter-clockwise."""
        p = np.atleast_2d(np.asarray(poses, float))
        c, s = np.cos(p[:, 2]), np.sin(p[:, 2])
        hl, hw = self.half_length, self.half_width
        loc = np.array([[hl, -hw], [hl, hw], [-hl, hw], [-hl, -hw]])
        x = p[:, 0, None] + c[:, None] * loc[None, :, 0] - s[:, None] * loc[None, :, 1]
        y = p[:, 1, None] + s[:, None] * loc[None, :, 0] + c[:, None] * loc[None, :, 1]
        return np.stack([x, y], axis=-1)

    def to_local(self, poses, pts) -> np.ndarray:
        """Points (m, 2) into every body frame -> (n, m, 2) [u along heading, v to the left]."""
        p = np.atleast_2d(np.asarray(poses, float))
        q = np.asarray(pts, float)
        dx = q[None, :, 0] - p[:, 0, None]
        dy = q[None, :, 1] - p[:, 1, None]
        c, s = np.cos(p[:, 2])[:, None], np.sin(p[:, 2])[:, None]
        return np.stack([c * dx + s * dy, -s * dx + c * dy], axis=-1)


# ---------------------------------------------------------------------------------------------- segment geometry
def _cross(ax, ay, bx, by):
    return ax * by - ay * bx


def point_segment_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = np.where(L2 > 0, ((px - ax) * dx + (py - ay) * dy) / np.where(L2 > 0, L2, 1.0), 0.0)
    t = np.clip(t, 0.0, 1.0)
    return np.hypot(px - (ax + t * dx), py - (ay + t * dy))


def segment_distance(a0, a1, b0, b1):
    """Broadcast distance between segments a0-a1 and b0-b1 (arrays [..., 2]); 0 where they intersect."""
    ax, ay, bx, by = a0[..., 0], a0[..., 1], a1[..., 0], a1[..., 1]
    cx, cy, dx, dy = b0[..., 0], b0[..., 1], b1[..., 0], b1[..., 1]
    d1 = _cross(bx - ax, by - ay, cx - ax, cy - ay)
    d2 = _cross(bx - ax, by - ay, dx - ax, dy - ay)
    d3 = _cross(dx - cx, dy - cy, ax - cx, ay - cy)
    d4 = _cross(dx - cx, dy - cy, bx - cx, by - cy)
    cross = (d1 * d2 <= 0) & (d3 * d4 <= 0) & ~((d1 == 0) & (d2 == 0))
    dist = np.minimum(np.minimum(point_segment_distance(ax, ay, cx, cy, dx, dy),
                                 point_segment_distance(bx, by, cx, cy, dx, dy)),
                      np.minimum(point_segment_distance(cx, cy, ax, ay, bx, by),
                                 point_segment_distance(dx, dy, ax, ay, bx, by)))
    return np.where(cross, 0.0, dist)


def points_in_polygon(pts: np.ndarray, poly: np.ndarray) -> np.ndarray:
    """pts (..., 2) inside a simple (possibly non-convex) polygon (k, 2)."""
    x, y = pts[..., 0], pts[..., 1]
    inside = np.zeros(x.shape, bool)
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i - 1], poly[i]
        if y1 == y2:
            continue
        hit = ((y1 > y) != (y2 > y)) & (x < (x2 - x1) * (y - y1) / (y2 - y1) + x1)
        inside ^= hit
    return inside


# ---------------------------------------------------------------------------------------------- obstacles
def shape_polygon(shape) -> np.ndarray | None:
    """nav.blueprint.Shape (map metres) -> polygon (k, 2), None for a circle."""
    if shape.type == "circle":
        return None
    return np.asarray(shape.corners(), float)


@dataclass
class ExactObstacles:
    polygons: list  # [(item_id, kind, (k, 2) array)]
    circles: list  # [(item_id, kind, cx, cy, r)]
    width_m: float
    height_m: float

    def __post_init__(self):
        edges, owner = [], []
        for n, (_, _, poly) in enumerate(self.polygons):
            for i in range(len(poly)):
                edges.append((poly[i - 1], poly[i]))
                owner.append(n)
        self._edges = np.asarray(edges, float).reshape(-1, 2, 2)
        self._owner = np.asarray(owner, int)
        self._verts = [p for _, _, p in self.polygons]

    # -------------------------------------------------------------- construction
    @classmethod
    def from_blueprint(cls, bp, extra: dict | None = None, include_keep_out: bool = True,
                       cells: np.ndarray | None = None, resolution_m: float | None = None) -> "ExactObstacles":
        """Blocking obstacles / objects (+ keep-out zones) of a parsed Blueprint, `extra` {id: Shape} (e.g. truth-only
        or dynamic obstacles), and optional occupied `cells` (bool [iy, ix]) as 5 cm squares for map cells without
        an exact shape (shared-map observations)."""
        polys, circles = [], []

        def add(iid, kind, shape):
            if shape.type == "circle":
                circles.append((iid, kind, shape.cx, shape.cy, shape.radius))
            else:
                polys.append((iid, kind, shape_polygon(shape)))

        for it in [*bp.obstacles, *bp.objects]:
            if it.blocking:
                add(it.item_id, it.kind, it.shape)
        if include_keep_out:
            for z in bp.zones:
                if z.kind == "keep_out":
                    add(z.item_id, "keep_out", z.shape)
        for iid, shape in (extra or {}).items():
            add(iid, "extra", shape)
        if cells is not None and cells.any():
            r = float(resolution_m)
            for iy, ix in zip(*np.nonzero(cells)):
                x0, y0 = ix * r, iy * r
                polys.append((f"cell:{iy},{ix}", "cell",
                              np.array([[x0, y0], [x0 + r, y0], [x0 + r, y0 + r], [x0, y0 + r]])))
        return cls(polys, circles, float(bp.width_m), float(bp.height_m))

    # -------------------------------------------------------------- queries
    def body_clearance(self, body: BodyModel, poses) -> tuple[np.ndarray, list]:
        """Exact distance [m] from the body rectangle at each pose to the nearest obstacle (0 = touching or
        overlapping) and the id of that obstacle (None when there is none)."""
        p = np.atleast_2d(np.asarray(poses, float))
        n = len(p)
        best = np.full(n, np.inf)
        who: list = [None] * n
        if n == 0:
            return best, who
        corners = body.corners(p)  # (n, 4, 2)
        if len(self._edges):
            a0, a1 = corners, np.roll(corners, -1, axis=1)  # body edges (n, 4, 2)
            d = segment_distance(a0[:, :, None, :], a1[:, :, None, :],
                                 self._edges[None, None, :, 0, :], self._edges[None, None, :, 1, :])  # (n, 4, m)
            d = d.min(axis=1)  # (n, m)
            per_poly = np.full((n, len(self.polygons)), np.inf)
            np.minimum.at(per_poly.T, self._owner, d.T)
            for k, (_, _, poly) in enumerate(self.polygons):
                loc = body.to_local(p, poly)  # polygon vertex inside the body
                vin = ((np.abs(loc[..., 0]) <= body.half_length) & (np.abs(loc[..., 1]) <= body.half_width)).any(1)
                cin = points_in_polygon(corners, poly).any(1)  # body corner inside the polygon
                per_poly[vin | cin, k] = 0.0
            k = per_poly.argmin(axis=1)
            v = per_poly[np.arange(n), k]
            upd = v < best
            best[upd] = v[upd]
            for i in np.nonzero(upd)[0]:
                who[i] = self.polygons[k[i]][0]
        for iid, _, cx, cy, r in self.circles:
            loc = body.to_local(p, [[cx, cy]])[:, 0, :]
            dx = np.maximum(np.abs(loc[:, 0]) - body.half_length, 0.0)
            dy = np.maximum(np.abs(loc[:, 1]) - body.half_width, 0.0)
            v = np.maximum(np.hypot(dx, dy) - r, 0.0)
            upd = v < best
            best[upd] = v[upd]
            for i in np.nonzero(upd)[0]:
                who[i] = iid
        return best, who

    def edge_clearance(self, body: BodyModel, poses) -> np.ndarray:
        """Distance [m] from the body to the field edge (negative = a corner is outside the field)."""
        c = body.corners(poses)
        return np.minimum(np.minimum(c[..., 0], self.width_m - c[..., 0]),
                          np.minimum(c[..., 1], self.height_m - c[..., 1])).min(axis=1)

    def point_clearance(self, pts) -> np.ndarray:
        """Exact distance from points (m, 2) to the nearest obstacle (0 inside one). Used for planner cells."""
        q = np.atleast_2d(np.asarray(pts, float))
        best = np.full(len(q), np.inf)
        if len(self._edges):
            e0, e1 = self._edges[None, :, 0, :], self._edges[None, :, 1, :]
            d = point_segment_distance(q[:, None, 0], q[:, None, 1], e0[..., 0], e0[..., 1], e1[..., 0], e1[..., 1])
            best = np.minimum(best, d.min(axis=1))
            for _, _, poly in self.polygons:
                best[points_in_polygon(q, poly)] = 0.0
        for _, _, cx, cy, r in self.circles:
            best = np.minimum(best, np.maximum(np.hypot(q[:, 0] - cx, q[:, 1] - cy) - r, 0.0))
        return best


def bodies_clearance(body: BodyModel, a, b) -> np.ndarray:
    """Exact distance between the body at poses a (n, 3) and the body at poses b (n, 3) (0 = touching)."""
    ca, cb = body.corners(a), body.corners(b)
    d = segment_distance(ca[:, :, None, :], np.roll(ca, -1, axis=1)[:, :, None, :],
                         cb[:, None, :, :], np.roll(cb, -1, axis=1)[:, None, :, :]).min(axis=(1, 2))
    inside = np.zeros(len(ca), bool)
    for i in range(len(ca)):
        inside[i] = points_in_polygon(cb[i], ca[i]).any() or points_in_polygon(ca[i], cb[i]).any()
    return np.where(inside, 0.0, d)


def ray_distances(exact: "ExactObstacles", origins, dirs, extra_polys=(), max_m: float = 1.0,
                  edge_is_wall: bool = True) -> np.ndarray:
    """Distance along each ray (origins / unit dirs (k, 2)) to the first obstacle edge / circle / extra polygon, and
    to the field edge when edge_is_wall. 0 when the origin is inside something; max_m when nothing is hit."""
    o = np.atleast_2d(np.asarray(origins, float))
    d = np.atleast_2d(np.asarray(dirs, float))
    best = np.full(len(o), float(max_m))
    polys = [p for _, _, p in exact.polygons] + [np.asarray(p, float) for p in extra_polys]
    for poly in polys:
        inside = points_in_polygon(o, poly)
        best[inside] = 0.0
        a, b = poly, np.roll(poly, -1, axis=0)
        e = b - a  # (m, 2)
        den = _cross(d[:, None, 0], d[:, None, 1], e[None, :, 0], e[None, :, 1])  # (k, m)
        w = a[None, :, :] - o[:, None, :]
        with np.errstate(divide="ignore", invalid="ignore"):
            t = _cross(w[..., 0], w[..., 1], e[None, :, 0], e[None, :, 1]) / den
            u = _cross(w[..., 0], w[..., 1], d[:, None, 0], d[:, None, 1]) / den
        ok = (np.abs(den) > 1e-12) & (t >= 0) & (u >= 0) & (u <= 1)
        tt = np.where(ok, t, np.inf).min(axis=1)
        best = np.minimum(best, tt)
    for _, _, cx, cy, r in exact.circles:
        f = o - np.array([cx, cy])
        bq = (f * d).sum(1)
        cq = (f * f).sum(1) - r * r
        disc = bq * bq - cq
        inside = cq <= 0
        best[inside] = 0.0
        with np.errstate(invalid="ignore"):
            t0 = -bq - np.sqrt(np.where(disc >= 0, disc, np.nan))
        hit = (disc >= 0) & (t0 >= 0)
        best = np.where(hit, np.minimum(best, t0), best)
    if edge_is_wall:
        W, H = exact.width_m, exact.height_m
        out = (o[:, 0] < 0) | (o[:, 0] > W) | (o[:, 1] < 0) | (o[:, 1] > H)
        with np.errstate(divide="ignore", invalid="ignore"):
            tx = np.where(d[:, 0] > 0, (W - o[:, 0]) / d[:, 0], np.where(d[:, 0] < 0, -o[:, 0] / d[:, 0], np.inf))
            ty = np.where(d[:, 1] > 0, (H - o[:, 1]) / d[:, 1], np.where(d[:, 1] < 0, -o[:, 1] / d[:, 1], np.inf))
        best = np.minimum(best, np.minimum(tx, ty))
        best[out] = 0.0
    return np.maximum(best, 0.0)


def exact_sonar(exact: "ExactObstacles", pose, other_poses=(), body: BodyModel | None = None,
                half_angle_deg: float = 12.5, max_m: float = 1.0, min_m: float = 0.10) -> float | None:
    """collision.simulate_sonar with EXACT geometry: three rays (-a, 0, +a) from the nose (length / 2 ahead of the
    centre), shortest echo; other robots as 237 x 126 mm boxes; the field edge as a wall. None inside the blind
    zone (< min_m), max_m when nothing is in range. A SIMULATED sensor reading (same cone as simulate_sonar)."""
    body = body or BodyModel()
    x, y, yaw = (float(v) for v in pose)
    nose = body.length_m / 2
    ang = yaw + np.radians([-half_angle_deg, 0.0, half_angle_deg])
    dirs = np.c_[np.cos(ang), np.sin(ang)]
    org = np.repeat([[x + nose * math.cos(yaw), y + nose * math.sin(yaw)]], 3, axis=0)
    others = [body.corners([q])[0] for q in other_poses]
    best = float(ray_distances(exact, org, dirs, others, max_m).min())
    return None if best < min_m else min(max_m, best)


__all__ = ["BodyModel", "ExactObstacles", "bodies_clearance", "segment_distance", "points_in_polygon",
           "ray_distances", "exact_sonar"]

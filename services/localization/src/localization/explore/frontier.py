"""Frontier-based exploration (Yamauchi 1997) on the exploration occupancy grid + safe path planning.

    frontier cell   : FREE cell with at least one 4-neighbour UNKNOWN cell
    frontier        : 8-connected cluster of frontier cells (>= frontier_min_cells)
    traversable     : FREE and farther than `inflation_m` from every OCCUPIED cell. UNKNOWN is never traversable
                      (the robot only drives through space that a sensor or its own body has shown to be free)
    goal of a frontier : the traversable cell nearest (in path length) to the robot from which a frontier cell is
                      within `view_radius` -- the robot stops short of the frontier and observes it
    score           : w_info * information gain [m^2 unknown within info_radius] - w_dist * path length [m]
                      - w_risk * risk [0..1, 1 = touching the inflation band]; scaled by localisation confidence
Frontier cells on the grid border are reported as `map_boundary` (the grid ends there, the space does not).
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field

import numpy as np

from .config import ExploreConfig

N4 = ((1, 0), (-1, 0), (0, 1), (0, -1))
N8 = N4 + ((1, 1), (1, -1), (-1, 1), (-1, -1))


def disk_offsets(radius_cells: float):
    r = int(math.ceil(radius_cells))
    return [(dy, dx) for dy in range(-r, r + 1) for dx in range(-r, r + 1) if dy * dy + dx * dx <= radius_cells ** 2]


def dilate(mask: np.ndarray, radius_cells: float) -> np.ndarray:
    out = np.zeros_like(mask)
    n0, n1 = mask.shape
    for dy, dx in disk_offsets(radius_cells):
        ys, yd = (slice(0, n0 - dy), slice(dy, n0)) if dy >= 0 else (slice(-dy, n0), slice(0, n0 + dy))
        xs, xd = (slice(0, n1 - dx), slice(dx, n1)) if dx >= 0 else (slice(-dx, n1), slice(0, n1 + dx))
        out[yd, xd] |= mask[ys, xs]
    return out


def traversable(classes: np.ndarray, inflation_cells: float) -> np.ndarray:
    """Cells where the robot may stand and turn: the whole disc of radius `inflation` (spin radius + margin) has been
    OBSERVED free. Unknown cells count as obstacles: the ultrasonic misses corners and grazing walls, so space that was
    never seen free is not assumed empty."""
    return (classes == 1) & ~dilate(classes != 1, inflation_cells)


def dijkstra(trav: np.ndarray, start: tuple[int, int]) -> np.ndarray:
    dist = np.full(trav.shape, np.inf)
    if not (0 <= start[0] < trav.shape[0] and 0 <= start[1] < trav.shape[1]) or not trav[start]:
        return dist
    dist[start] = 0.0
    pq = [(0.0, start)]
    while pq:
        d, (y, x) = heapq.heappop(pq)
        if d > dist[y, x]:
            continue
        for dy, dx in N8:
            ny, nx = y + dy, x + dx
            if 0 <= ny < trav.shape[0] and 0 <= nx < trav.shape[1] and trav[ny, nx]:
                nd = d + (1.4142 if dy and dx else 1.0)
                if nd < dist[ny, nx]:
                    dist[ny, nx] = nd
                    heapq.heappush(pq, (nd, (ny, nx)))
    return dist


def path_from(dist: np.ndarray, goal: tuple[int, int]) -> list[tuple[int, int]]:
    """Steepest descent on the Dijkstra field from goal back to the start."""
    if not np.isfinite(dist[goal]):
        return []
    path = [goal]
    cur = goal
    while dist[cur] > 0:
        best = None
        for dy, dx in N8:
            ny, nx = cur[0] + dy, cur[1] + dx
            if 0 <= ny < dist.shape[0] and 0 <= nx < dist.shape[1] and dist[ny, nx] < dist[cur]:
                if best is None or dist[ny, nx] < dist[best]:
                    best = (ny, nx)
        if best is None:
            break
        cur = best
        path.append(cur)
    return path[::-1]


def clearance(classes: np.ndarray) -> np.ndarray:
    """Distance [cells] to the nearest occupied cell (BFS, 8-connected, capped)."""
    occ = classes == 2
    d = np.full(classes.shape, np.inf)
    d[occ] = 0
    frontier = list(zip(*np.nonzero(occ)))
    k = 0
    while frontier and k < 40:
        k += 1
        nxt = []
        for y, x in frontier:
            for dy, dx in N8:
                ny, nx = y + dy, x + dx
                if 0 <= ny < d.shape[0] and 0 <= nx < d.shape[1] and d[ny, nx] == np.inf:
                    d[ny, nx] = k
                    nxt.append((ny, nx))
        frontier = nxt
    return d


@dataclass
class Frontier:
    id: int
    cells: list
    centroid_xy: tuple
    boundary: bool  # touches the grid border
    goal_cell: tuple | None = None
    goal_xy: tuple | None = None
    path_m: float | None = None
    info_m2: float = 0.0
    risk: float = 0.0
    score: float | None = None
    status: str = "candidate"  # candidate | unreachable | blacklisted | map_boundary | selected
    reasons: list = field(default_factory=list)

    def to_dict(self, emap) -> dict:
        return {"id": self.id, "size": len(self.cells), "centroid": self.centroid_xy, "boundary": self.boundary,
                "goal": self.goal_xy, "path_m": self.path_m, "info_m2": round(self.info_m2, 3),
                "risk": round(self.risk, 3), "score": None if self.score is None else round(self.score, 3),
                "status": self.status, "reasons": self.reasons,
                "cells": [emap.centre(y, x) for y, x in self.cells[:400]]}


def find_frontiers(classes: np.ndarray, min_cells: int, tile_cells: int | None = None) -> list[list[tuple[int, int]]]:
    free, unk = classes == 1, classes == 0
    fr = np.zeros_like(free)
    for dy, dx in N4:
        sh = np.zeros_like(unk)
        n0, n1 = unk.shape
        ys, yd = (slice(0, n0 - dy), slice(dy, n0)) if dy >= 0 else (slice(-dy, n0), slice(0, n0 + dy))
        xs, xd = (slice(0, n1 - dx), slice(dx, n1)) if dx >= 0 else (slice(-dx, n1), slice(0, n1 + dx))
        sh[yd, xd] = unk[ys, xs]
        fr |= free & sh
    # grid border free cells are frontier too (the map ends there)
    border = np.zeros_like(free)
    border[0, :] = border[-1, :] = border[:, 0] = border[:, -1] = True
    fr |= free & border
    seen = np.zeros_like(fr)
    clusters = []
    for y, x in zip(*np.nonzero(fr)):
        if seen[y, x]:
            continue
        stack, cl = [(y, x)], []
        seen[y, x] = True
        while stack:
            cy, cx = stack.pop()
            cl.append((cy, cx))
            for dy, dx in N8:
                ny, nx = cy + dy, cx + dx
                if 0 <= ny < fr.shape[0] and 0 <= nx < fr.shape[1] and fr[ny, nx] and not seen[ny, nx]:
                    seen[ny, nx] = True
                    stack.append((ny, nx))
        if len(cl) >= min_cells:
            clusters.extend(_split(cl, tile_cells, min_cells))
    return clusters


def _split(cl, tile_cells, min_cells):
    """Long frontiers are split into tiles so that each part gets its own goal (Yamauchi treats a long frontier
    as one; with a short-range sensor its far end would otherwise be dismissed together with the near end)."""
    if tile_cells is None:
        return [cl]
    tiles = {}
    for y, x in cl:
        tiles.setdefault((y // tile_cells, x // tile_cells), []).append((y, x))
    parts = [p for p in tiles.values() if len(p) >= min_cells]
    return parts or [cl]


def evaluate(emap, robot_xy: tuple, cfg: ExploreConfig, loc_confidence: float, blacklist: list,
             view_radius_m: float = 0.35, observed_from: list = ()) -> dict:
    """Frontiers with goals, reachability and scores. Returns {frontiers, selected, dist, trav, status}."""
    c = emap.classes()
    res = cfg.resolution_m
    turn_ok = traversable(c, cfg.inflation_m / res)  # may stop and turn here
    trav = traversable(c, cfg.pass_inflation_m / res)  # may drive through here (straight segments)
    start = emap.cell(*robot_xy)
    if emap.inside(*start):
        # the robot stands where it is: its own cell is passable and turnable
        trav = trav.copy()
        turn_ok = turn_ok.copy()
        trav[start] = turn_ok[start] = True
    dist = dijkstra(trav, start)
    goal_ok = np.where(turn_ok, dist, np.inf)  # goals are where a sweep (full turn) happens
    clr = clearance(c)
    unk = c == 0
    info_off = disk_offsets(cfg.info_radius_m / res)
    view_off = disk_offsets(view_radius_m / res)
    n = c.shape[0]
    out = []
    for i, cells in enumerate(find_frontiers(c, cfg.frontier_min_cells, max(2, int(round(0.5 / res))))):
        ys = np.array([p[0] for p in cells])
        xs = np.array([p[1] for p in cells])
        cy, cx = int(round(ys.mean())), int(round(xs.mean()))
        boundary = bool(((ys == 0) | (ys == n - 1) | (xs == 0) | (xs == n - 1)).any())
        f = Frontier(id=i, cells=cells, centroid_xy=emap.centre(cy, cx), boundary=boundary)
        # goal: reachable cell with the smallest path length from which a frontier cell is within view radius
        best = None
        # goal: reachable cell within view radius of the frontier's own centre (fallback: of any of its cells)
        my, mx = min(cells, key=lambda p: (p[0] - cy) ** 2 + (p[1] - cx) ** 2)
        for src in ([(my, mx)], cells[:: max(1, len(cells) // 30)]):
            for (fy, fx) in src:
                for dy, dx in view_off:
                    gy, gx = fy + dy, fx + dx
                    if 0 <= gy < n and 0 <= gx < n and np.isfinite(goal_ok[gy, gx]):
                        if best is None or dist[gy, gx] < dist[best]:
                            best = (gy, gx)
            if best is not None:
                break
        if boundary and all(y in (0, n - 1) or x in (0, n - 1) for y, x in cells):
            f.status = "map_boundary"
            f.reasons.append("frontier lies on the grid border: the grid ends here, not the space")
        if best is None:
            if f.status == "candidate":
                f.status = "unreachable"
                f.reasons.append("no traversable cell within view radius is connected to the robot")
            out.append(f)
            continue
        f.goal_cell = best
        f.goal_xy = emap.centre(*best)
        f.path_m = float(dist[best]) * res
        f.info_m2 = float(sum(1 for dy, dx in info_off if 0 <= cy + dy < n and 0 <= cx + dx < n and unk[cy + dy, cx + dx])) * res * res
        cl_m = float(clr[best]) * res
        f.risk = float(np.clip(1.0 - (cl_m - cfg.inflation_m) / 0.3, 0.0, 1.0))
        if any(math.hypot(f.goal_xy[0] - bx, f.goal_xy[1] - by) < 0.2 for bx, by in blacklist):
            f.status = "blacklisted"
            f.reasons.append("goal attempted before without progress")
        if f.status == "candidate" and any(math.hypot(f.goal_xy[0] - ox, f.goal_xy[1] - oy) <= cfg.goal_tolerance_m
                                           for ox, oy in observed_from):
            f.status = "observed_from_here"
            f.reasons.append("a full observation sweep was already made at this goal; the frontier did not resolve "
                             "(e.g. the ultrasonic cone cannot see it from here)")
        if f.status == "candidate":
            f.score = (cfg.w_info * f.info_m2 - cfg.w_dist * f.path_m - cfg.w_risk * f.risk) * loc_confidence
        out.append(f)
    cands = [f for f in out if f.status == "candidate"]
    sel = max(cands, key=lambda f: f.score) if cands else None
    if sel:
        sel.status = "selected"
    if not out:
        status = "no_frontier"
    elif sel is None:
        status = "no_reachable_frontier"
    else:
        status = "selected"
    return {"frontiers": out, "selected": sel, "dist": dist, "trav": trav, "turn_ok": turn_ok, "status": status}


def next_step(emap, robot_pose, goal_cell, dist, trav, max_step_m: float, turn_ok=None,
              max_leg_m: float = 1.0) -> dict | None:
    """Next straight leg along the shortest path: the farthest path cell (<= max_leg_m) in straight line of sight
    over passable cells where the robot may stop and turn (turn_ok). The robot walks towards it in steps of at most
    max_step_m without turning (intermediate stops need no turning space). Returns {target_xy, leg_xy, bearing,
    distance, path} or None when no such leg exists."""
    path = path_from(dist, goal_cell)
    if len(path) < 2:
        return None
    pts = [emap.centre(*p) for p in path]
    x0, y0 = robot_pose.x, robot_pose.y
    leg = None
    for (px, py), cell in zip(pts[1:], path[1:]):
        d = math.hypot(px - x0, py - y0)
        if d > max_leg_m + 1e-9:
            break
        if (turn_ok is None or turn_ok[cell]) and line_clear(emap, trav, (x0, y0), (px, py)):
            leg = (px, py)
    if leg is None:
        return None
    dl = math.hypot(leg[0] - x0, leg[1] - y0)
    k = min(1.0, max_step_m / max(dl, 1e-9))
    target = (x0 + (leg[0] - x0) * k, y0 + (leg[1] - y0) * k)
    return {"target_xy": target, "leg_xy": leg, "bearing": math.atan2(leg[1] - y0, leg[0] - x0),
            "distance": math.hypot(target[0] - x0, target[1] - y0), "path": pts}


def line_clear(emap, trav, a, b) -> bool:
    n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (emap.cfg.resolution_m / 2)) + 1)
    for k in range(n + 1):
        x = a[0] + (b[0] - a[0]) * k / n
        y = a[1] + (b[1] - a[1]) * k / n
        cy, cx = emap.cell(x, y)
        if not emap.inside(cy, cx) or not trav[cy, cx]:
            if k == 0:
                continue  # the start cell may be inside the inflation band
            return False
    return True

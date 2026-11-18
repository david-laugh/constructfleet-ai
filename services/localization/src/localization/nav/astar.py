"""Single-agent grid A* for Part B (B-05). Used by NavGrid.plan(), the shared world model and the simulation.

Input   NavGrid (classes already carry the robot footprint: INFLATED = centre may not be there, TURN_RESTRICTED = may
        pass but an in-place turn may touch something), start / goal in map metres, AStarConfig, optional
        unknown-cell mask (shared map: cells nobody has observed yet).
Output  PlanResult: ok / error_code / reason, raw cell path, line-of-sight simplified waypoints (map m), length [m],
        cost [cell units incl. penalties], expanded nodes, map version used, heading changes at the waypoints.

Search  4- or 8-connected. A diagonal step is allowed only when BOTH orthogonal neighbours are traversable (no
        squeezing through the corner of an inflated cell). Step cost = step length x (1 + penalty of the cell entered);
        penalties >= 0, so the octile (8) / manhattan (4) / euclidean heuristic stays admissible and the path is
        cost-optimal on the grid.
Penalties  TURN_RESTRICTED cells (prefer space where the robot can turn) and UNKNOWN cells (shared map: unobserved
        floor is passable but not preferred). Both are configurable; 0 makes them plain free cells.

What this is NOT: a MechDog-drivable trajectory. It ignores heading, turn time, the measured left drift and stop slip
(explore/config.py RobotSpec) and other robots. `turns` lists every heading change so the path follower (B-06) can
check / execute it; a turn on a TURN_RESTRICTED cell is flagged. Multi-robot conflicts are mapf.py's job.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass

import numpy as np

from .grid import CLASS_NAMES, TURN_RESTRICTED, NavGrid, PlanResult

N4 = ((1, 0), (-1, 0), (0, 1), (0, -1))
N8 = N4 + ((1, 1), (1, -1), (-1, 1), (-1, -1))
SQRT2 = math.sqrt(2.0)


@dataclass
class AStarConfig:
    connectivity: int = 8  # 4 | 8
    heuristic: str = "auto"  # auto (octile for 8, manhattan for 4) | octile | manhattan | euclidean | zero
    turn_restricted_penalty: float = 0.5  # extra cost per unit length on TURN_RESTRICTED cells
    unknown_penalty: float = 0.5  # extra cost per unit length on unobserved cells (shared map)
    simplify: bool = True  # line-of-sight shortcut of the cell path
    turn_flag_rad: float = math.radians(15.0)  # heading change at a waypoint reported as a turn
    max_expansions: int | None = None  # None = unlimited

    def resolved_heuristic(self) -> str:
        if self.connectivity not in (4, 8):
            raise ValueError("connectivity must be 4 or 8")
        h = self.heuristic
        if h == "auto":
            return "octile" if self.connectivity == 8 else "manhattan"
        if h == "manhattan" and self.connectivity == 8:
            raise ValueError("manhattan over-estimates diagonal steps (inadmissible with 8-connectivity)")
        if h not in ("octile", "manhattan", "euclidean", "zero"):
            raise ValueError(f"unknown heuristic {h!r}")
        return h


def _h(kind: str, a: tuple[int, int], b: tuple[int, int]) -> float:
    dy, dx = abs(a[0] - b[0]), abs(a[1] - b[1])
    if kind == "octile":
        return (dx + dy) + (SQRT2 - 2.0) * min(dx, dy)
    if kind == "manhattan":
        return float(dx + dy)
    if kind == "euclidean":
        return math.hypot(dx, dy)
    return 0.0


def astar_cells(passable: np.ndarray, start: tuple[int, int], goal: tuple[int, int],
                penalty: np.ndarray | None = None, cfg: AStarConfig | None = None
                ) -> tuple[list[tuple[int, int]] | None, float, int, bool]:
    """Pure grid A*. Returns (cells start..goal or None, cost, expanded nodes, hit_expansion_limit)."""
    cfg = cfg or AStarConfig()
    hk = cfg.resolved_heuristic()
    ny, nx = passable.shape
    moves = N8 if cfg.connectivity == 8 else N4
    g = np.full(passable.shape, np.inf)
    parent = np.full(passable.shape + (2,), -1, np.int32)
    closed = np.zeros(passable.shape, bool)
    g[start] = 0.0
    tie = 0
    pq = [(_h(hk, start, goal), 0.0, tie, start)]
    expanded = 0
    while pq:
        _, gc, _, cur = heapq.heappop(pq)
        if closed[cur]:
            continue
        closed[cur] = True
        expanded += 1
        if cur == goal:
            path = [cur]
            while path[-1] != start:
                py, px = parent[path[-1]]
                path.append((int(py), int(px)))
            return path[::-1], float(gc), expanded, False
        if cfg.max_expansions is not None and expanded >= cfg.max_expansions:
            return None, math.inf, expanded, True
        y, x = cur
        for dy, dx in moves:
            ny_, nx_ = y + dy, x + dx
            if not (0 <= ny_ < ny and 0 <= nx_ < nx) or not passable[ny_, nx_] or closed[ny_, nx_]:
                continue
            if dy and dx and not (passable[y + dy, x] and passable[y, x + dx]):
                continue  # corner cutting
            step = SQRT2 if (dy and dx) else 1.0
            if penalty is not None:
                step *= 1.0 + float(penalty[ny_, nx_])
            ng = gc + step
            if ng < g[ny_, nx_]:
                g[ny_, nx_] = ng
                parent[ny_, nx_] = (y, x)
                tie += 1
                heapq.heappush(pq, (ng + _h(hk, (ny_, nx_), goal), ng, tie, (ny_, nx_)))
    return None, math.inf, expanded, False


def _turns(grid: NavGrid, wps: list[tuple[float, float]], start_yaw: float | None, flag: float) -> list[dict]:
    """Heading change needed at each waypoint (index 0 = at the start, only if start_yaw is known)."""
    out = []
    heading = start_yaw
    for i in range(len(wps) - 1):
        a, b = wps[i], wps[i + 1]
        seg = math.atan2(b[1] - a[1], b[0] - a[0])
        if heading is not None:
            d = (seg - heading + math.pi) % (2 * math.pi) - math.pi
            if abs(d) >= flag:
                c = grid.class_at(*a)
                out.append({"waypoint_index": i, "x_m": round(a[0], 3), "y_m": round(a[1], 3),
                            "turn_rad": round(d, 4), "cell_class": CLASS_NAMES.get(c, "out_of_map"),
                            "turn_in_place_safe": c is not None and c < TURN_RESTRICTED})
        heading = seg
    return out


def plan_on_grid(grid: NavGrid, start_xy, goal_xy, cfg: AStarConfig | None = None,
                 unknown_mask: np.ndarray | None = None, start_yaw: float | None = None) -> PlanResult:
    cfg = cfg or AStarConfig()
    name = f"astar-{cfg.connectivity}"
    ver = grid.version()

    def fail(code, reason, **kw):
        return PlanResult(False, code, reason, planner=name, map_version=ver, **kw)

    try:
        sx, sy, gx, gy = (float(v) for v in (*start_xy, *goal_xy))
    except (TypeError, ValueError):
        return fail("BAD_REQUEST", "start / goal must be two numbers each")
    if not all(math.isfinite(v) for v in (sx, sy, gx, gy)):
        return fail("BAD_REQUEST", "start / goal not finite")
    s, gcell = grid.world_to_cell(sx, sy), grid.world_to_cell(gx, gy)
    if s is None or gcell is None:
        return fail("OUT_OF_MAP", f"{'start' if s is None else 'goal'} outside the map "
                                  f"[0, {grid.bp.width_m}) x [0, {grid.bp.height_m})")
    cls = grid.classes
    trav = grid.traversable()
    if not trav[s]:
        return fail("START_BLOCKED", f"start cell is {CLASS_NAMES[int(cls[s])]}")
    if not trav[gcell]:
        return fail("GOAL_BLOCKED", f"goal cell is {CLASS_NAMES[int(cls[gcell])]}")
    pen = np.where(cls == TURN_RESTRICTED, cfg.turn_restricted_penalty, 0.0)
    if unknown_mask is not None:
        pen = pen + np.where(unknown_mask, cfg.unknown_penalty, 0.0)
    cells, cost, expanded, limited = astar_cells(trav, s, gcell, pen, cfg)
    if cells is None:
        if limited:
            return fail("NO_PATH", f"search stopped after {expanded} expansions (max_expansions)", expanded=expanded)
        return fail("NO_PATH", "goal not connected to the start through traversable cells", expanded=expanded)
    pts = [(sx, sy)] + [grid.cell_to_world(*c) for c in cells[1:-1]] + [(gx, gy)]
    if len(cells) == 1:
        pts = [(sx, sy), (gx, gy)]
    wps = grid._simplify(pts, trav) if cfg.simplify else pts
    length = sum(math.dist(wps[i], wps[i + 1]) for i in range(len(wps) - 1))
    warn = ["grid path only: heading, turn time, drift and other robots not checked (path follower B-06 / MAPF)"]
    if cls[gcell] == TURN_RESTRICTED:
        warn.append("goal is turn_restricted: an in-place turn there may touch an obstacle")
    if unknown_mask is not None:
        n_unk = int(sum(unknown_mask[c] for c in cells))
        if n_unk:
            warn.append(f"path crosses {n_unk} unobserved cells (shared map unknown): re-check when observed")
    turns = _turns(grid, wps, start_yaw, cfg.turn_flag_rad)
    if any(not t["turn_in_place_safe"] for t in turns):
        warn.append("a heading change falls on a turn_restricted cell: turn there may touch an obstacle")
    return PlanResult(True, waypoints=wps, length_m=length, warnings=warn, planner=name, cells=cells, cost=cost,
                      expanded=expanded, map_version=ver, turns=turns)


def path_blocked(grid: NavGrid, cells: list[tuple[int, int]]) -> list[tuple[int, int]]:
    """Cells of a previously planned path that are no longer traversable on `grid` (replanning trigger)."""
    trav = grid.traversable()
    return [c for c in cells if not (0 <= c[0] < grid.ny and 0 <= c[1] < grid.nx) or not trav[c]]


def segments_blocked(grid: NavGrid, waypoints: list[tuple[float, float]]) -> bool:
    """True when a straight waypoint segment crosses a non-traversable cell (checks the simplified path too)."""
    trav = grid.traversable()
    return any(not grid._los(waypoints[i], waypoints[i + 1], trav) for i in range(len(waypoints) - 1))

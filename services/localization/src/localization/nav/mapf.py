"""Data structures for future multi-robot path finding (MAPF). NO MAPF solver here (out of scope 2026-11-17).

Shared definitions every future planner (Prioritized Planning, Cooperative A*, CBS) and the executor must agree on:

    space      the NavGrid of the current map (same cells for all robots; map frame, metres)
    time       discrete steps of `dt_s` seconds counted from `t0` (UTC epoch s) of the plan
    robot      RobotNavState: pose (from localization, with status), goal, priority, timed path
    conflict   vertex  : two robots within `min_sep_cells` (Chebyshev) at the same step
               edge    : two robots swap cells between step k and k+1
    reservation  (cell, step) -> robot_id table; a robot reserves the cells of its timed path (+ footprint)

A timed grid path is an ABSTRACT plan. It ignores MechDog's left drift, turn time, stop slip and pose error; the
navigation controller (B-06) must turn it into motion and re-plan when the robot leaves its corridor. Keep the two
separate: planners produce TimedPath, the controller consumes it.
"""

from __future__ import annotations

from dataclasses import dataclass, field

Cell = tuple[int, int]  # (iy, ix)


@dataclass
class TimedPath:
    robot_id: str
    t0: float  # UTC epoch [s] of step 0
    dt_s: float
    cells: list[Cell]  # cells[k] = where the robot is at step k (waiting = repeated cell)

    def at(self, k: int) -> Cell:
        return self.cells[min(k, len(self.cells) - 1)]  # stays at the goal after arriving

    @property
    def steps(self) -> int:
        return len(self.cells)


@dataclass
class RobotNavState:
    robot_id: str
    localization_status: str  # LocStatus value; planners must skip robots without a usable pose
    x_m: float | None
    y_m: float | None
    heading_rad: float | None
    goal: tuple[float, float, float | None] | None = None
    priority: int = 0  # higher plans first (prioritized planning)
    task_id: str | None = None
    path: TimedPath | None = None
    nav_status: str = "idle"  # navigation-status.v1 status

    @property
    def plannable(self) -> bool:
        return self.localization_status in ("localized", "degraded") and self.x_m is not None


@dataclass
class Conflict:
    kind: str  # vertex | edge
    step: int
    robots: tuple[str, str]
    cells: tuple[Cell, Cell]


def find_conflicts(paths: list[TimedPath], min_sep_cells: int = 0) -> list[Conflict]:
    """Pairwise vertex / edge conflicts. min_sep_cells > 0 treats robots closer than that (Chebyshev distance) as a
    vertex conflict (robot footprint > one cell). All paths must share t0 and dt_s."""
    if not paths:
        return []
    if any(p.t0 != paths[0].t0 or p.dt_s != paths[0].dt_s for p in paths):
        raise ValueError("paths must share t0 and dt_s (one time base)")
    horizon = max(p.steps for p in paths)
    out: list[Conflict] = []
    for i, a in enumerate(paths):
        for b in paths[i + 1:]:
            for k in range(horizon):
                ca, cb = a.at(k), b.at(k)
                if max(abs(ca[0] - cb[0]), abs(ca[1] - cb[1])) <= min_sep_cells:
                    out.append(Conflict("vertex", k, (a.robot_id, b.robot_id), (ca, cb)))
                    continue
                if k + 1 < horizon and a.at(k + 1) == cb and b.at(k + 1) == ca:
                    out.append(Conflict("edge", k, (a.robot_id, b.robot_id), (ca, cb)))
    return out


@dataclass
class ReservationTable:
    """(cell, step) reservations of committed paths. A planner checks `free()` before committing a new path."""

    t0: float
    dt_s: float
    footprint_cells: int = 0  # Chebyshev radius reserved around the path cell
    table: dict[tuple[Cell, int], str] = field(default_factory=dict)
    goals: dict[Cell, tuple[str, int]] = field(default_factory=dict)  # parked robots block their goal afterwards

    def _cells(self, c: Cell):
        r = self.footprint_cells
        return [(c[0] + dy, c[1] + dx) for dy in range(-r, r + 1) for dx in range(-r, r + 1)]

    def free(self, cell: Cell, step: int, robot_id: str) -> bool:
        for c in self._cells(cell):
            owner = self.table.get((c, step))
            if owner and owner != robot_id:
                return False
            g = self.goals.get(c)
            if g and g[0] != robot_id and step >= g[1]:
                return False
        return True

    def reserve(self, path: TimedPath) -> list[tuple[Cell, int]]:
        """Reserve a path; returns the clashing (cell, step) pairs and reserves nothing if there are any."""
        if path.t0 != self.t0 or path.dt_s != self.dt_s:
            raise ValueError("path time base differs from the table")
        clashes = [(c, k) for k, c in enumerate(path.cells) if not self.free(c, k, path.robot_id)]
        for k in range(len(path.cells) - 1):  # edge (swap) conflicts: someone moves c[k+1] -> c[k] meanwhile
            c0, c1 = path.cells[k], path.cells[k + 1]
            other = self.table.get((c1, k))
            if c0 != c1 and other and other != path.robot_id and self.table.get((c0, k + 1)) == other:
                clashes.append((c1, k))
        if clashes:
            return clashes
        for k, c in enumerate(path.cells):
            for cc in self._cells(c):
                self.table[(cc, k)] = path.robot_id
        self.goals[path.cells[-1]] = (path.robot_id, len(path.cells) - 1)
        return []

    def release(self, robot_id: str) -> None:
        self.table = {k: v for k, v in self.table.items() if v != robot_id}
        self.goals = {k: v for k, v in self.goals.items() if v[0] != robot_id}

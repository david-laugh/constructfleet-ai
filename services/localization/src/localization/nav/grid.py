"""Navigation occupancy grid built from the site blueprint (+ dynamic obstacles from perception).

This is a PLANNING map: it holds what the blueprint and the obstacle reports claim. It is separate from the
exploration grid (explore/map.py, ultrasonic evidence only) and from the SLAM map points.

Cell classes (uint8):
    FREE             0  robot centre may stand here and turn in place
    TURN_RESTRICTED  1  centre may stand / pass, but an in-place turn may touch something (within spin radius)
    INFLATED         2  centre may NOT be here (within half body width + margin of an obstacle / the field edge)
    OCCUPIED         3  obstacle, plank, material, dynamic obstacle
    KEEP_OUT         4  keep_out zone from the blueprint

Grid layout: row iy = y / resolution (row 0 = bottom edge, y up), column ix = x / resolution. Cell (iy, ix) covers
[ix*r, (ix+1)*r) x [iy*r, (iy+1)*r) in the map frame. Obstacles are rasterised conservatively: a cell is marked when
its centre lies within half a cell of the shape.

Robot size comes from explore.config.RobotSpec (measured / derived values with provenance). The inflation margin is
an ASSUMED safety reserve (default 2 cm).
"""

from __future__ import annotations

import base64
import json
import math
import time
import zlib
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from localization.explore.config import RobotSpec
from localization.explore.frontier import dilate

from .blueprint import Blueprint, Shape, parse_blueprint

FREE, TURN_RESTRICTED, INFLATED, OCCUPIED, KEEP_OUT = 0, 1, 2, 3, 4
CLASS_NAMES = {FREE: "free", TURN_RESTRICTED: "turn_restricted", INFLATED: "inflated", OCCUPIED: "occupied",
               KEEP_OUT: "keep_out"}
FORMAT = "dogistics-navgrid.v1"


@dataclass
class GridConfig:
    resolution_m: float = 0.05
    inflation_margin_m: float = 0.02  # ASSUMED reserve on top of the robot size
    boundary_is_obstacle: bool = True  # the field edge is treated like a wall
    robot: RobotSpec = field(default_factory=RobotSpec)

    @property
    def lethal_radius_m(self) -> float:
        """Robot centre must stay this far from obstacles: half body width + margin (in-line passing)."""
        return self.robot.width_m / 2 + self.inflation_margin_m

    @property
    def turn_radius_m(self) -> float:
        """Free disc needed for an in-place turn: spin radius (P0-2, derived) + margin."""
        return self.robot.spin_radius_m + self.inflation_margin_m

    def to_dict(self) -> dict:
        return {"resolution_m": self.resolution_m, "inflation_margin_m": self.inflation_margin_m,
                "inflation_margin_provenance": "assumed", "boundary_is_obstacle": self.boundary_is_obstacle,
                "lethal_radius_m": round(self.lethal_radius_m, 4), "turn_radius_m": round(self.turn_radius_m, 4),
                "robot_width_m": self.robot.width_m, "robot_length_m": self.robot.length_m,
                "robot_spin_radius_m": self.robot.spin_radius_m}


@dataclass
class DynamicObstacle:
    obstacle_id: str
    shape: Shape
    source: str  # e.g. "detections:mechdog-02" / "operator"
    stamp: float  # [s since epoch] when it was observed
    expires_at: float | None  # None = until replaced / cleared
    object_class: str | None = None

    def to_dict(self) -> dict:
        return {"obstacle_id": self.obstacle_id, "shape": self.shape.to_dict(), "source": self.source,
                "stamp": self.stamp, "expires_at": self.expires_at, "object_class": self.object_class}


@dataclass
class PlanResult:
    ok: bool
    error_code: str | None = None
    reason: str | None = None
    waypoints: list[tuple[float, float]] = field(default_factory=list)
    length_m: float | None = None
    warnings: list[str] = field(default_factory=list)
    # A* details (astar.py). `cells` = raw grid path (iy, ix); cost in cell units incl. penalties.
    planner: str | None = None
    cells: list[tuple[int, int]] = field(default_factory=list)
    cost: float | None = None
    expanded: int | None = None
    map_version: dict | None = None
    turns: list[dict] = field(default_factory=list)  # heading changes at waypoints, for the path follower (B-06)

    def to_dict(self) -> dict:
        return {"ok": self.ok, "error_code": self.error_code, "reason": self.reason,
                "waypoints_m": [[round(x, 3), round(y, 3)] for x, y in self.waypoints],
                "length_m": None if self.length_m is None else round(self.length_m, 3), "warnings": self.warnings,
                "planner": self.planner, "cost": None if self.cost is None else round(self.cost, 3),
                "expanded": self.expanded, "grid_cells": len(self.cells), "map_version": self.map_version,
                "turns": self.turns}


def _encode(a: np.ndarray) -> str:
    return base64.b64encode(zlib.compress(np.ascontiguousarray(a, np.uint8).tobytes(), 9)).decode("ascii")


def _decode(s: str, shape: tuple[int, int]) -> np.ndarray:
    return np.frombuffer(zlib.decompress(base64.b64decode(s)), np.uint8).reshape(shape).copy()


class NavGrid:
    def __init__(self, blueprint: Blueprint, cfg: GridConfig | None = None):
        self.cfg = cfg or GridConfig()
        self.bp = blueprint
        r = self.cfg.resolution_m
        self.nx = int(math.ceil(blueprint.width_m / r - 1e-9))
        self.ny = int(math.ceil(blueprint.height_m / r - 1e-9))
        xs = (np.arange(self.nx) + 0.5) * r
        ys = (np.arange(self.ny) + 0.5) * r
        self._cx, self._cy = np.meshgrid(xs, ys)  # [iy, ix]
        self.dynamic: dict[str, DynamicObstacle] = {}
        self.dynamic_revision = 0
        self.built_at = time.time()
        self.static = np.zeros((self.ny, self.nx), bool)
        self.keepout = np.zeros((self.ny, self.nx), bool)
        # cell-level obstacles observed by robots (Shared World Model, world_model.py); same inflation as the rest
        self.observed = np.zeros((self.ny, self.nx), bool)
        self._rasterise_static()
        self._classes = self._compute_classes()

    # ------------------------------------------------------------------ build
    def shape_mask(self, s: Shape) -> np.ndarray:
        g = self.cfg.resolution_m / 2
        x, y = self._cx, self._cy
        if s.type == "circle":
            return np.hypot(x - s.cx, y - s.cy) <= s.radius + g
        if s.type == "rect":
            c, sn = math.cos(s.yaw), math.sin(s.yaw)
            u = c * (x - s.cx) + sn * (y - s.cy)
            v = -sn * (x - s.cx) + c * (y - s.cy)
            return (np.abs(u) <= s.width / 2 + g) & (np.abs(v) <= s.height / 2 + g)
        pts = np.asarray(s.points, float)
        inside = np.zeros(x.shape, bool)
        near = np.zeros(x.shape, bool)
        for i in range(len(pts)):
            (x1, y1), (x2, y2) = pts[i - 1], pts[i]
            crosses = ((y1 > y) != (y2 > y)) & (x < (x2 - x1) * (y - y1) / ((y2 - y1) if y2 != y1 else 1e-12) + x1)
            inside ^= crosses
            dx, dy = x2 - x1, y2 - y1
            L2 = dx * dx + dy * dy
            t = np.clip(((x - x1) * dx + (y - y1) * dy) / L2, 0, 1) if L2 > 0 else 0.0
            near |= np.hypot(x - (x1 + t * dx), y - (y1 + t * dy)) <= g
        return inside | near

    def _rasterise_static(self):
        self.static[:] = False
        self.keepout[:] = False
        for z in self.bp.zones:
            if z.kind == "keep_out":
                self.keepout |= self.shape_mask(z.shape)
        for it in [*self.bp.obstacles, *self.bp.objects]:
            if it.blocking:
                self.static |= self.shape_mask(it.shape)

    def _dynamic_mask(self) -> np.ndarray:
        m = np.zeros((self.ny, self.nx), bool)
        for d in self.dynamic.values():
            m |= self.shape_mask(d.shape)
        return m

    def _edge_distance(self) -> np.ndarray:
        w, h = self.bp.width_m, self.bp.height_m
        return np.minimum(np.minimum(self._cx, w - self._cx), np.minimum(self._cy, h - self._cy))

    def _compute_classes(self) -> np.ndarray:
        r = self.cfg.resolution_m
        dyn = self._dynamic_mask()
        dyn = dyn | self.observed
        hard = self.static | self.keepout | dyn
        cls = np.full((self.ny, self.nx), FREE, np.uint8)
        turn = dilate(hard, self.cfg.turn_radius_m / r)
        lethal = dilate(hard, self.cfg.lethal_radius_m / r)
        if self.cfg.boundary_is_obstacle:
            ed = self._edge_distance()
            turn |= ed < self.cfg.turn_radius_m
            lethal |= ed < self.cfg.lethal_radius_m
        cls[turn] = TURN_RESTRICTED
        cls[lethal] = INFLATED
        cls[self.static | dyn] = OCCUPIED
        cls[self.keepout] = KEEP_OUT
        return cls

    def rebuild(self) -> int:
        """Recompute classes; returns the number of cells whose class changed."""
        before = self._classes
        self._classes = self._compute_classes()
        return int((before != self._classes).sum())

    def apply_blueprint(self, bp: Blueprint) -> dict:
        """Blueprint update (same field size): re-rasterise, keep dynamic obstacles. A different frame (map id /
        field size) needs a new NavGrid -> raises ValueError so the caller re-creates the grid on purpose."""
        if bp.frame_signature() != self.bp.frame_signature():
            raise ValueError("blueprint frame changed (map id or field size): build a new NavGrid")
        before = self._classes
        self.bp = bp
        self._rasterise_static()
        self._classes = self._compute_classes()
        self.built_at = time.time()
        return {"cells_changed": int((before != self._classes).sum()), "map_version": bp.map_version}

    # ------------------------------------------------------------------ dynamic obstacles (Part C)
    def update_obstacles(self, obstacles: list[DynamicObstacle], source: str, replace_source: bool = True) -> dict:
        """Add / replace dynamic obstacles reported by `source`. With replace_source the previous obstacles from the
        same source are removed first (a new detection list from one robot replaces its old list)."""
        if replace_source:
            for k in [k for k, d in self.dynamic.items() if d.source == source]:
                del self.dynamic[k]
        for o in obstacles:
            o.source = source
            self.dynamic[f"{source}/{o.obstacle_id}"] = o
        self.dynamic_revision += 1
        return {"cells_changed": self.rebuild(), "dynamic_obstacles": len(self.dynamic),
                "dynamic_revision": self.dynamic_revision}

    def expire(self, now: float) -> int:
        old = [k for k, d in self.dynamic.items() if d.expires_at is not None and d.expires_at <= now]
        for k in old:
            del self.dynamic[k]
        if old:
            self.dynamic_revision += 1
            self.rebuild()
        return len(old)

    def set_observed_obstacles(self, mask: np.ndarray) -> int:
        """Replace the cell-level observed-obstacle layer (shared world model). Returns cells whose class changed."""
        mask = np.asarray(mask, bool)
        if mask.shape != (self.ny, self.nx):
            raise ValueError(f"observed mask shape {mask.shape} != grid {(self.ny, self.nx)}")
        if np.array_equal(mask, self.observed):
            return 0
        self.observed = mask.copy()
        self.dynamic_revision += 1
        return self.rebuild()

    def clear_obstacles(self, source: str | None = None) -> int:
        ks = [k for k, d in self.dynamic.items() if source is None or d.source == source]
        for k in ks:
            del self.dynamic[k]
        if ks:
            self.dynamic_revision += 1
            self.rebuild()
        return len(ks)

    # ------------------------------------------------------------------ queries
    @property
    def classes(self) -> np.ndarray:
        return self._classes

    def world_to_cell(self, x: float, y: float) -> tuple[int, int] | None:
        r = self.cfg.resolution_m
        if not (0 <= x < self.bp.width_m and 0 <= y < self.bp.height_m):
            return None
        return (min(int(y / r), self.ny - 1), min(int(x / r), self.nx - 1))

    def cell_to_world(self, iy: int, ix: int) -> tuple[float, float]:
        r = self.cfg.resolution_m
        return ((ix + 0.5) * r, (iy + 0.5) * r)

    def class_at(self, x: float, y: float) -> int | None:
        c = self.world_to_cell(x, y)
        return None if c is None else int(self._classes[c])

    def traversable(self) -> np.ndarray:
        return self._classes <= TURN_RESTRICTED

    def plan(self, start_xy: tuple[float, float], goal_xy: tuple[float, float], cfg=None, unknown_mask=None,
             start_yaw: float | None = None) -> PlanResult:
        """Grid A* (astar.py; 8-connected, no corner cutting, octile heuristic) + line-of-sight simplified waypoints.
        A grid path only: heading, turn time, MechDog drift and other robots are NOT considered (B-06 / MAPF)."""
        from .astar import plan_on_grid

        return plan_on_grid(self, start_xy, goal_xy, cfg, unknown_mask=unknown_mask, start_yaw=start_yaw)

    def _los(self, a, b, trav) -> bool:
        """Continuous segment a -> b (map metres) stays on traversable cells (sampled every 1/8 cell)."""
        n = int(math.ceil(math.dist(a, b) / (self.cfg.resolution_m / 8))) + 1
        for t in np.linspace(0.0, 1.0, n):
            c = self.world_to_cell(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            if c is None or not trav[c]:
                return False
        return True

    def _simplify(self, pts, trav):
        """Greedy line-of-sight shortcut over the grid path (the raw 8-connected path is always kept if needed)."""
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self._los(pts[i], pts[j], trav):
                j -= 1
            out.append(pts[j])
            i = j
        return out

    # ------------------------------------------------------------------ versioning / IO
    def version(self) -> dict:
        return {"map_id": self.bp.map_id, "map_version": self.bp.map_version,
                "frame_signature": self.bp.frame_signature(), "blueprint_hash": self.bp.content_hash(),
                "dynamic_revision": self.dynamic_revision}

    def counts(self) -> dict:
        return {CLASS_NAMES[k]: int((self._classes == k).sum()) for k in CLASS_NAMES}

    def to_dict(self, include_layers: bool = True) -> dict:
        d = {"format": FORMAT, **self.version(), "resolution_m": self.cfg.resolution_m,
             "width": self.nx, "height": self.ny, "origin_m": [0.0, 0.0], "row_order": "bottom_to_top",
             "frame": "map", "class_names": CLASS_NAMES, "config": self.cfg.to_dict(), "counts": self.counts(),
             "built_at": self.built_at,
             "classes_zlib_b64": _encode(self._classes),
             "dynamic_obstacles": [o.to_dict() for o in self.dynamic.values()]}
        if include_layers:
            d["layers_zlib_b64"] = {"static": _encode(self.static), "keep_out": _encode(self.keepout),
                                    "observed": _encode(self.observed)}
            d["blueprint"] = self.bp.to_dict()
        return d

    def save(self, path: str | Path) -> Path:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(self.to_dict(), ensure_ascii=False), encoding="utf-8")
        return p

    @classmethod
    def load(cls, path: str | Path, cfg: GridConfig | None = None, verify: bool = True) -> "NavGrid":
        """Load a saved grid. With verify the stored blueprint is re-rasterised and must reproduce the stored
        classes and version (detects a file edited by hand, a different resolution or a code change)."""
        d = json.loads(Path(path).read_text(encoding="utf-8"))
        if d.get("format") != FORMAT:
            raise ValueError(f"not a {FORMAT} file")
        bp = parse_blueprint(d["blueprint"])
        c = cfg or GridConfig(resolution_m=d["resolution_m"],
                              inflation_margin_m=d["config"]["inflation_margin_m"],
                              boundary_is_obstacle=d["config"]["boundary_is_obstacle"])
        g = cls(bp, c)
        for o in d.get("dynamic_obstacles", []):
            s = o["shape"]
            g.dynamic[f"{o['source']}/{o['obstacle_id']}"] = DynamicObstacle(
                o["obstacle_id"], parse_blueprint_shape(s), o["source"], o["stamp"], o["expires_at"],
                o.get("object_class"))
        obs_l = (d.get("layers_zlib_b64") or {}).get("observed")
        if obs_l and (g.ny, g.nx) == (d["height"], d["width"]):
            g.observed = _decode(obs_l, (g.ny, g.nx)).astype(bool)
        g.dynamic_revision = d.get("dynamic_revision", 0)
        g.rebuild()
        if verify:
            problems = []
            if (g.ny, g.nx) != (d["height"], d["width"]):
                problems.append("grid size differs")
            elif not np.array_equal(g.classes, _decode(d["classes_zlib_b64"], (g.ny, g.nx))):
                problems.append("classes differ from the stored grid")
            for k in ("map_id", "map_version", "frame_signature", "blueprint_hash"):
                if g.version()[k] != d.get(k):
                    problems.append(f"{k} differs ({d.get(k)} vs {g.version()[k]})")
            if problems:
                raise ValueError("saved grid is inconsistent: " + "; ".join(problems))
        return g

    def render_png(self, path: str | Path, poses: dict | None = None, path_xy: list | None = None,
                   px_per_cell: int = 10) -> Path:
        """Top view for humans (y up). poses: {robot_id: (x, y, yaw | None)} drawn only if given."""
        import cv2

        colours = {FREE: (245, 245, 245), TURN_RESTRICTED: (200, 230, 250), INFLATED: (150, 190, 240),
                   OCCUPIED: (40, 40, 40), KEEP_OUT: (60, 60, 200)}  # BGR
        img = np.zeros((self.ny, self.nx, 3), np.uint8)
        for k, col in colours.items():
            img[self._classes == k] = col
        img = cv2.resize(img[::-1], (self.nx * px_per_cell, self.ny * px_per_cell), interpolation=cv2.INTER_NEAREST)
        s = px_per_cell / self.cfg.resolution_m

        def px(x, y):
            return int(round(x * s)), int(round((self.bp.height_m - y) * s))

        for z in self.bp.zones:
            pts = np.array([px(*p) for p in (z.shape.corners() if z.shape.type != "circle" else [])], np.int32)
            if len(pts) >= 3:
                cv2.polylines(img, [pts], True, (0, 140, 0), 1)
                cv2.putText(img, z.item_id, pts.min(0) + (3, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 110, 0), 1)
        if path_xy:
            cv2.polylines(img, [np.array([px(*p) for p in path_xy], np.int32)], False, (0, 160, 255), 2)
        for rid, (x, y, yaw) in (poses or {}).items():
            c = px(x, y)
            cv2.circle(img, c, max(3, int(self.cfg.robot.width_m / 2 * s)), (200, 60, 0), 2)
            if yaw is not None:
                cv2.line(img, c, px(x + 0.15 * math.cos(yaw), y + 0.15 * math.sin(yaw)), (200, 60, 0), 2)
            cv2.putText(img, rid[-2:], (c[0] + 6, c[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 60, 0), 1)
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        ok, buf = cv2.imencode(".png", img)  # cv2.imwrite fails on non-ASCII Windows paths
        if not ok:
            raise RuntimeError("PNG encoding failed")
        p.write_bytes(buf.tobytes())
        return p


def parse_blueprint_shape(d: dict) -> Shape:
    """Canonical (map metres) shape dict -> Shape (used for dynamic obstacles and saved grids)."""
    from .blueprint import _shape
    from .frames import DrawingFrame

    errs: list[str] = []
    s = _shape(d, DrawingFrame(), "shape", errs)
    if s is None:
        raise ValueError("; ".join(errs))
    return s

"""Exploration map: occupancy grid built ONLY from range observations (ultrasonic) and the robot's own footprint,
plus the raw log needed to rebuild it after a pose correction.

The 3D SLAM map points are never written into this grid (they are shown as a separate layer).

Every observation is stored raw (timestamp, range, validity) together with the pose that was used. When the pose
source corrects the past (loop closure / pose graph), `rebuild(pose_at)` re-integrates every raw observation with the
corrected poses, so old evidence is moved with the trajectory instead of being smeared.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import numpy as np

from localization.spatial.occupancy import L_MAX, L_MIN, OccupancyGrid

from .config import ExploreConfig

L_TRAVERSED = -1.2  # the robot body stood here: strong free evidence


@dataclass
class Pose2D:
    t: float
    x: float
    y: float
    h: float
    pos_sigma: float = 0.0
    h_sigma: float = 0.0

    def to_dict(self):
        return asdict(self)


@dataclass
class RawRange:
    t: float
    range_m: float | None
    valid: bool
    reason: str | None
    sensor_yaw: float = 0.0  # relative to the body


class ExplorationMap:
    def __init__(self, cfg: ExploreConfig):
        self.cfg = cfg
        self.grid = OccupancyGrid(resolution_m=cfg.resolution_m, half_size_m=cfg.half_size_m)
        self.ranges: list[RawRange] = []
        self.footprints: list[tuple] = []  # (timestamp, radius): where the robot body was (pose looked up at rebuild)
        self.poses: dict[float, Pose2D] = {}  # pose used for each timestamp at integration time
        self.rejected: dict[str, int] = {}
        self.rebuilds = 0

    # ------------------------------------------------------------------ integration
    def _integrate_range(self, r: RawRange, p: Pose2D) -> bool:
        s = self.cfg.sensor
        if not r.valid or r.range_m is None:
            return False  # no echo is not proof that the cone is empty
        if not (s.min_range_m <= r.range_m <= s.max_range_m):
            return False
        sh = p.h + r.sensor_yaw
        sx = p.x + math.cos(p.h) * s.sensor_offset_m
        sy = p.y + math.sin(p.h) * s.sensor_offset_m
        self.grid.integrate(sx, sy, sh, r.range_m, s.range_sigma_m, math.radians(s.beam_half_deg),
                            pos_sigma_m=p.pos_sigma, heading_sigma_rad=p.h_sigma, max_range_m=s.max_range_m,
                            free_half_rad=math.radians(s.beam_half_deg) * s.free_wedge_frac, l_free=s.l_free,
                            stop_at_occupied=True, free_full_within_m=s.free_full_within_m, flat_free=True,
                            l_occ=s.l_occ)
        return True

    def _integrate_footprint(self, p: Pose2D, rad: float):
        g = self.grid
        m = np.hypot(g._cx - p.x, g._cy - p.y) <= rad
        g.logodds[m] = np.clip(g.logodds[m] + L_TRAVERSED, L_MIN, L_MAX)
        g.hits[m] += 1

    def add_range(self, r: RawRange, p: Pose2D) -> bool:
        self.ranges.append(r)
        self.poses[r.t] = p
        ok = self._integrate_range(r, p)
        if not ok:
            key = r.reason or ("out_of_range" if r.valid else "invalid")
            self.rejected[key] = self.rejected.get(key, 0) + 1
        return ok

    def add_footprint(self, p: Pose2D, radius_m: float | None = None):
        """Body footprint as free space: half-width while standing / walking, the spin radius after a full in-place
        turn (the body swept that disc). Position uncertainty shrinks the disc (only the surely swept part)."""
        rad = (radius_m if radius_m is not None else self.cfg.robot.width_m / 2) - p.pos_sigma
        if rad <= 0:
            return
        self.footprints.append((p.t, rad))
        self.poses[p.t] = p
        self._integrate_footprint(p, rad)

    def rebuild(self, pose_at) -> dict:
        """Re-integrate every raw observation with corrected poses. pose_at(t) -> Pose2D | None."""
        before = self.grid.classes().copy()
        self.grid = OccupancyGrid(resolution_m=self.cfg.resolution_m, half_size_m=self.cfg.half_size_m)
        moved = 0
        for t, rad in self.footprints:
            p = pose_at(t) or self.poses[t]
            moved += self._moved(self.poses[t], p)
            self.poses[t] = p
            self._integrate_footprint(p, rad)
        for r in self.ranges:
            p = pose_at(r.t) or self.poses[r.t]
            moved += self._moved(self.poses[r.t], p)
            self.poses[r.t] = p
            self._integrate_range(r, p)
        self.rebuilds += 1
        after = self.grid.classes()
        return {"observations": len(self.ranges), "poses_changed": moved, "cells_changed": int((before != after).sum())}

    @staticmethod
    def _moved(a: Pose2D, b: Pose2D) -> int:
        return int(math.hypot(a.x - b.x, a.y - b.y) > 1e-6 or abs(a.h - b.h) > 1e-6)

    # ------------------------------------------------------------------ queries
    def classes(self) -> np.ndarray:
        return self.grid.classes()

    def cell(self, x: float, y: float) -> tuple[int, int]:
        r, h = self.cfg.resolution_m, self.cfg.half_size_m
        return int(math.floor((y + h) / r)), int(math.floor((x + h) / r))  # (iy, ix)

    def centre(self, iy: int, ix: int) -> tuple[float, float]:
        r, h = self.cfg.resolution_m, self.cfg.half_size_m
        return float((ix + 0.5) * r - h), float((iy + 0.5) * r - h)

    def inside(self, iy: int, ix: int) -> bool:
        return 0 <= iy < self.grid.n and 0 <= ix < self.grid.n

    def raw_log(self) -> dict:
        return {"ranges": [asdict(r) | {"pose": self.poses[r.t].to_dict()} for r in self.ranges],
                "footprints": [self.poses[t].to_dict() | {"radius_m": rad} for t, rad in self.footprints]}

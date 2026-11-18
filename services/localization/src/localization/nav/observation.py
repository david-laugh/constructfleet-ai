"""Robot-local observations for the Shared World Model (simulation sensor + message format + local map).

Separation of knowledge (enforced by structure, checked in tests):
    GroundTruth          SIMULATION ONLY. The true physical world (blueprint obstacles + objects + obstacles the
                         blueprint does not know about). Only `observe()` (the simulated sensor) reads it.
    LocalObservationMap  what ONE robot has seen itself (unknown / free / occupied + time + observation id).
    local-observation.v1 the message a robot publishes; the shared world model only ever sees these messages.

Sensor model (deterministic ray casting in the map frame, noise-free by default):
    field of view   hfov 32.4 deg  MEASURED: mechdog-01 camera calibration (data/calibrations/mechdog-01.json)
    max range       1.2 m          ASSUMED for simulation (no measured detection range for the MechDog camera yet)
    min range       0.10 m         ASSUMED (camera sits at the nose, close floor is outside the image)
    occlusion       a ray stops at the first occupied cell; cells behind it stay unknown
    keep-out zones  NOT physical: a camera sees the floor there (free), the planner still forbids them
    other robots    not modelled as obstacles (robot-robot conflicts belong to MAPF, see mapf.py)
Extension points: ObservationNoise (random false / missed obstacle cells, phantom regions) to inject misdetections
and disagreements between robots; replace `observe()` by projected camera detections later (Part C / SLAM).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from localization.common import utc_iso

from .blueprint import Shape
from .grid import NavGrid

UNKNOWN, FREE, OCCUPIED, CONFLICT = 0, 1, 2, 3  # CONFLICT only in the shared map
STATE_NAMES = {UNKNOWN: "unknown", FREE: "free", OCCUPIED: "occupied", CONFLICT: "conflict"}
SCHEMA = "local-observation.v1"


@dataclass
class SensorModel:
    range_m: float = 1.2  # ASSUMED
    hfov_deg: float = 32.4  # MEASURED (mechdog-01 calibration)
    min_range_m: float = 0.10  # ASSUMED
    confidence: float = 0.9  # ASSUMED per-cell confidence of a noise-free simulated observation
    kind: str = "simulated_camera"

    def provenance(self) -> dict:
        return {"range_m": [self.range_m, "assumed"], "hfov_deg": [self.hfov_deg, "measured mechdog-01 calibration"],
                "min_range_m": [self.min_range_m, "assumed"], "confidence": [self.confidence, "assumed"],
                "model": "deterministic ray casting on the simulation ground truth"}

    def to_dict(self) -> dict:
        return {"kind": self.kind, "range_m": self.range_m, "hfov_rad": round(math.radians(self.hfov_deg), 5),
                "min_range_m": self.min_range_m, "model": "raycast", "provenance": "simulation"}


@dataclass
class ObservationNoise:
    """Misdetection injection. Defaults = noise-free. Phantoms are regions reported OCCUPIED although free."""

    p_false_occupied: float = 0.0  # per observed free cell
    p_missed_occupied: float = 0.0  # per observed occupied cell (reported free, ray continues)
    phantoms: list[Shape] = field(default_factory=list)
    seed: int = 0

    def __post_init__(self):
        self.rng = np.random.default_rng(self.seed)

    @property
    def active(self) -> bool:
        return bool(self.p_false_occupied or self.p_missed_occupied or self.phantoms)


class GroundTruth:
    """SIMULATION ONLY. Physical occupancy = blueprint obstacles / objects + `extra` obstacles unknown to the
    blueprint. Robots never get a reference to this object."""

    def __init__(self, base: NavGrid, extra: dict[str, Shape] | None = None):
        self.base = base
        self.extra: dict[str, Shape] = dict(extra or {})
        self._recompute()

    def _recompute(self):
        m = self.base.static.copy()
        self.extra_mask = np.zeros_like(m)
        for s in self.extra.values():
            self.extra_mask |= self.base.shape_mask(s)
        self.occupied = m | self.extra_mask

    def add(self, obstacle_id: str, shape: Shape):
        self.extra[obstacle_id] = shape
        self._recompute()

    def remove(self, obstacle_id: str):
        self.extra.pop(obstacle_id, None)
        self._recompute()

    def planning_grid(self) -> NavGrid:
        """Truth grid with the robot footprint (for placement and for scoring plans, never for robot planning)."""
        import copy

        g = copy.deepcopy(self.base)
        g.set_observed_obstacles(self.extra_mask)
        return g


def observe(truth: GroundTruth, pose: tuple[float, float, float], sensor: SensorModel,
            noise: ObservationNoise | None = None) -> dict[tuple[int, int], int]:
    """Cells seen from `pose` (x, y, yaw in the map frame): {(iy, ix): FREE | OCCUPIED}. Unseen cells are absent."""
    g = truth.base
    r = g.cfg.resolution_m
    x0, y0, yaw = pose
    half = math.radians(sensor.hfov_deg) / 2
    n_rays = max(3, int(math.ceil(2 * half / ((r / 2) / sensor.range_m))) + 1)
    step = r / 4
    seen: dict[tuple[int, int], int] = {}
    phantom = np.zeros_like(truth.occupied)
    if noise:
        for s in noise.phantoms:
            phantom |= g.shape_mask(s)
    if not (noise and (noise.p_missed_occupied or noise.p_false_occupied)):
        return _observe_vectorized(g, truth.occupied | phantom, x0, y0, np.linspace(yaw - half, yaw + half, n_rays),
                                   sensor.min_range_m, sensor.range_m, step)
    for a in np.linspace(yaw - half, yaw + half, n_rays):
        c, s = math.cos(a), math.sin(a)
        d = sensor.min_range_m
        while d <= sensor.range_m:
            cell = g.world_to_cell(x0 + c * d, y0 + s * d)
            if cell is None:
                break
            occ = bool(truth.occupied[cell]) or bool(phantom[cell])
            if occ and noise and noise.p_missed_occupied and not phantom[cell] \
                    and noise.rng.random() < noise.p_missed_occupied:
                occ = False
            if occ:
                seen[cell] = OCCUPIED
                break
            seen.setdefault(cell, FREE)
            d += step
    if noise and noise.p_false_occupied:
        for cell, st in list(seen.items()):
            if st == FREE and noise.rng.random() < noise.p_false_occupied:
                seen[cell] = OCCUPIED
    return seen


def _observe_vectorized(g: NavGrid, occ: np.ndarray, x0: float, y0: float, angles: np.ndarray, d0: float, d1: float,
                        step: float) -> dict[tuple[int, int], int]:
    """Same result as the per-ray loop (same sample distances, same cell rule), computed with numpy. Used when no
    random noise is injected (random draws must keep the loop's order)."""
    ds = []
    d = d0
    while d <= d1:  # accumulate exactly like the loop
        ds.append(d)
        d += step
    ds = np.asarray(ds)
    c, s = np.cos(angles)[:, None], np.sin(angles)[:, None]
    x = x0 + c * ds[None, :]
    y = y0 + s * ds[None, :]
    inside = (x >= 0) & (x < g.bp.width_m) & (y >= 0) & (y < g.bp.height_m)
    inside = np.cumprod(inside, axis=1).astype(bool)  # a ray stops at the map edge
    r = g.cfg.resolution_m
    iy = np.minimum((np.where(inside, y, 0) / r).astype(int), g.ny - 1)
    ix = np.minimum((np.where(inside, x, 0) / r).astype(int), g.nx - 1)
    hit = inside & occ[iy, ix]
    first = np.where(hit.any(axis=1), hit.argmax(axis=1), ds.size)
    k = np.arange(ds.size)[None, :]
    free = inside & (k < first[:, None])
    out: dict[tuple[int, int], int] = {}
    for a, b in zip(iy[free].tolist(), ix[free].tolist()):
        out[(a, b)] = FREE
    rows = np.nonzero(first < ds.size)[0]
    for a, b in zip(iy[rows, first[rows]].tolist(), ix[rows, first[rows]].tolist()):
        out[(a, b)] = OCCUPIED
    return out


def clusters(grid: NavGrid, cells: list[tuple[int, int]]) -> list[dict]:
    """8-connected groups of occupied cells -> object summaries (map metres)."""
    import cv2

    if not cells:
        return []
    m = np.zeros((grid.ny, grid.nx), np.uint8)
    for c in cells:
        m[c] = 1
    n, lab = cv2.connectedComponents(m, connectivity=8)
    out = []
    r = grid.cfg.resolution_m
    for k in range(1, n):
        iy, ix = np.nonzero(lab == k)
        on_static = int(grid.static[iy, ix].sum())
        out.append({"cells": int(len(iy)),
                    "centroid_m": [round(float((ix.mean() + 0.5) * r), 3), round(float((iy.mean() + 0.5) * r), 3)],
                    "bbox_m": [round(float(ix.min() * r), 3), round(float(iy.min() * r), 3),
                               round(float((ix.max() + 1) * r), 3), round(float((iy.max() + 1) * r), 3)],
                    "matches_blueprint": bool(on_static == len(iy)), "label": lab, "k": k})
    return out


class LocalObservationMap:
    """One robot's own knowledge from its own sensor. Newest observation of a cell wins (it is one sensor)."""

    def __init__(self, ny: int, nx: int):
        self.state = np.full((ny, nx), UNKNOWN, np.uint8)
        self.stamp = np.full((ny, nx), -np.inf)
        self.observations = 0

    def apply(self, cells: dict[tuple[int, int], int], stamp: float) -> int:
        changed = 0
        for c, st in cells.items():
            if stamp >= self.stamp[c]:
                changed += int(self.state[c] != st)
                self.state[c] = st
                self.stamp[c] = stamp
        self.observations += 1
        return changed

    def counts(self) -> dict:
        return {STATE_NAMES[k]: int((self.state == k).sum()) for k in (UNKNOWN, FREE, OCCUPIED)}



def observation_message(robot_id: str, seq: int, stamp: float, grid: NavGrid, pose_msg: dict,
                        cells: dict[tuple[int, int], int], sensor: SensorModel, confidence: float | None = None,
                        source: str = "simulated", timestamp_basis: str = "simulated",
                        objects: list[dict] | None = None) -> dict:
    """local-observation.v1. Cells are (iy, ix) indices of the grid named by map_id / map_version / resolution_m /
    grid_size (the receiver rejects a message whose grid definition differs from its own)."""
    free = sorted([list(c) for c, s in cells.items() if s == FREE])
    occ = sorted([list(c) for c, s in cells.items() if s == OCCUPIED])
    return {
        "schema_version": SCHEMA,
        "observation_id": f"obs-{robot_id}-{seq:06d}",
        "robot_id": robot_id,
        "timestamp": utc_iso(stamp),
        "timestamp_basis": timestamp_basis,
        "map_id": grid.bp.map_id,
        "map_version": grid.bp.map_version,
        "frame_id": "map",
        "resolution_m": grid.cfg.resolution_m,
        "grid_size": [grid.ny, grid.nx],
        "cell_index": "iy_ix_bottom_left",
        "observer_pose": {"x_m": pose_msg.get("x_m"), "y_m": pose_msg.get("y_m"),
                          "heading_rad": pose_msg.get("heading_rad"),
                          "localization_status": pose_msg.get("localization_status"),
                          "source": pose_msg.get("source")},
        "sensor": sensor.to_dict(),
        "cells": {"free": free, "occupied": occ},
        "objects": [{k: v for k, v in o.items() if k not in ("label", "k")} for o in (objects or [])],
        "confidence": round(sensor.confidence if confidence is None else confidence, 3),
        "source": source,
    }


def cells_from_message(msg: dict) -> dict[tuple[int, int], int]:
    out: dict[tuple[int, int], int] = {}
    for c in msg["cells"].get("free", []):
        out[(int(c[0]), int(c[1]))] = FREE
    for c in msg["cells"].get("occupied", []):
        out[(int(c[0]), int(c[1]))] = OCCUPIED  # occupied wins if a sender listed a cell twice
    return out

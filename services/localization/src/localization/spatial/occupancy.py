"""Log-odds occupancy grid with an ultrasonic cone inverse sensor model.

An ultrasonic echo is the nearest reflector somewhere inside a wide cone (~25 deg full width assumed, see
mapping/range_map.py). The model therefore never puts the obstacle on a single ray:
    * cells inside the cone and closer than (range - 2 sigma) get FREE evidence,
    * cells inside the cone within +-2 sigma of the range get weak OCCUPIED evidence spread over the arc,
    * everything else is unchanged (UNKNOWN until observed).
Evidence is weighted by the angular position in the cone (centre > edges). Pose uncertainty widens the cone and the
range band. Re-observing a cell keeps accumulating log-odds (clamped), so a later free observation can clear an
earlier occupied one and vice versa.
Invalid readings (no echo, out of range) add NO free space: "no echo" is not proof that the cone is empty.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

L_FREE = -0.4
L_OCC = 0.85
L_MIN, L_MAX = -4.0, 4.0
P_FREE, P_OCC = 0.35, 0.65  # classification thresholds on the probability


@dataclass
class OccupancyGrid:
    resolution_m: float = 0.05
    half_size_m: float = 2.5  # grid covers [-half, +half] around the origin in x and y
    logodds: np.ndarray = field(init=False)
    hits: np.ndarray = field(init=False)
    updates: int = 0

    def __post_init__(self):
        n = int(round(2 * self.half_size_m / self.resolution_m))
        self.n = n
        self.logodds = np.zeros((n, n), np.float32)  # [iy, ix]
        self.hits = np.zeros((n, n), np.int32)
        c = (np.arange(n) + 0.5) * self.resolution_m - self.half_size_m
        self._cx, self._cy = np.meshgrid(c, c)

    def integrate(self, x: float, y: float, sensor_heading: float, range_m: float, range_sigma_m: float,
                  beam_half_rad: float, pos_sigma_m: float = 0.0, heading_sigma_rad: float = 0.0,
                  max_range_m: float = 4.0, free_half_rad: float | None = None, l_free: float = L_FREE,
                  stop_at_occupied: bool = False, free_full_within_m: float = 0.0, flat_free: bool = False,
                  l_occ: float = L_OCC) -> int:
        """One valid reading from a sensor at (x, y) [m, map frame] looking along `sensor_heading` [rad]."""
        if not (math.isfinite(range_m) and 0 < range_m <= max_range_m):
            return 0
        half = beam_half_rad + heading_sigma_rad
        sig = math.hypot(range_sigma_m, pos_sigma_m)
        dx, dy = self._cx - x, self._cy - y
        r = np.hypot(dx, dy)
        ang = np.arctan2(dy, dx) - sensor_heading
        ang = (ang + np.pi) % (2 * np.pi) - np.pi
        in_cone = (np.abs(ang) <= half) & (r <= range_m + 2 * sig)
        if not in_cone.any():
            return 0
        w = np.clip(1.0 - (ang / half) ** 2, 0.0, 1.0)
        free = in_cone & (r < range_m - 2 * sig)
        if free_half_rad is not None:
            # surfaces hit at a grazing angle near the cone edge may not echo: only the central wedge is declared free
            free &= (np.abs(ang) <= free_half_rad + heading_sigma_rad) | (r <= free_full_within_m)
        if stop_at_occupied and free.any():
            # a free ray ends at the first cell already believed occupied (1 deg bins): a reading that passes a wall at
            # a grazing angle (no echo from it) must not erase that wall or declare the space behind it free
            occ_now = in_cone & (self.logodds >= np.log(P_OCC / (1 - P_OCC)))
            if occ_now.any():
                b = np.round(np.degrees(ang)).astype(np.int32) + 180
                first = np.full(361, np.inf)
                np.minimum.at(first, b[occ_now], r[occ_now])
                free &= r < first[b] - self.resolution_m
        occ = in_cone & (np.abs(r - range_m) <= 2 * sig)
        # occupied evidence is spread over the arc: the echo came from *somewhere* on it
        arc_cells = max(1, int(occ.sum()))
        arc_share = min(1.0, 6.0 / arc_cells) ** 0.5
        g = np.exp(-0.5 * ((r - range_m) / max(sig, 1e-3)) ** 2)
        upd = np.zeros_like(self.logodds)
        upd[free] = l_free if flat_free else l_free * w[free]
        upd[occ] += (l_occ * w * g * arc_share)[occ]
        self.logodds = np.clip(self.logodds + upd, L_MIN, L_MAX)
        self.hits[in_cone] += 1
        self.updates += 1
        return int(in_cone.sum())

    def probability(self) -> np.ndarray:
        return 1.0 - 1.0 / (1.0 + np.exp(self.logodds))

    def classes(self) -> np.ndarray:
        """0 unknown, 1 free, 2 occupied (unknown = never observed or evidence still undecided)."""
        p = self.probability()
        c = np.zeros(p.shape, np.uint8)
        c[(self.hits > 0) & (p <= P_FREE)] = 1
        c[(self.hits > 0) & (p >= P_OCC)] = 2
        return c

    def to_dict(self) -> dict:
        c = self.classes()
        p = self.probability()
        # probabilities quantised to 0..100 for transport; rows = y (south -> north), cols = x
        return {
            "resolution_m": self.resolution_m, "origin_m": [-self.half_size_m, -self.half_size_m],
            "width": self.n, "height": self.n, "updates": self.updates,
            "prob_pct": np.round(p * 100).astype(np.uint8).ravel().tolist(),
            "class": c.ravel().tolist(),
            "counts": {"unknown": int((c == 0).sum()), "free": int((c == 1).sum()), "occupied": int((c == 2).sum())},
            "model": {"l_free": L_FREE, "l_occ": L_OCC, "clamp": [L_MIN, L_MAX], "p_free": P_FREE, "p_occ": P_OCC,
                      "note": "cone inverse sensor model; invalid / no-echo readings add no free space"},
        }

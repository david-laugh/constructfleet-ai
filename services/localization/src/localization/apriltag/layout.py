"""Marker layout: field size, wall-mounted tag poses (operator-measured), validation, editing.

File: services/localization/markers/marker_layout.yaml (schema dogistics-apriltag-layout.v1).

Every size / boundary / position is configuration: moving to the ~300 x 270 cm field means a new layout file
(``propose`` generates the slot plan from fractions of the field), not new code.

Honesty rules (enforced, not just documented):
    * ``proposed`` positions are planning suggestions. They are NEVER used for localization.
    * Only markers with status ``measured`` or ``verified`` AND measured x / y AND a facing are usable.
    * The printed size must be measured (``measured_size_m``); the nominal size is used only when the operator
      explicitly allows it (``localization.allow_nominal_size``), and fixes then say ``size_source: nominal``.
"""
from __future__ import annotations

import copy
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

from localization.apriltag import FAMILY
from localization.apriltag.geometry import make_T, wall_tag_rotation
from localization.apriltag.tags import MAX_ID

SCHEMA = "dogistics-apriltag-layout.v1"
STATUSES = ("planned", "installed", "measured", "verified", "disabled")
USABLE = ("measured", "verified")
WALLS = ("top", "bottom", "left", "right", "free")
# outward normal (into the field) of a tag on each wall of the [0, W] x [0, H] field, map heading [deg]
WALL_FACING_DEG = {"top": -90.0, "bottom": 90.0, "left": 0.0, "right": 180.0}

# the 6-marker initial proposal (fractions of the field): id -> (wall, slot, fraction along the wall)
PROPOSAL_6 = [(0, "top", "left", 0.25), (1, "top", "right", 0.75), (2, "left", "center", 0.5),
              (3, "right", "center", 0.5), (4, "bottom", "left", 0.25), (5, "bottom", "right", 0.75)]


@dataclass
class Marker:
    id: int
    wall: str = "free"
    slot: str | None = None
    family: str = FAMILY
    nominal_size_m: float = 0.07
    measured_size_m: float | None = None
    proposed: dict = field(default_factory=lambda: {"x_m": None, "y_m": None, "z_m": None})
    measured: dict = field(default_factory=lambda: {"x_m": None, "y_m": None, "z_m": None})
    facing_deg: float | None = None  # outward normal heading in map; None = from the wall
    roll_deg: float = 0.0
    status: str = "planned"
    verified_note: str | None = None
    note: str | None = None

    # ---------------------------------------------------------------- derived
    @property
    def facing(self) -> float | None:
        if self.facing_deg is not None:
            return math.radians(self.facing_deg)
        if self.wall in WALL_FACING_DEG:
            return math.radians(WALL_FACING_DEG[self.wall])
        return None

    def size(self, allow_nominal: bool = False) -> tuple[float | None, str]:
        if self.measured_size_m:
            return float(self.measured_size_m), "measured"
        if allow_nominal:
            return float(self.nominal_size_m), "nominal"
        return None, "unmeasured"

    def usable(self, allow_nominal_size: bool = False) -> tuple[bool, str | None]:
        if self.status not in USABLE:
            return False, f"status {self.status} (needs measured / verified)"
        if self.measured.get("x_m") is None or self.measured.get("y_m") is None:
            return False, "measured position missing"
        if self.facing is None:
            return False, "facing unknown"
        if self.size(allow_nominal_size)[0] is None:
            return False, "printed size not measured"
        return True, None

    def T_map_tag(self) -> np.ndarray:
        """Pose of the tag in the map frame from the MEASURED values (z defaults to 0 when not measured: it only
        affects the height check, never x / y / yaw)."""
        m = self.measured
        if m.get("x_m") is None or m.get("y_m") is None or self.facing is None:
            raise ValueError(f"marker {self.id}: measured pose incomplete")
        z = m.get("z_m") or 0.0
        return make_T(wall_tag_rotation(self.facing, math.radians(self.roll_deg or 0.0)), [m["x_m"], m["y_m"], z])

    def to_dict(self) -> dict:
        return {"id": self.id, "family": self.family, "wall": self.wall, "slot": self.slot,
                "nominal_size_m": self.nominal_size_m, "measured_size_m": self.measured_size_m,
                "proposed": dict(self.proposed), "measured": dict(self.measured), "facing_deg": self.facing_deg,
                "roll_deg": self.roll_deg, "status": self.status, "verified_note": self.verified_note,
                "note": self.note}

    @classmethod
    def from_dict(cls, d: dict, defaults: dict | None = None) -> "Marker":
        df = defaults or {}
        base = {"x_m": None, "y_m": None, "z_m": None}
        return cls(id=int(d["id"]), wall=d.get("wall", "free"), slot=d.get("slot"),
                   family=d.get("family", df.get("family", FAMILY)),
                   nominal_size_m=float(d.get("nominal_size_m", df.get("nominal_size_m", 0.07))),
                   measured_size_m=d.get("measured_size_m"), proposed={**base, **(d.get("proposed") or {})},
                   measured={**base, **(d.get("measured") or {})}, facing_deg=d.get("facing_deg"),
                   roll_deg=float(d.get("roll_deg") or 0.0), status=d.get("status", "planned"),
                   verified_note=d.get("verified_note"), note=d.get("note"))


@dataclass
class Site:
    site_id: str = "foam-120x180"
    width_m: float = 1.20
    height_m: float = 1.80
    grid_resolution_m: float = 0.05
    robot_start: dict = field(default_factory=dict)
    blueprint: str | None = None
    note: str | None = None

    def to_dict(self) -> dict:
        return {"site_id": self.site_id, "width_m": self.width_m, "height_m": self.height_m,
                "grid_resolution_m": self.grid_resolution_m,
                "frame": {"origin": "bottom_left", "x_axis": "right", "y_axis": "up", "units": "m",
                          "yaw": "ccw_from_+x", "same_as": "nav/frames.py MAP_FRAME_DEF (dashboard blueprint plane)"},
                "robot_start": self.robot_start, "blueprint": self.blueprint, "note": self.note}


@dataclass
class MarkerLayout:
    site: Site
    markers: list[Marker]
    localization: dict = field(default_factory=dict)
    defaults: dict = field(default_factory=lambda: {"family": FAMILY, "nominal_size_m": 0.07})
    path: Path | None = None

    # ---------------------------------------------------------------- io
    @classmethod
    def load(cls, path: str | Path) -> "MarkerLayout":
        p = Path(path)
        d = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
        lay = cls.from_dict(d)
        lay.path = p
        return lay

    @classmethod
    def from_dict(cls, d: dict) -> "MarkerLayout":
        if d.get("schema") != SCHEMA:
            raise ValueError(f"unknown layout schema {d.get('schema')!r} (expected {SCHEMA})")
        s = d.get("site") or {}
        site = Site(site_id=s.get("site_id", "site"), width_m=float(s["width_m"]), height_m=float(s["height_m"]),
                    grid_resolution_m=float(s.get("grid_resolution_m", 0.05)), robot_start=s.get("robot_start") or {},
                    blueprint=s.get("blueprint"), note=s.get("note"))
        defaults = {"family": FAMILY, "nominal_size_m": 0.07, **(d.get("defaults") or {})}
        return cls(site=site, markers=[Marker.from_dict(m, defaults) for m in d.get("markers") or []],
                   localization=dict(d.get("localization") or {}), defaults=defaults)

    def to_dict(self) -> dict:
        return {"schema": SCHEMA, "site": self.site.to_dict(), "defaults": dict(self.defaults),
                "localization": dict(self.localization), "markers": [m.to_dict() for m in self.markers]}

    def save(self, path: str | Path | None = None) -> Path:
        errs = [i for i in self.validate() if i["level"] == "error"]
        if errs:
            raise ValueError("layout has errors, not saved: " + "; ".join(e["msg"] for e in errs))
        p = Path(path or self.path)
        header = ("# AprilTag marker layout (schema dogistics-apriltag-layout.v1). Edit by hand or with\n"
                  "#   python -m localization.apriltag layout ...   /   the layout editor (apriltag layout-serve).\n"
                  "# 'proposed' = planning suggestion, never used for localization. 'measured' = tape-measured tag\n"
                  "# CENTRE (black square centre) in the map frame [m]; z = height of that centre above the floor.\n"
                  "# measured_size_m = ruler-measured edge of the printed BLACK square [m].\n"
                  "# Only status measured / verified markers are used. See markers/README.md.\n")
        p.write_text(header + yaml.safe_dump(self.to_dict(), sort_keys=False, allow_unicode=True), encoding="utf-8")
        self.path = p
        return p

    # ---------------------------------------------------------------- access
    def get(self, marker_id: int) -> Marker | None:
        return next((m for m in self.markers if m.id == marker_id), None)

    @property
    def allow_nominal_size(self) -> bool:
        return bool(self.localization.get("allow_nominal_size", False))

    def usable_markers(self) -> dict[int, Marker]:
        return {m.id: m for m in self.markers if m.usable(self.allow_nominal_size)[0]}

    def upsert(self, d: dict) -> Marker:
        m = Marker.from_dict({**(self.get(int(d["id"])).to_dict() if self.get(int(d["id"])) else {}), **d},
                             self.defaults)
        trial = copy.deepcopy(self)
        trial.markers = [x for x in trial.markers if x.id != m.id] + [m]
        errs = [i for i in trial.validate() if i["level"] == "error" and i.get("id") in (m.id, None)]
        if errs:
            raise ValueError("; ".join(e["msg"] for e in errs))
        self.markers = sorted(trial.markers, key=lambda x: x.id)
        return m

    def remove(self, marker_id: int) -> bool:
        n = len(self.markers)
        self.markers = [m for m in self.markers if m.id != marker_id]
        return len(self.markers) != n

    # ---------------------------------------------------------------- validation
    def validate(self, wall_tol_m: float = 0.03, bounds_tol_m: float = 0.05) -> list[dict]:
        out: list[dict] = []
        W, H = self.site.width_m, self.site.height_m

        def add(level, msg, mid=None):
            out.append({"level": level, "id": mid, "msg": msg})

        if not (W > 0 and H > 0):
            add("error", f"field size must be > 0 (got {W} x {H})")
        if not 0 < self.site.grid_resolution_m <= min(W, H):
            add("error", "grid_resolution_m invalid")
        ids = [m.id for m in self.markers]
        for i in sorted({i for i in ids if ids.count(i) > 1}):
            add("error", f"duplicate marker id {i}", i)
        fams = {m.family for m in self.markers}
        if len(fams) > 1:
            add("error", f"mixed families {sorted(fams)}: all markers must use one family")
        for m in self.markers:
            if m.family != FAMILY:
                add("error", f"marker {m.id}: family {m.family} not supported (only {FAMILY})", m.id)
            if not 0 <= m.id <= MAX_ID:
                add("error", f"marker {m.id}: id out of range 0..{MAX_ID}", m.id)
            if m.status not in STATUSES:
                add("error", f"marker {m.id}: unknown status {m.status}", m.id)
            if m.wall not in WALLS:
                add("error", f"marker {m.id}: unknown wall {m.wall}", m.id)
            if not m.nominal_size_m or m.nominal_size_m <= 0:
                add("error", f"marker {m.id}: nominal_size_m must be > 0", m.id)
            if m.measured_size_m is not None:
                if m.measured_size_m <= 0:
                    add("error", f"marker {m.id}: measured_size_m must be > 0", m.id)
                elif abs(m.measured_size_m / m.nominal_size_m - 1) > 0.03:
                    add("warning", f"marker {m.id}: measured size {m.measured_size_m * 1000:.1f} mm differs from "
                                   f"nominal {m.nominal_size_m * 1000:.1f} mm by > 3 % (printer scaling?)", m.id)
            if m.facing_deg is None and m.wall == "free":
                add("error" if m.status in USABLE else "warning", f"marker {m.id}: free-standing marker needs "
                                                                   "facing_deg", m.id)
            meas = m.measured
            has_xy = meas.get("x_m") is not None and meas.get("y_m") is not None
            if m.status in USABLE and not has_xy:
                add("error", f"marker {m.id}: status {m.status} but measured x / y missing", m.id)
            if m.status in USABLE and m.measured_size_m is None:
                add("warning" if self.allow_nominal_size else "error",
                    f"marker {m.id}: printed size not measured (measured_size_m)", m.id)
            if has_xy:
                x, y = float(meas["x_m"]), float(meas["y_m"])
                if not (-bounds_tol_m <= x <= W + bounds_tol_m and -bounds_tol_m <= y <= H + bounds_tol_m):
                    add("error", f"marker {m.id}: measured ({x:.3f}, {y:.3f}) outside the {W} x {H} m field", m.id)
                d_wall = {"top": abs(y - H), "bottom": abs(y), "left": abs(x), "right": abs(x - W)}.get(m.wall)
                if d_wall is not None and d_wall > wall_tol_m:
                    add("warning", f"marker {m.id}: {d_wall * 100:.1f} cm away from the {m.wall} wall line", m.id)
                z = meas.get("z_m")
                if z is None and m.status in USABLE:
                    add("warning", f"marker {m.id}: height z not measured (camera height check disabled)", m.id)
                elif z is not None and z <= 0:
                    add("error", f"marker {m.id}: z must be > 0 (tag centre above the floor)", m.id)
            if m.wall in WALL_FACING_DEG and m.facing_deg is not None:
                dd = abs((m.facing_deg - WALL_FACING_DEG[m.wall] + 180) % 360 - 180)
                if dd > 20:
                    add("error", f"marker {m.id}: facing {m.facing_deg} deg does not point into the field from the "
                                 f"{m.wall} wall (expected {WALL_FACING_DEG[m.wall]})", m.id)
        for i, a in enumerate(self.markers):
            for b in self.markers[i + 1:]:
                pa, pb = a.measured, b.measured
                if None in (pa.get("x_m"), pa.get("y_m"), pb.get("x_m"), pb.get("y_m")):
                    continue
                if math.hypot(pa["x_m"] - pb["x_m"], pa["y_m"] - pb["y_m"]) < 1.5 * max(a.nominal_size_m,
                                                                                       b.nominal_size_m):
                    add("warning", f"markers {a.id} and {b.id} overlap / almost touch", a.id)
        return out

    def summary(self) -> dict:
        usable = self.usable_markers()
        return {"site": self.site.to_dict(), "markers": len(self.markers), "usable": sorted(usable),
                "not_usable": {m.id: m.usable(self.allow_nominal_size)[1] for m in self.markers if m.id not in usable},
                "issues": self.validate()}


def propose(width_m: float, height_m: float, site_id: str, nominal_size_m: float = 0.07,
            robot_start: dict | None = None) -> MarkerLayout:
    """The 6-marker slot plan for a W x H field (proposal only: status planned, measured values empty)."""
    markers = []
    for mid, wall, slot, f in PROPOSAL_6:
        x = {"top": f * width_m, "bottom": f * width_m, "left": 0.0, "right": width_m}[wall]
        y = {"top": height_m, "bottom": 0.0, "left": f * height_m, "right": f * height_m}[wall]
        markers.append(Marker(id=mid, wall=wall, slot=slot, nominal_size_m=nominal_size_m,
                              proposed={"x_m": round(x, 3), "y_m": round(y, 3), "z_m": None}))
    return MarkerLayout(site=Site(site_id=site_id, width_m=width_m, height_m=height_m,
                                  robot_start=robot_start or {}), markers=markers,
                        localization={"allow_nominal_size": False},
                        defaults={"family": FAMILY, "nominal_size_m": nominal_size_m})


__all__ = ["SCHEMA", "STATUSES", "USABLE", "WALLS", "WALL_FACING_DEG", "Marker", "Site", "MarkerLayout", "propose"]

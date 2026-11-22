"""Site blueprint (`site-blueprint.v1`, topic dogistics/site/blueprint): parse, validate, normalise to the map frame.

The blueprint describes the STATIC site only (size, zones, obstacles, plank, materials, planned robot start spots).
It never carries the robot's current position: that is RobotPose from localization. `robot_starts` are planned
start spots that the operator promises to use; they are not a localization result.

Shapes (all in the drawing frame given by `coordinate_frame`, normalised to map metres on load):
    {"type": "rect", "cx": ., "cy": ., "width": ., "height": ., "yaw": 0}      centre + size (+ rotation)
    {"type": "circle", "cx": ., "cy": ., "radius": .}
    {"type": "polygon", "points": [[x, y], ...]}                                >= 3 points
Field names may carry the `_m` / `_rad` suffix of the contracts (cx_m, width_m, yaw_rad ...): both are accepted.
When coordinate_frame.units is not "m" (e.g. dashboard canvas pixels), EVERY coordinate / length field is read in
those units (the suffix is then only a name) and converted; width_m / height_m (field size) are always metres.
A drawing with y pointing down mirrors the plane, so angles change sign on conversion.

Zone kinds: work_zone | earthwork | material_target | plank_storage | start_area | keep_out
    keep_out zones are NOT traversable; every other zone kind is a label (traversable floor).
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

from .frames import MAP_FRAME_DEF, DrawingFrame, wrap

SCHEMA_VERSION = "site-blueprint.v1"
ZONE_KINDS = ("work_zone", "earthwork", "material_target", "plank_storage", "start_area", "keep_out")
SHAPES = ("rect", "circle", "polygon")
MAX_FIELD_M = 10.0  # sanity bound; the project field is <= 3 m x 3 m


class BlueprintError(ValueError):
    def __init__(self, errors: list[str]):
        super().__init__("; ".join(errors))
        self.errors = errors


def _g(d: dict, key: str, default=None):
    """Read `key` or `key_m` / `key_rad` (contract suffixes)."""
    for k in (key, f"{key}_m", f"{key}_rad"):
        if k in d:
            return d[k]
    return default


@dataclass
class Shape:
    type: str
    cx: float = 0.0
    cy: float = 0.0
    width: float = 0.0
    height: float = 0.0
    yaw: float = 0.0
    radius: float = 0.0
    points: list = field(default_factory=list)

    def bbox(self) -> tuple[float, float, float, float]:
        if self.type == "circle":
            return (self.cx - self.radius, self.cy - self.radius, self.cx + self.radius, self.cy + self.radius)
        pts = self.corners()
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        return (min(xs), min(ys), max(xs), max(ys))

    def corners(self) -> list[tuple[float, float]]:
        if self.type == "polygon":
            return [tuple(p) for p in self.points]
        if self.type == "rect":
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            hw, hh = self.width / 2, self.height / 2
            return [(self.cx + c * dx - s * dy, self.cy + s * dx + c * dy)
                    for dx, dy in ((-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh))]
        return [(self.cx, self.cy)]

    def area(self) -> float:
        if self.type == "circle":
            return math.pi * self.radius ** 2
        if self.type == "rect":
            return self.width * self.height
        p = self.points
        return abs(sum(p[i][0] * p[i - 1][1] - p[i - 1][0] * p[i][1] for i in range(len(p)))) / 2

    def to_dict(self) -> dict:
        if self.type == "circle":
            return {"type": "circle", "cx_m": self.cx, "cy_m": self.cy, "radius_m": self.radius}
        if self.type == "rect":
            return {"type": "rect", "cx_m": self.cx, "cy_m": self.cy, "width_m": self.width, "height_m": self.height,
                    "yaw_rad": self.yaw}
        return {"type": "polygon", "points_m": [list(p) for p in self.points]}


@dataclass
class Item:
    """A zone, obstacle, plank or material (anything with an id and a footprint)."""

    item_id: str
    category: str  # zone | obstacle | plank | material
    kind: str
    shape: Shape
    blocking: bool
    props: dict = field(default_factory=dict)


@dataclass
class RobotStart:
    robot_id: str
    x: float
    y: float
    yaw: float | None


@dataclass
class Blueprint:
    blueprint_id: str
    map_id: str
    map_version: int
    width_m: float
    height_m: float
    zones: list[Item]
    obstacles: list[Item]
    objects: list[Item]  # plank + materials
    robot_starts: list[RobotStart]
    timestamp: str | None = None
    source_frame: dict = field(default_factory=dict)
    warnings: list[str] = field(default_factory=list)
    raw: dict = field(default_factory=dict)
    input_format: str = "part_b"  # nav/blueprint_compat.py: part_b | dashboard_message | dashboard_doc

    # -------------------------------------------------------------- identity / versioning
    def frame_signature(self) -> str:
        """Hash of everything that defines the map FRAME (id, size, axes). Moving an obstacle does not change it;
        resizing the field or changing the map id does -> every slam->map alignment must be redone."""
        key = json.dumps({"map_id": self.map_id, "w": round(self.width_m, 4), "h": round(self.height_m, 4),
                          "frame": MAP_FRAME_DEF}, sort_keys=True)
        return hashlib.sha256(key.encode()).hexdigest()[:16]

    def content_hash(self) -> str:
        """Hash of the map CONTENT. The publish `timestamp` is left out: re-publishing the same map version (e.g. the
        dashboard's "apply" pressed twice) is the same content, not a reused version with different content."""
        d = self.to_dict()
        d.pop("timestamp", None)
        return hashlib.sha256(json.dumps(d, sort_keys=True).encode()).hexdigest()[:16]

    def items(self) -> list[Item]:
        return [*self.zones, *self.obstacles, *self.objects]

    def zone(self, zone_id: str) -> Item | None:
        return next((z for z in self.zones if z.item_id == zone_id), None)

    def start_for(self, robot_id: str) -> RobotStart | None:
        return next((s for s in self.robot_starts if s.robot_id == robot_id), None)

    def summary(self) -> dict:
        return {"blueprint_id": self.blueprint_id, "map_id": self.map_id, "map_version": self.map_version,
                "width_m": self.width_m, "height_m": self.height_m, "zones": len(self.zones),
                "obstacles": len(self.obstacles), "objects": len(self.objects),
                "robot_starts": len(self.robot_starts), "frame_signature": self.frame_signature(),
                "content_hash": self.content_hash(), "input_format": self.input_format, "warnings": self.warnings}

    def to_dict(self) -> dict:
        """Canonical (map frame, metres) blueprint message."""
        def it(i: Item, idk: str):
            d = {idk: i.item_id, "kind": i.kind, "shape": i.shape.to_dict(), "blocking": i.blocking}
            d.update(i.props)
            return d

        plank = [o for o in self.objects if o.category == "plank"]
        mats = [o for o in self.objects if o.category == "material"]
        out = {
            "schema_version": SCHEMA_VERSION, "blueprint_id": self.blueprint_id, "map_id": self.map_id,
            "map_version": self.map_version, "coordinate_frame": dict(MAP_FRAME_DEF),
            "width_m": self.width_m, "height_m": self.height_m,
            "zones": [it(z, "zone_id") for z in self.zones],
            "obstacles": [it(o, "obstacle_id") for o in self.obstacles],
            "plank": it(plank[0], "object_id") if plank else None,
            "materials": [it(m, "object_id") for m in mats],
            "robot_starts": [{"robot_id": s.robot_id, "x_m": s.x, "y_m": s.y, "heading_rad": s.yaw}
                             for s in self.robot_starts],
        }
        if self.timestamp:
            out["timestamp"] = self.timestamp
        return out


# ---------------------------------------------------------------------------------------------- parsing
def _shape(d: dict | None, fr: DrawingFrame, where: str, errs: list[str]) -> Shape | None:
    if not isinstance(d, dict) or d.get("type") not in SHAPES:
        errs.append(f"{where}: shape.type must be one of {SHAPES}")
        return None
    t = d["type"]
    try:
        if t == "polygon":
            pts = d.get("points", d.get("points_m"))
            if not isinstance(pts, list) or len(pts) < 3:
                errs.append(f"{where}: polygon needs >= 3 points")
                return None
            return Shape("polygon", points=[list(fr.point_to_map(float(p[0]), float(p[1]))) for p in pts])
        cx, cy = fr.point_to_map(float(_g(d, "cx")), float(_g(d, "cy")))
        if t == "circle":
            r = fr.length_to_m(float(_g(d, "radius")))
            if r <= 0:
                errs.append(f"{where}: radius must be > 0")
                return None
            return Shape("circle", cx=cx, cy=cy, radius=r)
        w, h = fr.length_to_m(float(_g(d, "width"))), fr.length_to_m(float(_g(d, "height")))
        if w <= 0 or h <= 0:
            errs.append(f"{where}: width/height must be > 0")
            return None
        return Shape("rect", cx=cx, cy=cy, width=w, height=h, yaw=fr.yaw_to_map(float(_g(d, "yaw", 0.0))))
    except (TypeError, ValueError, IndexError):
        errs.append(f"{where}: missing or non-numeric shape fields")
        return None


def _object_shape(d: dict, fr: DrawingFrame, where: str, errs: list[str], default_size: tuple[float, float]):
    """Plank / material: either a full `shape` or a point (x, y [, heading]) + size (length/width or footprint)."""
    if "shape" in d:
        return _shape(d["shape"], fr, where, errs)
    x, y = _g(d, "x"), _g(d, "y")
    if x is None or y is None:
        errs.append(f"{where}: needs `shape` or x_m/y_m")
        return None
    cx, cy = fr.point_to_map(float(x), float(y))
    fp = d.get("footprint_m")
    if fp:
        w, h = fr.length_to_m(float(fp[0])), fr.length_to_m(float(fp[1]))
    elif _g(d, "length") is not None:
        w, h = fr.length_to_m(float(_g(d, "length"))), fr.length_to_m(float(_g(d, "width", 0.05)))
    else:
        w, h = default_size
    yaw = d.get("heading_rad", d.get("yaw_rad", 0.0)) or 0.0
    return Shape("rect", cx=cx, cy=cy, width=w, height=h, yaw=fr.yaw_to_map(float(yaw)))


def parse_blueprint(msg: dict, default_material_size_m: tuple[float, float] = (0.15, 0.15)) -> Blueprint:
    """Parse + validate. Raises BlueprintError with every problem found (not only the first)."""
    errs: list[str] = []
    if not isinstance(msg, dict):
        raise BlueprintError(["blueprint must be a JSON object"])
    if msg.get("schema_version") not in (None, SCHEMA_VERSION):
        errs.append(f"schema_version must be {SCHEMA_VERSION}")
    for k in ("blueprint_id", "map_id"):
        if not isinstance(msg.get(k), str) or not msg.get(k):
            errs.append(f"{k} missing")
    ver = msg.get("map_version")
    if not isinstance(ver, int) or isinstance(ver, bool) or ver < 1:
        errs.append("map_version must be an integer >= 1")
    cf = msg.get("coordinate_frame") or {}
    if cf.get("frame_id", "map") != "map":
        errs.append("coordinate_frame.frame_id must be 'map'")
    try:
        w, h = float(msg["width_m"]), float(msg["height_m"])
        if not (0 < w <= MAX_FIELD_M and 0 < h <= MAX_FIELD_M):
            errs.append(f"width_m/height_m must be in (0, {MAX_FIELD_M}]")
    except (KeyError, TypeError, ValueError):
        errs.append("width_m / height_m (metres) missing")
        w = h = 0.0
    try:
        fr = DrawingFrame.from_dict(cf, w or 1.0, h or 1.0)
    except ValueError as e:
        errs.append(f"coordinate_frame: {e}")
        fr = DrawingFrame(width_m=w or 1.0, height_m=h or 1.0)
    if errs:
        raise BlueprintError(errs)

    zones, obstacles, objects, starts = [], [], [], []
    seen: set[str] = set()

    def _id(d: dict, key: str, where: str) -> str | None:
        v = d.get(key)
        if not isinstance(v, str) or not v:
            errs.append(f"{where}: {key} missing")
            return None
        if v in seen:
            errs.append(f"{where}: duplicate id {v!r}")
        seen.add(v)
        return v

    for i, z in enumerate(msg.get("zones") or []):
        where = f"zones[{i}]"
        zid = _id(z, "zone_id", where)
        kind = z.get("kind")
        if kind not in ZONE_KINDS:
            errs.append(f"{where}: kind must be one of {ZONE_KINDS}")
        s = _shape(z.get("shape"), fr, where, errs)
        if zid and s and kind in ZONE_KINDS:
            zones.append(Item(zid, "zone", kind, s, blocking=(kind == "keep_out"),
                              props={k: v for k, v in z.items() if k in ("name", "label")}))
    for i, o in enumerate(msg.get("obstacles") or []):
        where = f"obstacles[{i}]"
        oid = _id(o, "obstacle_id", where)
        s = _shape(o.get("shape"), fr, where, errs)
        if oid and s:
            obstacles.append(Item(oid, "obstacle", o.get("kind", "static"), s, blocking=bool(o.get("blocking", True)),
                                  props={k: v for k, v in o.items() if k in ("name", "height_m")}))
    pl = msg.get("plank")
    if pl:
        pid = _id(pl, "object_id", "plank")
        s = _object_shape(pl, fr, "plank", errs, (1.2, 0.08))
        if pid and s:
            objects.append(Item(pid, "plank", "plank", s, blocking=bool(pl.get("blocking", True))))
    for i, m in enumerate(msg.get("materials") or []):
        where = f"materials[{i}]"
        mid = _id(m, "object_id", where)
        s = _object_shape(m, fr, where, errs, default_material_size_m)
        if mid and s:
            objects.append(Item(mid, "material", m.get("size_class", "unknown"), s,
                                blocking=bool(m.get("blocking", True)),
                                props={k: v for k, v in m.items() if k in ("size_class", "target_zone_id")}))
    rids: set[str] = set()
    for i, r in enumerate(msg.get("robot_starts") or []):
        where = f"robot_starts[{i}]"
        rid = r.get("robot_id")
        if not isinstance(rid, str) or not rid.startswith("mechdog-"):
            errs.append(f"{where}: robot_id must look like mechdog-NN")
            continue
        if rid in rids:
            errs.append(f"{where}: duplicate robot_id {rid}")
        rids.add(rid)
        try:
            x, y = fr.point_to_map(float(_g(r, "x")), float(_g(r, "y")))
        except (TypeError, ValueError):
            errs.append(f"{where}: x_m / y_m missing")
            continue
        yaw = r.get("heading_rad")
        starts.append(RobotStart(rid, x, y, None if yaw is None else fr.yaw_to_map(float(yaw))))

    bp = Blueprint(blueprint_id=msg["blueprint_id"], map_id=msg["map_id"], map_version=ver, width_m=w, height_m=h,
                   zones=zones, obstacles=obstacles, objects=objects, robot_starts=starts,
                   timestamp=msg.get("timestamp"), source_frame=dict(cf) if cf else dict(MAP_FRAME_DEF),
                   raw=copy.deepcopy(msg))
    errs += _geometry_errors(bp)
    if errs:
        raise BlueprintError(errs)
    return bp


def _geometry_errors(bp: Blueprint) -> list[str]:
    """Same rules as Part D P0-02a (process_flow.py): everything inside the field; target / earthwork / storage zones
    must not overlap each other. Overlaps involving obstacles are warnings (an obstacle may stand in a work zone)."""
    errs: list[str] = []
    eps = 1e-6
    for it in bp.items():
        x0, y0, x1, y1 = it.shape.bbox()
        if x0 < -eps or y0 < -eps or x1 > bp.width_m + eps or y1 > bp.height_m + eps:
            errs.append(f"{it.category} {it.item_id!r} outside the field [0,{bp.width_m}]x[0,{bp.height_m}]")
    for s in bp.robot_starts:
        if not (0 <= s.x <= bp.width_m and 0 <= s.y <= bp.height_m):
            errs.append(f"robot_start {s.robot_id} outside the field")
    exclusive = [z for z in bp.zones if z.kind in ("material_target", "earthwork", "plank_storage")]
    for i, a in enumerate(exclusive):
        for b in exclusive[i + 1:]:
            if _bbox_overlap(a.shape.bbox(), b.shape.bbox()):
                errs.append(f"zones {a.item_id!r} and {b.item_id!r} overlap")
    for o in [*bp.obstacles, *bp.objects]:
        for z in bp.zones:
            if z.kind in ("material_target", "start_area") and _bbox_overlap(o.shape.bbox(), z.shape.bbox()):
                if not (o.category == "material" and o.props.get("target_zone_id") == z.item_id):
                    bp.warnings.append(f"{o.category} {o.item_id!r} overlaps zone {z.item_id!r}")
    return errs


def _bbox_overlap(a, b) -> bool:
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


def load_blueprint_file(path: str | Path) -> Blueprint:
    return parse_blueprint(json.loads(Path(path).read_text(encoding="utf-8")))


def yaw_deg_to_rad(d: float) -> float:
    return wrap(math.radians(d))

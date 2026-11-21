"""Blueprint input normaliser: every site blueprint Part B receives goes through `normalize_blueprint` first.

Three input forms reach Part B (the team dashboard is READ, never changed):

    part_b              contracts/schemas/site-blueprint.v1 (map_version, coordinate_frame, zones[].shape = object).
                        Returned unchanged; nav/blueprint.parse_blueprint validates it as before.
    dashboard_message   services/dashboard/dashboard/maps.py `to_message()`, published by the dashboard on
                        dogistics/site/blueprint ("현재 지도 적용"). Labelled site-blueprint.v1 but a different layout:
                        `version` instead of `map_version`, zone kinds work/target, `shape` is a STRING with the
                        geometry in `polygon`, plus walls / bucket / hoppers / storages blocks and a `frame` string.
    dashboard_doc       a saved dashboard map document services/dashboard/data/maps/<id>/vNNN.json
                        ({"name", "width_m", "height_m", "items": [...]}); map_id / version come from the file path.

Both dashboard forms are converted to the part_b form. Nothing is guessed: a form that cannot be identified, a
missing / non-numeric / inconsistent field, an unknown kind or a frame other than the dashboard's raises
BlueprintError with every problem found. Conversion notes (e.g. a wall clipped at the field edge) are returned as
warnings, never silently.

What each dashboard item becomes (geometry = dashboard maps.py, copied; tests cross-check against that code):

    work / target       zone work_zone / material_target (floor labels: traversable)
    material            material object (blocking, as before)
    obstacle            static obstacle (blocking)
    wall (polyline)     PHYSICAL wall: one blocking rect per segment, length + thickness. A wall drawn on the field
                        edge sticks out by thickness/2; that part is clipped to the field (warning), the inside part
                        stays blocking. Wall end points outside the field are an error.
    bucket (blade)      blocking obstacle = the dashboard footprint (I-shaped blade, 0.06 m deep x width_m)
    hopper              drive-through station: the two SIDE BOXES (0.2 m along heading x 0.1 m) are blocking
                        obstacles; the gap between them (width_m) stays floor, because the robot walks through it
                        under the bottle bar (overhead, not a floor obstacle). member-01 2026-11-20 report.
    storage (Stockpile) U-shaped walls: back + two sides are blocking (thickness STORAGE_WALL_THICKNESS_M, ASSUMED:
                        the dashboard has no thickness), drawn inside the dashboard footprint; the open side faces
                        `heading` (robots come from there to dump); the inside stays floor.
    robot_start         robot_starts entry (robot_id required)

The FIELD EDGE itself (foam board edge, no physical wall) is not an obstacle in the blueprint: the planning grid
keeps the robot away from it with GridConfig.boundary_is_obstacle (nav/grid.py). A physical wall is only what the
dashboard draws as `wall` (or a storage / hopper part).

Hoppers and storages are also listed under `stations` (approach information for later work: entry heading, passage /
opening width). parse_blueprint ignores that key; it is kept in Blueprint.raw.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from .blueprint import SCHEMA_VERSION, BlueprintError

FORMAT_PART_B = "part_b"
FORMAT_DASHBOARD_MESSAGE = "dashboard_message"
FORMAT_DASHBOARD_DOC = "dashboard_doc"

# dashboard/maps.py to_message(): "frame" value. Any other value is a frame Part B does not know -> error.
DASHBOARD_FRAME = "origin bottom-left, x right, y up, metres, heading ccw from +x"
DASHBOARD_ZONE_KIND = {"work": "work_zone", "target": "material_target"}
DASHBOARD_ONLY_KEYS = ("version", "frame", "walls", "bucket", "hoppers", "storages")
PART_B_ONLY_KEYS = ("map_version", "coordinate_frame", "plank")
DASHBOARD_MESSAGE_KEYS = {"schema_version", "blueprint_id", "map_id", "version", "name", "timestamp", "frame",
                          "width_m", "height_m", "zones", "materials", "obstacles", "walls", "bucket",
                          "robot_starts", "hoppers", "storages"}
DASHBOARD_ITEM_KINDS = ("work", "material", "obstacle", "target", "wall", "bucket", "robot_start", "hopper", "storage")

# Geometry of the dashboard pose items (services/dashboard/dashboard/maps.py pose_corners / static/map-core.js)
POSE_WIDTH_DEFAULT = {"bucket": 0.3, "hopper": 0.24, "storage": 0.4}
BUCKET_HALF_DEPTH_M = 0.03  # blade 0.06 m deep along heading
HOPPER_BOX_LENGTH_M = 0.2  # side box, along heading
HOPPER_BOX_WIDTH_M = 0.1  # side box, across heading
STORAGE_DEPTH_FRAC = 0.75  # depth = 0.75 x opening width
STORAGE_WALL_THICKNESS_M = 0.02  # ASSUMED (dashboard draws a line); same as the dashboard's default wall thickness
FOOTPRINT_TOL_M = 0.002  # sent footprint vs footprint recomputed from the pose (rounding is 1 mm)
EDGE_EPS_M = 1e-6


@dataclass
class NormalizedBlueprint:
    blueprint: dict  # part_b form (parse_blueprint input)
    input_format: str
    warnings: list[str] = field(default_factory=list)


# ---------------------------------------------------------------------------------------------- format detection
def _dash_shape_markers(msg: dict) -> bool:
    for key in ("zones", "materials", "obstacles"):
        for it in msg.get(key) or []:
            if isinstance(it, dict) and ("polygon" in it or isinstance(it.get("shape"), str)):
                return True
    return False


def _part_b_shape_markers(msg: dict) -> bool:
    for key in ("zones", "obstacles"):
        for it in msg.get(key) or []:
            if isinstance(it, dict) and isinstance(it.get("shape"), dict):
                return True
    return False


def detect_format(msg) -> str:
    """part_b | dashboard_message | dashboard_doc. Mixed or unrecognisable input -> BlueprintError."""
    if not isinstance(msg, dict):
        raise BlueprintError(["blueprint must be a JSON object"])
    if "items" in msg:
        if any(k in msg for k in ("zones", "obstacles", "map_version")):
            raise BlueprintError(["mixed blueprint format: dashboard map document `items` together with "
                                  "site-blueprint fields (zones / obstacles / map_version)"])
        return FORMAT_DASHBOARD_DOC
    dash = [k for k in DASHBOARD_ONLY_KEYS if k in msg] + (["zones/obstacles/materials[].polygon or string shape"]
                                                            if _dash_shape_markers(msg) else [])
    partb = [k for k in PART_B_ONLY_KEYS if k in msg] + (["zones/obstacles[].shape object"]
                                                         if _part_b_shape_markers(msg) else [])
    if dash and partb:
        raise BlueprintError([f"mixed blueprint format: dashboard fields {dash} together with Part B fields {partb}; "
                              "send one form only"])
    return FORMAT_DASHBOARD_MESSAGE if dash else FORMAT_PART_B


# ---------------------------------------------------------------------------------------------- small checks
class _Errors(list):
    def num(self, d: dict, key: str, where: str, positive: bool = False):
        v = d.get(key) if isinstance(d, dict) else None
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            self.append(f"{where}: {key} must be a number")
            return None
        if positive and v <= 0:
            self.append(f"{where}: {key} must be > 0")
            return None
        return float(v)

    def ident(self, d: dict, key: str, where: str, seen: set):
        v = d.get(key) if isinstance(d, dict) else None
        if not isinstance(v, str) or not v:
            self.append(f"{where}: {key} missing")
            return None
        if v in seen:
            self.append(f"{where}: duplicate id {v!r}")
        seen.add(v)
        return v

    def points(self, v, where: str, n_min: int):
        if not isinstance(v, list) or len(v) < n_min:
            self.append(f"{where}: needs a list of >= {n_min} [x, y] points")
            return None
        out = []
        for p in v:
            if (not isinstance(p, (list, tuple)) or len(p) != 2
                    or any(isinstance(c, bool) or not isinstance(c, (int, float)) or not math.isfinite(c) for c in p)):
                self.append(f"{where}: point {p!r} is not [x, y] numbers")
                return None
            out.append([float(p[0]), float(p[1])])
        return out


def _r(v: float, n: int = 4) -> float:
    return round(float(v), n)


def _local_rect(x: float, y: float, heading_rad: float, u0: float, u1: float, v0: float, v1: float) -> dict:
    """Rect given in a pose's local frame (u along heading, v to the left) -> canonical rect shape (map metres)."""
    c, s = math.cos(heading_rad), math.sin(heading_rad)
    uc, vc = (u0 + u1) / 2, (v0 + v1) / 2
    return {"type": "rect", "cx_m": _r(x + c * uc - s * vc), "cy_m": _r(y + s * uc + c * vc),
            "width_m": _r(u1 - u0), "height_m": _r(v1 - v0), "yaw_rad": _r(heading_rad, 6)}


def _rect_corners(shape: dict) -> list[list[float]]:
    c, s = math.cos(shape["yaw_rad"]), math.sin(shape["yaw_rad"])
    hw, hh = shape["width_m"] / 2, shape["height_m"] / 2
    return [[shape["cx_m"] + c * dx - s * dy, shape["cy_m"] + s * dx + c * dy]
            for dx, dy in ((-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh))]


def pose_corners(kind: str, x: float, y: float, heading_deg: float, width_m: float) -> list[list[float]]:
    """Floor footprint corners of a dashboard pose item: the same formula as dashboard maps.pose_corners."""
    a = math.radians(heading_deg)
    ux, uy, vx, vy = math.cos(a), math.sin(a), -math.sin(a), math.cos(a)
    if kind == "hopper":
        d, w = HOPPER_BOX_LENGTH_M / 2, width_m / 2 + HOPPER_BOX_WIDTH_M
    elif kind == "bucket":
        d, w = BUCKET_HALF_DEPTH_M, width_m / 2
    else:  # storage
        d, w = width_m * STORAGE_DEPTH_FRAC / 2, width_m / 2
    return [[x + su * d * ux + sv * w * vx, y + su * d * uy + sv * w * vy]
            for su, sv in ((-1, -1), (1, -1), (1, 1), (-1, 1))]


def _same_footprint(a: list, b: list) -> bool:
    return len(a) == len(b) == 4 and all(math.dist(p, q) <= FOOTPRINT_TOL_M for p, q in zip(a, b))


def _clip_to_field(poly: list[list[float]], w: float, h: float) -> list[list[float]]:
    """Sutherland-Hodgman clip of a convex polygon to [0, w] x [0, h]."""
    def clip(pts, inside, cut):
        out = []
        for i, cur in enumerate(pts):
            prev = pts[i - 1]
            if inside(cur):
                if not inside(prev):
                    out.append(cut(prev, cur))
                out.append(cur)
            elif inside(prev):
                out.append(cut(prev, cur))
        return out

    def at_x(x0):
        return lambda p, q: [x0, p[1] + (q[1] - p[1]) * (x0 - p[0]) / (q[0] - p[0])]

    def at_y(y0):
        return lambda p, q: [p[0] + (q[0] - p[0]) * (y0 - p[1]) / (q[1] - p[1]), y0]

    pts = [list(p) for p in poly]
    for inside, cut in ((lambda p: p[0] >= 0, at_x(0.0)), (lambda p: p[0] <= w, at_x(w)),
                        (lambda p: p[1] >= 0, at_y(0.0)), (lambda p: p[1] <= h, at_y(h))):
        pts = clip(pts, inside, cut)
        if not pts:
            return []
    return [[_r(x), _r(y)] for x, y in pts]


def _area(poly: list) -> float:
    return abs(sum(poly[i][0] * poly[i - 1][1] - poly[i - 1][0] * poly[i][1] for i in range(len(poly)))) / 2


def _inside(p, w, h) -> bool:
    return -EDGE_EPS_M <= p[0] <= w + EDGE_EPS_M and -EDGE_EPS_M <= p[1] <= h + EDGE_EPS_M


# ---------------------------------------------------------------------------------------------- dashboard message
def _wall_segments(wid: str, name: str, pts: list, thickness: float, w: float, h: float, errs: _Errors,
                   warns: list[str]) -> list[dict]:
    if any(not _inside(p, w, h) for p in pts):
        errs.append(f"walls {wid!r}: end point outside the field [0,{w}]x[0,{h}]")
        return []
    out = []
    for n, ((x0, y0), (x1, y1)) in enumerate(zip(pts, pts[1:]), start=1):
        L = math.hypot(x1 - x0, y1 - y0)
        if L < 1e-6:
            continue
        yaw = math.atan2(y1 - y0, x1 - x0)
        rect = {"type": "rect", "cx_m": _r((x0 + x1) / 2), "cy_m": _r((y0 + y1) / 2), "width_m": _r(L + thickness),
                "height_m": _r(thickness), "yaw_rad": _r(yaw, 6)}
        oid = f"{wid}-seg{n}"
        corners = _rect_corners(rect)
        if all(_inside(p, w, h) for p in corners):
            shape = rect
        else:
            poly = _clip_to_field(corners, w, h)
            if len(poly) < 3 or _area(poly) < 1e-8:
                errs.append(f"walls {wid!r} segment {n}: nothing of it lies inside the field")
                continue
            shape = {"type": "polygon", "points_m": poly}
            warns.append(f"wall {oid}: {round(rect['width_m'] * rect['height_m'] - _area(poly), 6)} m^2 "
                         f"outside the field (wall on the field edge, thickness {thickness} m) clipped; the inside "
                         "part stays a blocking obstacle")
        out.append({"obstacle_id": oid, "kind": "wall", "name": name, "shape": shape})
    if not out:
        errs.append(f"walls {wid!r}: no segment with a length > 0")
    return out


def _pose_item(d: dict, kind: str, where: str, errs: _Errors) -> tuple | None:
    """(x, y, heading_deg, width_m, footprint) of a dashboard bucket / hopper / storage, footprint checked."""
    x, y = errs.num(d, "x_m", where), errs.num(d, "y_m", where)
    hd = errs.num(d, "heading_deg", where)
    wm = errs.num(d, "width_m", where, positive=True)
    if None in (x, y, hd, wm):
        return None
    calc = pose_corners(kind, x, y, hd, wm)
    if "footprint" in d:
        fp = errs.points(d["footprint"], f"{where}.footprint", 4)
        if fp is None:
            return None
        if not _same_footprint(fp, calc):
            errs.append(f"{where}: footprint does not match the {kind} pose (x_m, y_m, heading_deg, width_m) "
                        "with the dashboard geometry known to Part B; the dashboard shape definition may have "
                        "changed -> update nav/blueprint_compat.py")
            return None
        return x, y, hd, wm, fp
    return x, y, hd, wm, [[_r(px), _r(py)] for px, py in calc]


def dashboard_message_to_part_b(msg: dict) -> NormalizedBlueprint:
    """dashboard maps.to_message() output -> part_b site-blueprint.v1 dict. Raises BlueprintError (all problems)."""
    errs, warns = _Errors(), []
    if msg.get("schema_version") != SCHEMA_VERSION:
        errs.append(f"schema_version must be {SCHEMA_VERSION}")
    mid = msg.get("map_id")
    if not isinstance(mid, str) or not mid:
        errs.append("map_id missing")
    ver = msg.get("version")
    if not isinstance(ver, int) or isinstance(ver, bool) or ver < 1:
        errs.append("version (dashboard map version) must be an integer >= 1")
    if "blueprint_id" in msg and isinstance(mid, str) and isinstance(ver, int) \
            and msg["blueprint_id"] != f"{mid}@v{ver}":
        errs.append(f"blueprint_id {msg['blueprint_id']!r} does not match map_id/version ({mid}@v{ver})")
    if "frame" in msg and msg["frame"] != DASHBOARD_FRAME:
        errs.append(f"frame {msg['frame']!r} is not the dashboard map frame ({DASHBOARD_FRAME!r}); "
                    "Part B does not guess another frame")
    w, h = errs.num(msg, "width_m", "field", positive=True), errs.num(msg, "height_m", "field", positive=True)
    unknown = sorted(set(msg) - DASHBOARD_MESSAGE_KEYS)
    if unknown:
        warns.append(f"dashboard message fields not used by Part B: {unknown}")
    for key in ("zones", "materials", "obstacles", "walls", "robot_starts", "hoppers", "storages"):
        if key in msg and not isinstance(msg[key], list):
            errs.append(f"{key} must be a list")
    if errs or w is None or h is None:
        raise BlueprintError(list(errs))

    seen: set[str] = set()
    zones, obstacles, materials, starts, stations = [], [], [], [], []

    def area_shape(it: dict, where: str):
        if it.get("shape") not in ("rect", "circle", "polygon"):
            errs.append(f"{where}: shape {it.get('shape')!r} must be rect | circle | polygon")
        pts = errs.points(it.get("polygon"), f"{where}.polygon", 3)
        return None if pts is None else {"type": "polygon", "points_m": pts}

    for i, z in enumerate(msg.get("zones") or []):
        where = f"zones[{i}]"
        zid = errs.ident(z, "zone_id", where, seen)
        kind = z.get("kind") if isinstance(z, dict) else None
        if kind not in DASHBOARD_ZONE_KIND:
            errs.append(f"{where}: dashboard zone kind {kind!r} must be one of {tuple(DASHBOARD_ZONE_KIND)}")
        s = area_shape(z, where) if isinstance(z, dict) else None
        if zid and s and kind in DASHBOARD_ZONE_KIND:
            zones.append({"zone_id": zid, "kind": DASHBOARD_ZONE_KIND[kind], "name": z.get("name"), "shape": s})
    for i, m in enumerate(msg.get("materials") or []):
        where = f"materials[{i}]"
        mid_ = errs.ident(m, "object_id", where, seen)
        s = area_shape(m, where) if isinstance(m, dict) else None
        if mid_ and s:
            materials.append({"object_id": mid_, "size_class": "unknown", "shape": s})
    for i, o in enumerate(msg.get("obstacles") or []):
        where = f"obstacles[{i}]"
        oid = errs.ident(o, "obstacle_id", where, seen)
        s = area_shape(o, where) if isinstance(o, dict) else None
        if oid and s:
            obstacles.append({"obstacle_id": oid, "kind": "static", "name": o.get("name"), "shape": s})
    for i, wl in enumerate(msg.get("walls") or []):
        where = f"walls[{i}]"
        wid = errs.ident(wl, "wall_id", where, seen)
        pts = errs.points(wl.get("points") if isinstance(wl, dict) else None, f"{where}.points", 2)
        t = errs.num(wl, "thickness_m", where, positive=True)
        if wid and pts and t:
            obstacles += _wall_segments(wid, wl.get("name") or wid, pts, t, w, h, errs, warns)
    b = msg.get("bucket")
    if b is not None:
        if not isinstance(b, dict):
            errs.append("bucket must be an object or null")
        else:
            got = _pose_item(b, "bucket", "bucket", errs)
            # the published message carries no bucket id; a saved document does (dashboard_doc_to_message)
            bid = b.get("bucket_id") or "bucket"
            if got:
                if bid in seen:
                    errs.append(f"bucket: id {bid!r} is already used by another item")
                seen.add(bid)
                obstacles.append({"obstacle_id": bid, "kind": "bucket", "name": b.get("name") or "bucket",
                                  "shape": {"type": "polygon", "points_m": got[4]}})
    for i, hp in enumerate(msg.get("hoppers") or []):
        where = f"hoppers[{i}]"
        hid = errs.ident(hp, "hopper_id", where, seen)
        got = _pose_item(hp, "hopper", where, errs) if isinstance(hp, dict) else None
        if hid and got:
            x, y, hd, wm, fp = got
            a = math.radians(hd)
            L, B = HOPPER_BOX_LENGTH_M / 2, HOPPER_BOX_WIDTH_M
            parts = []
            for side, v0, v1 in (("right", -wm / 2 - B, -wm / 2), ("left", wm / 2, wm / 2 + B)):
                oid = f"{hid}-box-{side}"
                seen.add(oid)
                parts.append(oid)
                obstacles.append({"obstacle_id": oid, "kind": "hopper_box", "name": hp.get("name"),
                                  "shape": _local_rect(x, y, a, -L, L, v0, v1)})
            stations.append({"station_id": hid, "kind": "hopper", "name": hp.get("name"), "x_m": x, "y_m": y,
                             "heading_rad": _r(a, 6), "passage_width_m": wm, "footprint_m": fp,
                             "blocking_parts": parts,
                             "use": "drive through along heading between the side boxes (bottle bar is overhead)"})
    for i, st in enumerate(msg.get("storages") or []):
        where = f"storages[{i}]"
        sid = errs.ident(st, "storage_id", where, seen)
        got = _pose_item(st, "storage", where, errs) if isinstance(st, dict) else None
        if sid and got:
            x, y, hd, wm, fp = got
            a = math.radians(hd)
            D, t = wm * STORAGE_DEPTH_FRAC / 2, STORAGE_WALL_THICKNESS_M
            if 2 * t >= wm or t >= 2 * D:
                errs.append(f"{where}: width_m {wm} too small for {t} m walls")
                continue
            parts = []
            for name, u0, u1, v0, v1 in (("back", -D, -D + t, -wm / 2, wm / 2), ("right", -D, D, -wm / 2, -wm / 2 + t),
                                         ("left", -D, D, wm / 2 - t, wm / 2)):
                oid = f"{sid}-wall-{name}"
                seen.add(oid)
                parts.append(oid)
                obstacles.append({"obstacle_id": oid, "kind": "storage_wall", "name": st.get("name"),
                                  "shape": _local_rect(x, y, a, u0, u1, v0, v1)})
            stations.append({"station_id": sid, "kind": "storage", "name": st.get("name"), "x_m": x, "y_m": y,
                             "heading_rad": _r(a, 6), "opening_width_m": wm, "depth_m": _r(2 * D),
                             "footprint_m": fp, "blocking_parts": parts,
                             "wall_thickness_m": t, "wall_thickness_provenance": "assumed",
                             "use": "open side faces heading; robots dump from the opening, inside stays floor"})
    for i, s in enumerate(msg.get("robot_starts") or []):
        where = f"robot_starts[{i}]"
        rid = s.get("robot_id") if isinstance(s, dict) else None
        if not isinstance(rid, str) or not rid:
            errs.append(f"{where}: robot_id missing (the dashboard start has no robot assigned)")
            continue
        x, y = errs.num(s, "x_m", where), errs.num(s, "y_m", where)
        hr = s.get("heading_rad")
        if hr is not None and (isinstance(hr, bool) or not isinstance(hr, (int, float)) or not math.isfinite(hr)):
            errs.append(f"{where}: heading_rad must be a number or null")
            continue
        if x is not None and y is not None:
            starts.append({"robot_id": rid, "x_m": x, "y_m": y, "heading_rad": None if hr is None else float(hr)})
    if errs:
        raise BlueprintError(list(errs))

    bp = {"schema_version": SCHEMA_VERSION, "blueprint_id": f"{mid}@v{ver}", "map_id": mid, "map_version": ver,
          "coordinate_frame": {"frame_id": "map", "origin": "bottom_left", "x_axis": "right", "y_axis": "up",
                               "units": "m"},
          "width_m": w, "height_m": h, "zones": zones, "obstacles": obstacles, "materials": materials,
          "robot_starts": starts, "stations": stations,
          "source": {"input_format": FORMAT_DASHBOARD_MESSAGE, "dashboard_name": msg.get("name"),
                     "converter": "nav/blueprint_compat.py", "warnings": list(warns)}}
    if isinstance(msg.get("timestamp"), str):
        bp["timestamp"] = msg["timestamp"]
    return NormalizedBlueprint(bp, FORMAT_DASHBOARD_MESSAGE, warns)


# ---------------------------------------------------------------------------------------------- dashboard document
def _item_polygon(i: dict, where: str, errs: _Errors) -> list | None:
    """Same outline as dashboard maps.polygon_of (circle = 24-gon), rounded like to_message (1 mm)."""
    s = i.get("shape")
    try:
        if s == "rect":
            x, y, w, h = (float(i[k]) for k in ("x", "y", "w", "h"))
            poly = [[x, y], [x + w, y], [x + w, y + h], [x, y + h]]
        elif s == "circle":
            cx, cy, r = float(i["cx"]), float(i["cy"]), float(i["r"])
            poly = [[cx + r * math.cos(2 * math.pi * k / 24), cy + r * math.sin(2 * math.pi * k / 24)]
                    for k in range(24)]
        elif s == "polygon":
            poly = errs.points(i.get("points"), f"{where}.points", 3)
            if poly is None:
                return None
        else:
            errs.append(f"{where}: shape {s!r} has no area (rect | circle | polygon)")
            return None
    except (KeyError, TypeError, ValueError):
        errs.append(f"{where}: missing or non-numeric {s} fields")
        return None
    return [[round(x, 3), round(y, 3)] for x, y in poly]


def dashboard_doc_to_message(doc: dict, map_id: str, map_version: int) -> dict:
    """Saved dashboard map document -> the message the dashboard would publish for it (to_message layout)."""
    errs = _Errors()
    if not isinstance(map_id, str) or not map_id:
        errs.append("dashboard map document: map_id (the map folder name) is required")
    if not isinstance(map_version, int) or isinstance(map_version, bool) or map_version < 1:
        errs.append("dashboard map document: map_version (the vNNN file number) is required")
    items = doc.get("items")
    if not isinstance(items, list):
        errs.append("dashboard map document: items must be a list")
        items = []
    out = {"schema_version": SCHEMA_VERSION, "blueprint_id": f"{map_id}@v{map_version}", "map_id": map_id,
           "version": map_version, "name": doc.get("name"), "frame": DASHBOARD_FRAME,
           "width_m": doc.get("width_m"), "height_m": doc.get("height_m"), "zones": [], "materials": [],
           "obstacles": [], "walls": [], "bucket": None, "robot_starts": [], "hoppers": [], "storages": []}
    for n, i in enumerate(items):
        where = f"items[{n}]"
        if not isinstance(i, dict) or i.get("kind") not in DASHBOARD_ITEM_KINDS:
            errs.append(f"{where}: unknown dashboard kind {i.get('kind') if isinstance(i, dict) else i!r}")
            continue
        k, iid = i["kind"], i.get("id")
        if k in ("work", "target", "material", "obstacle"):
            poly = _item_polygon(i, where, errs)
            if poly is None:
                continue
            d = {"name": i.get("name"), "shape": i.get("shape"), "polygon": poly}
            if k in ("work", "target"):
                out["zones"].append({"zone_id": iid, "kind": k, **d})
            elif k == "material":
                out["materials"].append({"object_id": iid, **d})
            else:
                out["obstacles"].append({"obstacle_id": iid, **d})
        elif k == "wall":
            out["walls"].append({"wall_id": iid, "name": i.get("name"), "points": i.get("points"),
                                 "thickness_m": i.get("thickness", 0.02)})
        elif k == "robot_start":
            hd = i.get("heading_deg", 0)
            out["robot_starts"].append({"robot_id": i.get("robot_id"), "x_m": i.get("x"), "y_m": i.get("y"),
                                        "heading_rad": round(math.radians(hd), 4)
                                        if isinstance(hd, (int, float)) and not isinstance(hd, bool) else hd})
        else:  # bucket / hopper / storage (pose items)
            p = {"x_m": i.get("x"), "y_m": i.get("y"), "heading_deg": i.get("heading_deg", 0),
                 "width_m": i.get("width_m", POSE_WIDTH_DEFAULT[k])}
            if k == "bucket":
                if out["bucket"] is not None:
                    errs.append(f"{where}: more than one bucket (the dashboard message carries one)")
                out["bucket"] = {"bucket_id": iid, "name": i.get("name"), **p}
            else:
                out[k + "s"].append({f"{k}_id": iid, "name": i.get("name"), **p})
    if errs:
        raise BlueprintError(list(errs))
    return out


# ---------------------------------------------------------------------------------------------- entry point
def normalize_blueprint(msg, map_id: str | None = None, map_version: int | None = None) -> NormalizedBlueprint:
    """Identify the input form and return the part_b form. `map_id` / `map_version` are only for a dashboard map
    DOCUMENT (they live in its file path); for any other form they must be None."""
    fmt = detect_format(msg)
    if fmt != FORMAT_DASHBOARD_DOC and (map_id is not None or map_version is not None):
        raise BlueprintError([f"map_id / map_version arguments only apply to a dashboard map document, not {fmt}"])
    if fmt == FORMAT_PART_B:
        return NormalizedBlueprint(msg, FORMAT_PART_B)
    if fmt == FORMAT_DASHBOARD_DOC:
        n = dashboard_message_to_part_b(dashboard_doc_to_message(msg, map_id, map_version))
        n.input_format = FORMAT_DASHBOARD_DOC
        n.blueprint["source"]["input_format"] = FORMAT_DASHBOARD_DOC
        return n
    return dashboard_message_to_part_b(msg)


__all__ = ["normalize_blueprint", "detect_format", "dashboard_message_to_part_b", "dashboard_doc_to_message",
           "pose_corners", "NormalizedBlueprint", "FORMAT_PART_B", "FORMAT_DASHBOARD_MESSAGE",
           "FORMAT_DASHBOARD_DOC", "DASHBOARD_FRAME"]

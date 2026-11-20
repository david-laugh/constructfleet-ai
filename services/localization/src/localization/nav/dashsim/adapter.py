"""Map documents between the team dashboard and Part B (READ-ONLY conversion; the dashboard is not touched).

The dashboard (services/dashboard, Part A) stores a map document

    {"name", "width_m", "height_m", "items": [{"id", "kind", "shape", ...}]}
    kind  work | material | obstacle | target | wall | bucket | robot_start
    shape rect {x, y, w, h} (bottom-left corner) | circle {cx, cy, r} | polygon {points} | polyline {points, thickness}
          | pose {x, y, heading_deg}

and sends `dashboard.maps.to_message()` on dogistics/site/blueprint. That message is labelled site-blueprint.v1 but its
fields differ from what Part B's parser (nav/blueprint.py) accepts (zone kinds work/target, `shape` as a string plus a
`polygon` list, `version` instead of `map_version`, walls / bucket blocks). Part B does not change the shared contract
here: `dashboard_doc_to_blueprint` converts either form into the canonical Part B blueprint, and the mismatch is
written up as a proposal (docs/reports/member-04/2026-11-20-part-b-astar-dashboard-sim.md).

`blueprint_to_view_doc` goes the other way, only for DRAWING with the copied MapCore (static/map-core.js).
"""

from __future__ import annotations

import json
import math
import re
from pathlib import Path

from ..blueprint import parse_blueprint

ZONE_KIND = {"work": "work_zone", "target": "material_target"}
VIEW_ZONE_KIND = {"material_target": "target", "keep_out": "obstacle"}  # everything else -> work


def _slug(s: str) -> str:
    s = re.sub(r"[^a-z0-9-]+", "-", str(s).lower()).strip("-")
    return s or "dashboard-map"


def _area_shape(i: dict) -> dict:
    s = i.get("shape")
    if s == "rect":
        return {"type": "rect", "cx_m": round(i["x"] + i["w"] / 2, 4), "cy_m": round(i["y"] + i["h"] / 2, 4),
                "width_m": i["w"], "height_m": i["h"]}
    if s == "circle":
        return {"type": "circle", "cx_m": i["cx"], "cy_m": i["cy"], "radius_m": i["r"]}
    if s == "polygon":
        return {"type": "polygon", "points_m": [[float(p[0]), float(p[1])] for p in i["points"]]}
    raise ValueError(f"item {i.get('id')}: shape {s!r} has no area")


def _segment_rects(points: list, thickness: float) -> list[dict]:
    out = []
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        L = math.hypot(x1 - x0, y1 - y0)
        if L < 1e-6:
            continue
        out.append({"type": "rect", "cx_m": round((x0 + x1) / 2, 4), "cy_m": round((y0 + y1) / 2, 4),
                    "width_m": round(L + thickness, 4), "height_m": round(max(thickness, 0.02), 4),
                    "yaw_rad": round(math.atan2(y1 - y0, x1 - x0), 5)})
    return out


def _bucket_corners(i: dict) -> list[list[float]]:
    """Same geometry as dashboard.maps.bucket_corners (depth 0.6 x width, opening along heading)."""
    a = math.radians(i["heading_deg"])
    ux, uy, vx, vy = math.cos(a), math.sin(a), -math.sin(a), math.cos(a)
    w = i.get("width_m", 0.3)
    d, hw = w * 0.3, w / 2
    return [[round(i["x"] + su * d * ux + sv * hw * vx, 4), round(i["y"] + su * d * uy + sv * hw * vy, 4)]
            for su, sv in ((-1, -1), (1, -1), (1, 1), (-1, 1))]


def _from_dashboard_message(msg: dict) -> dict:
    """dashboard.maps.to_message() output (its own site-blueprint.v1 variant) -> dashboard-like doc."""
    items = []
    for z in msg.get("zones") or []:
        items.append({"id": z["zone_id"], "kind": z.get("kind", "work"), "name": z.get("name"), "shape": "polygon",
                      "points": z["polygon"]})
    for m in msg.get("materials") or []:
        items.append({"id": m["object_id"], "kind": "material", "name": m.get("name"), "shape": "polygon",
                      "points": m["polygon"]})
    for o in msg.get("obstacles") or []:
        items.append({"id": o["obstacle_id"], "kind": "obstacle", "name": o.get("name"), "shape": "polygon",
                      "points": o["polygon"]})
    for w in msg.get("walls") or []:
        items.append({"id": w["wall_id"], "kind": "wall", "shape": "polyline", "points": w["points"],
                      "thickness": w.get("thickness_m", 0.02)})
    b = msg.get("bucket")
    if b:
        items.append({"id": "bucket", "kind": "bucket", "shape": "polygon_raw", "points": b["footprint"]})
    for s in msg.get("robot_starts") or []:
        items.append({"id": f"start-{s['robot_id']}", "kind": "robot_start", "shape": "pose", "robot_id": s["robot_id"],
                      "x": s["x_m"], "y": s["y_m"], "heading_deg": math.degrees(s.get("heading_rad") or 0.0)})
    return {"name": msg.get("name"), "width_m": msg["width_m"], "height_m": msg["height_m"], "items": items,
            "map_id": msg.get("map_id"), "version": msg.get("version")}


def dashboard_doc_to_blueprint(doc: dict, map_id: str | None = None, map_version: int | None = None) -> dict:
    """Dashboard map document (or its to_message() output) -> Part B site-blueprint.v1 dict (validated)."""
    if "items" not in doc and ("zones" in doc and any("polygon" in z for z in doc.get("zones") or [])):
        doc = _from_dashboard_message(doc)
    mid = map_id or doc.get("map_id") or _slug(doc.get("name") or "dashboard-map")
    ver = int(map_version or doc.get("version") or doc.get("v") or 1)
    zones, obstacles, materials, starts = [], [], [], []
    for i in doc.get("items") or []:
        k, iid = i.get("kind"), str(i.get("id") or f"item-{len(zones) + len(obstacles) + len(materials)}")
        if k in ZONE_KIND:
            zones.append({"zone_id": iid, "kind": ZONE_KIND[k], "name": i.get("name"), "shape": _area_shape(i)})
        elif k == "material":
            materials.append({"object_id": iid, "size_class": "unknown", "shape": _area_shape(i)})
        elif k == "obstacle":
            obstacles.append({"obstacle_id": iid, "kind": "static", "name": i.get("name"), "shape": _area_shape(i)})
        elif k == "wall":
            for n, s in enumerate(_segment_rects(i["points"], float(i.get("thickness") or 0.02))):
                obstacles.append({"obstacle_id": f"{iid}-seg{n + 1}", "kind": "wall", "shape": s})
        elif k == "bucket":
            pts = i["points"] if i.get("shape") == "polygon_raw" else _bucket_corners(i)
            obstacles.append({"obstacle_id": iid, "kind": "bucket", "shape": {"type": "polygon", "points_m": pts}})
        elif k == "robot_start":
            starts.append({"robot_id": i.get("robot_id"), "x_m": i["x"], "y_m": i["y"],
                           "heading_rad": round(math.radians(i.get("heading_deg") or 0.0), 5)})
    bp = {"schema_version": "site-blueprint.v1", "blueprint_id": f"{mid}@v{ver}", "map_id": mid, "map_version": ver,
          "coordinate_frame": {"frame_id": "map", "origin": "bottom_left", "x_axis": "right", "y_axis": "up",
                               "units": "m"},
          "width_m": float(doc["width_m"]), "height_m": float(doc["height_m"]), "zones": zones,
          "obstacles": obstacles, "materials": materials, "robot_starts": [s for s in starts if s["robot_id"]],
          "source": "converted from a dashboard map document (Part B adapter, read-only)"}
    parse_blueprint(bp)  # raises BlueprintError with every problem
    return bp


def _view_shape(shape: dict) -> dict:
    t = shape.get("type")
    if t == "circle":
        return {"shape": "circle", "cx": shape["cx_m"], "cy": shape["cy_m"], "r": shape["radius_m"]}
    if t == "rect" and abs(shape.get("yaw_rad") or 0.0) < 1e-9:
        w, h = shape["width_m"], shape["height_m"]
        return {"shape": "rect", "x": shape["cx_m"] - w / 2, "y": shape["cy_m"] - h / 2, "w": w, "h": h}
    if t == "rect":
        c, s = math.cos(shape["yaw_rad"]), math.sin(shape["yaw_rad"])
        hw, hh = shape["width_m"] / 2, shape["height_m"] / 2
        return {"shape": "polygon", "points": [[shape["cx_m"] + c * dx - s * dy, shape["cy_m"] + s * dx + c * dy]
                                               for dx, dy in ((-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh))]}
    return {"shape": "polygon", "points": shape.get("points_m") or shape.get("points")}


def blueprint_to_view_doc(bp_msg: dict) -> dict:
    """Canonical Part B blueprint -> MapCore drawing document (dashboard item format). Drawing only."""
    bp = parse_blueprint(bp_msg).to_dict()  # normalises shapes to map metres
    items = []
    for z in bp["zones"]:
        items.append({"id": z["zone_id"], "kind": VIEW_ZONE_KIND.get(z["kind"], "work"),
                      "name": z.get("name") or z["zone_id"], **_view_shape(z["shape"])})
    for o in bp["obstacles"]:
        items.append({"id": o["obstacle_id"], "kind": "obstacle", "name": o.get("name") or o["obstacle_id"],
                      **_view_shape(o["shape"])})
    for o in ([bp["plank"]] if bp.get("plank") else []) + list(bp.get("materials") or []):
        items.append({"id": o["object_id"], "kind": "material", "name": o["object_id"], **_view_shape(o["shape"])})
    return {"name": f"{bp['map_id']} v{bp['map_version']}", "width_m": bp["width_m"], "height_m": bp["height_m"],
            "items": items}


def load_dashboard_maps(root: Path) -> list[dict]:
    """Saved dashboard maps (services/dashboard/data/maps/<id>/vNNN.json), newest version each, read-only."""
    out = []
    if not root.is_dir():
        return out
    for d in sorted(p for p in root.iterdir() if p.is_dir()):
        vs = sorted(d.glob("v*.json"))
        if not vs:
            continue
        try:
            doc = json.loads(vs[-1].read_text(encoding="utf-8"))
            v = int(vs[-1].stem[1:])
            out.append({"ref": f"dashboard:{d.name}", "label": f"Dashboard: {doc.get('name', d.name)} v{v}",
                        "blueprint": dashboard_doc_to_blueprint(doc, map_id=d.name, map_version=v)})
        except (OSError, ValueError, KeyError, TypeError) as e:
            out.append({"ref": f"dashboard:{d.name}", "label": f"Dashboard: {d.name} (conversion failed)",
                        "error": str(e)})
    return out

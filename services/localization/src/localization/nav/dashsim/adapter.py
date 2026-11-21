"""Map documents between the team dashboard and the Part B A* dashboard (READ-ONLY; the dashboard is not touched).

The conversion itself lives in nav/blueprint_compat.py (shared with the real navigation service, so the MQTT path and
this simulator read a dashboard map identically). This module keeps the simulator-facing helpers:

    dashboard_doc_to_blueprint   dashboard map document (or its to_message() output) -> Part B site-blueprint.v1
    blueprint_to_view_doc        Part B blueprint -> MapCore drawing document (static/map-core.js), drawing only
    load_dashboard_maps          saved dashboard maps (services/dashboard/data/maps/<id>/vNNN.json), newest version
"""

from __future__ import annotations

import json
import math
from pathlib import Path

from ..blueprint import parse_blueprint
from ..blueprint_compat import FORMAT_DASHBOARD_DOC, FORMAT_DASHBOARD_MESSAGE, detect_format, normalize_blueprint

VIEW_ZONE_KIND = {"material_target": "target", "keep_out": "obstacle"}  # everything else -> work


def dashboard_doc_to_blueprint(doc: dict, map_id: str | None = None, map_version: int | None = None) -> dict:
    """Dashboard map document (needs map_id + map_version from its file path) or dashboard message -> Part B
    site-blueprint.v1 dict, validated. Raises BlueprintError with every problem (nothing is guessed)."""
    fmt = detect_format(doc)
    if fmt not in (FORMAT_DASHBOARD_DOC, FORMAT_DASHBOARD_MESSAGE):
        raise ValueError(f"not a dashboard map ({fmt}); load a Part B blueprint directly")
    bp = normalize_blueprint(doc, map_id, map_version).blueprint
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

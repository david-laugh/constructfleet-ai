"""ConstructFleet AI release markers: printable AprilTags for the demo site + the blade (dynamic object markers).

Reuses the existing generator (apriltag/tags.py: tag36h11 bits from OpenCV's dictionary, A4 PDF with 100 % print
instructions and a ruler, PNG + detector round-trip checks) and adds what a release needs:

    site/   12 STATIC landmark tags (wall-mounted, enter the localization layout once tape-measured)
            site_markers_A4.pdf, png/, svg/, marker_manifest.json, placement_plan.{svg,pdf},
            ../<site_id>.layout.yaml (dogistics-apriltag-layout.v1, every marker status 'planned')
    blade/  DYNAMIC object markers on the blade (never a world landmark: they move with the blade)
            blade_markers_A4.pdf, png/, svg/, blade_marker_manifest.json, blade_mounting_guide.{svg,pdf}

Tag size = edge of the BLACK square (8 x 8 modules, the outer black border included; white quiet zone excluded) -
the corners the detector returns, i.e. the `tagsize` of pose estimation. Planned positions are proposals only:
the layout keeps measured = null / status planned, so nothing is used for localization until tape-measured.

    python -m localization.apriltag.release_markers --out markers/constructfleet-demo-site-v1
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import time
from pathlib import Path

import numpy as np

from localization.apriltag.tags import (FAMILY, MAX_ID, MM, SheetSpec, TAG_MODULES, A4_PT, _pdf_document, _text,
                                        build_pdf, detect_ids, png_name, read_gray, tag_bits, tag_image, verify_image,
                                        write_png, pdf_tags)

PROJECT = "ConstructFleet AI"
SITE_ID = "constructfleet-demo-site-v1"
SITE_W_M, SITE_H_M = 2.44, 2.73
SITE_IDS = list(range(10, 22))           # 12 static landmarks
BLADE_IDS = [30, 31, 32]                 # dynamic object markers (blade-01)
RESERVED = {0: "hopper wall reference (marker 0)", 6: "hopper approach", 7: "hopper inside", 8: "hopper leg",
            9: "hopper leg", 1: "practice map wall", 2: "practice map wall", 3: "practice map wall",
            4: "practice map wall", 5: "practice map wall"}
SITE_SIZE_MM = 120.0                     # 12-01 simulation: single-tag fix usable to ~1.0 m (84 mm: ~0.6 m)
BLADE_SIZE_MM = 50.0
QUIET_MODULES = 2.0
TAG_CENTRE_Z_M = 0.13                    # camera height of a standing MechDog (operator estimate 11-30)
WALL_FACING_DEG = {"top": -90.0, "bottom": 90.0, "left": 0.0, "right": 180.0}
JPEG_SOI, JPEG_EOI = bytes([0xFF, 0xD8]), bytes([0xFF, 0xD9])


# ----------------------------------------------------------------------------------------------- placement
def placement(width_m: float = SITE_W_M, height_m: float = SITE_H_M, ids=None) -> list[dict]:
    """3 tags per wall at 1/4, 1/2, 3/4 of its length, centre at camera height, facing into the field.
    Order: bottom (left->right), right (bottom->top), top (right->left), left (top->bottom)."""
    ids = list(ids or SITE_IDS)
    if len(ids) != 12:
        raise ValueError("the plan places exactly 12 site markers")
    f = (0.25, 0.5, 0.75)
    slots = ([("bottom", width_m * t, 0.0) for t in f] + [("right", width_m, height_m * t) for t in f]
             + [("top", width_m * (1 - t), height_m) for t in f] + [("left", 0.0, height_m * (1 - t)) for t in f])
    return [{"id": i, "wall": w, "x_m": round(x, 3), "y_m": round(y, 3), "z_m": TAG_CENTRE_Z_M,
             "facing_deg": WALL_FACING_DEG[w]} for i, (w, x, y) in zip(ids, slots)]


def layout_yaml(plan: list[dict], width_m: float, height_m: float, size_mm: float, site_id: str = SITE_ID) -> str:
    """dogistics-apriltag-layout.v1 for the demo site: proposed positions only (status planned, measured null)."""
    lines = [
        f"# {PROJECT} demo site AprilTag layout (schema dogistics-apriltag-layout.v1), generated "
        f"{time.strftime('%Y-%m-%d')} by localization.apriltag.release_markers.",
        "# proposed = planning suggestion, NEVER used for localization. After installing, tape-measure each tag CENTRE",
        "# (x, y in the map frame, z above the floor) and the printed BLACK square edge, then set measured / status.",
        "# Only STATIC landmarks belong here. Blade tags (30-32) are dynamic object markers: never add them.",
        "schema: dogistics-apriltag-layout.v1",
        "site:",
        f"  site_id: {site_id}",
        f"  width_m: {width_m}",
        f"  height_m: {height_m}",
        "  grid_resolution_m: 0.05",
        "  frame: {origin: bottom_left, x_axis: right, y_axis: up, units: m, yaw: ccw_from_+x, "
        "same_as: nav/frames.py MAP_FRAME_DEF (dashboard blueprint plane)}",
        "  robot_start: {robot_id: null, x_m: null, y_m: null, heading_deg: null}",
        "  blueprint: null",
        "  note: 'dimensions are the planned 2440 x 2730 mm: confirm after installation'",
        "defaults:",
        f"  family: {FAMILY}",
        f"  nominal_size_m: {size_mm / 1000:.3f}",
        "localization:",
        "  allow_nominal_size: false",
        "markers:",
    ]
    for p in plan:
        lines += [
            f"- id: {p['id']}",
            f"  family: {FAMILY}",
            f"  wall: {p['wall']}",
            "  slot: null",
            f"  nominal_size_m: {size_mm / 1000:.3f}",
            "  measured_size_m: null",
            f"  proposed: {{x_m: {p['x_m']}, y_m: {p['y_m']}, z_m: {p['z_m']}}}",
            "  measured: {x_m: null, y_m: null, z_m: null}",
            f"  facing_deg: {p['facing_deg']}",
            "  roll_deg: 0.0",
            "  status: planned",
            "  verified_note: null",
            "  note: null",
        ]
    return "\n".join(lines) + "\n"


# ----------------------------------------------------------------------------------------------- SVG
def tag_svg(tag_id: int, size_mm: float, quiet_modules: float = QUIET_MODULES, kind: str = "static landmark") -> str:
    """One tag, exact millimetres (print at 100 %). Black modules are <rect class="m">; the ID label and the 50 mm
    check bar are OUTSIDE the quiet zone."""
    m = size_mm / TAG_MODULES
    q = quiet_modules * m
    side = size_mm + 2 * q
    W, H = side, side + 22.0
    bits = tag_bits(tag_id)
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.3f}mm" height="{H:.3f}mm" '
           f'viewBox="0 0 {W:.3f} {H:.3f}" data-family="{FAMILY}" data-id="{tag_id}" '
           f'data-black-square-mm="{size_mm:.3f}" data-quiet-mm="{q:.3f}">',
           f'<rect x="0" y="0" width="{W:.3f}" height="{H:.3f}" fill="#fff"/>',
           f'<rect x="0.15" y="0.15" width="{side - 0.3:.3f}" height="{side - 0.3:.3f}" fill="none" stroke="#999" '
           'stroke-width="0.3" stroke-dasharray="2 2"/>']
    for r in range(TAG_MODULES):
        for c in range(TAG_MODULES):
            if bits[r, c]:
                out.append(f'<rect class="m" x="{q + c * m:.4f}" y="{q + r * m:.4f}" width="{m:.4f}" '
                           f'height="{m:.4f}" fill="#000"/>')
    y0 = side + 6.0
    out.append(f'<text x="1" y="{y0:.2f}" font-family="Arial" font-size="4">{PROJECT} - ID {tag_id} - {FAMILY} - '
               f'black square {size_mm:.1f} mm - {kind}</text>')
    bar = min(50.0, W - 4)
    y1 = y0 + 6.0
    out.append(f'<line x1="1" y1="{y1:.2f}" x2="{1 + bar:.2f}" y2="{y1:.2f}" stroke="#000" stroke-width="0.3"/>')
    for i in range(int(bar) + 1):
        h = 2.5 if i % 10 == 0 else (1.6 if i % 5 == 0 else 0.9)
        out.append(f'<line x1="{1 + i:.2f}" y1="{y1:.2f}" x2="{1 + i:.2f}" y2="{y1 - h:.2f}" stroke="#000" '
                   'stroke-width="0.2"/>')
    out.append(f'<text x="1" y="{y1 + 5:.2f}" font-family="Arial" font-size="3">check bar = {bar:.0f} mm at '
               f'100 % print</text>')
    out.append("</svg>")
    return "\n".join(out) + "\n"


def svg_bits(svg: str) -> tuple[int, float, np.ndarray]:
    """Read back (id, black square mm, module grid) from a tag SVG (for verification)."""
    tid = int(re.search(r'data-id="(\d+)"', svg).group(1))
    size = float(re.search(r'data-black-square-mm="([\d.]+)"', svg).group(1))
    q = float(re.search(r'data-quiet-mm="([\d.]+)"', svg).group(1))
    m = size / TAG_MODULES
    g = np.zeros((TAG_MODULES, TAG_MODULES), np.uint8)
    for x, y in re.findall(r'<rect class="m" x="([\d.]+)" y="([\d.]+)"', svg):
        g[int(round((float(y) - q) / m)), int(round((float(x) - q) / m))] = 1
    return tid, size, g


def svg_raster(svg: str, px_per_module: int = 20) -> np.ndarray:
    """Rasterize the tag part of our own SVG (white quiet zone 2 modules) for the detector round trip."""
    _, _, g = svg_bits(svg)
    k = px_per_module
    img = np.full(((TAG_MODULES + 4) * k, (TAG_MODULES + 4) * k), 255, np.uint8)
    img[2 * k:-2 * k, 2 * k:-2 * k] = np.where(np.kron(g, np.ones((k, k), np.uint8)) > 0, 0, 255)
    return img


# ----------------------------------------------------------------------------------------------- vector pages
def _line(x1, y1, x2, y2, w=0.6, dash=None) -> str:
    d = f"[{dash} {dash}] 0 d " if dash else ""
    return f"q {d}{w} w {x1:.2f} {y1:.2f} m {x2:.2f} {y2:.2f} l S Q\n"


def _rect(x, y, w, h, fill=False, lw=0.8) -> str:
    return f"q {lw} w {x:.2f} {y:.2f} {w:.2f} {h:.2f} re {'f' if fill else 'S'} Q\n"


def plan_pdf(plan: list[dict], width_m: float, height_m: float, size_mm: float) -> bytes:
    W, H = A4_PT
    s = min((W - 2 * 60) / width_m, (H - 2 * 150) / height_m)          # pt per metre
    ox, oy = 60 + (W - 120 - width_m * s) / 2, 150
    ops = [_text(40, H - 40, 13, f"{PROJECT} - demo site AprilTag placement plan ({SITE_ID})"),
           _text(40, H - 58, 8.5, f"Field {width_m * 1000:.0f} x {height_m * 1000:.0f} mm (planned; confirm on "
                               f"site). Origin bottom-left, x right, y up, yaw CCW. {FAMILY} {size_mm:.0f} mm."),
           _text(40, H - 71, 8.5, f"Tag CENTRE height {TAG_CENTRE_Z_M * 1000:.0f} mm (standing robot camera "
                               "height). Positions are PROPOSALS:"),
           _text(40, H - 84, 8.5, f"tape-measure each installed centre and enter it in {SITE_ID}.layout.yaml."),
           _text(40, H - 97, 8.5, "Arrows = facing (into the field). Keep each tag flat, vertical, unobstructed "
                               "(not behind the hopper / equipment)."),
           _rect(ox, oy, width_m * s, height_m * s, lw=1.4)]
    for gx in np.arange(0.5, width_m, 0.5):
        ops.append(_line(ox + gx * s, oy, ox + gx * s, oy + height_m * s, 0.25, 2))
        ops.append(_text(ox + gx * s - 6, oy - 12, 7, f"{gx:.1f}"))
    for gy in np.arange(0.5, height_m, 0.5):
        ops.append(_line(ox, oy + gy * s, ox + width_m * s, oy + gy * s, 0.25, 2))
        ops.append(_text(ox - 22, oy + gy * s - 2, 7, f"{gy:.1f}"))
    half = size_mm / 2000 * s
    for p in plan:
        x, y = ox + p["x_m"] * s, oy + p["y_m"] * s
        a = math.radians(p["facing_deg"])
        tx, ty = -math.sin(a), math.cos(a)                              # along the wall
        ops.append(_line(x - tx * half, y - ty * half, x + tx * half, y + ty * half, 4.0))
        ops.append(_line(x, y, x + 22 * math.cos(a), y + 22 * math.sin(a), 0.8))
        lx, ly = x + 30 * math.cos(a) - 8, y + 30 * math.sin(a) - 3
        ops.append(_text(lx, ly, 9, f"{p['id']}"))
    ops.append(_text(40, 110, 8.5, "Marker table (proposed centre, m):"))
    for k, p in enumerate(plan):
        col, row = divmod(k, 6)
        ops.append(_text(40 + col * 270, 96 - row * 11, 7.5,
                         f"ID {p['id']:2d}  {p['wall']:6s}  x {p['x_m']:.3f}  y {p['y_m']:.3f}  z {p['z_m']:.2f}  "
                         f"facing {p['facing_deg']:.0f} deg"))
    ops.append(_text(40, 22, 7.5, "Hopper tags 0, 6, 7, 8, 9 and blade tags 30-32 are separate (not on these walls)."))
    return _pdf_document(["".join(ops)], W, H)


def plan_svg(plan: list[dict], width_m: float, height_m: float, size_mm: float) -> str:
    s = 200.0                                                            # svg units (mm) per metre
    pad = 40
    W, H = width_m * s + 2 * pad, height_m * s + 2 * pad
    y = lambda v: pad + (height_m - v) * s                               # noqa: E731
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.0f}mm" height="{H:.0f}mm" viewBox="0 0 {W:.0f} {H:.0f}">',
           f'<rect width="{W:.0f}" height="{H:.0f}" fill="#fff"/>',
           f'<rect x="{pad}" y="{pad}" width="{width_m * s:.1f}" height="{height_m * s:.1f}" fill="none" '
           'stroke="#000" stroke-width="1.5"/>',
           f'<text x="{pad}" y="{pad - 18}" font-family="Arial" font-size="11">{PROJECT} {SITE_ID}: '
           f'{width_m * 1000:.0f} x {height_m * 1000:.0f} mm, {FAMILY} {size_mm:.0f} mm, centre z '
           f'{TAG_CENTRE_Z_M * 1000:.0f} mm (proposed)</text>']
    half = size_mm / 2000 * s
    for p in plan:
        cx, cy = pad + p["x_m"] * s, y(p["y_m"])
        a = math.radians(p["facing_deg"])
        tx, ty = -math.sin(a), -math.cos(a)
        out.append(f'<line x1="{cx - tx * half:.1f}" y1="{cy - ty * half:.1f}" x2="{cx + tx * half:.1f}" '
                   f'y2="{cy + ty * half:.1f}" stroke="#000" stroke-width="5"/>')
        out.append(f'<line x1="{cx:.1f}" y1="{cy:.1f}" x2="{cx + 25 * math.cos(a):.1f}" y2="{cy - 25 * math.sin(a):.1f}" '
                   'stroke="#c00" stroke-width="1.2"/>')
        out.append(f'<text x="{cx + 34 * math.cos(a) - 6:.1f}" y="{cy - 34 * math.sin(a) + 4:.1f}" font-family="Arial" '
                   f'font-size="12">{p["id"]}</text>')
    out.append("</svg>")
    return "\n".join(out) + "\n"


def blade_guide_pdf(ids: list[int], size_mm: float) -> bytes:
    from localization.apriltag.tags import _tag_ops
    W, H = A4_PT
    q = QUIET_MODULES * size_mm / TAG_MODULES
    cell = size_mm + 2 * q
    lines = [
        f"Tags {ids}: {FAMILY}, black square {size_mm:.0f} mm, white margin {q:.1f} mm.",
        "Print them from blade_markers_A4.pdf at 100 % (this page is a reduced drawing).",
        "Mount on ONE flat face of the blade that the approaching robot camera sees.",
        "They MOVE with the blade: never add them to the site layout (not world landmarks).",
        "Use: blade pose / heading / attachment alignment (YOLO has no blade class).",
        "Curved or small face: fix a flat rigid bracket / marker board to the blade.",
        "Blade frame: origin = centre of the cutting edge, x = push direction, y = left, z = up.",
        "Measure each tag centre in that frame -> blade_marker_manifest.json T_blade_tag,",
        "and the attachment point -> T_blade_attach. Unmeasured = no precise alignment.",
    ]
    ops = [_text(40, H - 40, 13, f"{PROJECT} - blade marker mounting guide (dynamic markers)")]
    for i, t in enumerate(lines):
        ops.append(_text(40, H - 60 - 13 * i, 8.8, t))
    n, gap = len(ids), 10.0
    row_w = n * cell + (n - 1) * gap
    sc = min(1.0, (W / MM - 60.0) / row_w)
    x0 = (W / MM - row_w * sc) / 2
    y0 = 150.0
    ops.append(_rect((x0 - 10) * MM, (y0 - 22) * MM, (row_w * sc + 20) * MM, (cell * sc + 40) * MM, lw=1.0))
    ops.append(_text((x0 - 10) * MM, (y0 + cell * sc + 22) * MM, 8.5,
                     f"blade face (example), drawing scale {sc:.2f} : 1 - centre spacing {cell + gap:.0f} mm "
                     f"(min {cell:.0f} mm)"))
    for k, tid in enumerate(ids):
        cx = x0 + k * (cell + gap) * sc
        ops.append(_rect(cx * MM, y0 * MM, cell * sc * MM, cell * sc * MM, lw=0.4))
        ops.append(_tag_ops(tid, (cx + q * sc) * MM, (y0 + q * sc) * MM, size_mm * sc * MM))
        ops.append(_text(cx * MM, (y0 - 7) * MM, 8.5, f"ID {tid}"))
    rows = ["Measurement table (mm, blade frame):", "ID   |  x  |  y  |  z  | yaw | measured by / date"]
    rows += [f"{tid}   | ____ | ____ | ____ | ____ | ______________" for tid in ids]
    rows += ["attachment point | ____ | ____ | ____ | ____ |", "blade size L x W x H (mm): ________________"]
    for i, r in enumerate(rows):
        ops.append(_text(40, 280 - 16 * i, 9, r))
    return _pdf_document(["".join(ops)], W, H)


# ----------------------------------------------------------------------------------------------- build
def _sha(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()[:16]


def build_set(out: Path, ids: list[int], size_mm: float, kind: str, pdf_name: str, title: str,
              layout_hint: str) -> dict:
    out.mkdir(parents=True, exist_ok=True)
    (out / "png").mkdir(exist_ok=True)
    (out / "svg").mkdir(exist_ok=True)
    files, checks = [], []
    for tid in ids:
        img = tag_image(tid, module_px=40)
        pp = out / "png" / png_name(tid)
        write_png(pp, img)
        v = verify_image(read_gray(pp), tid)
        svg = tag_svg(tid, size_mm, kind=kind)
        sp = out / "svg" / f"{FAMILY}_id_{tid:02d}.svg"
        sp.write_text(svg, encoding="utf-8")
        sid, ssize, grid = svg_bits(svg)
        det = detect_ids(svg_raster(svg))
        sv = {"bits_match": bool((grid == tag_bits(tid)).all()), "id_match": sid == tid,
              "size_match": math.isclose(ssize, size_mm, abs_tol=1e-6), "detected": [d[0] for d in det]}
        sv["ok"] = sv["bits_match"] and sv["id_match"] and sv["size_match"] and sv["detected"] == [tid]
        checks.append({"id": tid, "png": v, "svg": sv})
        files.append({"id": tid, "png": f"png/{pp.name}", "png_sha256_16": _sha(pp.read_bytes()),
                      "svg": f"svg/{sp.name}", "svg_sha256_16": _sha(svg.encode())})
    spec = SheetSpec(tag_size_mm=size_mm, quiet_modules=QUIET_MODULES, title=title, layout_hint=layout_hint)
    pdf, sheet = build_pdf(ids, spec)
    (out / pdf_name).write_bytes(pdf)
    drawn = {d["id"]: d for d in pdf_tags(pdf)}
    pdf_checks = []
    for tid in ids:
        d = drawn.get(tid)
        ok = d is not None and math.isclose(d["size_pt"] / MM, size_mm, abs_tol=0.01) and \
            bool((d["bits"] == tag_bits(tid)).all())
        pdf_checks.append({"id": tid, "ok": ok, "size_mm": None if d is None else round(d["size_pt"] / MM, 3)})
    return {"files": files, "checks": checks, "pdf": {"file": pdf_name, "sha256_16": _sha(pdf), "sheet": sheet,
                                                       "checks": pdf_checks},
            "ok": all(c["png"]["ok"] and c["svg"]["ok"] for c in checks) and all(c["ok"] for c in pdf_checks)
            and len(set(ids)) == len(ids)}


def generate(out_root: Path, site_ids=None, blade_ids=None, site_mm: float = SITE_SIZE_MM,
             blade_mm: float = BLADE_SIZE_MM, width_m: float = SITE_W_M, height_m: float = SITE_H_M) -> dict:
    site_ids = list(site_ids or SITE_IDS)
    blade_ids = list(blade_ids or BLADE_IDS)
    clash = (set(site_ids) & set(blade_ids)) | ((set(site_ids) | set(blade_ids)) & set(RESERVED))
    if clash or max(site_ids + blade_ids) > MAX_ID:
        raise ValueError(f"tag ids clash with each other / reserved ids {sorted(clash)}: {RESERVED}")
    out_root = Path(out_root)
    plan = placement(width_m, height_m, site_ids)
    site = build_set(out_root / "site", site_ids, site_mm, "static landmark", "site_markers_A4.pdf",
                     f"{PROJECT} site markers ({SITE_ID})", f"{SITE_ID}.layout.yaml")
    (out_root / "site" / "placement_plan.svg").write_text(plan_svg(plan, width_m, height_m, site_mm), encoding="utf-8")
    (out_root / "site" / "placement_plan.pdf").write_bytes(plan_pdf(plan, width_m, height_m, site_mm))
    (out_root / f"{SITE_ID}.layout.yaml").write_text(layout_yaml(plan, width_m, height_m, site_mm), encoding="utf-8")
    created = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
    size_def = ("edge of the BLACK square = 8 modules incl. the black border; white quiet zone excluded "
                "(= detector corner square = pose-estimation tagsize)")
    site_manifest = {
        "schema": "constructfleet-marker-manifest.v1", "project": PROJECT, "site_id": SITE_ID, "family": FAMILY,
        "role": "static_landmark", "count": len(site_ids), "ids": site_ids, "black_square_mm": site_mm,
        "module_mm": round(site_mm / TAG_MODULES, 3), "quiet_zone_mm": round(QUIET_MODULES * site_mm / TAG_MODULES, 3),
        "size_definition": size_def, "field_mm": [width_m * 1000, height_m * 1000],
        "placement": [{**p, "status": "planned", "measured": None} for p in plan],
        "layout_file": f"../{SITE_ID}.layout.yaml", "reserved_ids": RESERVED,
        "size_evidence": "12-01 simulation (real estimator, mechdog-01 lens): single frontal tag fix passes to "
                         "~1.0 m at 120 mm (std 11.7 cm) vs ~0.6 m at 84 mm; detection to >= 2.2 m (30 px)",
        "files": site["files"], "pdf": {k: v for k, v in site["pdf"].items() if k != "sheet"},
        "verification": {"ok": site["ok"], "checks": site["checks"], "pdf_checks": site["pdf"]["checks"]},
        "created_utc": created}
    (out_root / "site" / "marker_manifest.json").write_text(json.dumps(site_manifest, indent=1), encoding="utf-8")
    blade = build_set(out_root / "blade", blade_ids, blade_mm, "DYNAMIC blade marker", "blade_markers_A4.pdf",
                      f"{PROJECT} BLADE markers (dynamic objects)", "blade_marker_manifest.json")
    (out_root / "blade" / "blade_mounting_guide.pdf").write_bytes(blade_guide_pdf(blade_ids, blade_mm))
    q = QUIET_MODULES * blade_mm / TAG_MODULES
    blade_manifest = {
        "schema": "constructfleet-marker-manifest.v1", "project": PROJECT, "family": FAMILY,
        "role": "dynamic_object_marker", "object_id": "blade-01", "object_kind": "blade", "ids": blade_ids,
        "black_square_mm": blade_mm, "quiet_zone_mm": round(q, 3), "size_definition": size_def,
        "never_a_world_landmark": True,
        "frames": {"chain": ["world->robot", "robot->camera", "camera->blade_tag", "blade_tag->blade",
                             "blade->attachment_point"],
                   "blade": "origin = centre of the cutting edge, x = push direction, y = left, z = up (metres)"},
        "T_blade_tag": {str(i): {"x_m": None, "y_m": None, "z_m": None, "yaw_deg": None, "status": "to_measure"}
                        for i in blade_ids},
        "T_blade_attach": {"x_m": None, "y_m": None, "z_m": None, "yaw_deg": None, "status": "to_measure"},
        "blade_size_mm": None,
        "mounting": {"face": "one flat face visible to the approaching robot camera",
                     "min_centre_spacing_mm": round(blade_mm + 2 * q, 1),
                     "fallback": "flat rigid bracket / marker board if the face is curved or too small"},
        "files": blade["files"], "pdf": {k: v for k, v in blade["pdf"].items() if k != "sheet"},
        "verification": {"ok": blade["ok"], "checks": blade["checks"], "pdf_checks": blade["pdf"]["checks"]},
        "created_utc": created}
    (out_root / "blade" / "blade_marker_manifest.json").write_text(json.dumps(blade_manifest, indent=1),
                                                                    encoding="utf-8")
    return {"ok": site["ok"] and blade["ok"], "site": site_manifest["verification"]["ok"],
            "blade": blade_manifest["verification"]["ok"], "out": str(out_root)}


def check_live(url: str, seconds: float = 10.0, expect=None) -> dict:
    """Printed-tag detection check on a real camera stream (camera relay MJPEG), BEFORE any measurement: raw
    detection only (id, side in px, frames seen) - no pose. Read only."""
    import cv2
    import requests
    from localization.apriltag.tags import detect_ids as _det
    seen: dict = {}
    frames = 0
    t_end = time.time() + seconds
    with requests.get(url, stream=True, timeout=5) as r:
        buf = b""
        for chunk in r.iter_content(8192):
            buf += chunk
            j = buf.find(JPEG_EOI)
            if j < 0:
                continue
            i = buf.rfind(JPEG_SOI, 0, j)
            jpg, buf = buf[i:j + 2] if i >= 0 else b"", buf[j + 2:]
            img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE) if jpg else None
            if img is None:
                continue
            frames += 1
            for tid, c in _det(img):
                side = float(np.mean([np.linalg.norm(c[k] - c[(k + 1) % 4]) for k in range(4)]))
                e = seen.setdefault(tid, {"frames": 0, "side_px": []})
                e["frames"] += 1
                e["side_px"].append(side)
            if time.time() > t_end:
                break
    out = {"url": url, "frames": frames, "tags": {str(k): {"detect_rate": round(v["frames"] / max(frames, 1), 3),
                                                           "side_px_median": round(float(np.median(v["side_px"])), 1),
                                                           "kind": "blade (dynamic)" if k in BLADE_IDS else
                                                           ("site (static)" if k in SITE_IDS else "other")}
                                                   for k, v in sorted(seen.items())}}
    if expect:
        out["missing"] = sorted(set(expect) - set(seen))
    return out


def main(argv=None) -> int:
    import sys
    if argv is None:
        argv = sys.argv[1:]
    if argv and argv[0] == "check-live":
        cp = argparse.ArgumentParser(prog="python -m localization.apriltag.release_markers check-live")
        cp.add_argument("--url", required=True, help="e.g. http://127.0.0.1:8180/mechdog-01/stream (camera relay)")
        cp.add_argument("--seconds", type=float, default=10.0)
        cp.add_argument("--expect", default="", help="comma separated ids that should be in view")
        c = cp.parse_args(argv[1:])
        exp = [int(x) for x in c.expect.split(",") if x.strip()]
        r = check_live(c.url, c.seconds, exp)
        print(json.dumps(r, indent=1))
        return 0 if r["frames"] and not r.get("missing") else 3
    ap = argparse.ArgumentParser(prog="python -m localization.apriltag.release_markers")
    ap.add_argument("--out", default=str(Path(__file__).resolve().parents[3] / "markers" / SITE_ID))
    ap.add_argument("--site-mm", type=float, default=SITE_SIZE_MM)
    ap.add_argument("--blade-mm", type=float, default=BLADE_SIZE_MM)
    ap.add_argument("--width-m", type=float, default=SITE_W_M)
    ap.add_argument("--height-m", type=float, default=SITE_H_M)
    a = ap.parse_args(argv)
    r = generate(Path(a.out), site_mm=a.site_mm, blade_mm=a.blade_mm, width_m=a.width_m, height_m=a.height_m)
    print(json.dumps(r, indent=1))
    return 0 if r["ok"] else 3


if __name__ == "__main__":
    raise SystemExit(main())

"""tag36h11 generation (PNG + print PDF) and round-trip verification.

SIZE DEFINITION (used everywhere, incl. pose estimation): ``tag_size_m`` is the edge length of the OUTER BLACK
SQUARE of the printed tag. For tag36h11 that square is 8 x 8 modules (6 x 6 data bits + a 1-module black border).
The white quiet zone around it (here 1 module in the PDF, 2 in the PNG; the official 10 x 10 module tag36h11 image
has exactly 1) is NOT part of ``tag_size_m``. OpenCV's detector returns the 4 corners of that black square.

The generator uses OpenCV's built-in AprilTag dictionary (cv2.aruco.DICT_APRILTAG_36h11, opencv-python-headless
already pinned in requirements.txt): no extra dependency. The PDF is written directly (vector modules, base-14
Helvetica), so its physical size is exact - as long as the printer does not scale it.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from localization.apriltag import FAMILY

DICT_ID = cv2.aruco.DICT_APRILTAG_36h11
TAG_MODULES = 8  # black square edge in modules (6 data + 2 x 1 border)
MAX_ID = 586     # tag36h11 has 587 codes


def dictionary():
    return cv2.aruco.getPredefinedDictionary(DICT_ID)


def tag_bits(tag_id: int) -> np.ndarray:
    """8 x 8 module matrix of the black square: 1 = black, 0 = white (row 0 = top as printed)."""
    if not 0 <= tag_id <= MAX_ID:
        raise ValueError(f"tag36h11 id must be 0..{MAX_ID}, got {tag_id}")
    img = cv2.aruco.generateImageMarker(dictionary(), int(tag_id), TAG_MODULES, borderBits=1)
    return (img < 128).astype(np.uint8)


def tag_image(tag_id: int, module_px: int = 40, quiet_modules: int = 2, label: bool = True) -> np.ndarray:
    """Printable grayscale PNG image: black square + white quiet zone (+ an ID label band BELOW the quiet zone,
    outside the detection pattern)."""
    bits = tag_bits(tag_id)
    core = np.where(np.kron(bits, np.ones((module_px, module_px), np.uint8)) > 0, 0, 255).astype(np.uint8)
    q = quiet_modules * module_px
    img = np.full((core.shape[0] + 2 * q, core.shape[1] + 2 * q), 255, np.uint8)
    img[q:q + core.shape[0], q:q + core.shape[1]] = core
    if label:
        band = np.full((int(module_px * 1.6), img.shape[1]), 255, np.uint8)
        text = f"{FAMILY}  ID {tag_id}"
        scale = module_px / 40.0 * 0.9
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, max(1, module_px // 20))
        cv2.putText(band, text, ((band.shape[1] - tw) // 2, (band.shape[0] + th) // 2), cv2.FONT_HERSHEY_SIMPLEX,
                    scale, 0, max(1, module_px // 20), cv2.LINE_AA)
        img = np.vstack([img, band])
    return img


def png_name(tag_id: int) -> str:
    return f"{FAMILY}_id_{tag_id:02d}.png"


# ----------------------------------------------------------------------------------------------- PDF sheet
MM = 72.0 / 25.4  # PDF points per millimetre
A4_PT = (595.276, 841.890)


@dataclass
class SheetSpec:
    tag_size_mm: float = 70.0
    quiet_modules: float = 1.0       # white margin around the black square, in modules (>= 1 required)
    margin_mm: float = 12.0          # page margin (printers cannot print to the edge)
    gap_mm: float = 8.0
    label_mm: float = 9.0
    header_mm: float = 34.0
    title: str = "Dogistics AprilTag sheet"   # page header (release sheets: "ConstructFleet AI ...")
    layout_hint: str = "marker_layout.yaml"   # where the measured size / position goes

    @property
    def module_mm(self) -> float:
        return self.tag_size_mm / TAG_MODULES

    @property
    def cell_mm(self) -> tuple[float, float]:
        side = self.tag_size_mm + 2 * self.quiet_modules * self.module_mm
        return side, side + self.label_mm


def _esc(s: str) -> str:
    return s.replace("\\", "\\\\").replace("(", "\\(").replace(")", "\\)")


def _text(x_pt: float, y_pt: float, size: float, s: str) -> str:
    return f"BT /F1 {size:.1f} Tf {x_pt:.2f} {y_pt:.2f} Td ({_esc(s)}) Tj ET\n"


def _tag_ops(tag_id: int, x0: float, y0: float, size_pt: float) -> str:
    """Vector modules of the black square whose BOTTOM-LEFT corner is (x0, y0) [pt]. Horizontal runs of black
    modules are merged into one rectangle."""
    bits = tag_bits(tag_id)
    m = size_pt / TAG_MODULES
    out = [f"% tag id={tag_id} x_pt={x0:.4f} y_pt={y0:.4f} size_pt={size_pt:.4f}\nq 0 g\n"]
    for r in range(TAG_MODULES):
        y = y0 + (TAG_MODULES - 1 - r) * m
        c = 0
        while c < TAG_MODULES:
            if bits[r, c]:
                c1 = c
                while c1 < TAG_MODULES and bits[r, c1]:
                    c1 += 1
                out.append(f"{x0 + c * m:.4f} {y:.4f} {(c1 - c) * m:.4f} {m:.4f} re\n")
                c = c1
            else:
                c += 1
    out.append("f Q\n% endtag\n")
    return "".join(out)


def _dashed_box(x: float, y: float, w: float, h: float) -> str:
    return f"q 0.6 G 0.3 w [3 3] 0 d {x:.2f} {y:.2f} {w:.2f} {h:.2f} re S Q\n"


def _ruler(x: float, y: float, length_mm: float = 100.0) -> str:
    L = length_mm * MM
    ops = [f"q 0 G 0.6 w {x:.2f} {y:.2f} m {x + L:.2f} {y:.2f} l S\n"]
    for i in range(int(length_mm) + 1):
        h = 4.0 if i % 10 == 0 else (2.6 if i % 5 == 0 else 1.4)
        xi = x + i * MM
        ops.append(f"{xi:.2f} {y:.2f} m {xi:.2f} {y + h * MM:.2f} l S\n")
    ops.append("Q\n")
    ops.append(_text(x, y - 4.2 * MM, 8, f"0"))
    ops.append(_text(x + L - 6 * MM, y - 4.2 * MM, 8, f"{length_mm:.0f} mm"))
    ops.append(_text(x + L + 3 * MM, y, 7.5, "<- check with a ruler: must be exactly "
                                            f"{length_mm:.0f} mm"))
    return "".join(ops)


def build_pdf(tag_ids: list[int], spec: SheetSpec | None = None) -> tuple[bytes, list[dict]]:
    """A4 print sheet(s). Returns (pdf bytes, manifest: per tag page / position / size in mm)."""
    spec = spec or SheetSpec()
    if spec.quiet_modules < 1.0:
        raise ValueError("quiet zone must be >= 1 module")
    W, H = A4_PT
    cw, ch = spec.cell_mm
    usable_w = W / MM - 2 * spec.margin_mm
    usable_h = H / MM - 2 * spec.margin_mm - spec.header_mm - 14.0  # 14 mm for the ruler at the bottom
    cols = int((usable_w + spec.gap_mm) // (cw + spec.gap_mm))
    rows = int((usable_h + spec.gap_mm) // (ch + spec.gap_mm))
    if cols < 1 or rows < 1:
        raise ValueError(f"tag {spec.tag_size_mm} mm does not fit on A4 with the margins")
    per_page = cols * rows
    pages, manifest = [], []
    q_mm = spec.quiet_modules * spec.module_mm
    for p0 in range(0, len(tag_ids), per_page):
        ids = tag_ids[p0:p0 + per_page]
        ops = []
        top = H - spec.margin_mm * MM
        ops.append(_text(spec.margin_mm * MM, top - 5 * MM, 13, f"{spec.title} - {FAMILY} - page "
                                                                  f"{len(pages) + 1}"))
        lines = [
            "PRINT AT 100 % / 'Actual size'. Turn OFF 'Fit to page', 'Shrink oversized pages' and any auto scaling.",
            f"Tag size = outer edge of the BLACK square = {spec.tag_size_mm:.1f} mm (white margin NOT included).",
            "After printing, MEASURE the black square edge of every tag with a ruler and enter the measured value",
            f"(metres) as measured_size_m in {spec.layout_hint}. A wrong size scales every distance (pose) error.",
            "Cut along the dashed line only: keep the white margin around the black square. Mount flat, no bending.",
        ]
        for i, s in enumerate(lines):
            ops.append(_text(spec.margin_mm * MM, top - (11 + 4.6 * i) * MM, 8.4, s))
        grid_w = cols * cw + (cols - 1) * spec.gap_mm
        x_start = (W / MM - grid_w) / 2
        y_top = H / MM - spec.margin_mm - spec.header_mm
        for k, tid in enumerate(ids):
            r, c = divmod(k, cols)
            cx_mm = x_start + c * (cw + spec.gap_mm)
            cy_top_mm = y_top - r * (ch + spec.gap_mm)
            box_bottom_mm = cy_top_mm - cw  # quiet-zone box (square)
            tag_x_mm, tag_y_mm = cx_mm + q_mm, box_bottom_mm + q_mm
            ops.append(_dashed_box(cx_mm * MM, box_bottom_mm * MM, cw * MM, cw * MM))
            ops.append(_tag_ops(tid, tag_x_mm * MM, tag_y_mm * MM, spec.tag_size_mm * MM))
            ops.append(_text(cx_mm * MM, (box_bottom_mm - 4.5) * MM, 9.5,
                             f"ID {tid}  |  {FAMILY}  |  black square {spec.tag_size_mm:.1f} mm"))
            ops.append(_text(cx_mm * MM, (box_bottom_mm - 8.2) * MM, 7,
                             "measured: ______ mm   wall: ______   (label outside the pattern)"))
            manifest.append({"id": tid, "page": len(pages) + 1, "x_mm": round(tag_x_mm, 3),
                             "y_mm": round(tag_y_mm, 3), "size_mm": spec.tag_size_mm,
                             "quiet_mm": round(q_mm, 3)})
        ops.append(_ruler(spec.margin_mm * MM, (spec.margin_mm + 6) * MM, 100.0))
        pages.append("".join(ops))
    return _pdf_document(pages, W, H), manifest


def _pdf_document(page_streams: list[str], W: float, H: float) -> bytes:
    objs: list[bytes] = []
    n_pages = len(page_streams)
    # 1 catalog, 2 pages, 3 font, then (page, content) pairs
    kids = " ".join(f"{4 + 2 * i} 0 R" for i in range(n_pages))
    objs.append(b"<< /Type /Catalog /Pages 2 0 R >>")
    objs.append(f"<< /Type /Pages /Kids [{kids}] /Count {n_pages} >>".encode())
    objs.append(b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>")
    for i, s in enumerate(page_streams):
        data = s.encode("latin-1", "replace")
        objs.append(f"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {W:.3f} {H:.3f}] "
                    f"/Resources << /Font << /F1 3 0 R >> >> /Contents {5 + 2 * i} 0 R "
                    f"/UserUnit 1 >>".encode())
        objs.append(f"<< /Length {len(data)} >>\nstream\n".encode() + data + b"\nendstream")
    out = bytearray(b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n")
    offsets = []
    for i, o in enumerate(objs):
        offsets.append(len(out))
        out += f"{i + 1} 0 obj\n".encode() + o + b"\nendobj\n"
    xref = len(out)
    out += f"xref\n0 {len(objs) + 1}\n0000000000 65535 f \n".encode()
    for off in offsets:
        out += f"{off:010d} 00000 n \n".encode()
    out += f"trailer\n<< /Size {len(objs) + 1} /Root 1 0 R >>\nstartxref\n{xref}\n%%EOF\n".encode()
    return bytes(out)


def pdf_tags(pdf: bytes) -> list[dict]:
    """Read back the tags drawn by build_pdf (for verification): id, page-local position/size [pt] and the module
    matrix rasterised from the vector rectangles."""
    text = pdf.decode("latin-1")
    out = []
    pos = 0
    while True:
        i = text.find("% tag id=", pos)
        if i < 0:
            break
        j = text.find("% endtag", i)
        head, body = text[i:j].split("\n", 1)
        kv = dict(p.split("=") for p in head[2:].split()[1:])
        tid = int(head.split("id=")[1].split()[0])
        x0, y0, size = float(kv["x_pt"]), float(kv["y_pt"]), float(kv["size_pt"])
        m = size / TAG_MODULES
        bits = np.zeros((TAG_MODULES, TAG_MODULES), np.uint8)
        for line in body.splitlines():
            if line.endswith(" re"):
                x, y, w, h = (float(v) for v in line.split()[:4])
                c0, c1 = round((x - x0) / m), round((x + w - x0) / m)
                rr = TAG_MODULES - 1 - round((y - y0) / m)
                bits[rr, c0:c1] = 1
        out.append({"id": tid, "x_pt": x0, "y_pt": y0, "size_pt": size, "bits": bits})
        pos = j + 1
    return out


def pdf_page_size(pdf: bytes) -> tuple[float, float]:
    t = pdf.decode("latin-1")
    k = t.find("/MediaBox [")
    a = t[k + len("/MediaBox ["):t.find("]", k)].split()
    return float(a[2]) - float(a[0]), float(a[3]) - float(a[1])


# ----------------------------------------------------------------------------------------------- verification
def detect_ids(img: np.ndarray) -> list[tuple[int, np.ndarray]]:
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
    det = cv2.aruco.ArucoDetector(dictionary(), params)
    gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = det.detectMarkers(gray)
    if ids is None:
        return []
    return [(int(i), c.reshape(4, 2)) for i, c in zip(ids.ravel(), corners)]


def verify_image(img: np.ndarray, expected_id: int, module_px: int | None = None) -> dict:
    """Round trip: the tag image must be detected exactly once with the expected id; the module pattern read from
    the image must equal the generated code (pattern not broken); the square must be square."""
    found = detect_ids(img)
    res = {"expected_id": expected_id, "family": FAMILY, "detected_ids": [f[0] for f in found], "ok": False}
    if len(found) != 1 or found[0][0] != expected_id:
        res["error"] = "not detected exactly once with the expected id"
        return res
    c = found[0][1]
    sides = np.linalg.norm(c - np.roll(c, 1, axis=0), axis=1)
    res["side_px"] = [round(float(s), 2) for s in sides]
    res["square"] = bool(sides.max() / sides.min() < 1.01)
    gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    # rectify and sample the module centres
    n = TAG_MODULES * 10
    dst = np.array([[0, 0], [n, 0], [n, n], [0, n]], np.float32)
    Hm = cv2.getPerspectiveTransform(c.astype(np.float32), dst)
    warp = cv2.warpPerspective(gray, Hm, (n, n), flags=cv2.INTER_NEAREST)
    sampled = (warp[5::10, 5::10] < 128).astype(np.uint8)
    res["pattern_ok"] = bool(np.array_equal(sampled, tag_bits(expected_id)))
    res["ok"] = res["square"] and res["pattern_ok"]
    return res


def write_png(path: Path, img: np.ndarray) -> None:
    """cv2.imwrite fails on non-ASCII paths on Windows: encode in memory, write bytes."""
    ok, buf = cv2.imencode(".png", img)
    if not ok:
        raise RuntimeError("PNG encoding failed")
    Path(path).write_bytes(buf.tobytes())


def read_gray(path: Path) -> np.ndarray:
    img = cv2.imdecode(np.frombuffer(Path(path).read_bytes(), np.uint8), cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise ValueError(f"cannot decode image {path}")
    return img


def generate(out_dir: Path, ids: list[int], tag_size_m: float = 0.07, module_px: int = 40) -> dict:
    """Write the PNGs + A4 PDF and verify every file. Returns a report (also written as generate_report.json)."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    if len(set(ids)) != len(ids):
        raise ValueError("duplicate tag ids")
    report = {"family": FAMILY, "ids": ids, "tag_size_m": tag_size_m,
              "size_definition": "outer edge of the black square (8x8 modules); white margin excluded",
              "png": [], "pdf": None}
    codes = set()
    for tid in ids:
        img = tag_image(tid, module_px=module_px)
        path = out_dir / png_name(tid)
        write_png(path, img)
        back = read_gray(path)
        v = verify_image(back, tid)
        codes.add(tag_bits(tid).tobytes())
        report["png"].append({"file": path.name, "shape": list(back.shape), "module_px": module_px, **v})
    report["unique_patterns"] = len(codes) == len(ids)
    pdf, manifest = build_pdf(ids, SheetSpec(tag_size_mm=tag_size_m * 1000))
    (out_dir / "apriltags_print.pdf").write_bytes(pdf)
    drawn = pdf_tags(pdf)
    pdf_checks = []
    for d in drawn:
        side = TAG_MODULES * 10 + 40
        img = np.full((side, side), 255, np.uint8)
        img[20:-20, 20:-20] = np.where(np.kron(d["bits"], np.ones((10, 10), np.uint8)) > 0, 0, 255)
        v = verify_image(img, d["id"])
        pdf_checks.append({"id": d["id"], "size_mm": round(d["size_pt"] / MM, 3), "ok": v["ok"]})
    report["pdf"] = {"file": "apriltags_print.pdf", "page_size_pt": list(pdf_page_size(pdf)), "tags": manifest,
                     "checks": pdf_checks}
    report["ok"] = (all(p["ok"] for p in report["png"]) and report["unique_patterns"]
                    and all(c["ok"] and math.isclose(c["size_mm"], tag_size_m * 1000, abs_tol=0.01)
                            for c in pdf_checks) and len(pdf_checks) == len(ids))
    return report


__all__ = ["FAMILY", "TAG_MODULES", "MAX_ID", "tag_bits", "tag_image", "png_name", "SheetSpec", "build_pdf",
           "pdf_tags", "pdf_page_size", "detect_ids", "verify_image", "generate", "write_png", "read_gray", "dictionary", "MM", "A4_PT"]

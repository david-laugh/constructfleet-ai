"""AprilTag marker generation (PNG / PDF round trip) and the marker layout (validation, honesty rules)."""
import math

import numpy as np
import pytest

from localization.apriltag.geometry import inv_T, make_T, rot_z, wall_tag_rotation
from localization.apriltag.layout import MarkerLayout, propose
from localization.apriltag.rig import DEFAULT_LAYOUT_FILE, SERVICE_DIR
from localization.apriltag.tags import (A4_PT, MAX_ID, MM, TAG_MODULES, SheetSpec, build_pdf, detect_ids, generate,
                                        pdf_page_size, pdf_tags, read_gray, tag_bits, tag_image, verify_image)

IDS = [0, 1, 2, 3, 4, 5]


@pytest.fixture(scope="module")
def generated(tmp_path_factory):
    out = tmp_path_factory.mktemp("markers")
    return out, generate(out, IDS, 0.07)


def test_six_distinct_ids_generated_and_redetected(generated):
    out, rep = generated
    assert rep["ok"] and rep["unique_patterns"]
    assert [p["detected_ids"] for p in rep["png"]] == [[i] for i in IDS]
    for i in IDS:
        img = read_gray(out / f"tag36h11_id_{i:02d}.png")
        v = verify_image(img, i)
        assert v["ok"] and v["pattern_ok"] and v["square"], v


def test_patterns_unique_and_family_bits():
    codes = {tag_bits(i).tobytes() for i in IDS}
    assert len(codes) == len(IDS)
    b = tag_bits(0)
    assert b.shape == (TAG_MODULES, TAG_MODULES)
    assert b[0].all() and b[-1].all() and b[:, 0].all() and b[:, -1].all()  # 1-module black border
    with pytest.raises(ValueError):
        tag_bits(MAX_ID + 1)


def test_png_size_and_quiet_zone():
    img = tag_image(2, module_px=40, quiet_modules=2, label=True)
    core = 8 * 40
    assert img.shape[1] == core + 2 * 2 * 40  # square tag + quiet zone
    assert img.shape[0] > img.shape[1]       # + label band BELOW the quiet zone
    assert (img[:80, :] == 255).all() and (img[:, :80] == 255).all()  # white quiet zone (2 modules)
    sq = tag_image(2, module_px=40, label=False)
    assert sq.shape[0] == sq.shape[1]


def test_pdf_a4_exact_size_and_patterns(generated):
    out, rep = generated
    pdf = (out / "apriltags_print.pdf").read_bytes()
    assert pdf.startswith(b"%PDF-1.4")
    w, h = pdf_page_size(pdf)
    assert (round(w, 1), round(h, 1)) == (round(A4_PT[0], 1), round(A4_PT[1], 1))
    tags = pdf_tags(pdf)
    assert sorted(t["id"] for t in tags) == IDS
    for t in tags:
        assert t["size_pt"] / MM == pytest.approx(70.0, abs=1e-3)
        assert np.array_equal(t["bits"], tag_bits(t["id"]))       # pattern drawn exactly
        assert 0 < t["x_pt"] and t["x_pt"] + t["size_pt"] < w      # inside the page
    text = pdf.decode("latin-1")
    for must in ("100 %", "Fit to page", "MEASURE", "measured_size_m", "check with a ruler"):
        assert must in text


def test_pdf_tags_do_not_overlap_and_respect_quiet_zone():
    _, manifest = build_pdf(IDS, SheetSpec(tag_size_mm=70.0))
    for p in {m["page"] for m in manifest}:
        boxes = [m for m in manifest if m["page"] == p]
        for i, a in enumerate(boxes):
            for b in boxes[i + 1:]:
                gap_x = max(b["x_mm"] - (a["x_mm"] + 70), a["x_mm"] - (b["x_mm"] + 70))
                gap_y = max(b["y_mm"] - (a["y_mm"] + 70), a["y_mm"] - (b["y_mm"] + 70))
                assert max(gap_x, gap_y) >= 2 * a["quiet_mm"]
    with pytest.raises(ValueError):
        build_pdf(IDS, SheetSpec(quiet_modules=0.5))
    with pytest.raises(ValueError):
        build_pdf(IDS, SheetSpec(tag_size_mm=400))


def test_generate_rejects_duplicates(tmp_path):
    with pytest.raises(ValueError):
        generate(tmp_path, [1, 1], 0.07)


def test_committed_marker_files_verify():
    d = SERVICE_DIR / "markers"
    for i in IDS:
        img = read_gray(d / f"tag36h11_id_{i:02d}.png")
        assert [f[0] for f in detect_ids(img)] == [i]
    assert sorted(t["id"] for t in pdf_tags((d / "apriltags_print.pdf").read_bytes())) == IDS


# ------------------------------------------------------------------------------------------- geometry
def test_wall_tag_rotation_axes():
    for facing in (0.0, math.pi / 2, math.pi, -math.pi / 2, 0.7):
        R = wall_tag_rotation(facing)
        assert np.allclose(R.T @ R, np.eye(3)) and np.linalg.det(R) == pytest.approx(1.0)
        assert np.allclose(R[:, 2], [math.cos(facing), math.sin(facing), 0])  # z out of the wall
        assert np.allclose(R[:, 1], [0, 0, 1])                                  # y up
    T = make_T(rot_z(0.3), [1, 2, 3])
    assert np.allclose(inv_T(T) @ T, np.eye(4))


# ------------------------------------------------------------------------------------------- layout
def test_committed_layout_has_no_pretended_measurements():
    """11-26 the committed layout was proposal-only; 11-27 the operator tape-measured the real site. Every marker is
    either an untouched proposal or a documented measurement (position, ruler size, provenance note)."""
    lay = MarkerLayout.load(DEFAULT_LAYOUT_FILE)
    assert (lay.site.width_m, lay.site.height_m, lay.site.grid_resolution_m) == (1.2, 1.8, 0.05)
    assert sorted(m.id for m in lay.markers) == IDS
    for m in lay.markers:
        if m.status == "planned":
            assert all(v is None for v in m.measured.values()) and m.measured_size_m is None
        else:
            assert m.status in ("measured", "verified")
            assert m.measured["x_m"] is not None and m.measured["y_m"] is not None
            assert m.measured_size_m is not None
            assert m.note and "operator" in m.note  # who / when measured it
    assert not [i for i in lay.validate() if i["level"] == "error"]


def test_proposal_slots_match_the_work_order():
    lay = propose(1.2, 1.8, "t")
    walls = {m.id: (m.wall, m.slot) for m in lay.markers}
    assert walls == {0: ("top", "left"), 1: ("top", "right"), 2: ("left", "center"), 3: ("right", "center"),
                     4: ("bottom", "left"), 5: ("bottom", "right")}
    m3 = lay.get(3)
    assert (m3.proposed["x_m"], m3.proposed["y_m"]) == (1.2, 0.9)
    assert math.degrees(m3.facing) == pytest.approx(180.0)  # right wall faces -x into the field
    big = propose(3.0, 2.7, "future")  # configuration only (not laid out / tested on the real field)
    assert big.get(1).proposed == {"x_m": 2.25, "y_m": 2.7, "z_m": None}


def _measured(lay, mid, x, y, z=0.1, size=0.0702, status="measured"):
    return lay.upsert({"id": mid, "measured": {"x_m": x, "y_m": y, "z_m": z}, "measured_size_m": size,
                       "status": status})


def test_layout_usable_only_when_measured(tmp_path):
    lay = propose(1.2, 1.8, "t")
    lay.upsert({"id": 0, "status": "installed"})
    assert lay.usable_markers() == {}
    with pytest.raises(ValueError):  # measured status but no position
        lay.upsert({"id": 0, "status": "measured"})
    _measured(lay, 0, 0.30, 1.80)
    assert list(lay.usable_markers()) == [0]
    lay.upsert({"id": 1, "measured": {"x_m": 0.9, "y_m": 1.8, "z_m": 0.1}, "status": "installed"})
    assert list(lay.usable_markers()) == [0]
    p = lay.save(tmp_path / "l.yaml")
    back = MarkerLayout.load(p)
    assert back.get(0).measured == {"x_m": 0.3, "y_m": 1.8, "z_m": 0.1}
    assert list(back.usable_markers()) == [0]


def test_layout_validation_errors():
    lay = propose(1.2, 1.8, "t")
    with pytest.raises(ValueError, match="outside"):
        _measured(lay, 0, 2.5, 1.8)
    with pytest.raises(ValueError, match="does not point into the field"):
        lay.upsert({"id": 3, "facing_deg": 0.0})
    with pytest.raises(ValueError, match="printed size not measured"):
        lay.upsert({"id": 2, "measured": {"x_m": 0.0, "y_m": 0.9, "z_m": 0.1}, "status": "measured"})
    lay.markers.append(lay.get(1))
    assert any("duplicate" in i["msg"] for i in lay.validate())


def test_layout_size_warning_and_nominal_policy():
    lay = propose(1.2, 1.8, "t")
    _measured(lay, 0, 0.3, 1.8, size=0.065)  # printer shrank it
    assert any("differs from nominal" in i["msg"] for i in lay.validate())
    m = lay.get(1)
    assert m.size() == (None, "unmeasured") and m.size(True) == (0.07, "nominal")


def test_layout_remove_and_wall_distance_warning():
    lay = propose(1.2, 1.8, "t")
    _measured(lay, 4, 0.3, 0.06)  # 6 cm off the bottom wall line
    assert any("away from the bottom wall" in i["msg"] for i in lay.validate())
    assert lay.remove(5) and lay.get(5) is None and not lay.remove(5)

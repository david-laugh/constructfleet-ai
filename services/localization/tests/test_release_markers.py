"""ConstructFleet AI release markers (apriltag/release_markers.py): printable, decodable, consistent, and blade tags
never become world landmarks."""
import hashlib
import json

import pytest

from localization.apriltag import release_markers as rm
from localization.apriltag.layout import MarkerLayout
from localization.apriltag.tags import FAMILY, detect_ids, pdf_tags, tag_bits


@pytest.fixture(scope="module")
def out(tmp_path_factory):
    d = tmp_path_factory.mktemp("cf_markers")
    r = rm.generate(d)
    assert r["ok"], r
    return d


def test_site_set_12_unique_tags_printable_and_decodable(out):
    man = json.loads((out / "site" / "marker_manifest.json").read_text(encoding="utf-8"))
    assert man["family"] == FAMILY == "tag36h11" and man["role"] == "static_landmark"
    assert man["ids"] == list(range(10, 22)) and len(set(man["ids"])) == 12
    assert not set(man["ids"]) & set(rm.RESERVED)                       # hopper 0 / 6-9 and practice 1-5 kept
    assert man["black_square_mm"] == 120.0 and man["verification"]["ok"]
    for f in man["files"]:                                              # manifest <-> files
        assert hashlib.sha256((out / "site" / f["png"]).read_bytes()).hexdigest()[:16] == f["png_sha256_16"]
        svg = (out / "site" / f["svg"]).read_text(encoding="utf-8")
        tid, size, grid = rm.svg_bits(svg)
        assert tid == f["id"] and size == 120.0 and (grid == tag_bits(tid)).all()
        assert [d[0] for d in detect_ids(rm.svg_raster(svg))] == [tid]
    drawn = pdf_tags((out / "site" / "site_markers_A4.pdf").read_bytes())
    assert sorted(d["id"] for d in drawn) == man["ids"]
    assert all(abs(d["size_pt"] * 25.4 / 72 - 120.0) < 0.01 for d in drawn)   # 100 % print size in the PDF


def test_site_layout_is_planned_only_and_valid(out):
    L = MarkerLayout.load(out / f"{rm.SITE_ID}.layout.yaml")
    assert L.site.width_m == 2.44 and L.site.height_m == 2.73
    assert len(L.markers) == 12 and L.usable_markers() == {}            # nothing used before tape measurement
    assert not [v for v in L.validate() if v["level"] == "error"]
    walls = [m.wall for m in L.markers.values()] if isinstance(L.markers, dict) else [m.wall for m in L.markers]
    assert all(walls.count(w) == 3 for w in ("top", "bottom", "left", "right"))


def test_blade_tags_are_dynamic_and_never_landmarks(out):
    man = json.loads((out / "blade" / "blade_marker_manifest.json").read_text(encoding="utf-8"))
    assert man["role"] == "dynamic_object_marker" and man["never_a_world_landmark"]
    assert man["ids"] == [30, 31, 32] and man["verification"]["ok"]
    assert all(v["status"] == "to_measure" for v in man["T_blade_tag"].values())
    L = MarkerLayout.load(out / f"{rm.SITE_ID}.layout.yaml")
    ids = set(L.markers) if isinstance(L.markers, dict) else {m.id for m in L.markers}
    assert not ids & set(man["ids"])
    with pytest.raises(ValueError):                                      # a clash is refused at generation time
        rm.generate(out / "bad", site_ids=list(range(20, 32)))

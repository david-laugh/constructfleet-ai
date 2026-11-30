"""planner.py: Gemini 응답 → 편집기 항목 (Gemini 호출 없음)."""
import base64

import pytest

from dashboard.maps import clean_item, to_message, validate
from dashboard.planner import LIMITS, decode_image, merge_items, parse_plan

W, H = 3.0, 2.0


def pl(t, u, v, **kw):
    return {"type": t, "u": u, "v": v, "reason": f"{t} 이유", **kw}


def test_converts_image_ratio_to_map_metres():
    got = parse_plan({"summary": "s", "placements": [pl("wood", 0.5, 0.25), pl("drop", 0.2, 0.8, heading_deg=90)]}, W, H)
    wood, drop = got["items"]
    assert wood["kind"] == "target" and wood["material_type"] == "wood" and wood["id"] == "ai-wood-1"
    assert (wood["x"] + wood["w"] / 2, wood["y"] + wood["h"] / 2) == pytest.approx((1.5, 1.5))  # v 아래로 → y 위로
    assert drop["kind"] == "storage" and drop["shape"] == "pose" and drop["heading_deg"] == 90
    assert (drop["x"], drop["y"]) == pytest.approx((0.6, 0.4))
    assert [n["name"] for n in got["notes"]] == ["나무 자재 1", "투하 구역 1"]


def test_limits_are_maximums():
    many = [pl("wood", 0.1 * k + 0.05, 0.5) for k in range(5)] + [pl("box", 0.2, 0.2)] * 3 + [pl("drop", 0.5, 0.9)] * 3
    got = parse_plan({"placements": many}, W, H)
    kinds = [i["id"].split("-")[1] for i in got["items"]]
    assert kinds.count("wood") == LIMITS["wood"] and kinds.count("box") == LIMITS["box"]
    assert kinds.count("drop") == LIMITS["drop"]
    assert any("초과분" in w for w in got["warnings"])
    assert parse_plan({"placements": [pl("box", 0.5, 0.5)]}, W, H)["items"][0]["id"] == "ai-box-1"  # 적게 써도 됨


def test_bad_or_outside_points_are_dropped_and_edges_clamped():
    got = parse_plan({"placements": [pl("wood", 1.6, 0.5), {"type": "wood"}, pl("pipe", 0.5, 0.5), pl("box", 1.0, 0.0)]},
                     W, H)
    assert len(got["items"]) == 1
    box = got["items"][0]
    assert box["x"] + box["w"] <= W + 1e-9 and box["y"] + box["h"] <= H + 1e-9


def test_overlap_with_obstacle_is_warned():
    obstacle = clean_item({"id": "o1", "kind": "obstacle", "name": "기둥", "shape": "rect", "x": 1.3, "y": 0.8, "w": 0.4,
                           "h": 0.4})
    got = parse_plan({"placements": [pl("wood", 0.5, 0.5)]}, W, H, [obstacle])
    assert any("장애물" in w for w in got["warnings"])


def test_items_pass_map_validation_and_reach_the_blueprint():
    got = parse_plan({"placements": [pl("wood", 0.2, 0.3), pl("box", 0.7, 0.3), pl("drop", 0.5, 0.8, heading_deg=270)]},
                     W, H)
    doc = {"name": "t", "width_m": W, "height_m": H, "items": [clean_item(i) for i in got["items"]]}
    assert validate(doc)["ok"]
    msg = to_message("m", 1, doc)
    assert {z["material_type"] for z in msg["zones"]} == {"wood", "box"}
    assert len(msg["storages"]) == 1


def test_merge_replaces_only_previous_ai_draft():
    mine = {"id": "wall-01", "kind": "wall"}
    old = {"id": "ai-wood-1", "kind": "target"}
    new = [{"id": "ai-box-1", "kind": "target"}]
    assert merge_items([mine, old], new) == [mine] + new


def test_decode_image():
    png = b"\x89PNG" + b"0" * 200
    raw, mime = decode_image("data:image/png;base64," + base64.b64encode(png).decode())
    assert raw == png and mime == "image/png"
    with pytest.raises(ValueError):
        decode_image("")

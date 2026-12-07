"""site_link: 대시보드 site/blueprint → 공정 엔진 World, site/order 받기 (2026-11-29).  python -m pytest test_site_link.py"""
import json

import process_flow as pf
from site_link import T_BLUEPRINT, T_ORDER, SiteInbox, apply_blueprint


def bp(**over):
    d = {"schema_version": "site-blueprint.v1", "blueprint_id": "m@v2", "width_m": 3.0, "height_m": 2.0,
         "zones": [
             {"zone_id": "w1", "kind": "work", "name": "토공", "polygon": [[0.9, 0.7], [2.1, 0.7], [2.1, 1.9], [0.9, 1.9]],
              "center": [1.5, 1.3]},
             {"zone_id": "ai-wood-1", "kind": "target", "name": "나무 1", "material_type": "wood",
              "polygon": [[0.3, 1.5], [0.7, 1.5], [0.7, 1.7], [0.3, 1.7]], "center": [0.5, 1.6]},
             {"zone_id": "ai-box-1", "kind": "target", "name": "박스 1", "material_type": "box",
              "polygon": [[2.3, 1.5], [2.7, 1.5], [2.7, 1.9], [2.3, 1.9]], "center": [2.5, 1.7]},
             {"zone_id": "ai-wood-2", "kind": "target", "name": "나무 2", "material_type": "wood",
              "polygon": [[1.3, 0.1], [1.5, 0.1], [1.5, 0.2], [1.3, 0.2]], "center": [1.4, 0.15]}],
         "materials": [{"object_id": "m-box", "name": "박스", "center": [2.4, 1.0], "polygon": []},
                       {"object_id": "m-wood", "name": "나무", "center": [0.6, 1.0], "polygon": []}],
         "storages": [{"storage_id": "ai-drop-1", "name": "투하 1", "x_m": 2.6, "y_m": 0.5, "heading_deg": 180, "width_m": 0.4}],
         "hoppers": [{"hopper_id": "h1", "name": "호퍼", "x_m": 0.4, "y_m": 0.5, "heading_deg": 90, "width_m": 0.24}]}
    d.update(over)
    return d


def test_apply_blueprint_pairs_nearest_material_and_keeps_destinations():
    w = pf.make_world()
    old_field = pf.FIELD_M
    try:
        res = apply_blueprint(w, bp(), pf)
        assert set(w.zones) == {"ai-wood-1", "ai-box-1"}                 # 자재가 2개뿐 → 나무 2 는 빠짐
        assert w.materials["m-wood"].target_zone == "ai-wood-1" and w.materials["m-wood"].size == "small"
        assert w.materials["m-box"].target_zone == "ai-box-1" and w.materials["m-box"].size == "medium"
        assert abs(w.zones["ai-box-1"].half - 0.2) < 1e-9
        assert abs(w.earthwork.cx - 1.5) < 1e-9 and abs(w.earthwork.cy - 1.3) < 1e-9
        assert any("나무 2" in x for x in res["warnings"])
        assert res["site"]["drops"][0]["id"] == "ai-drop-1" and res["site"]["hoppers"][0]["id"] == "h1"
        assert pf.FIELD_M == 3.0
    finally:
        pf.FIELD_M = old_field


def test_apply_blueprint_without_targets_keeps_sim_zones():
    w = pf.make_world()
    old = pf.FIELD_M
    try:
        res = apply_blueprint(w, bp(zones=[], materials=[], hoppers=[]), pf)
        assert set(w.zones) == {"A", "B", "C"} and res["warnings"] and w.mission == "full"
    finally:
        pf.FIELD_M = old


def test_hopper_site_is_relative_to_the_hopper():
    """출발점·관찰 위치는 호퍼 위치·방향에서만 계산 (샘플맵 좌표 없음). 지도가 달라도 상대 위치는 같다."""
    import math
    for x, y, hd in ((0.4, 0.5, 90.0), (2.4, 1.2, 200.0)):
        h = pf.hopper_site({"id": "h", "x": x, "y": y, "heading_deg": hd})
        a = math.radians(hd)
        for key, back in (("staging", pf.HOPPER_STAGING_M), ("spotter", pf.HOPPER_SPOTTER_BACK_M)):
            px, py = h[key]
            assert abs(px - (x - back * math.cos(a))) < 1e-9 and abs(py - (y - back * math.sin(a))) < 1e-9
        assert h["staging_heading_deg"] == hd


def test_hopper_only_map_is_a_hopper_mission():
    w = pf.make_world()
    old = pf.FIELD_M
    try:
        hop = [{"hopper_id": "h1", "name": "호퍼", "x_m": 0.4, "y_m": 1.5, "heading_deg": 90, "width_m": 0.38}]
        res = apply_blueprint(w, bp(zones=[], materials=[], hoppers=hop), pf)
        assert w.mission == "hopper" and w.zones == {} and len(w.hoppers) == 1
        assert res["site"]["mission"] == "hopper" and res["site"]["hoppers"][0]["staging"] == [0.4, 1.05]
        assert res["site"]["hoppers"][0]["spotter"] == [0.4, 0.45] and not res["site"]["hoppers"][0]["problems"]
        e = pf.Engine("normal", 1, False)
        e.w = w
        out = e.run()
        assert out["status"] == "done" and "P7-04" in e.visits and "P2-02" not in e.visits
    finally:
        pf.FIELD_M = old


def test_spotter_pose_must_fit_in_the_map():
    near_edge = pf.hopper_site({"id": "h", "x": 2.3, "y": 1.2, "heading_deg": 180.0}, field=(3.0, 2.7))
    assert near_edge["spotter"] is None and near_edge["problems"]          # 1.05 / 0.95 / 0.90 m 뒤 모두 지도 밖
    shorter = pf.hopper_site({"id": "h", "x": 1.95, "y": 1.2, "heading_deg": 180.0}, field=(3.0, 2.7))
    assert shorter["spotter_back_m"] == 0.9 and not shorter["problems"]    # 1.05 는 밖, 0.90 은 안
    e = pf.Engine("hopper", 1, False)
    e.w.hoppers = [near_edge]
    out = e.run()
    assert out["status"] == "waiting_operator" and out["end_state"] == "P7-02" and "P7-03" not in e.visits


def test_mixed_map_keeps_hoppers_after_zones():
    w = pf.make_world()
    old = pf.FIELD_M
    try:
        apply_blueprint(w, bp(), pf)
        assert w.mission == "full" and w.hoppers and w.zones
    finally:
        pf.FIELD_M = old


def test_inbox():
    box = SiteInbox()
    assert box.on_message(T_BLUEPRINT, json.dumps(bp()).encode())
    assert box.latest_blueprint()["blueprint_id"] == "m@v2"
    assert box.on_message(T_ORDER, json.dumps({"order": "start", "blueprint_id": "m@v2"}).encode())
    assert box.on_message(T_ORDER, json.dumps({"order": "dance"}).encode())   # 모르는 지시는 버림
    assert box.orders.get_nowait()["order"] == "start" and box.orders.empty()
    assert not box.on_message("dogistics/robots/x/telemetry", b"{}")


def test_drawing_flow_circle_goals_pair_by_number():
    """12-02 도면 입력 흐름: goal-n ↔ mat-n 짝, 성공 판정은 반경 원."""
    import process_flow as pf
    from site_link import apply_blueprint
    sq = lambda cx, cy, h: [[cx - h, cy - h], [cx + h, cy - h], [cx + h, cy + h], [cx - h, cy + h]]  # noqa: E731
    bp = {"width_m": 2.44, "height_m": 2.74, "success_radius_m": 0.3,
          "zones": [{"zone_id": "goal-1", "kind": "target", "material_type": "wood", "polygon": sq(0.4, 1.9, 0.06), "center": [0.4, 1.9]},
                    {"zone_id": "goal-2", "kind": "target", "material_type": "box", "polygon": sq(0.9, 2.4, 0.08), "center": [0.9, 2.4]}],
          "materials": [{"object_id": "mat-2", "polygon": sq(2.1, 1.9, 0.08), "center": [2.1, 1.9]},
                        {"object_id": "mat-1", "polygon": sq(2.1, 0.8, 0.06), "center": [2.1, 0.8]}]}
    w = pf.make_world()
    apply_blueprint(w, bp, pf)
    assert w.materials["mat-1"].target_zone == "goal-1" and w.materials["mat-2"].target_zone == "goal-2"
    z = w.zones["goal-1"]
    assert z.contains((0.4 + 0.29, 1.9)) and not z.contains((0.4 + 0.22, 1.9 + 0.22))

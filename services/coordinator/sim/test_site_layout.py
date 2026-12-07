"""12-02 v2 시연맵 고정 배치 + 협동 운반 대형 (T1·T6·T7·T8·T9 오프라인).  python -m pytest test_site_layout.py

대시보드 도면 흐름(site_flow)이 만드는 지도 → site_link → 공정 엔진(가짜 로봇)으로 전체 공정을 돌린다.
가짜 로봇이므로 SIMULATION 수준도 아닌 UNIT/INTEGRATION 검증이다 (실제 이동·장착·운반 아님).
"""
import math
import sys
from pathlib import Path

import pytest

import process_flow as pf
from site_link import apply_blueprint

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "dashboard"))
from dashboard import formation as F          # noqa: E402
from dashboard import site_flow                # noqa: E402
from dashboard.maps import to_message, validate  # noqa: E402
from dashboard.planner import parse_plan       # noqa: E402

SITE = site_flow.load_site()
SITE.pop("demo_objects", None)   # 12-03 시연 선택(자재 + 박스 1개) 대신 기본 3물체 공정으로 회귀 시험
GOOD = [("wood", 0.33, 2.00), ("box", 1.22, 1.25), ("box", 1.21, 1.96)]   # 12-02: 호퍼(10번 마커 앞) 진입 통로 밖


def planned(placements=GOOD):
    W, H = SITE["width_m"], SITE["height_m"]
    data = {"summary": "test", "placements": [{"type": t, "u": x / W, "v": 1 - y / H, "reason": "시험"} for t, x, y in placements]}
    plan = parse_plan(data, W, H) | {"model": "test"}
    return site_flow.planned_doc(SITE, site_flow.drawing_doc(SITE, "시험"), plan)


def engine_from(doc):
    eng = pf.Engine("normal", 1, verbose=False)
    apply_blueprint(eng.w, to_message("m", 2, doc), pf)
    for rid, (x, y) in zip(sorted(eng.w.robots), SITE["parking"]["spots"]):   # 로봇을 대기 자리에 놓음
        r = eng.w.robots[rid]
        r.x, r.y, r.heading_deg = x, y, 90.0
    e = eng.w.earthwork
    eng.w.debris = [[e.cx - e.half + fx * 2 * e.half, e.cy - e.half + fy * 2 * e.half, 0]
                    for fx, fy in ((0.25, 0.35), (0.55, 0.6), (0.8, 0.45), (0.4, 0.8))]
    eng.blueprint_mats = {m.mid: m.pos for m in eng.w.materials.values()}
    return eng


@pytest.fixture(autouse=True)
def keep_field():
    old = pf.FIELD_M
    yield
    pf.FIELD_M = old


def test_t1_layout_fixed_equipment_valid():
    doc = site_flow.drawing_doc(SITE, "시험")
    assert validate(doc)["errors"] == []
    m = to_message("m", 1, doc)
    assert m["site_layout"]["hopper"]["wall_marker"]["id"] == 10 and len(m["obstacles"]) == 3 and len(m["hoppers"]) == 1
    # 12-03: 고정 스포터(3호기)는 호퍼 옆 상자 2개 + 자기 자리 장애물 1개, spotters 에도 기록
    assert [sp["robot_id"] for sp in m["spotters"]] == ["mechdog-03"] and m["spotters"][0]["stationary"]
    # 블레이드 슬롯 4개 → 접근 자세 = 대기 자리, 서로 몸 지름(0.22) 이상 떨어짐
    plan = F.blade_mount_plan(SITE, {f"r{i}": tuple(p) for i, p in enumerate(SITE["parking"]["spots"])})
    for i, p in enumerate(SITE["parking"]["spots"]):
        assert math.dist(plan[f"r{i}"]["approach"], p) < 0.02
    aps = [v["approach"] for v in plan.values()]
    assert min(math.dist(a, b) for i, a in enumerate(aps) for b in aps[i + 1:]) > 0.22
    # 호퍼: 출발점·관찰 위치가 지도 안, 공급기 자세는 벽(마커 0)에서 0.25~0.35 m (코 끝이 초음파 정지 15 cm 밖)
    h = pf.hopper_site({"id": "h", "x": SITE["hopper"]["x"], "y": SITE["hopper"]["y"], "heading_deg": SITE["hopper"]["heading_deg"]},
                       field=(SITE["width_m"], SITE["height_m"]))
    assert not h["problems"]
    stand = SITE["hopper"]["stand_pose"]
    assert stand["y"] - F.ROBOT_L / 2 >= 0.15


def test_t2_destinations_typed_and_checked():
    doc, warns = planned()
    assert warns == [] and validate(doc)["errors"] == []
    plan = doc["site_layout"]["plan"]
    assert sorted(c["object"] for c in plan["checks"] if c["accepted"]) == ["boxA", "boxB", "wood"]
    assert [c["robots"] for c in sorted(plan["checks"], key=lambda c: c["object"])] == [2, 3, 1]
    # 박스 A/B 는 box 후보에서만, 자재는 wood 후보에서만 (종류 섞어 매칭 안 함)
    assert {i["id"]: i["material_type"] for i in doc["items"] if i["kind"] == "target"} == \
        {"goal-wood": "wood", "goal-boxA": "box", "goal-boxB": "box"}


def test_t2_rejects_bad_destinations_with_reason():
    doc, warns = planned([("wood", 0.76, 0.60), ("box", 1.22, 1.25), ("box", 0.80, 1.50)])
    rej = [c for c in doc["site_layout"]["plan"]["checks"] if not c["accepted"]]
    assert rej and all(c["reasons"] for c in rej)
    assert any("호퍼" in r or "벽" in r for c in rej for r in c["reasons"])


def test_t6_t7_formation_geometry():
    cfg = F.FormationCfg.from_layout(SITE)
    objs = {o["id"]: o for o in SITE["stockpile"]["objects"]}
    a = F.plan_formation(objs["boxA"], (-1.0, 0.0), 2, cfg, (SITE["width_m"], SITE["height_m"]))
    b = F.plan_formation(objs["boxB"], (-1.0, 0.0), 3, cfg, (SITE["width_m"], SITE["height_m"]))
    assert a["feasible"] and b["feasible"]
    for fm in (a, b):
        c = fm["contact"]
        assert all(math.dist(p, q) >= 2 * 0.11 for i, p in enumerate(c) for q in c[i + 1:])    # 몸이 안 겹침
        rear_x = objs["boxA" if fm is a else "boxB"]["x"] + 0.15
        assert all(p[0] - F.ROBOT_L / 2 >= rear_x for p in c)                                    # 박스 뒤에 섬
        assert all(s[0] > p[0] for s, p in zip(fm["staging"], c))                                # 대기 자세가 더 뒤


def test_t9_old_failure_reproduced_and_rejected():
    """기존 실패: 16 cm 박스 뒤에 3대를 12 cm 간격으로 세움 → 몸이 겹치고 near_lock. 이제는 대형 불가로 거부."""
    old_slots = [(0.12 * (i - 1)) for i in range(3)]
    assert min(abs(a - b) for i, a in enumerate(old_slots) for b in old_slots[i + 1:]) < 2 * 0.11
    fm = F.plan_formation({"x": 1.7, "y": 1.5, "w": 0.16, "h": 0.16}, (-1.0, 0.0), 3, F.FormationCfg(), (2.44, 2.74))
    assert not fm["feasible"] and "뒤 면 폭" in fm["reasons"][0]
    # 벽에 붙은 박스: 뒤에 설 자리가 없음
    fm = F.plan_formation({"x": 2.20, "y": 1.5, "w": 0.30, "h": 0.42}, (-1.0, 0.0), 2, F.FormationCfg(), (2.44, 2.74))
    assert not fm["feasible"] and any("벽" in r for r in fm["reasons"])


def test_t8_full_process_offline():
    doc, _ = planned()
    eng = engine_from(doc)
    s = eng.run()
    assert s["status"] == "done", (s["end_state"], s["warnings"])
    assert sorted(s["zones_done"]) == ["goal-boxA", "goal-boxB", "goal-wood"]
    assert eng.hoppers_done == ["hopper-01"]
    for m in eng.w.materials.values():
        assert eng.w.zones[m.target_zone].contains(m.pos)
    assert eng.debris_result["in_disposal"] == 4 and eng.debris_result["stray"] == 0
    roles = [r for r in eng.log if r.get("to") == "P5-02b"]
    assert len(roles) == 3


def test_t9_idle_robots_park_after_earthwork():
    """12-02 시뮬 실패 재현 방지: 토공이 끝난 로봇이 토공 구역 위(미는 길)에 남아 다음 운반을 막음 → 대기 자리로 복귀."""
    doc, _ = planned()
    eng = engine_from(doc)
    eng.run()
    assert any("대기 자리로 복귀 (토공 끝)" in (r.get("event") or "") for r in eng.log)


def test_t9_stalled_transport_stops_group():
    """운반이 막혀 자재가 안 나아가면 같은 구간을 끝없이 반복하지 않고 그룹 정지 + 관리자 알림."""
    doc, _ = planned()
    eng = engine_from(doc)
    orig = eng.s_P5_05a

    def stuck_once():
        for rid in eng.laborers:
            eng.w.robots[rid].stuck = True       # 앞이 막혀 명령은 받지만 못 움직임
        return orig()
    eng.s_P5_05a = stuck_once
    s = eng.run()
    assert s["status"] == "waiting_operator" and s["end_state"] == "P5-05a"
    assert any("운반 정체" in w for w in s["warnings"])


def test_t2_gemini_error_nudged_within_15cm():
    """12-02 시뮬: 보조 모델(flash-lite) 좌표가 표시에서 10~14 cm 어긋나 박스 2개가 거부됨 → 15 cm 안에서만 조정, 기록."""
    doc, warns = planned([("wood", 0.33, 2.00), ("box", 1.22, 1.25), ("box", 1.15, 2.07)])   # 박스 B 가 배출 구역에 걸침
    acc = [c for c in doc["site_layout"]["plan"]["checks"] if c["accepted"]]
    assert sorted(c["object"] for c in acc) == ["boxA", "boxB", "wood"]
    for c in acc:
        if c.get("nudged_from"):
            assert math.dist(c["goal"], c["nudged_from"]) <= 0.15 + 1e-6
    assert any("cm 옮김" in w for w in warns)
    # 15 cm 로도 안 되는 후보는 그대로 거부 (호퍼 위)
    doc, _ = planned([("wood", 0.79, 0.60), ("box", 1.22, 1.25), ("box", 1.21, 1.96)])     # 자재가 호퍼 통로 한가운데
    assert any(not c["accepted"] and c["object"] == "wood" for c in doc["site_layout"]["plan"]["checks"])

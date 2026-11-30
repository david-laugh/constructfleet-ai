import pytest

from dashboard.maps import MapStore, to_message, validate


def doc(items, w=3.0, h=2.0):
    return {"name": "시험", "width_m": w, "height_m": h, "background": None, "items": items}


GOOD = [
    {"id": "work-1", "kind": "work", "name": "A", "shape": "rect", "x": 0.1, "y": 0.1, "w": 1.0, "h": 0.8},
    {"id": "target-1", "kind": "target", "name": "T", "shape": "polygon", "points": [[2, 0.2], [2.8, 0.2], [2.8, 1], [2.4, 1.2]]},
    {"id": "obs-1", "kind": "obstacle", "name": "기둥", "shape": "circle", "cx": 1.5, "cy": 1.5, "r": 0.1},
    {"id": "mat-1", "kind": "material", "name": "자재", "shape": "rect", "x": 0.2, "y": 1.5, "w": 0.2, "h": 0.2},
    {"id": "wall-1", "kind": "wall", "name": "벽", "shape": "polyline", "points": [[0, 2], [3, 2]], "thickness": 0.02},
    {"id": "bucket-1", "kind": "bucket", "name": "버켓", "shape": "pose", "x": 1.5, "y": 0.3, "heading_deg": 0, "width_m": 0.3},
] + [{"id": f"rs-{n}", "kind": "robot_start", "name": f"{n}호기", "shape": "pose", "x": 0.3 + 0.3 * n, "y": 1.0,
      "heading_deg": 90, "robot_id": f"mechdog-0{n}"} for n in range(1, 5)]


def test_versions_and_apply(tmp_path):
    st = MapStore(tmp_path)
    m = st.create("연습장")
    mid = m["map_id"]
    assert m["v"] == 1 and m["doc"]["items"] == []
    r = st.save(mid, doc(GOOD), note="첫 그림")
    assert r["v"] == 2 and r["check"]["ok"] and r["check"]["warnings"] == []
    st.save(mid, doc(GOOD[:1]))
    assert st.get(mid)["v"] == 3 and len(st.get(mid, 2)["doc"]["items"]) == len(GOOD)   # 예전 버전 그대로
    a = st.apply(mid, 2)
    assert a["check"]["ok"] and st.active() ["v"] == 2
    msg = to_message(mid, 2, a["doc"])
    assert len(msg["zones"]) == 2 and len(msg["robot_starts"]) == 4 and msg["bucket"]["width_m"] == 0.3 and len(msg["bucket"]["footprint"]) == 4
    assert len(msg["obstacles"][0]["polygon"]) == 24          # 원은 24각형으로도 줌


def test_validation_errors():
    bad = [dict(GOOD[0]), {**GOOD[0], "id": "work-2", "x": 0.5},                       # 겹치는 구역
           {"id": "out", "kind": "material", "name": "밖", "shape": "rect", "x": 2.9, "y": 0, "w": 0.3, "h": 0.1},
           {"id": "rs", "kind": "robot_start", "name": "1", "shape": "pose", "x": 1.5, "y": 1.5, "heading_deg": 0, "robot_id": "mechdog-01"},
           GOOD[2]]
    c = validate(doc(bad))
    assert not c["ok"]
    text = " ".join(c["errors"])
    assert "겹침" in text and "지도 밖" in text and "장애물" in text


def test_rejects_bad_items(tmp_path):
    st = MapStore(tmp_path)
    mid = st.create("x")["map_id"]
    with pytest.raises(ValueError):
        st.save(mid, doc([{"id": "w", "kind": "wall", "name": "", "shape": "rect", "x": 0, "y": 0, "w": 1, "h": 1}]))
    with pytest.raises(ValueError):
        st.save(mid, doc([GOOD[0], GOOD[0]]))                  # id 중복
    with pytest.raises(KeyError):
        st.get("../etc")


def test_hopper_and_storage(tmp_path):
    hop = {"id": "hopper-1", "kind": "hopper", "name": "호퍼", "shape": "pose", "x": 0.45, "y": 1.65, "heading_deg": 0, "width_m": 0.24}
    sto = {"id": "storage-1", "kind": "storage", "name": "보관함", "shape": "pose", "x": 2.2, "y": 0.25, "heading_deg": 90, "width_m": 0.4}
    st = MapStore(tmp_path)
    mid = st.create("호퍼")["map_id"]
    r = st.save(mid, doc(GOOD + [hop, sto]))
    assert r["check"]["ok"]
    msg = to_message(mid, r["v"], r["doc"])
    h, s = msg["hoppers"][0], msg["storages"][0]
    assert h["hopper_id"] == "hopper-1" and h["width_m"] == 0.24
    xs = sorted({p[0] for p in h["footprint"]}); ys = sorted({p[1] for p in h["footprint"]})
    assert xs == [0.35, 0.55] and ys == [1.43, 1.87]            # 상자 길이 0.2, 바깥 폭 0.24 + 0.1 × 2
    ys = sorted({p[1] for p in s["footprint"]}); xs = sorted({p[0] for p in s["footprint"]})
    assert ys == [0.1, 0.4] and xs == [2.0, 2.4]               # 깊이 0.75 × 0.4 = 0.3 (입구 방향), 폭 0.4
    # 장애물과 겹치거나 지도 밖이면 오류, 자세가 아니면 거부
    c = validate(doc(GOOD + [{**hop, "x": 1.5, "y": 1.5}, {**sto, "y": 0.05}]))
    assert "장애물" in " ".join(c["errors"]) and "지도 밖" in " ".join(c["errors"])
    with pytest.raises(ValueError):
        st.save(mid, doc([{**sto, "shape": "rect", "x": 0, "y": 0, "w": 1, "h": 1}]))


def test_drawing_concepts(tmp_path):
    """도면 컨셉 3개: 기본 작업 지점이 검사를 통과하고, 도면 필드(작업 계획)가 저장·메시지에 남는다."""
    import json
    from pathlib import Path
    root = Path(__file__).resolve().parent.parent / "dashboard" / "static" / "drawings"
    st = MapStore(tmp_path)
    for cid in ("pavilion", "warehouse", "datacenter"):
        spec = json.loads((root / f"{cid}.map.json").read_text(encoding="utf-8"))
        assert (root / f"{cid}.png").is_file()
        assert [h["task"] for h in spec["haul_plan"]] == ["버켓 운반", "협동 정리", "타설", "목재 운반"]
        m = st.create(spec["name"], 3.05, 2.73)
        got = st.save(m["map_id"], {"name": spec["name"], "width_m": 3.05, "height_m": 2.73, "background": None,
                                    "background_kind": "drawing", "concept": cid, "items": spec["items"],
                                    "haul_plan": spec["haul_plan"]})
        assert got["check"]["ok"], got["check"]
        assert not [w for w in got["check"]["warnings"] if "작업 계획" in w]      # 계획이 가리키는 지점이 모두 있음
        doc = st.get(m["map_id"])["doc"]
        assert doc["background_kind"] == "drawing" and doc["concept"] == cid and len(doc["haul_plan"]) == 4
        msg = to_message(m["map_id"], got["v"], doc)
        assert msg["concept"] == cid and msg["work_plan"][2]["material"] == "콘크리트"
        assert len(msg["hoppers"]) == 1 and len(msg["storages"]) == 1 and len(msg["robot_starts"]) == 4


def test_drawing_plan_rejects_bad(tmp_path):
    st = MapStore(tmp_path)
    m = st.create("x", 3.05, 2.73)
    with pytest.raises(ValueError):
        st.save(m["map_id"], {"name": "x", "width_m": 3.05, "height_m": 2.73, "items": [], "concept": "../evil"})
    with pytest.raises(ValueError):
        st.save(m["map_id"], {"name": "x", "width_m": 3.05, "height_m": 2.73, "items": [], "haul_plan": "nope"})

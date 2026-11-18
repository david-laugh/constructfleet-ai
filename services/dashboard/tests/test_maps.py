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

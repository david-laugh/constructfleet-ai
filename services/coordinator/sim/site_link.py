"""대시보드 ↔ 공정 엔진 연결 (2026-11-29): site/blueprint (지도·목적지) 와 site/order (음성·버튼 지시).

대시보드 (services/dashboard) 가 보내는 것:
    dogistics/site/blueprint  site-blueprint.v1, retained. '현재 지도로 적용' 때. 지도 편집 + Gemini 자재 배치 결과
        zones[]      {zone_id, kind: work|target, polygon, center, material_type?: wood|box}
        materials[]  {object_id, polygon, center}   (현장에 놓인 자재)
        storages[]   {storage_id, x_m, y_m, heading_deg, width_m}   (Stockpile Area = 호퍼 자재를 떨굴 곳)
        hoppers[]    {hopper_id, x_m, y_m, heading_deg, width_m}
        robot_starts[], obstacles[], walls[], width_m, height_m, blueprint_id = "<map_id>@v<n>"
    dogistics/site/order      site-order.v1. order = start | approve | pause | resume, source = voice | button, text
        start 에는 blueprint_id (어느 지도로 시작하는지), 일부 로봇만이면 robot_ids

공정 엔진 (process_flow.World) 에 넣는 방법 (apply_blueprint):
    target 구역 (material_type 있음) → World.zones (구역 id 그대로, 정사각형 반폭 = 다각형 외접 사각형의 큰 쪽 / 2)
    materials → World.materials. 각 target 구역에 가장 가까운 남은 자재를 짝짓는다
                크기 등급: 구역의 material_type wood → small (레이버러 1), box → medium (레이버러 2, 함께 옮기는 짐)
                짝이 없는 구역은 뺀다 (경고)
    work 구역 (첫 번째) → World.earthwork (토공 구역)
    storages → site["drops"] (목적지로만 들고 있음)
    hoppers → World.hoppers (2026-11-30: P7 호퍼 단계). 출발점·관찰 위치는 호퍼 기준 상대 위치 (process_flow.hopper_site)
    지도에 호퍼만 있고 옮길 자재·토공 구역이 없으면 World.mission = "hopper" (토공·자재 단계를 건너뜀)
    지도 크기 → process_flow.FIELD_M (정사각형 가정이라 가로·세로 중 큰 값)
"""
from __future__ import annotations

import json
import queue
import threading

T_BLUEPRINT = "dogistics/site/blueprint"
T_ORDER = "dogistics/site/order"
ORDERS = ("start", "approve", "pause", "resume")
SIZE_OF = {"wood": "small", "box": "medium"}


def _bbox(poly):
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    return min(xs), min(ys), max(xs), max(ys)


def apply_blueprint(world, bp: dict, pf) -> dict:
    """bp (site-blueprint.v1) 를 world 에 넣는다. 반환 {"notes", "warnings", "site"}."""
    notes, warns = [], []
    targets = [z for z in bp.get("zones", []) if z.get("kind") == "target"]
    works = [z for z in bp.get("zones", []) if z.get("kind") == "work"]
    mats = list(bp.get("materials", []))
    zones, materials = {}, {}
    free = {m["object_id"]: m for m in mats}
    lay = bp.get("site_layout") or None
    reg = {o["id"]: o for o in ((lay or {}).get("stockpile") or {}).get("objects", [])}
    for z in targets:
        cx, cy = z["center"]
        x0, y0, x1, y1 = _bbox(z["polygon"])
        r = float(bp.get("success_radius_m") or 0.0)
        zone = pf.Zone(z["zone_id"], cx, cy, half=max(max(x1 - x0, y1 - y0) / 2, r), radius=r)
        if not free:
            warns.append(f"구역 {z['zone_id']} ({z.get('name', '')}): 옮길 자재가 지도에 없음 — 공정에서 뺌")
            continue
        # 도면 입력 흐름: goal-<k> ↔ obj-<k> (12-02 v2 고정 배치) / mat-<k> (v1). 다른 종류끼리 최근접 매칭 안 함
        key = z["zone_id"][5:] if z["zone_id"].startswith("goal-") else None
        pair = next((p for p in (f"obj-{key}", f"mat-{key}") if key and p in free), None)
        if pair is None and reg:
            warns.append(f"구역 {z['zone_id']}: 짝 물체(obj-{key}) 없음 — 다른 물체로 대신하지 않음")
            continue
        mid = pair or min(free, key=lambda k: pf.dist(free[k]["center"], (cx, cy)))
        m = free.pop(mid)
        size = SIZE_OF.get(z.get("material_type") or "", "small")
        o = reg.get(mid[4:]) if mid.startswith("obj-") else None
        zones[zone.zid] = zone
        if o:
            size = {1: "small", 2: "medium", 3: "large"}.get(int(o["required_robots"]), size)
            materials[mid] = pf.Material(mid, m["center"][0], m["center"][1], size, zone.zid, w=float(o["w"]), h=float(o["h"]),
                                         name=o.get("name", mid), need=int(o["required_robots"]))
        else:
            materials[mid] = pf.Material(mid, m["center"][0], m["center"][1], size, zone.zid)
        notes.append(f"{m.get('name', mid)} → {z.get('name', zone.zid)} ({z.get('material_type') or '종류 없음'}, {size})")
        if r > 0:
            notes.append(f"  성공 판정: {z.get('name', zone.zid)} 중심 ({cx:.2f}, {cy:.2f}) 에서 반경 {r:.2f} m 안")
    for mid in free:
        warns.append(f"자재 {free[mid].get('name', mid)}: 가져다 둘 구역이 없음 (공정에서 안 옮김)")
    hoppers = [pf.hopper_site({"id": h["hopper_id"], "name": h.get("name"), "x": h["x_m"], "y": h["y_m"],
                               "heading_deg": h["heading_deg"], "width_m": h.get("width_m")},
                              field=(float(bp.get("width_m") or pf.FIELD_M), float(bp.get("height_m") or pf.FIELD_M)))
               for h in bp.get("hoppers", [])]
    hl = (lay or {}).get("hopper") or {}
    for h in hoppers:
        if hl.get("stand_pose") and h["id"] == hl.get("id"):
            sp = hl["stand_pose"]
            h["stand"] = (float(sp["x"]), float(sp["y"]))          # 전진 진입 → 공급기 위에서 일어섬 → 후진 퇴장
        if h["problems"]:
            warns.append(f"호퍼 {h.get('name') or h['id']}: {', '.join(h['problems'])}")
    world.hoppers = hoppers
    hopper_only = bool(hoppers) and not zones and not works
    if hopper_only:
        world.mission, world.zones, world.materials = "hopper", {}, {}
        notes.append(f"호퍼 임무: 지도에 옮길 자재·토공 구역 없음 → 호퍼 {len(hoppers)}개만")
    elif zones:
        world.zones, world.materials = zones, materials
    elif bp.get("success_radius_m") is not None:
        world.zones, world.materials = {}, {}      # 도면 입력 직후 (목적지는 '작업 시작' 때 Gemini 가 정함)
        notes.append("도면 지도: 자재 목적지는 아직 없음 ('작업 시작' 때 정함)")
    else:
        warns.append("옮길 자재·구역 짝이 하나도 없음 — 시뮬레이터 기본 구역 유지")
    if hopper_only:
        pass
    elif works:
        z = works[0]
        x0, y0, x1, y1 = _bbox(z["polygon"])
        world.earthwork = pf.Zone("earthwork", (x0 + x1) / 2, (y0 + y1) / 2, half=max(x1 - x0, y1 - y0) / 2)
        notes.append(f"토공 구역 = {z.get('name', z['zone_id'])}")
    else:
        warns.append("작업구역(토공)이 지도에 없음 — 시뮬레이터 기본 토공 구역 유지")
    W, H = float(bp.get("width_m") or pf.FIELD_M), float(bp.get("height_m") or pf.FIELD_M)
    pf.FIELD_M = max(W, H)
    world.layout = lay
    order = ((lay or {}).get("plan") or {}).get("order") or []
    world.zone_order = [f"goal-{k}" for k in order]
    if lay:
        notes.append(f"고정 배치 {lay.get('version')} (임시값 포함): 거치대 슬롯 {len((lay.get('blade_station') or {}).get('slots', []))}, "
                     f"운반 순서 {order}")
    site = {"blueprint_id": bp.get("blueprint_id"), "width_m": W, "height_m": H,
            "drops": [{"id": s["storage_id"], "name": s.get("name"), "x": s["x_m"], "y": s["y_m"],
                       "heading_deg": s["heading_deg"]} for s in bp.get("storages", [])],
            "hoppers": [{"id": h["id"], "name": h.get("name"), "x": h["x"], "y": h["y"],
                         "heading_deg": h["heading_deg"], "width_m": h.get("width_m"),
                         "staging": [round(v, 3) for v in h["staging"]],
                         "spotter": None if h["spotter"] is None else [round(v, 3) for v in h["spotter"]],
                         "problems": h["problems"]} for h in hoppers],
            "mission": world.mission,
            "targets": [{"id": z.zid, "x": z.cx, "y": z.cy, "material": m.mid, "size": m.size}
                        for z, m in ((zones[m.target_zone], m) for m in materials.values())]}
    notes.append(f"목적지: 자재 구역 {len(zones)}, 투하 구역 {len(site['drops'])}, 호퍼 {len(site['hoppers'])}")
    return {"notes": notes, "warnings": warns, "site": site}


class SiteInbox:
    """MQTT 콜백 스레드에서 넣고 공정 엔진 스레드에서 꺼낸다. blueprint 는 최신 하나, order 는 차례대로."""

    def __init__(self):
        self.lock = threading.Lock()
        self.blueprint: dict | None = None
        self.orders: queue.Queue = queue.Queue()

    def on_message(self, topic: str, payload: bytes) -> bool:
        if topic not in (T_BLUEPRINT, T_ORDER):
            return False
        try:
            d = json.loads(payload)
        except ValueError:
            return True
        if topic == T_BLUEPRINT and d.get("schema_version") == "site-blueprint.v1":
            with self.lock:
                self.blueprint = d
        elif topic == T_ORDER and d.get("order") in ORDERS:
            self.orders.put(d)
        return True

    def latest_blueprint(self) -> dict | None:
        with self.lock:
            return self.blueprint

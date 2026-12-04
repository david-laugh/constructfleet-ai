"""현장 지도 관리 — 여러 지도 + 버전, 형식 검사, 팀에 보낼 도면 메시지(site-blueprint.v1).

저장 구조 (services/dashboard/data/maps, git 제외):
    <map_id>/meta.json            {"map_id", "name", "created", "updated", "versions": [{"v", "saved_at", "note", "items"}]}
    <map_id>/v001.json ...        지도 문서 (아래 형식). 저장할 때마다 새 버전, 예전 버전은 지우지 않음
    <map_id>/bg-<sha8>.png        배경 PNG (선택). 버전 문서가 파일 이름으로 가리킴
    active.json                   {"map_id", "v", "applied_at"} — 팀에 보낸 "현재 지도"

지도 문서: {"name", "width_m", "height_m", "background": "bg-....png" | null, "items": [...]}
    (선택) 도면 지도: "background_kind": "drawing" (배경 = 도면, 테두리 = 현장 경계), "concept": "pavilion" 등,
           "haul_plan": [{"task", "material", "from", "to", "to_items": [항목 id], "note"}] — 작업 계획 (임의 기본값, 바꿀 수 있음)
좌표는 m, 원점은 지도 왼쪽 아래, x 오른쪽·y 위쪽 (RobotPose 와 같은 방향). 방향(heading_deg)은 +x 기준 반시계.
item 공통: {"id", "kind", "name", "shape", ...}
    kind  : work(작업구역) material(자재) obstacle(장애물) target(목표 시공 구역, material_type wood|box 가 있으면 그 자재를 가져다 둘 자리) wall(벽·경계선) bucket(블레이드: I 자 날, heading = 미는 방향) robot_start(로봇 출발)
            hopper(호퍼 적재소: 양옆 상자 + 병, heading = 로봇이 지나가는 방향, width_m = 상자 안쪽 간격)
            storage(Stockpile Area: ㄷ 자, 실어 온 재료를 붓는 곳, heading = 터진 쪽(입구), width_m = 입구 폭, 깊이 0.75W)
    shape : rect {x,y,w,h} | polygon {points:[[x,y],...]} | circle {cx,cy,r} | polyline {points, thickness}
            | pose {x,y,heading_deg} (+ bucket·hopper·storage 는 width_m(폭, 방향과 수직), robot_start 는 robot_id)
"""
from __future__ import annotations

import base64
import hashlib
import json
import math
import re
import time
from datetime import datetime, timezone
from pathlib import Path

KINDS = {"work": "작업구역", "material": "자재", "obstacle": "장애물", "target": "목표 시공 구역",
         "wall": "벽·경계선", "bucket": "블레이드", "robot_start": "로봇 출발", "hopper": "호퍼", "storage": "Stockpile Area",
         "spotter": "스포터 (고정)"}
POSE_KINDS = ("bucket", "robot_start", "hopper", "storage", "spotter")
POSE_WIDTH = {"bucket": 0.3, "hopper": 0.24, "storage": 0.4}   # width_m 기본값
AREA_KINDS = ("work", "material", "obstacle", "target")
SHAPES = {"rect", "polygon", "circle", "polyline", "pose"}
MATERIAL_TYPES = ("wood", "box")   # target 에 가져다 둘 자재: 나무 자재 · 나무 자재 박스
ID_RE = re.compile(r"^[a-z0-9][a-z0-9-]{0,39}$")


def now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


# ------------------------------------------------------------------ 도형
def _f(v) -> float:
    x = float(v)
    if not math.isfinite(x):
        raise ValueError("숫자가 아님")
    return round(x, 3)


def clean_item(i: dict) -> dict:
    """브라우저에서 온 항목을 검사·정리한다. 형식이 틀리면 ValueError."""
    kind, shape = i.get("kind"), i.get("shape")
    if kind not in KINDS or shape not in SHAPES:
        raise ValueError(f"알 수 없는 종류/모양: {kind}/{shape}")
    out = {"id": str(i.get("id", ""))[:40], "kind": kind, "name": str(i.get("name") or KINDS[kind])[:40], "shape": shape}
    if shape == "rect":
        out.update({k: _f(i[k]) for k in ("x", "y", "w", "h")})
        if out["w"] <= 0 or out["h"] <= 0:
            raise ValueError("크기가 0")
    elif shape == "circle":
        out.update(cx=_f(i["cx"]), cy=_f(i["cy"]), r=_f(i["r"]))
        if out["r"] <= 0:
            raise ValueError("반지름이 0")
    elif shape in ("polygon", "polyline"):
        pts = [[_f(p[0]), _f(p[1])] for p in i["points"]][:200]
        if len(pts) < (3 if shape == "polygon" else 2):
            raise ValueError("점이 모자람")
        out["points"] = pts
        if shape == "polyline":
            out["thickness"] = _f(i.get("thickness", 0.02))
    else:  # pose
        out.update(x=_f(i["x"]), y=_f(i["y"]), heading_deg=_f(i.get("heading_deg", 0)))
        if kind in POSE_WIDTH:
            out["width_m"] = _f(i.get("width_m", POSE_WIDTH[kind]))
            if out["width_m"] <= 0:
                raise ValueError("폭이 0")
        if kind in ("robot_start", "spotter"):
            out["robot_id"] = str(i.get("robot_id") or "")[:20]
        if kind == "spotter":   # 12-03: 움직이지 않는 관찰 로봇 자리 (지도에 고정 장애물로 들어감)
            out["keepout_r_m"] = _f(i.get("keepout_r_m", 0.2))
    if kind == "target" and i.get("material_type") in MATERIAL_TYPES:   # 이 자리에 가져다 둘 자재 (planner.py)
        out["material_type"] = i["material_type"]
    if (kind in ("wall",) and shape != "polyline") or (kind in POSE_KINDS and shape != "pose") \
            or (kind in AREA_KINDS and shape not in ("rect", "polygon", "circle")):
        raise ValueError(f"{KINDS[kind]} 에 쓸 수 없는 모양: {shape}")
    return out


PLAN_KEYS = ("task", "material", "from", "to", "note")
CONCEPT_RE = re.compile(r"^[a-z0-9-]{1,20}$")


def clean_plan(plan) -> list[dict]:
    """작업 계획 (도면 지도). 글자만 정리한다. 형식이 틀리면 ValueError."""
    if not isinstance(plan, list):
        raise ValueError("haul_plan 은 목록")
    out = []
    for h in plan[:20]:
        if not isinstance(h, dict):
            raise ValueError("haul_plan 항목 형식")
        d = {k: str(h.get(k) or "")[:60] for k in PLAN_KEYS}
        d["to_items"] = [str(x)[:40] for x in (h.get("to_items") or [])][:20]
        out.append(d)
    return out


def doc_extras(doc: dict) -> dict:
    """도면 지도용 선택 필드 (background_kind, concept, haul_plan)."""
    ex = {}
    if doc.get("background_kind") == "drawing":
        ex["background_kind"] = "drawing"
    if doc.get("concept"):
        c = str(doc["concept"])
        if not CONCEPT_RE.match(c):
            raise ValueError("concept 형식")
        ex["concept"] = c
    if doc.get("haul_plan"):
        ex["haul_plan"] = clean_plan(doc["haul_plan"])
    # 12-02 도면 입력 흐름: 목적지 성공 반경 [m] (자재 중심이 목적지 중심에서 이 거리 안이면 성공) + Gemini 근거
    if doc.get("success_radius_m") is not None:
        r = _f(doc["success_radius_m"])
        if not 0.05 <= r <= 2.0:
            raise ValueError("success_radius_m 범위 0.05~2.0")
        ex["success_radius_m"] = r
    if doc.get("site_layout"):   # 12-02 v2: 시연맵 고정 배치 + 확정 계획 (site.json 기반, JSON 그대로 · 64 KB 제한)
        lay = doc["site_layout"]
        if not isinstance(lay, dict) or len(json.dumps(lay, ensure_ascii=False)) > 65536:
            raise ValueError("site_layout 형식")
        ex["site_layout"] = lay
    if doc.get("site_plan"):
        sp = doc["site_plan"]
        ex["site_plan"] = {"summary": str(sp.get("summary", ""))[:400], "model": str(sp.get("model", ""))[:60],
                           "notes": [{"id": str(n.get("id", ""))[:40], "name": str(n.get("name", ""))[:40],
                                      "reason": str(n.get("reason", ""))[:160]} for n in (sp.get("notes") or [])[:10]],
                           "warnings": [str(w)[:160] for w in (sp.get("warnings") or [])[:20]]}
    return ex


def polygon_of(i: dict, n: int = 24) -> list[list[float]] | None:
    """면적이 있는 항목의 외곽선 (원은 n각형). 벽·자세는 None."""
    s = i["shape"]
    if s == "rect":
        x, y, w, h = i["x"], i["y"], i["w"], i["h"]
        return [[x, y], [x + w, y], [x + w, y + h], [x, y + h]]
    if s == "circle":
        return [[i["cx"] + i["r"] * math.cos(2 * math.pi * k / n), i["cy"] + i["r"] * math.sin(2 * math.pi * k / n)] for k in range(n)]
    if s == "polygon":
        return i["points"]
    return None


def pose_corners(i: dict) -> list[list[float]]:
    """방향이 있는 항목의 바닥 네 모서리 (브라우저 MapCore.poseCorners 와 같은 식). 폭은 heading 과 수직.
    bucket(블레이드): 날 두께 0.06 m · storage: 깊이 0.75W · hopper: 상자 길이 0.2 m, 바깥 폭 W + 상자 두께 0.1 m × 2."""
    a = math.radians(i["heading_deg"])
    ux, uy, vx, vy = math.cos(a), math.sin(a), -math.sin(a), math.cos(a)
    W = i["width_m"]
    if i["kind"] == "hopper":
        d, w = 0.1, W / 2 + 0.1
    elif i["kind"] == "bucket":
        d, w = 0.03, W / 2
    else:
        d, w = W * 0.375, W / 2
    return [[i["x"] + su * d * ux + sv * w * vx, i["y"] + su * d * uy + sv * w * vy] for su, sv in ((-1, -1), (1, -1), (1, 1), (-1, 1))]


def points_of(i: dict) -> list[list[float]]:
    """범위 검사에 쓰는 대표 점들."""
    if i["shape"] == "pose":
        if i["kind"] in POSE_WIDTH:   # 블레이드·호퍼·Stockpile Area 는 바닥 네 모서리
            return pose_corners(i)
        return [[i["x"], i["y"]]]
    if i["shape"] == "polyline":
        return i["points"]
    return polygon_of(i)


def centroid(poly: list[list[float]]) -> list[float]:
    return [round(sum(p[0] for p in poly) / len(poly), 3), round(sum(p[1] for p in poly) / len(poly), 3)]


def _seg_cross(a, b, c, d) -> bool:
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    return (o1 * o2 < 0) and (o3 * o4 < 0)


def point_in(pt, poly) -> bool:
    x, y, inside = pt[0], pt[1], False
    for k in range(len(poly)):
        (x1, y1), (x2, y2) = poly[k], poly[k - 1]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


def overlap(p: list, q: list) -> bool:
    """두 다각형이 면적으로 겹치는지 (변이 닿기만 하는 것은 겹침 아님)."""
    for a in range(len(p)):
        for b in range(len(q)):
            if _seg_cross(p[a - 1], p[a], q[b - 1], q[b]):
                return True
    return point_in(centroid(p), q) or point_in(centroid(q), p)


# ------------------------------------------------------------------ 검사 (공정 엔진 P0-02a 와 같은 기준)
def validate(doc: dict) -> dict:
    errors, warnings = [], []
    W, H = doc["width_m"], doc["height_m"]
    items = doc["items"]
    name = lambda i: f"{i['name']}({KINDS[i['kind']]})"  # noqa: E731
    for i in items:
        if any(not (-1e-6 <= x <= W + 1e-6 and -1e-6 <= y <= H + 1e-6) for x, y in points_of(i)):
            errors.append(f"{name(i)} 이(가) 지도 밖으로 나감")
    zones = [(i, polygon_of(i)) for i in items if i["kind"] in ("work", "target")]
    for a in range(len(zones)):
        for b in range(a + 1, len(zones)):
            kinds = {zones[a][0]["kind"], zones[b][0]["kind"]}
            if kinds == {"work", "target"} and doc.get("site_layout"):
                continue    # 고정 배치 도면: 목적지는 정리 끝난 토공 구역 위에 둠 (토공 → 자재 순서)
            if overlap(zones[a][1], zones[b][1]):
                errors.append(f"{name(zones[a][0])} 와 {name(zones[b][0])} 가 겹침")
    obstacles = [(i, polygon_of(i)) for i in items if i["kind"] == "obstacle"]
    for i in items:
        if i["kind"] in ("robot_start", "material"):
            pts = [[i["x"], i["y"]]] if i["shape"] == "pose" else [centroid(polygon_of(i))]
            for o, poly in obstacles:
                if point_in(pts[0], poly):
                    errors.append(f"{name(i)} 이(가) 장애물 {o['name']} 안에 있음")
    for i in items:
        if i["kind"] in ("hopper", "storage"):
            for o, poly in obstacles:
                if i["kind"] == "hopper" and str(o["id"]).startswith("hopper-box"):
                    continue    # 호퍼 자신의 옆 상자 (고정 배치 도면이 정적 장애물로 넣음)
                if overlap(pose_corners(i), poly):
                    errors.append(f"{name(i)} 이(가) 장애물 {o['name']} 와 겹침")
    starts = [i for i in items if i["kind"] == "robot_start"]
    ids = [s.get("robot_id") for s in starts]
    if len(set(ids)) != len(ids):
        errors.append("같은 로봇의 출발 위치가 두 개 이상")
    if not any(i["kind"] == "target" for i in items):
        warnings.append("목표 시공 구역이 없음")
    if not any(i["kind"] == "work" for i in items):
        warnings.append("작업구역이 없음")
    if not any(i["kind"] == "bucket" for i in items):
        warnings.append("블레이드 위치가 없음 (P1 에서 씀)")
    if len(starts) < 4:
        warnings.append(f"로봇 출발 위치 {len(starts)}/4 대")
    ids = {i["id"] for i in items}
    for h in doc.get("haul_plan") or []:
        miss = [x for x in h.get("to_items", []) if x not in ids]
        if miss:
            warnings.append(f"작업 계획 '{h.get('task')}' 의 지점 {', '.join(miss)} 이(가) 지도에 없음")
    return {"ok": not errors, "errors": errors, "warnings": warnings}


# ------------------------------------------------------------------ 팀에 보내는 메시지
def to_message(map_id: str, v: int, doc: dict) -> dict:
    """공정 엔진(Part D)·경로(Part B)용 기준 지도. 모든 면적 항목은 polygon 으로도 준다 (원은 24각형)."""
    def area(i):
        poly = [[round(x, 3), round(y, 3)] for x, y in polygon_of(i)]
        d = {"name": i["name"], "shape": i["shape"], "polygon": poly, "center": centroid(poly)}
        if i["shape"] == "circle":
            d["radius_m"] = i["r"]
        return d
    out = {"schema_version": "site-blueprint.v1", "blueprint_id": f"{map_id}@v{v}", "map_id": map_id, "version": v,
           "name": doc["name"], "timestamp": now_iso(), "frame": "origin bottom-left, x right, y up, metres, heading ccw from +x",
           "width_m": doc["width_m"], "height_m": doc["height_m"],
           "zones": [], "materials": [], "obstacles": [], "walls": [], "bucket": None, "robot_starts": [],
           "hoppers": [], "storages": [], "spotters": []}
    for i in doc["items"]:
        k = i["kind"]
        if k in ("work", "target"):
            z = {"zone_id": i["id"], "kind": k, **area(i)}
            if i.get("material_type"):
                z["material_type"] = i["material_type"]
            out["zones"].append(z)
        elif k == "material":
            out["materials"].append({"object_id": i["id"], **area(i)})
        elif k == "obstacle":
            out["obstacles"].append({"obstacle_id": i["id"], **area(i)})
        elif k == "wall":
            out["walls"].append({"wall_id": i["id"], "name": i["name"], "points": i["points"], "thickness_m": i["thickness"]})
        elif k == "bucket":
            out["bucket"] = {"x_m": i["x"], "y_m": i["y"], "heading_deg": i["heading_deg"], "width_m": i["width_m"],
                             "footprint": [[round(x, 3), round(y, 3)] for x, y in pose_corners(i)]}
        elif k in ("hopper", "storage"):
            out[k + "s"].append({f"{k}_id": i["id"], "name": i["name"], "x_m": i["x"], "y_m": i["y"],
                                 "heading_deg": i["heading_deg"], "width_m": i["width_m"],
                                 "footprint": [[round(x, 3), round(y, 3)] for x, y in pose_corners(i)]})
        elif k == "spotter":              # 고정 스포터: 자리 + 그 둘레를 장애물로 (다른 로봇 경로가 피함)
            r = float(i.get("keepout_r_m", 0.2))
            out["spotters"].append({"robot_id": i.get("robot_id"), "name": i["name"], "x_m": i["x"], "y_m": i["y"],
                                    "heading_deg": i["heading_deg"], "keepout_r_m": r, "stationary": True})
            sq = [[round(i["x"] + sx * r, 3), round(i["y"] + sy * r, 3)] for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            out["obstacles"].append({"obstacle_id": i["id"], "name": i["name"], "shape": "polygon", "polygon": sq,
                                     "center": [i["x"], i["y"]]})
        elif k == "robot_start":
            out["robot_starts"].append({"robot_id": i["robot_id"], "x_m": i["x"], "y_m": i["y"],
                                        "heading_rad": round(math.radians(i["heading_deg"]), 4)})
    if doc.get("haul_plan"):              # 도면 지도의 작업 계획 (추가 필드, 기존 필드는 그대로)
        out["concept"] = doc.get("concept")
        out["work_plan"] = doc["haul_plan"]
    if doc.get("site_layout"):            # 공정 엔진(대형·거치대·배출 구역·호퍼 절차)·가상 로봇(대기 자리)이 읽음
        out["site_layout"] = doc["site_layout"]
    if doc.get("success_radius_m") is not None:   # 도면 입력 흐름: 목적지 원 반경 (공정 엔진이 도착 판정에 씀)
        out["success_radius_m"] = doc["success_radius_m"]
    return out


# ------------------------------------------------------------------ 저장소
class MapStore:
    def __init__(self, root: Path):
        self.root = root

    def _dir(self, map_id: str) -> Path:
        if not ID_RE.match(map_id or ""):
            raise KeyError(map_id)
        return self.root / map_id

    def _meta(self, map_id: str) -> dict:
        p = self._dir(map_id) / "meta.json"
        if not p.is_file():
            raise KeyError(map_id)
        return json.loads(p.read_text(encoding="utf-8"))

    def _write(self, p: Path, data) -> None:
        p.parent.mkdir(parents=True, exist_ok=True)
        tmp = p.with_suffix(".tmp")
        tmp.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
        tmp.replace(p)

    def active(self) -> dict | None:
        p = self.root / "active.json"
        return json.loads(p.read_text(encoding="utf-8")) if p.is_file() else None

    def list(self) -> list[dict]:
        out, act = [], self.active() or {}
        if self.root.is_dir():
            for d in sorted(self.root.iterdir()):
                if (d / "meta.json").is_file():
                    m = json.loads((d / "meta.json").read_text(encoding="utf-8"))
                    out.append({"map_id": m["map_id"], "name": m["name"], "updated": m["updated"],
                                "latest": m["versions"][-1]["v"] if m["versions"] else 0, "versions": m["versions"],
                                "active_v": act.get("v") if act.get("map_id") == m["map_id"] else None})
        return sorted(out, key=lambda m: m["updated"], reverse=True)

    def create(self, name: str, width_m: float = 3.0, height_m: float = 2.0) -> dict:
        base = re.sub(r"[^a-z0-9]+", "-", name.lower()).strip("-")[:20]
        base = base if len(base) >= 3 else "map"   # 한글 이름은 id 에 못 쓰므로 map-<시각>
        map_id = f"{base}-{time.strftime('%m%d%H%M%S')}"
        meta = {"map_id": map_id, "name": name[:40] or "새 지도", "created": now_iso(), "updated": now_iso(), "versions": []}
        self._write(self._dir(map_id) / "meta.json", meta)
        self.save(map_id, {"name": meta["name"], "width_m": width_m, "height_m": height_m, "background": None, "items": []},
                  note="새로 만듦")
        return self.get(map_id)

    def get(self, map_id: str, v: int | None = None) -> dict:
        meta = self._meta(map_id)
        v = v or (meta["versions"][-1]["v"] if meta["versions"] else 0)
        p = self._dir(map_id) / f"v{v:03d}.json"
        if not p.is_file():
            raise KeyError(f"{map_id} v{v}")
        return {"map_id": map_id, "v": v, "doc": json.loads(p.read_text(encoding="utf-8")), "meta": meta}

    def save(self, map_id: str, doc: dict, image: str | None = None, note: str = "") -> dict:
        meta = self._meta(map_id)
        W, H = _f(doc["width_m"]), _f(doc["height_m"])
        if not (0.2 <= W <= 20 and 0.2 <= H <= 20):
            raise ValueError("지도 크기는 0.2–20 m")
        items, seen = [], set()
        for raw in doc.get("items", [])[:500]:
            it = clean_item(raw)
            if not it["id"] or it["id"] in seen:
                raise ValueError(f"항목 id 중복/없음: {it['id']}")
            seen.add(it["id"])
            items.append(it)
        bg = doc.get("background")
        if image:  # data:image/png;base64,...
            head, _, b64 = image.partition(",")
            if "image/png" not in head:
                raise ValueError("배경은 PNG 만 됩니다")
            raw = base64.b64decode(b64)
            bg = f"bg-{hashlib.sha256(raw).hexdigest()[:8]}.png"
            (self._dir(map_id) / bg).write_bytes(raw)
        if bg and not (self._dir(map_id) / str(bg)).is_file():
            bg = None
        name = str(doc.get("name") or meta["name"])[:40]
        clean = {"name": name, "width_m": W, "height_m": H, "background": bg, "items": items, **doc_extras(doc)}
        v = (meta["versions"][-1]["v"] if meta["versions"] else 0) + 1
        self._write(self._dir(map_id) / f"v{v:03d}.json", clean)
        meta["versions"].append({"v": v, "saved_at": now_iso(), "note": str(note)[:80], "items": len(items)})
        meta["name"], meta["updated"] = name, now_iso()
        self._write(self._dir(map_id) / "meta.json", meta)
        return {"map_id": map_id, "v": v, "doc": clean, "check": validate(clean)}

    def rename(self, map_id: str, name: str) -> None:
        meta = self._meta(map_id)
        meta["name"], meta["updated"] = name[:40] or meta["name"], now_iso()
        self._write(self._dir(map_id) / "meta.json", meta)

    def apply(self, map_id: str, v: int) -> dict:
        got = self.get(map_id, v)
        check = validate(got["doc"])
        if check["ok"]:
            self._write(self.root / "active.json", {"map_id": map_id, "v": got["v"], "applied_at": now_iso()})
        return {**got, "check": check}

    def background(self, map_id: str, name: str) -> Path:
        p = self._dir(map_id) / name
        if not re.match(r"^bg-[0-9a-f]{8}\.png$", name) or not p.is_file():
            raise KeyError(name)
        return p

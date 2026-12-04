"""도면 입력 흐름 (2026-12-02 v2): '지도 입력' → 도면 지도 → '작업 시작' 때 Gemini 가 목적지 후보 → 기하 검사로 확정.

    고정 배치 (site.json, status=provisional 은 실측 전 임시값):
        토공 구역 · 공 배출 구역 · 블레이드 거치대(슬롯 4) · 로봇 대기 자리 · 호퍼(0번 마커 앞, 전진 진입·후진 퇴장)
        · 자재/박스 시작 위치 (자재 1대, 박스 A 2대, 박스 B 3대 — 시나리오 설정값)
    1. 지도 입력   도면 이미지 + 고정 배치로 지도 문서를 만든다. 지도의 site_layout 이 공정 엔진·경로 계획·가상 로봇에 감.
                  호퍼 옆 상자는 정적 장애물 (경로 계획·초음파). 로봇 출발 위치는 없다 (스스로 위치 추정).
    2. 작업 시작   Gemini (planner.GeminiPlanner) 는 '후보' 만 낸다 (wood = 자재, box = 박스). 여기서 결정론적으로 확정:
                  종류별 짝 (자재 ↔ wood 후보, 박스 A/B ↔ box 후보 — 다른 종류끼리 최근접 매칭 안 함)
                  금지 구역(호퍼·통로·거치대·대기·배출·시작 구역)·벽 여유·목적지끼리 간격
                  협동 운반 대형 (formation.plan_formation: 박스 뒤 면 폭·대기/접촉 자세·벽·장애물)
                  미는 길 (먼저 옮긴 물체의 목적지·아직 안 옮긴 물체와 겹침 없음 → 되는 순서를 고름)
                  불가능한 후보는 쓰지 않고 이유를 남긴다 (site_layout.plan.checks).
                  목적지 반경 success_radius_m (0.30) = 위치 도착 판정 (정밀 작업 성공 판정은 공정 엔진의 확인 단계).
"""
from __future__ import annotations

import itertools
import json
import math
from pathlib import Path

from dashboard import formation as F

SITE_FILE = Path(__file__).resolve().parent / "site.json"
MARGIN_M = 0.15   # 목적지 중심과 금지 구역 사이 최소 거리
WALL_M = 0.30     # 목적지 중심과 현장 벽 사이 최소 거리


def load_site(path: Path | None = None) -> dict:
    return json.loads((path or SITE_FILE).read_text(encoding="utf-8"))


def _rect_dist(px: float, py: float, r: dict) -> float:
    dx = max(r["x"] - px, 0.0, px - (r["x"] + r["w"]))
    dy = max(r["y"] - py, 0.0, py - (r["y"] + r["h"]))
    return math.hypot(dx, dy)


def hopper_boxes(site: dict) -> list[dict]:
    """호퍼 옆 상자 2개 (정적 장애물): 입구 가운데 x 양옆, side_box_y 범위."""
    h = site["hopper"]
    g, bw = h["inner_gap_m"] / 2, h["side_box_w_m"]
    y0, y1 = h["side_box_y"]
    return [{"name": "호퍼 옆 상자 (왼)", "x": h["x"] - g - bw, "y": y0, "w": bw, "h": y1 - y0},
            {"name": "호퍼 옆 상자 (오)", "x": h["x"] + g, "y": y0, "w": bw, "h": y1 - y0}]


def blade_area(site: dict) -> dict:
    bs = site["blade_station"]
    half = bs.get("blade_w_m", 0.38) / 2
    xs = [s["x"] for s in bs["slots"]]
    ys = [s["y"] for s in bs["slots"]]
    return {"name": bs.get("name", "블레이드 거치대"), "x": min(xs) - half, "y": min(ys) - 0.05,
            "w": max(xs) - min(xs) + 2 * half, "h": max(ys) - min(ys) + 0.10}


def forbidden(site: dict) -> list[dict]:
    """목적지를 둘 수 없는 곳 (토공 구역은 정리 뒤 목적지로 쓰므로 넣지 않음)."""
    h = site["hopper"]
    out = [dict(h["corridor"], name="호퍼 진입 통로")] + hopper_boxes(site) + [blade_area(site)]
    for key, default in (("parking", "로봇 대기 구역"), ("debris_disposal", "공 배출 구역"), ("stockpile", "자재·박스 시작 구역")):
        r = site[key]
        out.append({"name": r.get("name", default), "x": r["x"], "y": r["y"], "w": r["w"], "h": r["h"]})
    for rs in site.get("robot_spots", []):   # 로봇 시작 자리 (목적지로 쓰지 않음)
        out.append({"name": f"{rs['robot_id']} 시작 자리", "x": rs["x"] - 0.15, "y": rs["y"] - 0.15, "w": 0.3, "h": 0.3})
    sp = site.get("spotter")
    if sp:
        r = sp.get("keepout_r_m", 0.2)
        out.append({"name": sp.get("name", "스포터"), "x": sp["x"] - r, "y": sp["y"] - r, "w": 2 * r, "h": 2 * r})
    return out


def objects(site: dict) -> list[dict]:
    """옮길 물체. site.demo_objects 가 있으면 그 목록만 (12-03 시연: 자재 + 박스 1개), 없으면 demo_only 가 아닌 것."""
    allo = site["stockpile"]["objects"]
    want = site.get("demo_objects")
    sel = [o for o in allo if o["id"] in want] if want else [o for o in allo if not o.get("demo_only")]
    return sorted(sel, key=lambda o: o.get("order", 0))


def gemini_hint(site: dict) -> str:
    W, H = site["width_m"], site["height_m"]
    lines = ["이 현장의 목적지 후보만 표시하라 (wood = 자재 1개, box = 박스 2개). 최종 목적지는 시스템이 다시 검사한다.",
             f"다음 구역 안이나 경계 {MARGIN_M * 100:.0f} cm 안에는 목적지를 두지 마라 (u, v 는 도면 비율 좌표, 왼쪽 위 0,0):"]
    for r in forbidden(site):
        u0, u1 = r["x"] / W, (r["x"] + r["w"]) / W
        v0, v1 = 1 - (r["y"] + r["h"]) / H, 1 - r["y"] / H
        lines.append(f"- {r['name']}: u {max(u0, 0):.2f}~{min(u1, 1):.2f}, v {max(v0, 0):.2f}~{min(v1, 1):.2f}")
    e = site["earthwork"]
    lines.append(f"토공 구역(u {e['x'] / W:.2f}~{(e['x'] + e['w']) / W:.2f}, v {1 - (e['y'] + e['h']) / H:.2f}~{1 - e['y'] / H:.2f})"
                 " 은 정리 뒤 자재를 놓는 곳이라 목적지로 쓸 수 있다.")
    lines.append(f"현장 벽(도면 테두리)에서 {WALL_M:.2f} m 이상, 목적지끼리 {2 * site['success_radius_m'] + 0.05:.2f} m 이상 "
                 f"떨어뜨려라. wood 최대 {sum(o['kind'] == 'material' for o in objects(site))}개, "
                 f"box 최대 {sum(o['kind'] == 'box' for o in objects(site))}개. drop 은 만들지 마라.")
    return "\n".join(lines)


def drawing_doc(site: dict, name: str) -> dict:
    """지도 입력 직후의 지도 문서: 토공 구역(work) · 호퍼(hopper) · 호퍼 옆 상자(obstacle) + site_layout."""
    e, h = site["earthwork"], site["hopper"]
    items = [{"id": "earthwork", "kind": "work", "name": e.get("name", "토공 구역"), "shape": "rect",
              "x": e["x"], "y": e["y"], "w": e["w"], "h": e["h"]},
             {"id": h["id"], "kind": "hopper", "name": h.get("name", "호퍼"), "shape": "pose",
              "x": h["x"], "y": h["y"], "heading_deg": h["heading_deg"], "width_m": h["inner_gap_m"]}]
    sp = site.get("spotter")
    if sp:   # 12-03: 고정 스포터 (3호기) 자리 — 지도 입력 때 같이 놓임
        items.append({"id": "spotter-fixed", "kind": "spotter", "name": sp.get("name", "스포터"), "shape": "pose",
                      "x": sp["x"], "y": sp["y"], "heading_deg": sp["heading_deg"], "robot_id": sp.get("robot_id", ""),
                      "keepout_r_m": sp.get("keepout_r_m", 0.2)})
    for rs in site.get("robot_spots", []):   # 12-03: 1·2·4호기 시작 자리 (마커가 보이는 곳 → 스스로 위치 추정)
        items.append({"id": f"start-{rs['robot_id'][-2:]}", "kind": "robot_start", "name": f"{rs['robot_id'][-2:]}호기 시작",
                      "shape": "pose", "x": rs["x"], "y": rs["y"], "heading_deg": rs["heading_deg"],
                      "robot_id": rs["robot_id"]})
    for i, b in enumerate(hopper_boxes(site)):
        items.append({"id": f"hopper-box-{i + 1}", "kind": "obstacle", "name": b["name"], "shape": "rect",
                      "x": b["x"], "y": b["y"], "w": b["w"], "h": b["h"]})
    return {"name": name[:40], "width_m": site["width_m"], "height_m": site["height_m"], "background": None,
            "background_kind": "drawing", "success_radius_m": site["success_radius_m"], "items": items,
            "site_layout": site}


def _obstacle_polys(site: dict) -> list[dict]:
    return [{"name": b["name"], "poly": F.rect_poly(b)} for b in hopper_boxes(site)]


def check_goal(site: dict, obj: dict, goal, cfg: F.FormationCfg | None = None) -> tuple[list[str], dict | None]:
    """물체 obj 를 goal 로 옮기는 목적지 하나 검사 → (거부 이유 목록, 대형). 이유가 없으면 가능."""
    cfg = cfg or F.FormationCfg.from_layout(site)
    W, H = site["width_m"], site["height_m"]
    why = []
    cx, cy = goal
    if min(cx, cy, W - cx, H - cy) < WALL_M:
        why.append(f"현장 벽 {WALL_M:.2f} m 안")
    body = F.rect_poly(F.centered_rect(cx, cy, obj["w"], obj["h"]))
    for z in forbidden(site):
        if _rect_dist(cx, cy, z) < MARGIN_M or F.polys_overlap(body, F.rect_poly(z)):
            why.append(f"{z['name']} 와 겹치거나 {MARGIN_M:.2f} m 안")
    d = math.hypot(cx - obj["x"], cy - obj["y"])
    if d < 0.05:
        return why + ["시작 위치와 같음"], None
    u = ((cx - obj["x"]) / d, (cy - obj["y"]) / d)
    fm = F.plan_formation(obj, u, int(obj["required_robots"]), cfg, (W, H), _obstacle_polys(site))
    why += [f"운반 대형 불가: {r}" for r in fm["reasons"]]
    return why, fm


NUDGE_M = 0.15   # Gemini 후보를 이 거리 안에서만 옮겨 봄 (더 멀면 거부: 도면 의도에서 벗어남)


def goal_conflicts(site, o, goal, cfg, ok: dict, objs: list, R: float) -> list[str]:
    """check_goal + 이미 확정된 목적지와의 간격(성공 원·물체 외곽)."""
    why, _ = check_goal(site, o, goal, cfg)
    mine = F.rect_poly(F.centered_rect(goal[0], goal[1], o["w"], o["h"]))
    for oid, g in ok.items():
        o2 = next(x for x in objs if x["id"] == oid)
        if math.hypot(goal[0] - g[0], goal[1] - g[1]) < 2 * R + 0.05:
            why.append(f"{o2['name']} 목적지와 {2 * R + 0.05:.2f} m 안 (성공 원이 겹침)")
        elif F.polys_overlap(mine, F.rect_poly(F.centered_rect(g[0], g[1], o2["w"], o2["h"])), 0.10):
            why.append(f"{o2['name']} 목적지와 물체가 10 cm 안으로 붙음")
    return why


def nudge(site, o, goal, cfg, ok: dict, objs: list, R: float, step: float = 0.025):
    """goal 에서 NUDGE_M 안의 격자 점 중 검사를 통과하는 가장 가까운 자리 (없으면 None)."""
    k = int(NUDGE_M / step)
    pts = sorted(((goal[0] + i * step, goal[1] + j * step) for i in range(-k, k + 1) for j in range(-k, k + 1)
                  if 0 < math.hypot(i * step, j * step) <= NUDGE_M + 1e-9), key=lambda p: math.hypot(p[0] - goal[0], p[1] - goal[1]))
    for p in pts:
        if not goal_conflicts(site, o, p, cfg, ok, objs, R):
            return (round(p[0], 3), round(p[1], 3))
    return None


def transport_order(site: dict, goals: dict[str, tuple[float, float]]) -> tuple[list[str] | None, list[str]]:
    """옮길 순서: 미는 길이 다른 물체(먼저 옮긴 것은 목적지, 아직 안 옮긴 것은 시작 위치)와 안 겹치는 첫 순서.
    없으면 (None, 이유들)."""
    objs = {o["id"]: o for o in objects(site)}
    first_why: list[str] = []
    for perm in itertools.permutations(sorted(goals, key=lambda k: objs[k].get("order", 0))):
        why, done = [], []
        for k, oid in enumerate(perm):
            others = [dict(objs[x], x=goals[x][0], y=goals[x][1]) for x in done] + \
                     [objs[x] for x in perm[k + 1:]] + [objs[x] for x in objs if x not in goals]
            hit = F.sweep_hits(objs[oid], goals[oid], others)
            if hit:
                why.append(f"{objs[oid]['name']} 를 미는 길에 {', '.join(hit)}")
            done.append(oid)
        if not why:
            return list(perm), []
        first_why = first_why or why
    return None, first_why


def planned_doc(site: dict, base: dict, plan: dict) -> tuple[dict, list[str]]:
    """Gemini 후보(planner.parse_plan 출력) → 확정 목적지·물체가 들어간 지도 문서. (doc, 경고들)."""
    R = float(site["success_radius_m"])
    cfg = F.FormationCfg.from_layout(site)
    warns: list[str] = list(plan.get("warnings") or [])
    notes = {n.get("id"): n for n in plan.get("notes") or []}
    cands = {"wood": [], "box": []}
    for it in plan.get("items") or []:
        t = it.get("material_type")
        if it.get("kind") == "target" and t in cands:
            cands[t].append({"name": it["name"], "goal": (it["x"] + it["w"] / 2, it["y"] + it["h"] / 2),
                             "reason": (notes.get(it["id"]) or {}).get("reason", "")})
    objs = objects(site)
    want = {"wood": [o for o in objs if o["kind"] == "material"], "box": [o for o in objs if o["kind"] == "box"]}

    def options(t):
        cs, os_ = cands[t], want[t]
        k = min(len(cs), len(os_))
        return [[(os_[i], cs[j]) for i, j in enumerate(p)] for p in itertools.permutations(range(len(cs)), k)] or [[]]

    best = None
    combos = [(wp + bp, seq) for wp in options("wood") for bp in options("box")
              for seq in itertools.permutations(range(len(wp + bp)))]
    for pairs0, seq in combos:
        if True:
            pairs, ok, rej, moved = [pairs0[i] for i in seq], {}, [], {}   # 확정 순서를 바꿔 보며 가장 많이 확정되는 조합
            for o, c0 in pairs:
                c = dict(c0)
                why = goal_conflicts(site, o, c["goal"], cfg, ok, objs, R)
                if why:   # Gemini 좌표 오차(시험에서 10~14 cm) 허용: 반경 NUDGE_M 안의 가장 가까운 가능한 자리로
                    alt = nudge(site, o, c["goal"], cfg, ok, objs, R)
                    if alt:
                        c["nudged_from"], c["goal"] = c["goal"], alt
                        why = []
                if why:
                    rej.append((o, c, why))
                else:
                    ok[o["id"]] = c["goal"]
                    moved[o["id"]] = c
            order, order_why = transport_order(site, ok) if ok else ([], [])
            work = sum(int(o["required_robots"]) for o, _ in pairs if o["id"] in ok)   # 같은 개수면 큰 작업(박스) 우선
            score = (order is not None, len(ok), work, -len(rej))
            if best is None or score > best[0]:
                best = (score, pairs, ok, rej, order, order_why, moved)
    _, pairs, ok, rej, order, order_why, moved = best
    pairs = sorted(pairs, key=lambda oc: oc[0].get("order", 0))
    checks = []
    for o, c, why in rej:
        warns.append(f"{c['name']} → {o['name']}: 거부 ({'; '.join(why[:3])})")
        checks.append({"object": o["id"], "candidate": c["name"], "goal": [round(v, 3) for v in c["goal"]],
                       "accepted": False, "reasons": why})
    if order is None:
        warns.append("운반 순서를 정할 수 없음: " + "; ".join(order_why[:3]))
    missing = [o["name"] for o in objs if o["id"] not in ok]
    if missing:
        warns.append(f"목적지 없음 (옮기지 않음): {', '.join(missing)}")
    items = [i for i in base["items"] if i.get("kind") not in ("target", "material")]
    notes_out = []
    for o, c in pairs:
        if o["id"] not in ok:
            continue
        gx, gy = ok[o["id"]]
        _, fm = check_goal(site, o, (gx, gy), cfg)
        items.append({"id": f"goal-{o['id']}", "kind": "target", "name": f"{o['name']} 목적지", "shape": "rect",
                      "x": round(gx - o["w"] / 2, 3), "y": round(gy - o["h"] / 2, 3), "w": o["w"], "h": o["h"],
                      "material_type": "wood" if o["kind"] == "material" else "box"})
        items.append({"id": f"obj-{o['id']}", "kind": "material", "name": o["name"], "shape": "rect",
                      "x": round(o["x"] - o["w"] / 2, 3), "y": round(o["y"] - o["h"] / 2, 3), "w": o["w"], "h": o["h"]})
        nf = (moved.get(o["id"]) or {}).get("nudged_from")
        if nf:
            warns.append(f"{o['name']}: Gemini 후보 ({nf[0]:.2f}, {nf[1]:.2f}) 가 검사에 걸려 "
                         f"{math.hypot(gx - nf[0], gy - nf[1]) * 100:.0f} cm 옮김 → ({gx:.2f}, {gy:.2f})")
        notes_out.append({"id": f"goal-{o['id']}", "name": f"{o['name']} 목적지 ({o['required_robots']}대)",
                          "reason": c["reason"] + (f" [후보에서 {math.hypot(gx - nf[0], gy - nf[1]) * 100:.0f} cm 조정]" if nf else "")})
        checks.append({"object": o["id"], "candidate": c["name"], "goal": [round(gx, 3), round(gy, 3)], "accepted": True,
                       "nudged_from": [round(v, 3) for v in nf] if nf else None,
                       "robots": o["required_robots"], "face_m": fm["face_m"], "need_face_m": fm["need_face_m"],
                       "heading_deg": round(fm["heading_deg"], 1),
                       "staging": [[round(v, 3) for v in p] for p in fm["staging"]],
                       "contact": [[round(v, 3) for v in p] for p in fm["contact"]]})
    if not ok:
        warns.append("쓸 수 있는 목적지가 없음")
    lay = dict(site, plan={"order": order or list(ok), "checks": checks})
    doc = dict(base, items=items, success_radius_m=R, site_layout=lay,
               site_plan={"summary": plan.get("summary", ""), "model": plan.get("model", ""),
                          "notes": notes_out, "warnings": warns})
    return doc, warns

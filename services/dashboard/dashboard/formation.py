"""작업 단위 기하 계획 (12-02, Layer 2): 자재·박스 뒤 협동 운반 대형, 블레이드 장착 자세, 배치 검사.

상태 머신(process_flow)이 '무엇을 누가' 정하고, 이 모듈이 '어느 자세로' 서는지 계산하고, 이동은 기존 경로 계획
(MAPPO+A*, nav/request)이 한다. A* 는 대형을 정하지 않는다 — 대형은 여기서 박스 자세·밀 방향·로봇 크기로 계산.

대형 (박스 하나, 참여 로봇 n 대, 밀 방향 u):
    뒤 면        = 박스 중심 - u x (박스의 u 방향 반길이)
    접촉 자세 i  = 뒤 면 - u x (contact_gap + 로봇 반길이) + 옆 x 오프셋 i   (오프셋 = (i - (n-1)/2) x contact_spacing)
    대기 자세 i  = 접촉 자세 - u x staging_back, 옆 간격은 staging_spacing (A* 로 가는 곳: 로봇끼리 여유를 더 둠)
    가능 조건    = (n-1) x contact_spacing + 로봇 폭 <= 뒤 면 폭 (모든 로봇이 박스 뒤 면 안쪽에 닿음)
                  + 자세마다 로봇 사각형이 지도 안(벽 여유)·고정 장애물과 안 겹침
    → 뒤 면 폭이 모자라면 간격을 줄여 억지로 만들지 않고 '불가능 + 이유' 를 돌려준다.
배정: 로봇과 자리를 옆 방향 좌표 순으로 짝지음 (접근 경로가 서로 엇갈리지 않게).
좌표: site-blueprint.v1 (왼쪽 아래 원점, x 오른쪽, y 위, m). 하드코딩 좌표 없음 (site_layout 에서 받음).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

ROBOT_L, ROBOT_W = 0.237, 0.126       # localization.explore.config.RobotSpec (실측)


@dataclass
class FormationCfg:
    contact_gap_m: float = 0.03
    contact_spacing_m: float = 0.26
    staging_back_m: float = 0.15
    staging_spacing_m: float = 0.26
    wall_margin_m: float = 0.15
    robot_l: float = ROBOT_L
    robot_w: float = ROBOT_W

    @classmethod
    def from_layout(cls, lay: dict | None) -> "FormationCfg":
        f = dict((lay or {}).get("formation") or {})
        r = (lay or {}).get("robot") or {}
        c = cls(**{k: float(v) for k, v in f.items() if k in cls.__dataclass_fields__})
        if r.get("length_m"):
            c.robot_l = float(r["length_m"])
        if r.get("width_m"):
            c.robot_w = float(r["width_m"])
        if r.get("wall_margin_m"):
            c.wall_margin_m = float(r["wall_margin_m"])
        return c


def robot_rect(x, y, heading_deg, L=ROBOT_L, W=ROBOT_W):
    a = math.radians(heading_deg)
    ux, uy, px, py = math.cos(a), math.sin(a), -math.sin(a), math.cos(a)
    return [(x + sx * L / 2 * ux + sy * W / 2 * px, y + sx * L / 2 * uy + sy * W / 2 * py)
            for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))]


def rect_poly(r: dict):
    return [(r["x"], r["y"]), (r["x"] + r["w"], r["y"]), (r["x"] + r["w"], r["y"] + r["h"]), (r["x"], r["y"] + r["h"])]


def centered_rect(cx, cy, w, h):
    return {"x": cx - w / 2, "y": cy - h / 2, "w": w, "h": h}


def _axes(p):
    out = []
    for i in range(len(p)):
        (x0, y0), (x1, y1) = p[i], p[(i + 1) % len(p)]
        n = (-(y1 - y0), x1 - x0)
        L = math.hypot(*n) or 1.0
        out.append((n[0] / L, n[1] / L))
    return out


def polys_overlap(p, q, clearance: float = 0.0) -> bool:
    """볼록 다각형 둘이 겹치는지 (분리축). clearance > 0 이면 그만큼 떨어져 있어야 '안 겹침'."""
    for ax in _axes(p) + _axes(q):
        a = [x * ax[0] + y * ax[1] for x, y in p]
        b = [x * ax[0] + y * ax[1] for x, y in q]
        if max(a) + clearance <= min(b) or max(b) + clearance <= min(a):
            return False
    return True


def in_field(poly, W, H, margin=0.0) -> bool:
    return all(margin - 1e-9 <= x <= W - margin + 1e-9 and margin - 1e-9 <= y <= H - margin + 1e-9 for x, y in poly)


def box_extent(w, h, u):
    """축 정렬 박스(w = x 폭, h = y 폭)를 u 방향으로 밀 때: (u 방향 반길이, 뒤 면 폭 = u 에 수직인 투영 폭)."""
    ux, uy = abs(u[0]), abs(u[1])
    return 0.5 * (ux * w + uy * h), uy * w + ux * h


def plan_formation(obj: dict, push_u: tuple[float, float], n: int, cfg: FormationCfg, field: tuple[float, float],
                   obstacles: list | None = None) -> dict:
    """obj {x, y, w, h} (박스 중심·크기), push_u 단위 벡터. 반환 {feasible, reasons, contact[], staging[], heading_deg,
    face_m, need_face_m, combined}. contact / staging 은 옆 방향(왼쪽 +) 순서 목록."""
    ux, uy = push_u
    px, py = -uy, ux                                   # 밀 방향의 왼쪽
    half_along, face = box_extent(obj["w"], obj["h"], push_u)
    need = (n - 1) * cfg.contact_spacing_m + cfg.robot_w
    hd = math.degrees(math.atan2(uy, ux))
    back = half_along + cfg.contact_gap_m + cfg.robot_l / 2
    cx, cy = obj["x"] - ux * back, obj["y"] - uy * back
    offs = [(i - (n - 1) / 2) for i in range(n)]
    contact = [(cx + px * k * cfg.contact_spacing_m, cy + py * k * cfg.contact_spacing_m) for k in offs]
    sx, sy = cx - ux * cfg.staging_back_m, cy - uy * cfg.staging_back_m
    staging = [(sx + px * k * cfg.staging_spacing_m, sy + py * k * cfg.staging_spacing_m) for k in offs]
    reasons = []
    if need > face + 1e-9:
        reasons.append(f"박스 뒤 면 폭 {face:.2f} m < 필요 {need:.2f} m ({n}대 x 간격 {cfg.contact_spacing_m:.2f} m + 로봇 폭)")
    W, H = field
    for what, pts in (("접촉", contact), ("대기", staging)):
        for i, (x, y) in enumerate(pts):
            body = robot_rect(x, y, hd, cfg.robot_l, cfg.robot_w)
            if not (cfg.wall_margin_m <= x <= W - cfg.wall_margin_m and cfg.wall_margin_m <= y <= H - cfg.wall_margin_m) \
                    or not in_field(body, W, H):
                reasons.append(f"{what} 자세 {i + 1} ({x:.2f}, {y:.2f}) 가 벽 여유 {cfg.wall_margin_m:.2f} m 밖")
            for o in obstacles or []:
                if polys_overlap(body, o["poly"], 0.02):
                    reasons.append(f"{what} 자세 {i + 1} 가 {o.get('name', '장애물')} 와 겹침")
    hull = rect_poly(centered_rect(obj["x"], obj["y"], obj["w"], obj["h"])) + \
        [c for x, y in contact for c in robot_rect(x, y, hd, cfg.robot_l, cfg.robot_w)]
    return {"feasible": not reasons, "reasons": reasons, "contact": contact, "staging": staging, "heading_deg": hd,
            "face_m": round(face, 3), "need_face_m": round(need, 3), "n": n, "combined": convex_hull(hull),
            "rear_clear_m": round(back + cfg.staging_back_m + cfg.robot_l / 2 - half_along, 3)}


def assign(robots: dict[str, tuple[float, float]], slots: list[tuple[float, float]], push_u) -> dict[str, int]:
    """로봇 → 자리 번호. 밀 방향의 옆(왼쪽 +) 좌표 순으로 짝지어 접근 경로가 엇갈리지 않게."""
    px, py = -push_u[1], push_u[0]
    rs = sorted(robots, key=lambda r: (robots[r][0] * px + robots[r][1] * py, r))
    order = sorted(range(len(slots)), key=lambda i: slots[i][0] * px + slots[i][1] * py)
    return {r: order[i] for i, r in enumerate(rs)}


def convex_hull(pts):
    pts = sorted(set((round(x, 4), round(y, 4)) for x, y in pts))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], p) <= 0:
            hi.pop()
        hi.append(p)
    return lo[:-1] + hi[:-1]


def sweep_hits(obj: dict, goal: tuple[float, float], others: list[dict], step: float = 0.05) -> list[str]:
    """박스를 obj 중심에서 goal 까지 밀 때 지나가는 자리가 다른 물체(others: {name, x, y, w, h})와 겹치는지."""
    d = math.hypot(goal[0] - obj["x"], goal[1] - obj["y"])
    k = max(1, int(d / step))
    hit = []
    for o in others:
        q = rect_poly(centered_rect(o["x"], o["y"], o["w"], o["h"]))
        for i in range(k + 1):
            t = i / k
            p = rect_poly(centered_rect(obj["x"] + (goal[0] - obj["x"]) * t, obj["y"] + (goal[1] - obj["y"]) * t,
                                        obj["w"], obj["h"]))
            if polys_overlap(p, q, 0.02):
                hit.append(o.get("name", "?"))
                break
    return hit


def blade_mount_plan(layout: dict, robots: dict[str, tuple[float, float]]) -> dict:
    """블레이드 거치대: 로봇 → 슬롯 (x 순서로 짝), 접근 자세(슬롯 뒤 approach_back) / 장착 자세(+mount_advance)."""
    bs = layout["blade_station"]
    hd = float(bs.get("attach_heading_deg", 90.0))
    a = math.radians(hd)
    ux, uy = math.cos(a), math.sin(a)
    back, adv = float(bs.get("approach_back_m", 0.25)), float(bs.get("mount_advance_m", 0.21))
    slots = bs["slots"]
    px, py = -uy, ux
    rs = sorted(robots, key=lambda r: (-(robots[r][0] * px + robots[r][1] * py), r))
    ss = sorted(slots, key=lambda s: -(s["x"] * px + s["y"] * py))
    out = {}
    for rid, s in zip(rs, ss):
        ap = (s["x"] - ux * back, s["y"] - uy * back)
        out[rid] = {"slot": s["id"], "row": s.get("row", "front"), "lane_x": s["x"], "approach": ap,
                    "mount": (ap[0] + ux * adv, ap[1] + uy * adv), "heading_deg": hd}
    return out

"""컨셉 도면 3개 (데이터센터 · 파빌리온 · 웨어하우스) 만들기 — 흰 바탕 CAD 스타일.

    python tools/make_drawings.py            # SVG + 기본 작업 지점 JSON
    python tools/make_drawings.py --png      # + PNG (지도 배경용, Chrome 헤드리스로 그림)

결과: dashboard/static/drawings/<id>.svg, <id>.png, <id>.map.json
- 도면 테두리 = 현장 경계 3050 × 2730 mm (지도에 올리면 자동으로 맞는다). 치수·표제란도 테두리 안에 그린다.
- 좌표는 현장 기준 mm, 원점 왼쪽 아래, x 오른쪽 · y 위쪽 (지도·RobotPose 와 같음). SVG 는 y 를 뒤집어 그린다.
- <id>.map.json = 작업 계획(haul_plan: 버켓 운반·협동 정리·타설·목재 운반, 임의 기본값) + 지도 문서 형식(maps.py)의 기본 작업 지점: 로봇 출발 4, 호퍼, Stockpile Area, 타설 지점(target).
  정지 구역은 도면에만 그린다 (지도 검사: 작업구역과 타설 지점이 겹치면 오류).
"""
from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path

W, H = 3050, 2730
OUT = Path(__file__).resolve().parent.parent / "dashboard" / "static" / "drawings"
FONT = "'Malgun Gothic','Noto Sans KR','Apple SD Gothic Neo',sans-serif"
DATE = "2026-11-27"


def Y(y: float) -> float:          # 현장 y(위쪽) → SVG y(아래쪽)
    return H - y


class D:
    """SVG 조각 모음 + 지도 항목."""

    def __init__(self):
        self.s: list[str] = []
        self.items: list[dict] = []
        self.haul: list[dict] = []      # 운반 계획 [{material, to, to_items, note}] — 호퍼 하나에 자재를 바꿔 가며 받는다

    def add(self, x: str):
        self.s.append(x)

    def line(self, x1, y1, x2, y2, cls="thin"):
        self.add(f'<line class="{cls}" x1="{x1:g}" y1="{Y(y1):g}" x2="{x2:g}" y2="{Y(y2):g}"/>')

    def rect(self, x, y, w, h, cls="thin", extra=""):
        self.add(f'<rect class="{cls}" x="{x:g}" y="{Y(y + h):g}" width="{w:g}" height="{h:g}" {extra}/>')

    def text(self, x, y, t, size=46, anchor="middle", weight=400, cls="txt", rot=None):
        tr = f' transform="rotate({rot} {x:g} {Y(y):g})"' if rot else ""
        self.add(f'<text class="{cls}" x="{x:g}" y="{Y(y):g}" font-size="{size}" text-anchor="{anchor}" '
                 f'font-weight="{weight}" dominant-baseline="middle"{tr}>{t}</text>')

    def circle(self, cx, cy, r, cls="thin"):
        self.add(f'<circle class="{cls}" cx="{cx:g}" cy="{Y(cy):g}" r="{r:g}"/>')

    def item(self, **kw):
        self.items.append(kw)


# ---------------------------------------------------------------- 공통 틀
def frame(d: D, title: str, no: str, xs: list[float], ys: list[float], xl: str = "X", yl: str = "Y"):
    # 그리드(통심선): 일점쇄선, 위쪽·왼쪽 원 번호, 치수 사슬
    top_b, left_b = H - 150, 150
    for i, x in enumerate(xs, 1):
        d.line(x, 760, x, top_b - 60, "grid")
        d.circle(x, top_b, 55, "bubble")
        d.text(x, top_b, f"{xl}{i}", 50, weight=700)
    for j, y in enumerate(ys, 1):
        d.line(left_b + 60, y, W - 120, y, "grid")
        d.circle(left_b, y, 55, "bubble")
        d.text(left_b, y, f"{yl}{j}", 50, weight=700)
    dim_chain(d, xs, H - 270, horizontal=True)
    dim_chain(d, ys, 270, horizontal=False)
    # 전체 치수 (현장 경계)
    dim(d, 0, H - 45, W, H - 45, f"현장 {W:,}", ext=False, inward=True)
    dim(d, 45, 0, 45, H, f"현장 {H:,}", ext=False, vertical=True, inward=True)
    # 테두리 = 현장 경계
    d.rect(0, 0, W, H, "border")
    north(d, W - 150, H - 470)
    title_block(d, title, no)
    scale_bar(d, W - 760, 340)
    haul_table(d)


def dim_chain(d: D, vals: list[float], at: float, horizontal: bool):
    for a, b in zip(vals, vals[1:]):
        if horizontal:
            dim(d, a, at, b, at, f"{b - a:,.0f}")
        else:
            dim(d, at, a, at, b, f"{b - a:,.0f}", vertical=True)


def dim(d: D, x1, y1, x2, y2, label, ext=True, vertical=False, inward=False):
    d.line(x1, y1, x2, y2, "dim")
    t = 22  # 사선 틱
    for (x, y) in ((x1, y1), (x2, y2)):
        d.add(f'<line class="dimtick" x1="{x - t:g}" y1="{Y(y) + t:g}" x2="{x + t:g}" y2="{Y(y) - t:g}"/>')
    off = -38 if inward else 38          # 테두리에 붙은 전체 치수는 글자를 안쪽에
    if vertical:
        d.text(x1 - off, (y1 + y2) / 2, label, 40, rot=-90)
    else:
        d.text((x1 + x2) / 2, y1 + off, label, 40)


def north(d: D, x, y):
    d.circle(x, y, 70, "thin")
    d.add(f'<path class="solid" d="M{x:g},{Y(y + 95):g} L{x - 32:g},{Y(y - 40):g} L{x:g},{Y(y - 10):g} Z"/>')
    d.add(f'<path class="thin" fill="none" d="M{x:g},{Y(y + 95):g} L{x + 32:g},{Y(y - 40):g} L{x:g},{Y(y - 10):g}"/>')
    d.text(x, y + 135, "N", 48, weight=700)


def haul_table(d: D):
    """작업 계획표 (표제란 위). 컨셉마다 임의로 정한 기본값, 바꿀 수 있다."""
    x0, w, rh = W - 770, 760, 58
    short = {"버켓 운반": f"{d.haul[0]['material']} → Stockpile", "협동 정리": "덤핑 후 블레이드로 밀기",
             "타설": f"콘크리트 → {d.haul[2]['to']}", "목재 운반": "나무젓가락 → 하역"}
    rows = [("순서", "작업", "내용")] + [(str(k), h["task"], short.get(h["task"], h["to"])) for k, h in enumerate(d.haul, 1)]
    y_top = 430 + rh * len(rows)
    d.rect(x0, 430, w, rh * len(rows), "frame")
    d.text(x0, y_top + 38, "작업 계획", 36, anchor="start", weight=700)
    for k, (a_, b_, c_) in enumerate(rows):
        yy = y_top - (k + 0.5) * rh
        if k:
            d.line(x0, y_top - k * rh, x0 + w, y_top - k * rh, "thin")
        cls = "muted" if k == 0 else "txt"
        d.text(x0 + 45, yy, a_, 28, cls=cls)
        d.text(x0 + 105, yy, b_, 29, anchor="start", weight=400 if k == 0 else 700, cls=cls)
        d.text(x0 + 290, yy, c_, 28, anchor="start", cls=cls)
    for xx in (x0 + 90, x0 + 275):
        d.line(xx, 430, xx, y_top, "thin")


def scale_bar(d: D, x, y):
    for k in range(5):
        d.rect(x + k * 100, y, 100, 24, "solid" if k % 2 == 0 else "thin")
    for k, lab in ((0, "0"), (2, "200"), (5, "500 mm")):
        d.text(x + k * 100, y + 58, lab, 32, anchor="start" if k == 5 else "middle")


def title_block(d: D, title: str, no: str):
    x0, y0, w, h = W - 770, 10, 760, 300
    d.rect(x0, y0, w, h, "frame")
    rows = [("공사명", "Dogistics 현장 시공 시연"), ("도면명", title), ("축척", "1 : 1 (현장)  ·  모형 1 : 20  ·  단위 mm"),
            ("도면번호", f"{no}    {DATE}    Part A")]
    rh = h / len(rows)
    for k, (a, b) in enumerate(rows):
        yy = y0 + h - (k + 1) * rh
        if k:
            d.line(x0, yy + rh, x0 + w, yy + rh, "thin")
        d.text(x0 + 20, yy + rh / 2, a, 30, anchor="start", cls="muted")
        d.text(x0 + 170, yy + rh / 2, b, 36 if k != 1 else 42, anchor="start", weight=700 if k == 1 else 400)
    d.line(x0 + 150, y0, x0 + 150, y0 + h, "thin")


def logistics(d: D, stock_material: str):
    """모든 컨셉 공통: 아래 띠 = 가설 작업장 (로봇 대기, 목재 야적장, 호퍼, Stockpile Area)."""
    d.rect(150, 120, 2080, 600, "zone")
    d.text(170, 690, "가설 작업장 (TEMPORARY YARD)", 36, anchor="start", cls="muted")
    # 로봇 출발 4칸 (위쪽을 보고 선다)
    for k in range(4):
        x = 250 + k * 170
        d.rect(x - 70, 170, 140, 260, "slot")
        d.text(x, 300, f"R{k + 1}", 42, weight=700)
        d.item(id=f"start-{k + 1}", kind="robot_start", name=f"{k + 1}호기 출발", shape="pose",
               x=x / 1000, y=0.33, heading_deg=90, robot_id=f"mechdog-0{k + 1}")
    d.text(505, 470, "로봇 대기·충전", 32, cls="muted")
    # 목재 야적장 (나무젓가락 = 목재, 사람이 버켓에 실어 줌)
    tx, ty, tw, th = 880, 170, 220, 330
    d.rect(tx, ty, tw, th, "slot")
    for k in range(7):
        yy = ty + 40 + k * 22
        d.line(tx + 25, yy, tx + tw - 25, yy, "timber")
    d.text(tx + tw / 2, ty + th - 70, "목재", 36, weight=700)
    d.text(tx + tw / 2, ty + th + 40, "목재 야적장", 30, cls="muted")
    d.item(id="timber-yard", kind="material", name="목재 야적장 (나무젓가락)", shape="rect",
           x=tx / 1000, y=ty / 1000, w=tw / 1000, h=th / 1000)
    # 호퍼 (로봇이 +x 로 지나감, 상자 안쪽 간격 240)
    hx, hy, gap = 1450, 400, 240
    for s_ in (-1, 1):
        d.rect(hx - 100, hy + s_ * (gap / 2 + 50) - 50, 200, 100, "box")
    d.circle(hx, hy, 55, "thick")
    d.line(hx - 70, hy, hx + 70, hy, "thin")
    d.line(hx, hy - 70, hx, hy + 70, "thin")
    d.circle(1190, hy, 36, "hidden")
    d.text(1190, hy - 80, "대기", 30, cls="muted")
    arrow(d, 1235, hy, 1320, hy)
    arrow(d, hx + 150, hy, hx + 330, hy)
    d.text(hx, hy + 255, "호퍼 (자재 공급)", 38, weight=700)
    d.item(id="hopper-1", kind="hopper", name="호퍼 (자재 공급)", shape="pose", x=hx / 1000, y=hy / 1000, heading_deg=0, width_m=gap / 1000)
    # Stockpile Area (ㄷ, 터진 쪽 = -x). 덤핑한 뒤 블레이드 로봇이 밀어 정리 (협동)
    sx, sy, sw = 2070, 420, 400
    dep = sw * 0.75
    x0, x1 = sx - dep / 2, sx + dep / 2
    d.add(f'<path class="thick" fill="none" d="M{x0:g},{Y(sy + sw / 2):g} L{x1:g},{Y(sy + sw / 2):g} '
          f'L{x1:g},{Y(sy - sw / 2):g} L{x0:g},{Y(sy - sw / 2):g}"/>')
    d.rect(x0 + 10, sy - sw / 2 + 10, dep - 20, sw - 20, "dots", 'stroke="none"')
    d.text(sx, sy + sw / 2 + 50, "Stockpile Area", 36, weight=700)
    d.text(sx + 20, sy + 70, stock_material, 32, weight=700)
    # 블레이드 정리 표시: 날(I) + 미는 화살표
    d.line(x0 + 35, sy - 110, x0 + 35, sy - 10, "thick")
    arrow(d, x0 + 50, sy - 60, x1 - 40, sy - 60)
    d.text(sx + 15, sy - 135, "블레이드 정리", 26, cls="muted")
    d.item(id="storage-1", kind="storage", name=f"Stockpile Area ({stock_material})", shape="pose", x=sx / 1000, y=sy / 1000,
           heading_deg=180, width_m=sw / 1000)


def common_tasks(d: D, stock_material: str, pour_to: str, pour_items: list[str], timber_to: str, note: str):
    """컨셉 공통 작업 4가지 (작업 계획표·map.json 의 haul_plan). 자재·목적지는 임의 기본값, 나중에 바꿀 수 있다."""
    d.haul = [
        {"task": "버켓 운반", "material": stock_material, "from": "hopper-1", "to": "Stockpile", "to_items": ["storage-1"], "note": note},
        {"task": "협동 정리", "material": stock_material, "from": "storage-1", "to": "블레이드로 밀기", "to_items": ["storage-1"],
         "note": "누가 Stockpile 에 덤핑하면 블레이드 로봇이 밀어 정리"},
        {"task": "타설", "material": "콘크리트", "from": "hopper-1", "to": pour_to, "to_items": pour_items, "note": "호퍼에서 받아 타설"},
        {"task": "목재 운반", "material": "목재 (나무젓가락)", "from": "timber-yard", "to": timber_to, "to_items": ["timber-drop"],
         "note": "야적장에서 실어 하역 지점까지"},
    ]


def timber_drop(d: D, x, y, w, h, label="목재 하역"):
    d.rect(x, y, w, h, "drop")
    for k in range(3):
        d.line(x + 30, y + h / 2 - 25 + k * 25, x + w - 30, y + h / 2 - 25 + k * 25, "timber")
    d.text(x + w / 2, y + h + 35, label, 30, weight=700)
    d.item(id="timber-drop", kind="material", name=label, shape="rect", x=x / 1000, y=y / 1000, w=w / 1000, h=h / 1000)


def arrow(d: D, x1, y1, x2, y2):
    d.add(f'<line class="flow" x1="{x1:g}" y1="{Y(y1):g}" x2="{x2:g}" y2="{Y(y2):g}" marker-end="url(#arr)"/>')


def grading(d: D, x, y, w, h, name="정지 구역"):
    # 지도 항목으로는 넣지 않는다: 지도 검사에서 작업구역(work)과 타설 지점(target)이 겹치면 오류 (팀 지도 형식)
    d.rect(x, y, w, h, "grade")


def pour(d: D, pid: str, x, y, w, h, label: str | None = None, text_at=None, cls="pour"):
    d.rect(x, y, w, h, cls)
    if label:
        tx, ty = text_at or (x + w / 2, y + h / 2)
        d.text(tx, ty, label, 36, weight=700)
    d.item(id=f"pour-{pid.lower()}", kind="target", name=f"타설 {pid}", shape="rect",
           x=round(x / 1000, 3), y=round(y / 1000, 3), w=round(w / 1000, 3), h=round(h / 1000, 3))


def survey(d: D, xs, ys):
    """측량·진척 촬영 지점 = 그리드 교차점 (⊕)."""
    for x in xs:
        for y in ys:
            d.circle(x, y, 26, "survey")
            d.line(x - 40, y, x + 40, y, "survey")
            d.line(x, y - 40, x, y + 40, "survey")


def note(d: D, x, y, lines: list[str]):
    for k, t in enumerate(lines):
        d.text(x, y - k * 52, t, 34, anchor="start", cls="muted")


# ---------------------------------------------------------------- 컨셉 3개
def pavilion() -> D:
    d = D()
    xs, ys = [1000, 2400], [1100, 2100]
    grading(d, 800, 900, 1800, 1400, "정지 구역 (데크 바닥)")
    d.rect(1000, 1100, 1400, 1000, "wall")                       # 데크 외곽
    d.rect(750, 850, 1900, 1500, "hidden")                       # 지붕선
    d.text(1700, 2390, "지붕선 (ROOF LINE, 처마 250)", 32, cls="muted")
    for k, (x, y) in enumerate(((1000, 1100), (2400, 1100), (2400, 2100), (1000, 2100)), 1):
        pour(d, f"F{k}", x - 150, y - 150, 300, 300)
        d.rect(x - 60, y - 60, 120, 120, "solid")                 # 기둥
        d.text(x + (230 if x > 1700 else -230), y + (210 if y > 1600 else -210), f"F{k}", 40, weight=700)
    d.text(1700, 1680, "파빌리온 (PAVILION)", 64, weight=700)
    d.text(1700, 1580, "목조 데크 1,400 × 1,000 · 기둥 4", 38, cls="muted")
    survey(d, xs, ys)
    note(d, 1150, 760, ["F1–F4 독립기초 300 × 300 · ⊕ 측량·촬영 지점"])
    timber_drop(d, 1550, 1200, 300, 180, "목재 하역 (데크)")
    common_tasks(d, "탑소일", "F1–F4", [f"pour-f{k}" for k in range(1, 5)], "데크 하역", "조경용 표토")
    frame(d, "파빌리온 배치·기초 평면도", "A-101", xs, ys)
    logistics(d, "탑소일")
    return d


def warehouse() -> D:
    d = D()
    xs, ys = [550, 1250, 1950, 2650], [900, 1600, 2300]
    grading(d, 450, 800, 2300, 1600, "정지 구역 (슬래브)")
    order = {(0, 0): 1, (1, 0): 2, (2, 0): 3, (2, 1): 4, (1, 1): 5, (0, 1): 6}   # 타설 순서 (입구 쪽부터)
    for (i, j), n in order.items():
        x, y = xs[i], ys[j]
        pour(d, f"S{n}", x + 40, y + 40, 620, 620, cls="pour light")
        d.circle(x + 350, y + 350, 60, "thin")
        d.text(x + 350, y + 350, str(n), 52, weight=700)
    # 벽 (남쪽 셔터 2곳 열림)
    x0, x1, y0, y1 = xs[0], xs[-1], ys[0], ys[-1]
    d.add(f'<path class="wall" fill="none" d="M{760:g},{Y(y0):g} L{x0:g},{Y(y0):g} L{x0:g},{Y(y1):g} L{x1:g},{Y(y1):g} '
          f'L{x1:g},{Y(1950):g} M{x1:g},{Y(1350):g} L{x1:g},{Y(y0):g} L{1740:g},{Y(y0):g} M{1460:g},{Y(y0):g} L{1040:g},{Y(y0):g}"/>')
    for a, b in ((760, 1040), (1460, 1740)):
        d.line(a, y0, b, y0, "hidden")
        d.text((a + b) / 2, y0 - 70, "셔터", 32, cls="muted")
    for x in xs:
        for y in ys:
            d.rect(x - 45, y - 45, 90, 90, "solid")
    # 하역장 (동쪽)
    d.rect(x1, 1350, 280, 600, "zone")
    d.text(x1 + 140, 1650, "하역장", 36, weight=700, rot=90)
    d.text(1600, 2130, "웨어하우스 (WAREHOUSE)", 60, weight=700)
    survey(d, xs, ys)
    note(d, 1200, 760, ["슬래브 2,100 × 1,400 · 6구획 ①–⑥ 순서 타설"])
    timber_drop(d, 2700, 900, 280, 300, "목재 하역")
    common_tasks(d, "로드베이스", "①–⑥", [f"pour-s{k}" for k in range(1, 7)], "하역장 옆", "슬래브 하부 기층")
    frame(d, "웨어하우스 슬래브 타설 계획도", "A-201", xs, ys)
    logistics(d, "로드베이스")
    return d


def datacenter() -> D:
    d = D()
    xs, ys = [550, 1150, 1750, 2350], [900, 1625, 2350]
    grading(d, 450, 800, 2000, 1650, "정지 구역 (건물 바닥)")
    d.rect(550, 900, 1800, 1450, "wall")
    # 전기실 (남서)
    d.add(f'<path class="thick" fill="none" d="M550,{Y(1180):g} L960,{Y(1180):g} L960,{Y(900):g}"/>')
    d.text(755, 1040, "전기실 UPS", 34, weight=700)
    # 서버랙 열 3 (콘크리트 받침)
    for k, y in enumerate((1250, 1650, 2050)):
        pour(d, f"R{'ABC'[k]}", 1050, y - 90, 1100, 180, cls="pour rack")
        d.text(1600, y, f"서버랙 열 R-{'ABC'[k]}", 36, weight=700)
    for y, t in ((1450, "콜드 아일"), (1850, "핫 아일")):
        d.text(1600, y, t, 32, cls="muted")
    # 케이블 트렌치 (북쪽 안쪽)
    d.line(650, 2250, 2250, 2250, "hidden")
    d.line(650, 2200, 2250, 2200, "hidden")
    d.text(1450, 2300, "케이블 트렌치", 30, cls="muted")
    # 바깥 설비 받침 (동쪽)
    pour(d, "CH1", 2500, 1950, 300, 300, "CH-1")
    pour(d, "CH2", 2500, 1550, 300, 300, "CH-2")
    pour(d, "GEN", 2480, 1000, 340, 340, "GEN")
    d.text(2650, 2320, "냉각기", 32, cls="muted")
    d.text(2650, 935, "발전기", 32, cls="muted")
    d.text(1650, 1030, "데이터센터 (DATA CENTER)", 56, weight=700)
    survey(d, xs, ys)
    note(d, 1000, 760, ["랙 받침 R-A–C · 설비 받침 CH-1·CH-2·GEN"])
    timber_drop(d, 600, 1360, 300, 180, "목재 하역 (거푸집)")
    common_tasks(d, "블루메탈", "받침 6곳", ["pour-ra", "pour-rb", "pour-rc", "pour-ch1", "pour-ch2", "pour-gen"],
                 "거푸집용", "터파기 후 되메우기용 쇄석")
    frame(d, "데이터센터 배치·기초 평면도", "A-301", xs, ys)
    logistics(d, "블루메탈")
    return d


CONCEPTS = {"pavilion": ("파빌리온", pavilion), "warehouse": ("웨어하우스", warehouse), "datacenter": ("데이터센터", datacenter)}

STYLE = f"""
  text {{ font-family: {FONT}; fill: #111; paint-order: stroke; stroke: #fff; stroke-width: 10px; stroke-linejoin: round; }}
  .muted {{ fill: #555; }}
  .border {{ fill: none; stroke: #000; stroke-width: 14; }}
  .frame {{ fill: #fff; stroke: #000; stroke-width: 6; }}
  .thin {{ fill: none; stroke: #222; stroke-width: 3; }}
  .thick {{ fill: none; stroke: #000; stroke-width: 9; }}
  .solid {{ fill: #111; stroke: #111; stroke-width: 2; }}
  .wall {{ fill: none; stroke: #000; stroke-width: 12; }}
  .grid {{ stroke: #777; stroke-width: 3; stroke-dasharray: 60 14 8 14; }}
  .bubble {{ fill: #fff; stroke: #000; stroke-width: 4; }}
  .dim {{ stroke: #333; stroke-width: 2.5; }}
  .dimtick {{ stroke: #000; stroke-width: 4; }}
  .hidden {{ fill: none; stroke: #444; stroke-width: 4; stroke-dasharray: 30 18; }}
  .zone {{ fill: none; stroke: #666; stroke-width: 4; stroke-dasharray: 12 12; }}
  .slot {{ fill: #fafafa; stroke: #444; stroke-width: 3; }}
  .box {{ fill: url(#cross); stroke: #000; stroke-width: 5; }}
  .grade {{ fill: url(#dots); stroke: #999; stroke-width: 3; stroke-dasharray: 4 10; }}
  .dots {{ fill: url(#dots); }}
  .pour {{ fill: url(#hatch); stroke: #000; stroke-width: 6; }}
  .pour.light {{ stroke-width: 4; }}
  .pour.rack {{ fill: url(#cross); }}
  .survey {{ fill: none; stroke: #000; stroke-width: 3; }}
  .flow {{ stroke: #000; stroke-width: 5; }}
  .timber {{ stroke: #8a6a3a; stroke-width: 9; stroke-linecap: round; }}
  .drop {{ fill: #fff; stroke: #000; stroke-width: 4; stroke-dasharray: 16 8; }}
"""

DEFS = """
  <pattern id="hatch" width="40" height="40" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">
    <rect width="40" height="40" fill="#fff"/><line x1="0" y1="0" x2="0" y2="40" stroke="#555" stroke-width="4"/></pattern>
  <pattern id="cross" width="40" height="40" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">
    <rect width="40" height="40" fill="#fff"/><path d="M0 0V40M0 0H40" stroke="#777" stroke-width="3"/></pattern>
  <pattern id="dots" width="40" height="40" patternUnits="userSpaceOnUse">
    <circle cx="20" cy="20" r="3.2" fill="#bbb"/></pattern>
  <marker id="arr" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5" markerHeight="5" orient="auto">
    <path d="M0,0 L10,5 L0,10 Z" fill="#000"/></marker>
"""


def svg(d: D, name: str) -> str:
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
            f'data-field-mm="{W}x{H}">\n<title>{name} 도면 ({W}×{H} mm)</title>\n<style>{STYLE}</style>\n<defs>{DEFS}</defs>\n'
            f'<rect width="{W}" height="{H}" fill="#fff"/>\n' + "\n".join(d.s) + "\n</svg>\n")


def chrome() -> str | None:
    for p in (r"C:\Program Files\Google\Chrome\Application\chrome.exe",
              r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"):
        if Path(p).is_file():
            return p
    return shutil.which("chrome") or shutil.which("google-chrome")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--png", action="store_true", help="PNG 도 만든다 (Chrome/Edge 헤드리스)")
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    for cid, (name, fn) in CONCEPTS.items():
        d = fn()
        (OUT / f"{cid}.svg").write_text(svg(d, name), encoding="utf-8")
        doc = {"name": f"{name} 도면", "concept": cid, "width_m": W / 1000, "height_m": H / 1000,
               "background_svg": f"{cid}.svg", "background_png": f"{cid}.png",
               "haul_plan": d.haul, "items": d.items}
        (OUT / f"{cid}.map.json").write_text(json.dumps(doc, ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"{cid}: 항목 {len(d.items)}개")
        if a.png:
            exe = chrome()
            if not exe:
                sys.exit("Chrome/Edge 를 못 찾음 — PNG 생략")
            subprocess.run([exe, "--headless=new", "--disable-gpu", "--hide-scrollbars", "--force-device-scale-factor=1",
                            f"--window-size={W},{H}", f"--screenshot={OUT / (cid + '.png')}",
                            (OUT / f"{cid}.svg").as_uri()], check=True, capture_output=True, timeout=60)
    print(f"저장: {OUT}")


if __name__ == "__main__":
    main()

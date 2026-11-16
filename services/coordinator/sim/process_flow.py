#!/usr/bin/env python3
"""공정 상태 머신 흐름 테스트 (Part D, D-05) — 가짜 로봇 4대로 P0~P6 을 끝까지 돌린다.

설계: docs/reports/member-03/2026-11-15-process-state-machine.md (상태 번호·조건을 그대로 따름)

MQTT 없이 한 프로세스 안에서 돈다. 시간은 흉내 낸 시계(sim 초)라 몇 초 만에 끝난다.
로봇 속도·응답 시간은 실측값 근처로 둔다 (직진 16 cm/s, 회전 10 °/s: 이성민 측정 /
명령 응답 0.34~0.98 s: 이수민 측정). 숫자는 모두 임시값.

사용:
  python process_flow.py states                 상태 목록
  python process_flow.py run [시나리오] [-v]     시나리오 하나 실행, 전이 기록 출력
  python process_flow.py check                  모든 시나리오 실행 + 기대 결과와 비교 (PASS/FAIL)
  python process_flow.py run normal --drift     이동 오차(옆 밀림, 도착 오차)를 넣어 실행
  python process_flow.py drift --runs 50        오차 넣은 정상 흐름을 여러 번 돌려 집계
  옵션: --seed N, --out DIR (전이 기록 JSONL 저장, 기본 data/process_sim)
"""
from __future__ import annotations

import argparse
import json
import math
import random
import sys
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

# ---------------------------------------------------------------- 임시값 (상태 머신 문서와 같음)
P = {
    "speed_mps": 0.16,        # 직진 (이성민 측정 약 16 cm/s)
    "turn_dps": 10.0,         # 회전 (이성민 측정 약 10 °/s)
    "back_mps": 0.068,        # 후진 step 50 (이성민 측정 6.8 cm/s, step 100 후진은 사용 금지)
    "resp_s": (0.34, 0.98),   # 명령 응답 왕복 p50~p95 (이수민 측정)
    "resp_wait_s": 2.0,       # 여러 대 응답 대기 (P2-02, P5-04)
    "arrive_tol_m": 0.10,     # 도착 허용 오차
    "align_tol_m": 0.05,      # 판대기 줄 앞뒤 차이
    "align_tol_deg": 5.0,
    "consec": 3,              # N번 연속 같은 결과
    "rework_max": 2,          # 잔재 재작업 최대
    "nav_retry": 2,
    "segment_m": 0.30,        # 판 밀기·공동 이송 한 구간 (성민님과 정할 값)
    "back_m": 0.20,           # 판대기에서 물러나기
    "sonar_stop_m": 0.12,     # 초음파 10~15 cm 에서 멈춤
    "attach_m": 0.08,         # 붙는 전진 거리 (실측으로 정함)
    "battery_min": 0.30,
    "robot_wait_s": 30.0,     # P4-03 작업 가능 로봇 부족 시 대기
    "laborer_wait_s": 60.0,   # P4-05 레이버러 부족 시 대기
    "path_clear_wait_s": 30.0,
    "frame_s": 0.15,          # 판정 1프레임 (인식 약 6.7~8.1 fps)
    "inventory_tol_m": 0.30,  # P0-02b 도면과 실제 위치 차이
    "realign_max": 3,         # 줄 재정렬 최대
    # 오차 모드(--drift) 전용
    "drift_per_m": (0.12, 0.20),  # 직진 1 m 당 왼쪽 밀림 (이성민 측정 약 0.16, 로봇별 차이는 가정)
    "fwd_err_frac": 0.03,     # 직진 거리 오차 (이성민 측정: 1 m 에서 배터리에 따라 최대 +7%)
    "lat_noise_m": 0.01,      # 한 번 이동마다 옆 잡음
    "nav_err_m": 0.06,        # 경로 이동(Part B) 끝 위치 오차 (가정, Part B 실측 필요)
    "fine_err_m": 0.015,      # 짧은 보정 이동 끝 오차 (가정)
}
LABORERS = {"small": 1, "medium": 2, "large": 3}
FIELD_M = 3.0

STATES = [
    ("P0-01", "도면 수신"), ("P0-02a", "도면 형식 검사"), ("P0-03a", "로봇 연결 확인"),
    ("P0-03b", "로봇 준비 확인"), ("P0-04", "시작 위치 확인"), ("P0-02b", "현장 물체 확인"),
    ("P0-05", "공정 계획 생성"), ("P0-06", "시작 승인 대기"),
    ("P1-01", "판대기 위치 확인"), ("P1-02", "접근 위치 계산"), ("P1-03a", "접근 경로 생성"),
    ("P1-03b", "접근 위치로 이동"), ("P1-04", "판대기 앞 일렬 정렬"), ("P1-05a", "판대기에 붙기"),
    ("P1-05b", "작업 가능 승인"),
    ("P2-01", "토공 구역 진입"), ("P2-02", "구간 명령 동시 발행"), ("P2-03", "구간 밀기"),
    ("P2-04a", "판대기에서 물러나기"), ("P2-04b", "잔재 확인"), ("P2-05a", "재작업 경로 생성"),
    ("P2-05b", "재작업 시작"),
    ("P3-01", "복귀 경로 생성"), ("P3-02", "판대기와 함께 복귀"), ("P3-03a", "판대기 최종 정렬"),
    ("P3-03b", "분리"), ("P3-04", "토공 정리 결과 검증"),
    ("P4-01", "다음 작업 구역 선정"), ("P4-03", "작업 가능 로봇 확인"), ("P4-04a", "스포터 선정"),
    ("P4-04b", "스포터 관측 위치로 이동"), ("P4-02", "자재 크기 등급 판단"), ("P4-05", "레이버러 선정"),
    ("P5-02a", "레이버러 경로 생성"), ("P5-02b", "자재로 이동"), ("P5-02c", "자재 주변 정렬"),
    ("P5-03", "작업 승인 신호 발행"), ("P5-04", "레이버러 승인 확인"), ("P5-05a", "공동 이송 구간 이동"),
    ("P5-05b", "목표 구역 도착"), ("P5-06", "도착 확인"), ("P5-07", "역할 해제·구역 완료"),
    ("P6-01a", "최종 점검 관측"), ("P6-01b", "결과 확정"), ("P6-02a", "로봇 종료 상태"),
    ("P6-02b", "결과 저장"),
]
STATE_NAMES = dict(STATES)


def dist(a, b) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


# ---------------------------------------------------------------- 가짜 현장
@dataclass
class Robot:
    rid: str
    x: float
    y: float
    heading_deg: float = 90.0
    battery: float = 0.9
    connected: bool = True
    estop: bool = False
    tracking: bool = True
    role: str | None = None

    @property
    def pos(self):
        return (self.x, self.y)


@dataclass
class Zone:
    zid: str
    cx: float
    cy: float
    half: float = 0.25

    def contains(self, p) -> bool:
        return abs(p[0] - self.cx) <= self.half and abs(p[1] - self.cy) <= self.half

    def inside_field(self) -> bool:
        return (self.half <= self.cx <= FIELD_M - self.half) and (self.half <= self.cy <= FIELD_M - self.half)

    def overlaps(self, o: "Zone") -> bool:
        return abs(self.cx - o.cx) < self.half + o.half and abs(self.cy - o.cy) < self.half + o.half


@dataclass
class Material:
    mid: str
    x: float
    y: float
    size: str
    target_zone: str

    @property
    def pos(self):
        return (self.x, self.y)


@dataclass
class World:
    robots: dict[str, Robot]
    zones: dict[str, Zone]            # A, B, C (자재 목표 구역)
    earthwork: Zone                   # 토공 구역
    storage: tuple[float, float]      # 판대기 보관 위치 (중심)
    plank_len: float
    plank: tuple[float, float]        # 판대기 현재 중심
    debris: list[list]                # [x, y, stuck_count] stuck_count>0 이면 그만큼 밀어도 남음
    materials: dict[str, Material]
    dolls: list[tuple[float, float]]
    blueprint_ok: bool = True


def make_world() -> World:
    robots = {f"mechdog-0{i}": Robot(f"mechdog-0{i}", 0.6 + 0.5 * (i - 1), 0.2) for i in range(1, 5)}
    zones = {"A": Zone("A", 0.5, 2.6), "B": Zone("B", 1.5, 2.6), "C": Zone("C", 2.5, 2.6)}
    earth = Zone("earthwork", 1.5, 1.3, half=0.6)
    debris = [[1.2, 1.1, 0], [1.6, 1.4, 0], [1.9, 1.6, 0]]
    mats = {
        "mat-A": Material("mat-A", 0.5, 2.0, "small", "A"),
        "mat-B": Material("mat-B", 1.5, 2.0, "medium", "B"),
        "mat-C": Material("mat-C", 2.5, 2.0, "large", "C"),
    }
    return World(robots, zones, earth, storage=(1.5, 0.45), plank_len=1.2, plank=(1.5, 0.45),
                 debris=debris, materials=mats, dolls=[])


# ---------------------------------------------------------------- 시나리오 (일부러 넣는 상황)
SCENARIOS = {
    "normal": "정상 흐름",
    "debris_rework": "1차 밀기 뒤 잔재 1개 남음 → 재작업 1번으로 해결",
    "debris_stuck": "잔재 1개가 계속 남음 → 재작업 2번 후 관리자 알림, 관리자가 진행 선택",
    "estop": "P5-05a(구역 B 이송 중) 비상정지 → 5초 뒤 관리자 재개",
    "zone_change": "구역 B 이송 중 관리자가 구역 B 위치를 변경 → P4-01 로 재배정",
    "doll_on_path": "구역 A 승인 전 경로 위에 인형 → 8초 뒤 치워짐",
    "dropout_p5": "구역 A 이송 중 레이버러 1대 통신 끊김 → 남은 로봇으로 재배정",
    "dropout_p2": "토공 밀기 중 1대 통신 끊김 → 전체 정지, 관리자 알림",
    "low_battery": "시작 전 1대 배터리 부족 → P0-03b 관리자 알림",
}

# 기대 결과: (끝 상태 status, 끝 state, 꼭 지나야 하는 상태들, 지나면 안 되는 상태들)
EXPECT = {
    "normal": ("done", "P6-02b", ["P2-04b", "P3-04", "P5-07", "P6-02b"], ["P2-05a"]),
    "debris_rework": ("done", "P6-02b", ["P2-05a", "P2-05b"], []),
    "debris_stuck": ("done", "P6-02b", ["P2-05a"], []),
    "estop": ("done", "P6-02b", ["P5-05a"], []),
    "zone_change": ("done", "P6-02b", ["P4-04a"], []),
    "doll_on_path": ("done", "P6-02b", ["P5-03"], []),
    # 1대가 빠지면 대형 자재(레이버러 3 + 스포터 1 = 4대)는 못 옮김 → 관리자 판단 대기
    "dropout_p5": ("waiting_operator", "P4-05", ["P4-03"], []),
    "dropout_p2": ("waiting_operator", "P2-02", [], ["P3-01"]),
    "low_battery": ("waiting_operator", "P0-03b", [], ["P0-04"]),
}


# ---------------------------------------------------------------- 공정 엔진
class Abort(Exception):
    """관리자 판단이 필요해 멈춤."""


class Engine:
    def __init__(self, scenario: str, seed: int, verbose: bool, drift: bool = False):
        self.w = make_world()
        self.sc = scenario
        self.rng = random.Random(seed)
        self.verbose = verbose
        self.drift = drift
        # 로봇마다 직진 1 m 당 왼쪽 밀림 (이성민 측정 약 16 cm, 개체 차이는 가정)
        self.bias = {rid: self.rng.uniform(*P["drift_per_m"]) for rid in sorted(self.w.robots)}
        self.retries = 0
        self.realigns = 0
        self.t = 0.0
        self.state = "P0-01"
        self.status = "running"
        self.log: list[dict] = []
        self.visits: dict[str, int] = {}
        self.zone_queue: list[str] = []
        self.zones_done: list[str] = []
        self.zone: str | None = None
        self.spotter: str | None = None
        self.laborers: list[str] = []
        self.rework = 0
        self.sweep_rows: list[float] = []
        self.warnings: list[str] = []
        self.fired: set[str] = set()
        self.excluded: set[str] = set()
        self.blueprint_mats = {m.mid: m.pos for m in self.w.materials.values()}
        self._setup_scenario()

    # ---------- 기록
    def note(self, msg: str):
        self.log.append({"t": round(self.t, 2), "state": self.state, "event": msg})
        if self.verbose:
            print(f"  {self.t:8.1f}s  {self.state:7s}  · {msg}")

    def go(self, nxt: str, why: str):
        rec = {"t": round(self.t, 2), "from": self.state, "to": nxt, "why": why, "zone": self.zone,
               "roles": {r.rid: r.role for r in self.w.robots.values() if r.role}}
        self.log.append(rec)
        if self.verbose:
            print(f"  {self.t:8.1f}s  {self.state:7s} → {nxt:7s} {STATE_NAMES.get(nxt, '')}  ({why})")
        self.state = nxt

    def operator(self, why: str, decision: str | None = None):
        """관리자 알림. decision 이 있으면 관리자가 그렇게 결정한 것으로 보고 계속, 없으면 멈춤."""
        self.warnings.append(f"{self.state}: {why}")
        if decision is None:
            self.status = "waiting_operator"
            self.note(f"관리자 알림 → 판단 대기: {why}")
            raise Abort(why)
        self.t += 5.0
        self.note(f"관리자 알림: {why} → 관리자 결정: {decision}")

    # ---------- 시나리오 준비
    def _setup_scenario(self):
        if self.sc == "debris_rework":
            self.w.debris[1][2] = 1
        elif self.sc == "debris_stuck":
            self.w.debris[2][2] = 99
        elif self.sc == "low_battery":
            self.w.robots["mechdog-03"].battery = 0.2

    def _fire_once(self, key: str) -> bool:
        if key in self.fired:
            return False
        self.fired.add(key)
        return True

    def inject(self):
        """상태에 들어올 때 일부러 넣는 상황. 처리했으면 True."""
        if self.sc == "estop" and self.state == "P5-05a" and self.zone == "B" and self._fire_once("estop"):
            self.note("E1 비상정지 수신 → 4대 EMERGENCY_STOP, 일시정지")
            for r in self.w.robots.values():
                r.estop = True
            self.status = "paused"
            self.t += 5.0
            for r in self.w.robots.values():
                r.estop = False
            self.status = "running"
            self.note("관리자 resume + 로봇별 CLEAR_ESTOP → 이 상태를 처음부터 다시")
            return False
        if self.sc == "zone_change" and self.state == "P5-05a" and self.zone == "B" and self._fire_once("zc"):
            self.note("E2 구역 변경 지시: B 위치 (1.5, 2.6) → (2.6, 1.3), 진행 중 작업 취소")
            self.w.zones["B"] = Zone("B", 2.6, 1.3)
            self._release_roles()
            self.zone_queue.insert(0, "B")
            self.zone = None
            self.go("P4-01", "E2 비상 구역 변경")
            return True
        if self.sc == "doll_on_path" and self.state == "P5-03" and self.zone == "A" and self._fire_once("doll"):
            self.w.dolls.append((0.5, 2.3))
            self._doll_clear_at = self.t + 8.0
        if self.sc == "dropout_p5" and self.state == "P5-05a" and self.zone == "A" and self._fire_once("d5"):
            rid = self.laborers[0]
            self.w.robots[rid].connected = False
            self.note(f"E3 {rid} 통신 끊김")
        if self.sc == "dropout_p2" and self.state == "P2-02" and self._fire_once("d2"):
            self.w.robots["mechdog-02"].connected = False
            self.note("E3 mechdog-02 통신 끊김")
        return False

    # ---------- 가짜 로봇·경로·비전
    def avail(self) -> list[Robot]:
        return [r for r in self.w.robots.values()
                if r.connected and not r.estop and r.tracking and r.battery >= P["battery_min"]
                and r.rid not in self.excluded]

    def responses(self, rids: list[str]) -> tuple[bool, list[str], float]:
        """명령을 동시에 보내고 응답(accepted)을 기다린다. (전원 응답?, 응답 없는 로봇, 걸린 시간)"""
        lat, missing = [], []
        for rid in rids:
            r = self.w.robots[rid]
            if not r.connected:
                missing.append(rid)
            else:
                lat.append(self.rng.uniform(*P["resp_s"]))
        waited = P["resp_wait_s"] if missing else (max(lat) if lat else 0.0)
        self.t += waited
        return (not missing, missing, waited)

    def move(self, rids: list[str], goals: dict[str, tuple[float, float]], backward: bool = False,
             noise: str | None = None) -> list[str]:
        """여러 대를 목표로 보낸다. 통신 끊긴 로봇은 움직이지 않음. 못 간 로봇 목록을 돌려준다.
        backward=True 면 돌지 않고 뒷걸음 (판대기에서 물러나기, 판대기 끌고 복귀).
        noise (오차 모드에서만): "nav" 경로 이동 끝 오차, "fine" 짧은 보정 이동,
        "group" 여럿이 같이 직진 (거리 오차 + 로봇별 왼쪽 밀림)."""
        ok, missing, _ = self.responses(rids)
        longest = 0.0
        for rid in rids:
            r = self.w.robots[rid]
            if rid in missing:
                continue
            gx, gy = goals[rid]
            d = dist(r.pos, (gx, gy))
            ux, uy = ((gx - r.x) / d, (gy - r.y) / d) if d > 1e-6 else (0.0, 0.0)
            if backward:
                longest = max(longest, d / P["back_mps"])
            else:
                want = math.degrees(math.atan2(gy - r.y, gx - r.x)) if d > 1e-6 else r.heading_deg
                turn = abs((want - r.heading_deg + 180) % 360 - 180)
                longest = max(longest, d / P["speed_mps"] + turn / P["turn_dps"])
                r.heading_deg = want if d > 1e-6 else r.heading_deg
            ex, ey = self._error(rid, noise, d, ux, uy, backward)
            r.x, r.y = gx + ex, gy + ey
        self.t += longest
        return missing

    def _error(self, rid, noise, d, ux, uy, backward) -> tuple[float, float]:
        if not self.drift or noise is None or d < 1e-6:
            return 0.0, 0.0
        g = self.rng.gauss
        if noise == "nav":
            return g(0, P["nav_err_m"]), g(0, P["nav_err_m"])
        if noise == "fine":
            return g(0, P["fine_err_m"]), g(0, P["fine_err_m"])
        # group: 진행 방향 거리 오차 + 진행 방향 왼쪽으로 밀림 (후진은 밀림 측정값이 없어 잡음만)
        along = g(0, P["fwd_err_frac"] * d)
        side = (0.0 if backward else self.bias[rid] * d) + g(0, P["lat_noise_m"])
        lx, ly = -uy, ux   # 진행 방향의 왼쪽
        return ux * along + lx * side, uy * along + ly * side

    def _arrive(self, rids: list[str], goals: dict[str, tuple[float, float]]) -> list[str]:
        """목표 허용 오차 안인지 확인하고, 벗어난 로봇만 보정 이동 (nav_retry 번). 끝까지 벗어난 로봇 목록."""
        for attempt in range(P["nav_retry"] + 1):
            off = [rid for rid in rids if dist(self.w.robots[rid].pos, goals[rid]) > P["arrive_tol_m"]]
            if not off:
                return []
            if attempt == P["nav_retry"]:
                return off
            self.retries += 1
            self.note(f"도착 오차 초과 {off} → 보정 이동 {attempt + 1}")
            self.move(off, {rid: goals[rid] for rid in off}, noise="fine")
        return []

    def _spread(self, rids: list[str], u: tuple[float, float]) -> float:
        """진행 방향 u 로 본 로봇들의 앞뒤 차이 (줄이 얼마나 어긋났는지)."""
        proj = [self.w.robots[rid].x * u[0] + self.w.robots[rid].y * u[1] for rid in rids]
        return max(proj) - min(proj)

    def _keep_line(self, rids: list[str], u: tuple[float, float], what: str):
        """줄 확인. 앞뒤 차이가 허용치를 넘으면 전원 멈추고 앞선 로봇만 짧게 맞춤 (realign_max 번), 그래도 안 되면 관리자."""
        if len(rids) < 2:
            return
        for attempt in range(P["realign_max"] + 1):
            s = self._spread(rids, u)
            if s <= P["align_tol_m"]:
                self.t += P["consec"] * 0.2
                return
            if attempt == P["realign_max"]:
                self.operator(f"{what}: 줄 앞뒤 차이 {s * 100:.1f} cm, 재정렬 {P['realign_max']}번 실패")
            self.realigns += 1
            proj = {rid: self.w.robots[rid].x * u[0] + self.w.robots[rid].y * u[1] for rid in rids}
            back = min(proj.values())
            self.note(f"{what}: 줄 앞뒤 차이 {s * 100:.1f} cm → 정지 후 재정렬 {attempt + 1}")
            # 가장 뒤처진 로봇에 맞춰 나머지가 뒤로 조금 물러남 (옆걸음 불가라 앞뒤로만 맞춤)
            goals = {rid: (self.w.robots[rid].x - u[0] * (proj[rid] - back),
                           self.w.robots[rid].y - u[1] * (proj[rid] - back)) for rid in rids}
            self.move(rids, goals, backward=True, noise="fine")

    def nav_plan(self, rids: list[str]) -> bool:
        self.t += 0.2 * len(rids)
        return True

    def vision(self, kind: str, cam: str, **kw):
        """판정을 프레임마다 내고 N번 연속 같은 결과가 나오면 확정. (결과, 프레임 수)"""
        frames, last, run = 0, None, 0
        while True:
            frames += 1
            self.t += P["frame_s"]
            res = self._vision_frame(kind, **kw)
            run = run + 1 if res == last else 1
            last = res
            if run >= P["consec"]:
                return res, frames
            if frames > 200:
                return None, frames

    def _vision_frame(self, kind: str, **kw):
        w = self.w
        if kind == "debris_count":
            return sum(1 for d in w.debris if w.earthwork.contains((d[0], d[1])))
        if kind == "material_size":
            return w.materials[kw["mid"]].size
        if kind == "material_arrival":
            m = w.materials[kw["mid"]]
            return w.zones[m.target_zone].contains(m.pos)
        if kind == "path_clear":
            if w.dolls and self.t >= getattr(self, "_doll_clear_at", 1e9):
                w.dolls.clear()
            return not w.dolls
        if kind == "object_inventory":
            # 가짜 현장은 도면과 같은 곳에 자재가 있다 (도면 불일치 시나리오는 아직 없음)
            return all(dist(m.pos, self.blueprint_mats[m.mid]) <= P["inventory_tol_m"] for m in w.materials.values())
        raise ValueError(kind)

    def _release_roles(self):
        for r in self.w.robots.values():
            r.role = None
        self.spotter, self.laborers = None, []

    def _all(self) -> list[str]:
        return list(self.w.robots)

    def _check_links(self, rids: list[str]) -> list[str]:
        return [rid for rid in rids if not self.w.robots[rid].connected]

    # ---------- P0 현장 초기화
    def s_P0_01(self):
        self.t += 0.5
        self.go("P0-02a", "site/blueprint 수신")

    def s_P0_02a(self):
        zs = list(self.w.zones.values()) + [self.w.earthwork]
        bad = [z.zid for z in zs if not z.inside_field()]
        bad += [f"{a.zid}~{b.zid}" for i, a in enumerate(zs) for b in zs[i + 1:] if a.overlaps(b)]
        if bad:
            self.operator(f"도면 오류 {bad}")
        self.go("P0-03a", "구역·좌표 모두 지도 안, 겹침 없음")

    def s_P0_03a(self):
        down = self._check_links(self._all())
        if down:
            self.t += 10.0
            down = self._check_links(self._all())
            if down:
                self.operator(f"연결 안 됨 {down}")
        self.t += 2.0
        self.go("P0-03b", "4대 모두 최근 2초 안 telemetry")

    def s_P0_03b(self):
        bad = [r.rid for r in self.w.robots.values()
               if r.estop or r.battery < P["battery_min"]]
        if bad:
            self.operator(f"준비 안 됨(비상정지·배터리) {bad}")
        self.go("P0-04", "4대 비상정지 아님, 배터리 기준 이상, 정지 상태")

    def s_P0_04(self):
        self.t += P["consec"] * 0.2
        if not all(r.tracking for r in self.w.robots.values()):
            self.operator("위치 추적 안 됨")
        self.go("P0-02b", "4대 tracking, 3번 연속 안정")

    def s_P0_02b(self):
        ok, n = self.vision("object_inventory", "mechdog-01")
        if not ok:
            self.operator("도면과 현장 물체 불일치")
        self.go("P0-05", f"container·doll 위치 도면과 일치 ({n}프레임)")

    def s_P0_05(self):
        self.zone_queue = sorted(self.w.zones)
        e = self.w.earthwork
        rows, y = [], self.w.storage[1]
        top = e.cy + e.half
        while y < top - 1e-6:
            y = min(y + P["segment_m"], top)
            rows.append(round(y, 3))
        self.sweep_rows = rows
        self.t += 0.5
        self.go("P0-06", f"공정 계획: 구역 순서 {self.zone_queue}, 밀기 {len(rows)}구간")

    def s_P0_06(self):
        self.t += 1.0
        self.go("P1-01", "site/order start 수신")

    # ---------- P1 판대기 회수
    def s_P1_01(self):
        self.go("P1-02", f"도면의 판대기 좌표 {self.w.storage}")

    def _plank_slots(self, center) -> dict[str, tuple[float, float]]:
        n, L = 4, self.w.plank_len
        xs = [center[0] - L / 2 + L * (i + 0.5) / n for i in range(n)]
        y = center[1] - P["sonar_stop_m"]
        return {rid: (xs[i], y) for i, rid in enumerate(sorted(self.w.robots))}

    def s_P1_02(self):
        self.goals = self._plank_slots(self.w.plank)
        self.go("P1-03a", "4개 접근 목표, 장애물과 안 겹침")

    def s_P1_03a(self):
        self.nav_plan(self._all())
        self.go("P1-03b", "4대 경로 생성 성공 (nav/status planned)")

    def s_P1_03b(self):
        missing = self.move(self._all(), self.goals, noise="nav")
        if missing:
            self._group_dropout(missing)
        off = self._arrive(self._all(), self.goals)
        if off:
            self.operator(f"접근 위치 도착 실패 {off}")
        self.go("P1-04", "4대 모두 목표 10 cm 안")

    def s_P1_04(self):
        for r in self.w.robots.values():
            r.heading_deg = 90.0
        self.t += 3.0
        self._keep_line(self._all(), (0.0, 1.0), "P1-04 정렬")
        self.go("P1-05a", "일렬, 앞뒤 5 cm·방향 5° 안 3번 연속")

    def s_P1_05a(self):
        rids = self._all()
        missing = self.move(rids, {rid: (self.w.robots[rid].x, self.w.robots[rid].y + P["attach_m"]) for rid in rids},
                            noise="group")
        if missing:
            self._group_dropout(missing)
        self.w.plank = (sum(self.w.robots[r].x for r in rids) / len(rids), self.w.plank[1])
        self.go("P1-05b", "초음파 멈춤 후 붙기 전진 4대 completed")

    def s_P1_05b(self):
        self.t += 2.0
        self.go("P2-01", "관리자 승인 (site/order approve)")

    # ---------- P2 협동 토공 정리
    def _push_to(self, y_target: float):
        """판대기를 y_target 까지 민다 (로봇 4대 + 판대기). 지나간 잔재는 판대기 앞으로 밀려 구역 밖으로 나감."""
        y0 = self.w.plank[1]
        rids = self._all()
        goals = {rid: (self.w.robots[rid].x, self.w.robots[rid].y + (y_target - y0)) for rid in rids}
        px0 = self.w.plank[0]
        missing = self.move(rids, goals, noise="group")
        if missing:
            self._group_dropout(missing)
        # 판대기는 4대 평균 위치를 따라감 (모두 왼쪽으로 밀리면 판대기도 왼쪽으로 감)
        px1 = sum(self.w.robots[r].x for r in rids) / len(rids)
        self.w.plank = (px1, y_target)
        pxm = (px0 + px1) / 2
        x0, x1 = pxm - self.w.plank_len / 2, pxm + self.w.plank_len / 2
        for d in self.w.debris:
            if x0 <= d[0] <= x1 and y0 <= d[1] <= y_target:
                if d[2] > 0:
                    d[2] -= 1
                    continue
                d[1] = self.w.earthwork.cy + self.w.earthwork.half + 0.15   # 구역 밖으로 밀려 나감

    def _group_dropout(self, missing: list[str]):
        """P1~P3 판대기 작업 중 이탈: 전원 정지 후 관리자 알림 (3대로 계속할지는 미정)."""
        self.note(f"응답 없음 {missing} → 전원 STOP")
        self.operator(f"판대기 작업 중 로봇 이탈 {missing} (3대로 계속할지 팀장님 확인 필요)")

    def s_P2_01(self):
        start = self.w.earthwork.cy - self.w.earthwork.half
        self._push_to(start)
        self.seg_i = 0
        self.go("P2-02", "판대기 중심이 시작선 10 cm 안")

    def s_P2_02(self):
        rids = self._all()
        ok, missing, waited = self.responses(rids)
        if not ok:
            self._group_dropout(missing)
        self.t -= waited   # 응답 시간은 다음 이동에 포함되므로 두 번 세지 않음
        self.go("P2-03", f"4대 accepted ({waited:.2f}s ≤ {P['resp_wait_s']}s)")

    def s_P2_03(self):
        rows = [y for y in self.sweep_rows if y > self.w.plank[1] + 1e-6]
        if not rows:
            self.go("P2-04a", "정리 경로 끝")
            return
        self._push_to(rows[0])
        self._keep_line(self._all(), (0.0, 1.0), "P2-03 구간 밀기")
        if len(rows) > 1:
            self.go("P2-02", f"구간 완료 y={rows[0]:.2f}, 줄 유지 → 다음 구간")
        else:
            self.go("P2-04a", "정리 경로 끝, 줄 유지")

    def s_P2_04a(self):
        rids = self._all()
        self.move(rids, {rid: (self.w.robots[rid].x, self.w.robots[rid].y - P["back_m"]) for rid in rids}, backward=True)
        self.go("P2-04b", "4대 20 cm 후진 완료")

    def s_P2_04b(self):
        cam = min(self.avail(), key=lambda r: dist(r.pos, (self.w.earthwork.cx, self.w.earthwork.cy))).rid
        n, frames = self.vision("debris_count", cam)
        if n == 0:
            self.go("P3-01", f"{cam} 카메라: 구역 안 ball 0개 ({frames}프레임)")
        else:
            self.go("P2-05a", f"{cam} 카메라: 구역 안 ball {n}개 ({frames}프레임)")

    def s_P2_05a(self):
        if self.rework >= P["rework_max"]:
            self.operator(f"재작업 {self.rework}번 후에도 잔재 남음", decision="P3 진행")
            self.go("P3-01", "관리자 결정: 남은 잔재 보고 후 반납 진행")
            return
        self.rework += 1
        self.t += 0.5
        self.go("P2-05b", f"재작업 {self.rework}번째 경로 생성")

    def s_P2_05b(self):
        start = self.w.earthwork.cy - self.w.earthwork.half
        rids = self._all()
        # 판대기에 다시 붙어서 시작선까지 끌고 뒤로 (단순화)
        self.move(rids, {rid: (self.w.robots[rid].x, self.w.robots[rid].y + P["back_m"]) for rid in rids}, noise="fine")
        back = self.w.plank[1] - start
        self.move(rids, {rid: (self.w.robots[rid].x, self.w.robots[rid].y - back) for rid in rids},
                  backward=True, noise="group")
        # 남은 잔재가 판대기 폭 밖이면 판대기를 옆으로 옮겨야 함: 옆걸음이 안 돼서 방법 미정 → 시간만 계산
        left = [d for d in self.w.debris if self.w.earthwork.contains((d[0], d[1]))]
        cx = self.w.plank[0]
        if left:
            want = min(max(sum(d[0] for d in left) / len(left), self.w.earthwork.cx - 0.3), self.w.earthwork.cx + 0.3)
            shift = want - cx
            if abs(shift) > 0.05:
                if self._fire_once("sideways"):
                    self.warnings.append("P2-05b: 판대기를 옆으로 옮기는 방법 미정 (옆걸음 불가) — 판 밀기 담당 확인 필요")
                self.note(f"판대기 옆으로 {shift * 100:+.0f} cm 옮김 (방법 미정, 90° 회전 2번 + 이동 시간으로 계산)")
                self.t += 2 * 90 / P["turn_dps"] + abs(shift) / P["speed_mps"]
                cx = want
        self.w.plank = (cx, start)
        slots = self._plank_slots(self.w.plank)
        slots = {rid: (x, y + P["attach_m"]) for rid, (x, y) in slots.items()}
        self.move(rids, slots, noise="nav")
        off = self._arrive(rids, slots)
        if off:
            self.operator(f"재작업 위치 도착 실패 {off}")
        self._keep_line(rids, (0.0, 1.0), "P2-05b 재정렬")
        self.go("P2-02", "다시 정렬·붙기 완료")

    # ---------- P3 판대기 반납
    def s_P3_01(self):
        self.nav_plan(self._all())
        self.go("P3-02", "판대기와 함께 갈 복귀 경로 생성")

    def s_P3_02(self):
        # 판대기를 잡고 뒤로 끌고 간다고 가정 (결속 방법 미정)
        y_from, y_to = self.w.plank[1], self.w.storage[1]
        n = max(1, math.ceil(abs(y_from - y_to) / P["segment_m"]))
        rids = self._all()
        for i in range(n):
            ok, missing, _ = self.responses(rids)
            if not ok:
                self._group_dropout(missing)
            dy = (y_to - y_from) / n
            self.move(rids, {rid: (self.w.robots[rid].x, self.w.robots[rid].y + dy) for rid in rids},
                      backward=True, noise="group")
            self.w.plank = (self.w.plank[0], self.w.plank[1] + dy)
            self._keep_line(rids, (0.0, 1.0), "P3-02 복귀")
        self.go("P3-03a", f"{n}구간 복귀, 판대기 중심이 보관 위치 10 cm 안")

    def s_P3_03a(self):
        self.t += 3.0
        self.go("P3-03b", "판대기 방향 보관 방향과 5° 안")

    def s_P3_03b(self):
        rids = self._all()
        self.move(rids, {rid: (self.w.robots[rid].x, self.w.robots[rid].y - P["back_m"]) for rid in rids}, backward=True)
        self.go("P3-04", "4대 20 cm 후진(분리) 완료")

    def s_P3_04(self):
        cam = min(self.avail(), key=lambda r: dist(r.pos, (self.w.earthwork.cx, self.w.earthwork.cy))).rid
        self.move([cam], {cam: (self.w.earthwork.cx, self.w.earthwork.cy - self.w.earthwork.half - 0.2)})
        n, frames = self.vision("debris_count", cam)
        if n:
            self.operator(f"토공 구역 ball {n}개 남음", decision="P4 진행")
        self.go("P4-01", f"토공 결과 ball {n}개 ({frames}프레임)")

    # ---------- P4 배정 (구역마다)
    def s_P4_01(self):
        if not self.zone_queue:
            self.zone = None
            self.go("P6-01a", f"남은 구역 없음 (완료 {self.zones_done})")
            return
        self.zone = self.zone_queue.pop(0)
        self.go("P4-03", f"다음 구역 {self.zone}")

    def s_P4_03(self):
        if len(self.avail()) < 2:
            self.t += P["robot_wait_s"]
            if len(self.avail()) < 2:
                self.operator("작업 가능 로봇 2대 미만")
        self.go("P4-04a", f"작업 가능 로봇 {len(self.avail())}대 (2대 이상)")

    def s_P4_04a(self):
        z = self.w.zones[self.zone]
        sp = min(self.avail(), key=lambda r: (dist(r.pos, (z.cx, z.cy)), r.rid))
        sp.role = "spotter"
        self.spotter = sp.rid
        self.responses([sp.rid])
        self.go("P4-04b", f"스포터 {sp.rid} (구역 {self.zone} 에 가장 가까움, 동점은 번호 작은 쪽)")

    def s_P4_04b(self):
        z = self.w.zones[self.zone]
        obs = (z.cx + z.half + 0.25 if z.cx + z.half + 0.25 < FIELD_M else z.cx - z.half - 0.25, z.cy - 0.3)
        self.move([self.spotter], {self.spotter: obs}, noise="nav")
        if self._arrive([self.spotter], {self.spotter: obs}):
            self.operator("스포터 관측 위치 도착 실패")
        self.go("P4-02", f"스포터 관측 위치 {tuple(round(v, 2) for v in obs)} 도착")

    def s_P4_02(self):
        mat = next(m for m in self.w.materials.values() if m.target_zone == self.zone)
        self.mat = mat.mid
        size, frames = self.vision("material_size", self.spotter, mid=mat.mid)
        self.need = LABORERS[size]
        self.go("P4-05", f"{mat.mid} 크기 {size} → 레이버러 {self.need}대 ({frames}프레임)")

    def s_P4_05(self):
        mat = self.w.materials[self.mat]
        cands = sorted((r for r in self.avail() if r.rid != self.spotter),
                       key=lambda r: (dist(r.pos, mat.pos), r.rid))
        if len(cands) < self.need:
            self.t += P["laborer_wait_s"]
            cands = sorted((r for r in self.avail() if r.rid != self.spotter),
                           key=lambda r: (dist(r.pos, mat.pos), r.rid))
            if len(cands) < self.need:
                self.operator(f"레이버러 {self.need}대 필요, 가능 {len(cands)}대 (구역 {self.zone})")
        self.laborers = [r.rid for r in cands[: self.need]]
        for rid in self.laborers:
            self.w.robots[rid].role = "laborer"
        self.responses(self.laborers)
        self.go("P5-02a", f"레이버러 {self.laborers}")

    # ---------- P5 이송
    def _mat_slots(self) -> dict[str, tuple[float, float]]:
        m = self.w.materials[self.mat]
        n = len(self.laborers)
        return {rid: (m.x - 0.12 * (n - 1) / 2 + 0.12 * i, m.y - 0.15) for i, rid in enumerate(self.laborers)}

    def s_P5_02a(self):
        self.nav_plan(self.laborers)
        self.go("P5-02b", "레이버러 전원 경로 생성")

    def s_P5_02b(self):
        slots = self._mat_slots()
        missing = self.move(self.laborers, slots, noise="nav")
        if missing:
            return self._laborer_dropout(missing)
        off = self._arrive(self.laborers, slots)
        if off:
            self.operator(f"자재 앞 도착 실패 {off}")
        self.go("P5-02c", "레이버러 전원 자재 앞 10 cm 안")

    def s_P5_02c(self):
        m = self.w.materials[self.mat]
        z = self.w.zones[m.target_zone]
        d = dist(m.pos, (z.cx, z.cy)) or 1.0
        self.t += 2.0
        self._keep_line(self.laborers, ((z.cx - m.x) / d, (z.cy - m.y) / d), "P5-02c 자재 앞 정렬")
        self.go("P5-03", "정렬 오차 안 3번 연속")

    def s_P5_03(self):
        t0 = self.t
        while True:
            clear, frames = self.vision("path_clear", self.spotter)
            if clear:
                break
            if self.t - t0 > P["path_clear_wait_s"]:
                self.operator("경로 위 인형이 계속 보임")
            self.t += 1.0
        waited = f", {self.t - t0:.1f}s 대기" if self.t - t0 > 1.0 else ""
        self.go("P5-04", f"스포터 카메라 경로 위 doll 없음 3번 연속 → process/approval 발행{waited}")

    def s_P5_04(self):
        for attempt in range(3):
            ok, missing, waited = self.responses(self.laborers)
            if ok:
                self.go("P5-05a", f"레이버러 전원 approval/ack ({waited:.2f}s)")
                return
            self.note(f"ack 없음 {missing}, 승인 재발행 {attempt + 1}")
        return self._laborer_dropout(missing)

    def _laborer_dropout(self, missing: list[str]):
        """P4~P5 이탈: 그 로봇을 빼고 P4-03 부터 다시 배정 (같은 구역)."""
        for rid in missing:
            self.excluded.add(rid)
        self.note(f"레이버러 이탈 {missing} → 빼고 재배정")
        self._release_roles()
        self.zone_queue.insert(0, self.zone)
        self.go("P4-01", f"E3 로봇 이탈 {missing}")

    def s_P5_05a(self):
        m = self.w.materials[self.mat]
        z = self.w.zones[m.target_zone]
        d = dist(m.pos, (z.cx, z.cy))
        if z.contains(m.pos):
            self.go("P5-05b", "자재가 목표 구역 안")
            return
        step = min(P["segment_m"], d)
        ux, uy = (z.cx - m.x) / d, (z.cy - m.y) / d
        ok, missing, _ = self.responses(self.laborers)
        if not ok:
            return self._laborer_dropout(missing)
        before = {rid: self.w.robots[rid].pos for rid in self.laborers}
        self.move(self.laborers, {rid: (self.w.robots[rid].x + ux * step, self.w.robots[rid].y + uy * step)
                                  for rid in self.laborers}, noise="group")
        # 자재는 레이버러들의 평균 이동만큼 감
        n = len(self.laborers)
        m.x += sum(self.w.robots[r].x - before[r][0] for r in self.laborers) / n
        m.y += sum(self.w.robots[r].y - before[r][1] for r in self.laborers) / n
        self._keep_line(self.laborers, (ux, uy), "P5-05a 공동 이송")
        self.go("P5-05a", f"구간 {step:.2f} m 완료, 남은 {max(0.0, d - step):.2f} m")

    def s_P5_05b(self):
        self.go("P5-06", "레이버러 전원 목표 구역 도착")

    def s_P5_06(self):
        ok, frames = self.vision("material_arrival", self.spotter, mid=self.mat)
        if not ok:
            self.operator("자재 도착 확인 실패")
        self.go("P5-07", f"스포터 카메라 container 목표 구역 안 3번 연속 ({frames}프레임) → 완료 승인")

    def s_P5_07(self):
        self.zones_done.append(self.zone)
        self._release_roles()
        self.go("P4-01", f"구역 {self.zone} 완료, 역할 해제")

    # ---------- P6 종료
    def s_P6_01a(self):
        left = sum(1 for d in self.w.debris if self.w.earthwork.contains((d[0], d[1])))
        missing = [z for z in self.w.zones if not any(
            m.target_zone == z and self.w.zones[z].contains(m.pos) for m in self.w.materials.values())]
        self.t += 3 * P["frame_s"] * (1 + len(self.w.zones))
        if left or missing:
            self.operator(f"최종 점검 차이: 잔재 {left}개, 자재 없는 구역 {missing}", decision="결과에 기록하고 종료")
        self.go("P6-01b", f"토공 ball {left}개, 구역 {sorted(self.w.zones)} container 확인")

    def s_P6_01b(self):
        self.go("P6-02a", "최종 결과 기록 발행")

    def s_P6_02a(self):
        self.responses([r.rid for r in self.w.robots.values() if r.connected])
        self.go("P6-02b", "4대 정지·대기")

    def s_P6_02b(self):
        self.t += 1.0
        self.status = "done"
        self.note("site/result/ack 수신 → 종료")

    # ---------- 실행
    def run(self, max_steps: int = 2000) -> dict:
        steps = 0
        try:
            while self.status == "running" and steps < max_steps:
                steps += 1
                self.visits[self.state] = self.visits.get(self.state, 0) + 1
                if self.inject():
                    continue
                getattr(self, "s_" + self.state.replace("-", "_"))()
        except Abort:
            pass
        if steps >= max_steps:
            self.status = "stuck"
        return {"scenario": self.sc, "status": self.status, "end_state": self.state,
                "sim_time_s": round(self.t, 1), "transitions": sum(1 for r in self.log if "to" in r),
                "zones_done": self.zones_done, "warnings": self.warnings, "visits": self.visits,
                "drift": self.drift, "retries": self.retries, "realigns": self.realigns, "reworks": self.rework}


# ---------------------------------------------------------------- CLI
def save(out: Path | None, eng: Engine, summary: dict):
    if out is None:
        return None
    out.mkdir(parents=True, exist_ok=True)
    p = out / f"{summary['scenario']}.jsonl"
    with p.open("w", encoding="utf-8") as f:
        for rec in eng.log:
            f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        f.write(json.dumps({"summary": summary}, ensure_ascii=False) + "\n")
    return p


def out_dir(args) -> Path | None:
    if args.no_save:
        return None
    return Path(args.out) / datetime.now().strftime("%Y-%m-%d-%H%M%S")


def cmd_states(args):
    for sid, name in STATES:
        print(f"{sid:7s} {name}")


def cmd_run(args):
    if args.scenario not in SCENARIOS:
        sys.exit(f"시나리오 없음: {args.scenario} (가능: {', '.join(SCENARIOS)})")
    print(f"[{args.scenario}] {SCENARIOS[args.scenario]}" + (" + 이동 오차" if args.drift else ""))
    eng = Engine(args.scenario, args.seed, verbose=True, drift=args.drift)
    s = eng.run()
    p = save(out_dir(args), eng, s)
    print(f"\n결과: {s['status']} @ {s['end_state']}, 흉내 시간 {s['sim_time_s']} s "
          f"({s['sim_time_s'] / 60:.1f} 분), 전이 {s['transitions']}번, 완료 구역 {s['zones_done']}")
    if args.drift:
        print(f"도착 보정 {s['retries']}번, 줄 재정렬 {s['realigns']}번, 잔재 재작업 {s['reworks']}번")
    for w in s["warnings"]:
        print(f"  관리자 알림: {w}")
    if p:
        print(f"기록: {p}")


def cmd_check(args):
    od = out_dir(args)
    fails = 0
    print(f"{'시나리오':14s} {'결과':5s} {'끝 상태':24s} {'시간(분)':>8s} {'전이':>5s}  설명")
    for sc in SCENARIOS:
        eng = Engine(sc, args.seed, verbose=False)
        s = eng.run()
        save(od, eng, s)
        exp_status, exp_state, must, never = EXPECT[sc]
        problems = []
        if s["status"] != exp_status or s["end_state"] != exp_state:
            problems.append(f"끝 {s['status']}@{s['end_state']} (기대 {exp_status}@{exp_state})")
        problems += [f"{m} 안 지남" for m in must if m not in s["visits"]]
        problems += [f"{n} 지나면 안 됨" for n in never if n in s["visits"]]
        ok = not problems
        fails += not ok
        end = f"{s['status']}@{s['end_state']}"
        print(f"{sc:14s} {'PASS' if ok else 'FAIL':5s} {end:24s} {s['sim_time_s'] / 60:8.1f} {s['transitions']:5d}  "
              f"{SCENARIOS[sc]}")
        for pr in problems:
            print(f"{'':20s}! {pr}")
        # 정상 흐름은 재작업(P2-05a·b) 빼고 모든 상태를 지나야 한다
        unvisited = [sid for sid, _ in STATES if sid not in s["visits"] and sid not in ("P2-05a", "P2-05b")] \
            if sc == "normal" else []
        if unvisited:
            print(f"{'':20s}! normal 에서 안 지난 상태: {unvisited}")
            fails += 1
    if od:
        print(f"\n기록: {od}")
    print(f"\n{len(SCENARIOS) - fails}/{len(SCENARIOS)} PASS")
    sys.exit(1 if fails else 0)


def cmd_drift(args):
    """정상 시나리오를 이동 오차를 넣어 여러 번 돌려 결과를 센다."""
    od = out_dir(args)
    res = []
    for k in range(args.runs):
        eng = Engine("normal", args.seed + k, verbose=False, drift=True)
        s = eng.run()
        s["scenario"] = f"drift-seed{args.seed + k}"
        save(od, eng, s)
        res.append(s)
    done = [s for s in res if s["status"] == "done"]
    clean = [s for s in done if not s["warnings"]]
    print(f"이동 오차 모드 {args.runs}번 (직진 1 m 당 왼쪽 {P['drift_per_m'][0] * 100:.0f}~{P['drift_per_m'][1] * 100:.0f} cm, "
          f"경로 이동 끝 오차 σ {P['nav_err_m'] * 100:.0f} cm, 줄 허용 {P['align_tol_m'] * 100:.0f} cm)")
    print(f"  P6 까지 끝남: {len(done)}/{args.runs} (관리자 알림 없이 {len(clean)})")

    def avg(key, rows):
        return sum(r[key] for r in rows) / len(rows) if rows else 0.0
    print(f"  평균 시간 {avg('sim_time_s', res) / 60:.1f} 분, 도착 보정 {avg('retries', res):.1f}번, "
          f"줄 재정렬 {avg('realigns', res):.1f}번, 잔재 재작업 {avg('reworks', res):.1f}번")
    stops: dict[str, int] = {}
    for s in res:
        if s["status"] != "done":
            stops[s["end_state"]] = stops.get(s["end_state"], 0) + 1
    if stops:
        print(f"  멈춘 곳: {stops}")
    warns: dict[str, int] = {}
    for s in res:
        for w in s["warnings"]:
            key = w.split(":")[0] + ": " + w.split(":", 1)[1].split("(")[0].split(",")[0].strip()[:40]
            warns[key] = warns.get(key, 0) + 1
    for k, v in sorted(warns.items(), key=lambda kv: -kv[1]):
        print(f"  관리자 알림 {v}번  {k}")
    if od:
        print(f"기록: {od}")


def main():
    ap = argparse.ArgumentParser(description="공정 상태 머신 흐름 테스트 (가짜 로봇 4대, P0~P6)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default="data/process_sim")
    ap.add_argument("--no-save", action="store_true", help="기록 파일을 남기지 않음")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("states", help="상태 목록").set_defaults(fn=cmd_states)
    r = sub.add_parser("run", help="시나리오 하나 실행 (전이 출력)")
    r.add_argument("scenario", nargs="?", default="normal", help=", ".join(SCENARIOS))
    r.add_argument("--drift", action="store_true", help="이동 오차를 넣음 (옆 밀림, 도착 오차)")
    r.set_defaults(fn=cmd_run)
    d = sub.add_parser("drift", help="정상 시나리오를 이동 오차를 넣어 여러 번 실행, 결과 집계")
    d.add_argument("--runs", type=int, default=20)
    d.set_defaults(fn=cmd_drift)
    sub.add_parser("check", help="모든 시나리오 실행 + 기대 결과 비교").set_defaults(fn=cmd_check)
    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    main()

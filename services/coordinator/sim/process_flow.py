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

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "dashboard"))
from dashboard import formation as FM  # noqa: E402  (12-02 v2: 운반 대형·블레이드 장착 자세 — 대시보드와 같은 계산)

# ---------------------------------------------------------------- 임시값 (상태 머신 문서와 같음)
P = {
    "speed_mps": 0.16,        # 직진 (이성민 측정 약 16 cm/s)
    "turn_dps": 10.0,         # 회전 (이성민 측정 약 10 °/s)
    "back_mps": 0.068,        # 후진 step 50 (이성민 측정 6.8 cm/s, step 100 후진은 사용 금지)
    "resp_s": (0.34, 0.98),   # 명령 응답 왕복 p50~p95 (이수민 측정)
    "resp_wait_s": 2.0,       # 여러 대 응답 대기 (P2-02, P5-04). 넘으면 재발행
    "link_lost_s": 5.0,       # 이 시간 동안 신호가 없으면 로봇 이탈(고장)로 판정 (2026-11-18 팀장님 기준)
    "arrive_tol_m": 0.10,     # 도착 허용 오차
    "align_tol_m": 0.05,      # 판대기 줄 앞뒤 차이
    "align_tol_deg": 5.0,
    "consec": 3,              # N번 연속 같은 결과
    "rework_max": 2,          # 잔재 재작업 최대
    "nav_retry": 2,
    "segment_m": 0.30,        # 판 밀기·공동 이송 한 구간 (성민님과 정할 값)
    "back_m": 0.20,           # 판대기에서 물러나기
    "approach_m": 0.25,       # 판대기·자재 앞 접근 거리 (일반 이동 16.5 cm 제한·근접 잠금 30 cm 안쪽은 DOCK 으로)
    "dock_m": 0.21,           # DOCK 전진 거리 (25 cm → 4 cm, 실험으로 정함)
    "cam_fov_deg": 31.0,      # 스포터 카메라 가로 화각 (2026-11-18 실측: 1 m 앞에서 보이는 폭 55 cm → 31°)
    "cam_range_m": 1.5,       # 스포터 카메라로 container 를 판정할 수 있는 거리 (임시값, 실측 필요)
    "battery_min": 0.30,
    "robot_wait_s": 30.0,     # P4-03 작업 가능 로봇 부족 시 대기
    "laborer_wait_s": 60.0,   # P4-05 레이버러 부족: 이 시간이 지나면 관리자에게 알림 (대기는 계속)
    "laborer_wait_max_s": 600.0,  # 시뮬레이터 전용: 이만큼 기다려도 안 오면 대기 상태로 끝냄 (실제는 계속 대기)
    "wait_step_s": 5.0,       # 대기 중 다시 확인하는 간격
    "path_clear_wait_s": 30.0,
    "frame_s": 0.15,          # 판정 1프레임 (인식 약 6.7~8.1 fps)
    "inventory_tol_m": 0.30,  # P0-02b 도면과 실제 위치 차이
    "realign_max": 3,         # 줄 재정렬 최대
    # 오차 모드(--drift) 전용
    "drift_per_m": (0.12, 0.20),  # 직진 1 m 당 왼쪽 밀림 (이성민 측정 약 0.16, 로봇별 차이는 가정)
    "dock_drift_per_m": 0.107,    # 느린 전진(DOCK 대신 step 30) 1 m 당 왼쪽 밀림 (2026-11-18 이수민 측정: 22.4 cm 에 2.4 cm, 5번)
    "fwd_err_frac": 0.03,     # 직진 거리 오차 (이성민 측정: 1 m 에서 배터리에 따라 최대 +7%)
    "lat_noise_m": 0.01,      # 한 번 이동마다 옆 잡음
    "nav_err_m": 0.06,        # 경로 이동(Part B) 끝 위치 오차 (가정, Part B 실측 필요)
    "fine_err_m": 0.015,      # 짧은 보정 이동 끝 오차 (가정)
    # 토공 방식 (2026-11-18 팀장님 결정: 개별 블레이드)
    "earthwork": "blade",     # blade: 로봇마다 블레이드 (판 가지러 가기·반납 없음) | plank: 긴 판 하나를 4대가 같이
    "blade_w": 0.38,          # 블레이드 폭 (지그재그 대형이라 줄 간격 30 cm 보다 넓게 겹침, `bladefit` 결과)
    "blade_stagger_m": 0.20,  # 지그재그 대형: 2·4번 로봇이 1·3번보다 이만큼 뒤 (블레이드가 옆과 안 닿게)
    "lane_deadband_m": 0.05,  # 블레이드 줄 복귀: 줄에서 이보다 많이 벗어났을 때만 고침 (작은 오차는 측정 잡음이 더 큼)
    # 판대기 쏠림 대책 (2026-11-18 비교용)
    "plank_len_m": 1.2,       # 판대기 길이 (토공 구역 폭 1.2 m)
    "push_comp": "feedback",  # none | fleet (밀릴 만큼 미리 오른쪽으로) | feedback (구간마다 중심선으로 되돌아가게) | both
    "drift_est_per_m": 0.16,  # fleet 보정에 쓰는 밀림 추정값 (로봇 4대 평균, 이성민 측정)
    "pose_err_m": 0.03,       # feedback 보정이 쓰는 위치 측정 오차 (가정, Part B 실측 필요)
}
LABORERS = {"small": 1, "medium": 2, "large": 3}
FIELD_M = 3.0

STATES = [
    ("P0-01", "도면 수신"), ("P0-02a", "도면 형식 검사"), ("P0-03a", "로봇 연결 확인"),
    ("P0-03b", "로봇 준비 확인"), ("P0-04", "시작 위치 확인"), ("P0-02b", "현장 물체 확인"),
    ("P0-05", "공정 계획 생성"), ("P0-06", "시작 승인 대기"),
    ("P1-01", "블레이드 확인 (긴 판: 판대기 위치)"), ("P1-02", "출발 위치 계산"), ("P1-03a", "접근 경로 생성"),
    ("P1-03b", "출발 위치로 이동"), ("P1-04", "일렬 정렬"), ("P1-05a", "판대기에 붙기 (긴 판)"),
    ("P1-05b", "작업 가능 승인"),
    ("P2-01", "토공 구역 진입"), ("P2-02", "구간 명령 동시 발행"), ("P2-03", "구간 밀기"),
    ("P2-04a", "물러나기"), ("P2-04b", "잔재 확인"), ("P2-05a", "재작업 경로 생성"),
    ("P2-05b", "재작업 시작"),
    ("P3-01", "토공 마무리 (긴 판: 복귀 경로)"), ("P3-02", "판대기와 함께 복귀 (긴 판)"), ("P3-03a", "판대기 최종 정렬 (긴 판)"),
    ("P3-03b", "분리 (긴 판)"), ("P3-04", "토공 정리 결과 검증"),
    ("P4-01", "다음 작업 구역 선정"), ("P4-03", "작업 가능 로봇 확인"), ("P4-04a", "스포터 선정"),
    ("P4-04b", "스포터 관측 위치로 이동"), ("P4-02", "자재 크기 등급 판단"), ("P4-05", "레이버러 선정"),
    ("P5-02a", "레이버러 경로 생성"), ("P5-02b", "자재로 이동"), ("P5-02c", "자재 주변 정렬"),
    ("P5-03", "작업 승인 신호 발행"), ("P5-04", "레이버러 승인 확인"), ("P5-05a", "공동 이송 구간 이동"),
    ("P5-05b", "목표 구역 도착"), ("P5-06", "도착 확인"), ("P5-07", "역할 해제·구역 완료"),
    ("P7-01", "다음 호퍼 작업 선정"), ("P7-02", "호퍼 역할 배정 (스포터·레이버러)"),
    ("P7-03", "호퍼 위치로 이동 (관찰 위치·출발점)"), ("P7-04", "호퍼 작업 실행 (작업 로봇 controller)"),
    ("P7-05", "호퍼 결과 확인·역할 해제"),
    ("P6-01a", "최종 점검 관측"), ("P6-01b", "결과 확정"), ("P6-02a", "로봇 종료 상태"),
    ("P6-02b", "결과 저장"),
]
STATE_NAMES = dict(STATES)
PLANK_ONLY = {"P1-05a", "P3-02", "P3-03a", "P3-03b"}   # 긴 판 방식에서만 지나는 상태


def dist(a, b) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


# 호퍼 로컬 좌표 (services/localization/src/localization/robot/hopper_local.py 와 같은 정의, 같은 값):
#   원점 = 입구 가운데 (지도 hopper 항목의 x, y 로 가정), +u = heading_deg (로봇이 지나가는 방향)
HOPPER_STAGING_M = 0.45        # 작업 로봇 출발점: 축 위 입구 앞
HOPPER_SPOTTER_BACK_M = 1.05   # 관찰 로봇: 축 위 입구 뒤 (11-30 시야 계산: 옆으로 비키면 다리 8 이 가려짐)
HOPPER_SPOTTER_BACKS = (1.05, 0.95, 0.90)   # 지도 안에 안 들어가면 차례로 (0.9 m 미만은 1호기가 다리를 가림)
FIELD_MARGIN_M = 0.15          # 로봇 중심이 벽에서 이만큼 안쪽이어야 (몸 반폭 + 여유)


def hopper_site(h: dict, field: tuple[float, float] | None = None) -> dict:
    """지도 hopper {id, x, y, heading_deg, width_m?} → 출발점·관찰 위치 (지도 좌표, 호퍼 기준 상대 위치로만 계산).
    field (W, H) 가 있으면 지도 밖 위치를 거른다: 관찰 위치는 HOPPER_SPOTTER_BACKS 차례로, 다 밖이면 spotter=None
    (11-30 E2E: 300x270 지도 가장자리 호퍼에서 1.05 m 뒤가 지도 밖 → 관찰 로봇이 못 가고 관리자 알림)."""
    a = math.radians(float(h["heading_deg"]))
    ux, uy = math.cos(a), math.sin(a)
    x, y = float(h["x"]), float(h["y"])

    def inside(p):
        if field is None:
            return True
        return FIELD_MARGIN_M <= p[0] <= field[0] - FIELD_MARGIN_M and FIELD_MARGIN_M <= p[1] <= field[1] - FIELD_MARGIN_M

    staging = (x - HOPPER_STAGING_M * ux, y - HOPPER_STAGING_M * uy)
    spotter, back = None, None
    for b in HOPPER_SPOTTER_BACKS:
        p = (x - b * ux, y - b * uy)
        if inside(p):
            spotter, back = p, b
            break
    problems = []
    if not inside(staging):
        problems.append("작업 로봇 출발점이 지도 밖")
    if spotter is None:
        problems.append(f"관찰 위치(축 위 {HOPPER_SPOTTER_BACKS[-1]}~{HOPPER_SPOTTER_BACKS[0]} m 뒤)가 지도 밖")
    return {**h, "staging": staging, "staging_heading_deg": float(h["heading_deg"]),
            "spotter": spotter, "spotter_back_m": back, "spotter_heading_deg": float(h["heading_deg"]),
            "problems": problems}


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
    stuck: bool = False      # 시험용: 길이 막혀 명령은 받지만 움직이지 못함
    blade_ok: bool = True    # 블레이드가 달려 있고 초음파 앞을 가리지 않음 (블레이드 방식)

    @property
    def pos(self):
        return (self.x, self.y)


@dataclass
class Zone:
    zid: str
    cx: float
    cy: float
    half: float = 0.25
    radius: float = 0.0     # > 0: 도착 판정을 원 (중심 거리 <= radius) 으로 — 도면 입력 흐름 (12-02, 반경 0.30 m)

    def contains(self, p) -> bool:
        if self.radius > 0:
            return (p[0] - self.cx) ** 2 + (p[1] - self.cy) ** 2 <= self.radius ** 2
        return abs(p[0] - self.cx) <= self.half and abs(p[1] - self.cy) <= self.half

    def inside_field(self) -> bool:
        if self.radius > 0:     # 원 목적지: 자재 중심이 지도 안이면 됨 (원 일부가 벽 밖이어도 판정엔 지장 없음)
            return 0.1 <= self.cx <= FIELD_M - 0.1 and 0.1 <= self.cy <= FIELD_M - 0.1
        return (self.half <= self.cx <= FIELD_M - self.half) and (self.half <= self.cy <= FIELD_M - self.half)

    def overlaps(self, o: "Zone") -> bool:
        if self.radius > 0 and o.radius > 0:
            return (self.cx - o.cx) ** 2 + (self.cy - o.cy) ** 2 < (self.radius + o.radius) ** 2
        if self.radius > 0 or o.radius > 0:     # 원 목적지 vs 사각 구역: 목적지 중심(자재 자리)이 사각 안(+0.1 m)이면 겹침
            c, sq = (self, o) if self.radius > 0 else (o, self)
            return abs(c.cx - sq.cx) < sq.half + 0.1 and abs(c.cy - sq.cy) < sq.half + 0.1
        return abs(self.cx - o.cx) < self.half + o.half and abs(self.cy - o.cy) < self.half + o.half


@dataclass
class Material:
    mid: str
    x: float
    y: float
    size: str
    target_zone: str
    w: float = 0.0          # 12-02 v2 고정 배치: 물체 크기 (x 폭, y 폭) — 0 이면 예전 방식(크기 없음)
    h: float = 0.0
    name: str = ""
    need: int = 0           # 시나리오 설정 운반 대수 (자재 1, 박스 A 2, 박스 B 3). 0 이면 크기 등급 판정으로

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
    # 2026-11-30 호퍼 작업 (site_link.apply_blueprint 가 지도의 hoppers[] 로 채움). 각 항목:
    #   {id, x, y, heading_deg, width_m, staging: (x, y), staging_heading_deg, spotter: (x, y), spotter_heading_deg}
    #   staging / spotter 는 호퍼 기준 상대 위치 (localization/robot/hopper_local.py 와 같은 정의) → 샘플맵 좌표 없음
    hoppers: list = field(default_factory=list)
    mission: str = "full"             # full: 토공 → 자재 → 호퍼 | hopper: 호퍼만 (지도에 호퍼만 있을 때)
    layout: dict | None = None        # 12-02 v2: 시연맵 고정 배치 (site_layout: 거치대·배출 구역·대형 설정·순서)
    zone_order: list = field(default_factory=list)


def make_world() -> World:
    # 출발 위치 = 판대기 앞 접근 위치 일렬, 판대기를 봄 (판대기 접근 때 회전·이동이 없어짐, 2026-11-18 비교 결과)
    # 블레이드 방식이면 2·4번은 지그재그 뒷줄에서 출발
    back = P["blade_stagger_m"] if P["earthwork"] == "blade" else 0.0
    robots = {f"mechdog-0{i}": Robot(f"mechdog-0{i}", 1.05 + 0.3 * (i - 1), 0.45 - P["approach_m"] - (back if i % 2 == 0 else 0.0))
              for i in range(1, 5)}
    zones = {"A": Zone("A", 0.5, 2.6), "B": Zone("B", 1.5, 2.6), "C": Zone("C", 2.5, 2.6)}
    earth = Zone("earthwork", 1.5, 1.3, half=0.6)
    debris = [[1.2, 1.1, 0], [1.6, 1.4, 0], [1.9, 1.6, 0]]
    mats = {
        "mat-A": Material("mat-A", 0.5, 2.0, "small", "A"),
        "mat-B": Material("mat-B", 1.5, 2.0, "medium", "B"),
        "mat-C": Material("mat-C", 2.5, 2.0, "large", "C"),
    }
    return World(robots, zones, earth, storage=(1.5, 0.45), plank_len=P["plank_len_m"], plank=(1.5, 0.45),
                 debris=debris, materials=mats, dolls=[])


# ---------------------------------------------------------------- 시나리오 (일부러 넣는 상황)
SCENARIOS = {
    "normal": "정상 흐름",
    "debris_rework": "1차 밀기 뒤 잔재 1개 남음 → 재작업 1번으로 해결",
    "debris_stuck": "잔재 1개가 계속 남음 → 재작업 2번 후 관리자 알림, 관리자가 진행 선택",
    "estop": "P5-05a(구역 B 이송 중) 비상정지 → 5초 뒤 관리자 재개",
    "zone_change": "구역 B 이송 중 관리자가 구역 B 위치를 변경 → P4-01 로 재배정",
    "doll_on_path": "구역 A 승인 전 경로 위에 인형 → 8초 뒤 치워짐",
    "dropout_p5": "구역 A 이송 중 레이버러 1대 끊김 → 남은 로봇으로 재배정, 구역 C 는 레이버러 부족으로 관리자 알림 후 계속 대기",
    "dropout_p2": "토공 밀기 중 1대 통신 끊김 → 전체 정지, 관리자 알림",
    "low_battery": "시작 전 1대 배터리 부족 → P0-03b 관리자 알림",
    "dropout_p5_return": "구역 A 이송 중 레이버러 1대 끊김 → 200초 뒤 다시 연결 → 구역 C 는 관리자 알림 후 기다렸다 출발",
    "material_hidden": "구역 A 첫 관측 위치에서 자재가 안 보임 → 다른 관측 위치에서 다시 봄",
    "hopper": "자재 구역 다 끝난 뒤 호퍼 1개: 스포터·레이버러 배정 → 이동 → 호퍼 작업 → 완료",
    "hopper_only": "지도에 호퍼만 (토공·자재 없음): 바로 호퍼 작업",
    "hopper_fail": "호퍼 작업이 RECOVERY_REQUIRED 로 끝남 → 관리자 알림 (재시도 안 함)",
}

# 기대 결과: (끝 상태 status, 끝 state, 꼭 지나야 하는 상태들, 지나면 안 되는 상태들)
EXPECT = {
    "normal": ("done", "P6-02b", ["P2-04b", "P3-04", "P5-07", "P6-02b"], ["P2-05a"]),
    "debris_rework": ("done", "P6-02b", ["P2-05a", "P2-05b"], []),
    "debris_stuck": ("done", "P6-02b", ["P2-05a"], []),
    "estop": ("done", "P6-02b", ["P5-05a"], []),
    "zone_change": ("done", "P6-02b", ["P4-04a"], []),
    "doll_on_path": ("done", "P6-02b", ["P5-03"], []),
    # 1대가 빠지면 대형 자재(레이버러 3 + 스포터 1 = 4대)는 못 옮김 → 관리자에게 알리고 계속 대기 (강행 안 함)
    "dropout_p5": ("waiting_robots", "P4-05", ["P4-03"], []),
    "dropout_p5_return": ("done", "P6-02b", ["P4-05"], []),
    "material_hidden": ("done", "P6-02b", ["P4-02"], []),
    "hopper": ("done", "P6-02b", ["P5-07", "P7-01", "P7-02", "P7-03", "P7-04", "P7-05"], []),
    "hopper_only": ("done", "P6-02b", ["P7-04", "P7-05"], ["P1-02", "P2-02", "P4-03"]),
    "hopper_fail": ("waiting_operator", "P7-05", ["P7-04"], ["P6-01a"]),
    "dropout_p2": ("waiting_operator", "P2-02", [], ["P3-01"]),
    "low_battery": ("waiting_operator", "P0-03b", [], ["P0-04"]),
}


# ---------------------------------------------------------------- 공정 엔진
class Abort(Exception):
    """관리자 판단이 필요해 멈춤."""


class Engine:
    def __init__(self, scenario: str, seed: int, verbose: bool, drift: bool = False, parallel: bool = False):
        self.w = make_world()
        self.blade = P["earthwork"] == "blade"
        self.lane_off = 0.0           # 블레이드 재작업 때 줄을 옆으로 비키는 양
        self.parallel = parallel      # 두 구역 동시 진행 허용 (스포터 한 자리에서 둘 다 보이고, 레이버러 수가 맞을 때)
        self.pair: tuple[str, str] | None = None
        self.pair_obs: tuple[tuple[float, float], float] | None = None
        self.jobs: list[tuple[str, str, int, list[str]]] = []   # (구역, 자재, 레이버러 수, 레이버러)
        self.obs_try = 0              # P4-02 관측 위치 후보 번호 (자재가 안 보이면 다음 후보로)
        self.force_vision: dict = {}  # 시험용 판정 결과 강제
        self.no_spotter: set[str] = set()   # 관측 위치에 못 간 스포터 (이번 구역에서 다시 안 고름)
        self.blocked: set[str] = set()      # 자재까지 못 간 레이버러 (이번 구역에서 다시 안 고름)
        self._extra_push = False
        self.sc = scenario
        self.hopper_queue: list | None = None   # P4-01 에서 처음 채움 (지도 적용 뒤)
        if scenario.startswith("hopper"):        # 시험용 현장: 자재 구역 위쪽에 호퍼 1개 (지나가는 방향 +y)
            self.w.hoppers = [hopper_site({"id": "hopper-01", "x": 1.5, "y": 1.6, "heading_deg": 90.0, "width_m": 0.38})]
            if scenario == "hopper_only":
                self.w.mission, self.w.zones, self.w.materials = "hopper", {}, {}
        self.hopper = None
        self.hopper_result: dict | None = None
        self.hoppers_done: list[str] = []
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
        if self.sc in ("dropout_p5", "dropout_p5_return") and self.state == "P5-05a" and self.zone == "A" \
                and self._fire_once("d5"):
            rid = self.laborers[0]
            self.w.robots[rid].connected = False
            self._dropped = (rid, self.t)
            self.note(f"E3 {rid} 통신 끊김")
        if self.sc == "dropout_p2" and self.state == "P2-02" and self._fire_once("d2"):
            self.w.robots["mechdog-02"].connected = False
            self.note("E3 mechdog-02 통신 끊김")
        return False

    def tick(self):
        """시간에 따라 일어나는 일 (대기 중에도 확인). 끊긴 로봇이 다시 연결되는 시나리오."""
        d = getattr(self, "_dropped", None)
        if self.sc == "dropout_p5_return" and d and self.t >= d[1] + 200.0:
            rid = d[0]
            self.w.robots[rid].connected = True
            self.excluded.discard(rid)
            self._dropped = None
            self.note(f"{rid} 다시 연결됨 (끊긴 지 {self.t - d[1]:.0f}s), 작업 가능 목록에 다시 넣음")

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
             noise: str | None = None, headings: dict | None = None) -> list[str]:
        """여러 대를 목표로 보낸다. 통신 끊긴 로봇은 움직이지 않음. 못 간 로봇 목록을 돌려준다.
        backward=True 면 돌지 않고 뒷걸음 (판대기에서 물러나기, 판대기 끌고 복귀).
        noise (오차 모드에서만): "nav" 경로 이동 끝 오차, "fine" 짧은 보정 이동,
        "group" 여럿이 같이 직진 (거리 오차 + 로봇별 왼쪽 밀림)."""
        ok, missing, _ = self.responses(rids)
        longest = 0.0
        for rid in rids:
            r = self.w.robots[rid]
            if rid in missing or r.stuck:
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
        if noise in ("nav", "staging"):
            return g(0, P["nav_err_m"]), g(0, P["nav_err_m"])
        if noise == "fine":
            return g(0, P["fine_err_m"]), g(0, P["fine_err_m"])
        if noise == "dock":   # 느린 전진: 측정한 밀림 (로봇별 차이는 직진 밀림과 같은 비율로)
            along = g(0, P["fwd_err_frac"] * d)
            side = self.bias[rid] / 0.16 * P["dock_drift_per_m"] * d + g(0, P["lat_noise_m"] / 2)
            return ux * along - uy * side, uy * along + ux * side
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
        proj = [self.w.robots[rid].x * u[0] + self.w.robots[rid].y * u[1] + self._stagger(rid) for rid in rids]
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
            proj = {rid: self.w.robots[rid].x * u[0] + self.w.robots[rid].y * u[1] + self._stagger(rid) for rid in rids}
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
            if frames >= 40:
                return None, frames

    def _vision_frame(self, kind: str, **kw):
        w = self.w
        if kind in self.force_vision:
            v = self.force_vision[kind]
            if v == "flicker":
                self._flick = not getattr(self, "_flick", False)
                return self._flick
            return v
        if kind == "debris_count":
            return sum(1 for d in w.debris if w.earthwork.contains((d[0], d[1])))
        if kind == "material_size":
            if self.sc == "material_hidden" and w.materials[kw["mid"]].target_zone == "A" and self.obs_try == 0:
                return None   # 이 자리에서는 안 보임 (not_found)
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

    def _park(self, rids: list[str], why: str):
        """12-02 v2: 일이 없는 로봇은 대기 자리로 (토공 끝·운반 한 건 끝). 토공 구역·미는 길에 서 있으면 다음 운반의
        초음파 정지 원인이 됨 (12-02 run: 레이버러가 쉬는 로봇에 막혀 P5-05a 정체). 자리 = 블레이드 배정 때의 대기 자리."""
        lay = self.w.layout or {}
        spots = (lay.get("parking") or {}).get("spots") or []
        if not spots or not rids:
            return
        bp = getattr(self, "blade_plan", None) or {}
        taken = {rid: tuple(bp[rid]["approach"]) for rid in self.w.robots if rid in bp}
        goals = {}
        free = [tuple(p) for p in spots if tuple(p) not in taken.values()]
        for rid in rids:
            goals[rid] = taken.get(rid) or min(free or [tuple(p) for p in spots], key=lambda p: dist(p, self.w.robots[rid].pos))
            if goals[rid] in free:
                free.remove(goals[rid])
        far = [rid for rid in rids if dist(self.w.robots[rid].pos, goals[rid]) > P["arrive_tol_m"]]
        if not far:
            return
        hd = float((lay.get("parking") or {}).get("heading_deg", 90.0))
        missing = self.move(far, {r: goals[r] for r in far}, noise="staging", headings={r: hd for r in far})
        off = [r for r in self._arrive(far, {r: goals[r] for r in far}) if r not in missing]
        self.note(f"대기 자리로 복귀 ({why}): {far}" + (f" — 못 간 로봇 {off}" if off else ""))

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
        bad += [f"{a.zid}~{b.zid}" for i, a in enumerate(zs) for b in zs[i + 1:] if a.overlaps(b)
                and not (self.w.layout and "earthwork" in (a.zid, b.zid))]   # 고정 배치: 목적지는 정리된 토공 구역 위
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
        self.go("P0-03b", "4대 모두 최근 5초 안 신호 (telemetry)")

    def s_P0_03b(self):
        bad = [r.rid for r in self.w.robots.values()
               if r.estop or r.battery < P["battery_min"]]
        if bad:
            self.operator(f"준비 안 됨(비상정지·배터리) {bad}")
        self.go("P0-04", "4대 비상정지 아님, 배터리 기준 이상, 정지 상태")

    def s_P0_04(self):
        self.t += P["consec"] * 0.2
        lost = [r.rid for r in self.w.robots.values() if not r.tracking]
        if lost:
            self.note(f"위치 추적 안 됨 {lost} → 위치 다시 추정 1회")
            self.t += 2.0
            self.tick()
            lost = [r.rid for r in self.w.robots.values() if not r.tracking]
            if lost:
                self.operator(f"위치 추적 안 됨 {lost} (다시 추정 후에도)")
        self.go("P0-02b", "4대 tracking, 3번 연속 안정")

    def s_P0_02b(self):
        ok, n = self.vision("object_inventory", "mechdog-01")
        if not ok:
            self.operator("도면과 현장 물체 불일치")
        self.go("P0-05", f"container·doll 위치 도면과 일치 ({n}프레임)")

    def s_P0_05(self):
        order = [z for z in self.w.zone_order if z in self.w.zones]
        self.zone_queue = order + sorted(z for z in self.w.zones if z not in order)   # 고정 배치: 미는 길이 안 겹치는 순서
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
        if self.w.mission == "hopper":
            self.go("P4-01", "호퍼 임무: 토공·자재 단계 없음")
            return
        if self.blade and (self.w.layout or {}).get("blade_station"):
            return self._mount_blades()
        if self.blade:
            bad = [r.rid for r in self.w.robots.values() if not r.blade_ok]
            if bad:
                self.operator(f"블레이드 장착·초음파 확인 실패 {bad}")
            self.go("P1-02", "4대 블레이드 장착, 초음파 앞 막히지 않음")
            return
        self.go("P1-02", f"도면의 판대기 좌표 {self.w.storage}")

    def _mount_blades(self):
        """12-02 v2: 블레이드 거치대 (site_layout.blade_station). 로봇 → 슬롯 (옆 순서로 짝: 경로 안 엇갈림),
        접근 자세(슬롯 뒤 approach_back) → 장착 방향으로 직선 전진(mount_advance) → 장착 확인.
        장착 기구·장착 센서가 아직 없음 → 시뮬레이션은 '모의 장착' 으로 기록 (실제 장착 성공 아님)."""
        rids = self._all()
        plan = FM.blade_mount_plan(self.w.layout, {rid: self.w.robots[rid].pos for rid in rids})
        if len(plan) < len(rids):
            self.operator(f"블레이드 슬롯 {len(plan)}개 < 로봇 {len(rids)}대")
        self.blade_plan = plan
        heads = {rid: plan[rid]["heading_deg"] for rid in rids}
        ap = {rid: plan[rid]["approach"] for rid in rids}
        self.note("블레이드 슬롯 배정: " + ", ".join(f"{rid}→{plan[rid]['slot']}" for rid in rids))
        missing = self.move(rids, ap, noise="staging", headings=heads)
        if missing:
            self._group_dropout(missing)
        off = self._arrive(rids, ap)
        if off:
            self.operator(f"블레이드 접근 자세 도착 실패 {off}")
        mt = {rid: plan[rid]["mount"] for rid in rids}
        missing = self.move(rids, mt, noise="dock", headings=heads)
        if missing:
            self._group_dropout(missing)
        off = self._arrive(rids, mt)
        if off:
            self.operator(f"블레이드 장착 자세 도착 실패 {off}")
        for rid in rids:
            self.w.robots[rid].blade_ok = True
        self.blade_mount = "simulated" if self._simulated() else "unverified"
        self.go("P1-02", f"{len(rids)}대 거치대에서 블레이드 장착 "
                         f"({'모의 장착: 장착 기구·센서 없음' if self._simulated() else '장착 확인 센서 없음 → 관리자 확인 필요'})")

    def _simulated(self) -> bool:
        return True                           # 이 파일의 Engine 은 가짜 로봇. process_live.LiveEngine 이 sim 값으로 덮어씀

    def _stagger(self, rid: str) -> float:
        """블레이드 방식 지그재그: 2·4번(짝수 번째)은 뒷줄. 거치대가 있으면 그 슬롯의 줄(front/back)."""
        if not self.blade:
            return 0.0
        bp = getattr(self, "blade_plan", None)
        if bp and rid in bp:
            return P["blade_stagger_m"] if bp[rid]["row"] == "back" else 0.0
        return P["blade_stagger_m"] if sorted(self.w.robots).index(rid) % 2 else 0.0

    def _lanes(self) -> dict[str, float]:
        """블레이드 방식: 토공 구역을 4줄(30 cm 간격)로 나눈 줄 가운데 x. 거치대가 있으면 슬롯 줄 = 그 로봇의 줄."""
        bp = getattr(self, "blade_plan", None)
        if bp:
            return {rid: bp[rid]["lane_x"] for rid in self.w.robots if rid in bp}
        ew = self.w.earthwork
        return {rid: ew.cx - ew.half + 0.15 + 0.3 * i for i, rid in enumerate(sorted(self.w.robots))}

    def _plank_slots(self, center) -> dict[str, tuple[float, float]]:
        n, L = 4, self.w.plank_len
        xs = [center[0] - L / 2 + L * (i + 0.5) / n for i in range(n)]
        y = center[1] - P["approach_m"]
        return {rid: (xs[i], y) for i, rid in enumerate(sorted(self.w.robots))}

    def s_P1_02(self):
        if self.blade:
            self.lanes = self._lanes()
            y0 = self.w.earthwork.cy - self.w.earthwork.half - 0.5
            self.goals = {rid: (x, y0 - self._stagger(rid)) for rid, x in self.lanes.items()}
            self.go("P1-03a", "4개 줄 출발 위치 (토공 구역 시작선 50 cm 앞, 2·4번은 20 cm 뒤 지그재그)")
            return
        self.line_x = self.w.plank[0]   # 밀기 중심선 (feedback 보정 기준)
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
        turn = max(abs((90.0 - r.heading_deg + 180) % 360 - 180) for r in self.w.robots.values())
        for r in self.w.robots.values():
            r.heading_deg = 90.0
        self.t += 3.0 + turn / P["turn_dps"]   # 4대 동시 회전, 가장 오래 도는 로봇 기준
        self._keep_line(self._all(), (0.0, 1.0), "P1-04 정렬")
        if self.blade:   # 판에 붙는 단계 없음. 앞줄 = 4대 평균 위치
            self.w.plank = (sum(r.x for r in self.w.robots.values()) / 4, sum(r.y for r in self.w.robots.values()) / 4)
            self.go("P1-05b", "일렬, 앞뒤 5 cm·방향 5° 안 3번 연속 (블레이드: 붙기 없음)")
            return
        self.go("P1-05a", "일렬, 앞뒤 5 cm·방향 5° 안 3번 연속")

    def s_P1_05a(self):
        rids = self._all()
        comp = P["dock_drift_per_m"] * P["dock_m"] if P["push_comp"] in ("fleet", "both") else 0.0
        missing = self.move(rids, {rid: (self.w.robots[rid].x + comp, self.w.robots[rid].y + P["dock_m"]) for rid in rids},
                            noise="dock")
        if missing:
            self._group_dropout(missing)
        self.w.plank = (sum(self.w.robots[r].x for r in rids) / len(rids), self.w.plank[1])
        self.go("P1-05b", "DOCK 4대 completed")

    def s_P1_05b(self):
        self.t += 2.0
        self.go("P2-01", "관리자 승인 (site/order approve)")

    # ---------- P2 협동 토공 정리
    def _push_to(self, y_target: float):
        """판대기를 y_target 까지 민다 (로봇 4대 + 판대기). 지나간 잔재는 판대기 앞으로 밀려 구역 밖으로 나감."""
        y0 = self.w.plank[1]
        rids = self._all()
        px0 = self.w.plank[0]
        dy = y_target - y0
        comp = 0.0   # 오른쪽(+x)으로 비스듬히 밀기: 왼쪽 밀림 상쇄
        if P["push_comp"] in ("fleet", "both"):
            comp += P["drift_est_per_m"] * dy
        if P["push_comp"] in ("feedback", "both") and self.drift:
            measured = px0 + self.rng.gauss(0, P["pose_err_m"] / 2)   # 4대 평균이라 오차가 줄어듦
            comp += getattr(self, "line_x", px0) - measured
        goals = {rid: (self.w.robots[rid].x + comp, self.w.robots[rid].y + dy) for rid in rids}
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

    def _blade_push(self, y_target: float):
        """블레이드 방식: 4대가 각자 자기 줄을 y_target 까지 밂. 줄 복귀 보정(push_comp)은 로봇마다 따로.
        블레이드 폭 안(공 반지름 3 cm 포함)을 지나간 잔재는 구역 밖으로 밀려 나감."""
        y0 = self.w.plank[1]
        rids = self._all()
        lanes = getattr(self, "lanes", None) or self._lanes()
        y_end = self.w.earthwork.cy + self.w.earthwork.half
        last = y_target >= y_end - 1e-6
        goals = {}
        for rid in rids:
            r = self.w.robots[rid]
            ty = y_end if last else y_target - self._stagger(rid)   # 마지막 구간은 뒷줄도 끝선까지
            dy = ty - r.y
            if dy <= 1e-6:
                continue
            comp = 0.0
            if P["push_comp"] in ("fleet", "both"):
                comp += P["drift_est_per_m"] * dy
            if P["push_comp"] in ("feedback", "both") and self.drift:
                err = lanes[rid] + self.lane_off - (r.x + self.rng.gauss(0, P["pose_err_m"]))
                if abs(err) > P["lane_deadband_m"]:
                    comp += err
            goals[rid] = (r.x + comp, ty)
        movers = [rid for rid in rids if rid in goals]
        before = {rid: self.w.robots[rid].pos for rid in movers}
        missing = self.move(movers, goals, noise="group")
        if missing:
            self._group_dropout(missing)
        for rid in movers:
            xm = (before[rid][0] + self.w.robots[rid].x) / 2
            ya, yb = before[rid][1], self.w.robots[rid].y
            for d in self.w.debris:
                if abs(d[0] - xm) <= P["blade_w"] / 2 + 0.03 and ya <= d[1] <= yb:
                    if d[2] > 0:
                        d[2] -= 1
                        continue
                    d[1] = self.w.earthwork.cy + self.w.earthwork.half + 0.15
        self.w.plank = (sum(self.w.robots[r].x for r in rids) / len(rids), y_target)

    def _group_dropout(self, missing: list[str]):
        """P1~P3 판대기 작업 중 이탈: 전원 정지 후 관리자 알림 (3대로 계속할지는 미정)."""
        self.t += P["link_lost_s"] - P["resp_wait_s"]   # 응답 대기 뒤 신호 없음이 5초가 될 때까지
        self.note(f"{missing} {P['link_lost_s']:.0f}초 동안 신호 없음 → 이탈 판정, 전원 STOP")
        what = "토공(블레이드) 중" if self.blade else "판대기 작업 중"
        self.operator(f"{what} 로봇 이탈 {missing} → 전원 정지, 재계획 필요")

    def s_P2_01(self):
        start = self.w.earthwork.cy - self.w.earthwork.half
        if self.blade:
            self._blade_push(start)
            self.seg_i = 0
            self.go("P2-02", "4대 블레이드가 시작선")
            return
        self._push_to(start)
        self.seg_i = 0
        self.go("P2-02", "판대기 중심이 시작선 10 cm 안")

    def s_P2_02(self):
        rids = self._all()
        ok, missing, waited = self.responses(rids)
        if not ok:
            self.note(f"응답 없음 {missing} → 전체 정지, 구간 명령 1회 재발행")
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
        (self._blade_push if self.blade else self._push_to)(rows[0])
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
        cams = sorted(self.avail(), key=lambda r: dist(r.pos, (self.w.earthwork.cx, self.w.earthwork.cy)))
        cam = cams[0].rid
        n, frames = self.vision("debris_count", cam)
        if n is None and len(cams) > 1:
            cam = cams[1].rid
            self.note(f"잔재 개수 확정 안 됨 ({frames}프레임) → 다른 위치({cam} 카메라)에서 1회 다시")
            n, frames = self.vision("debris_count", cam)
        if n is None:
            self.operator("잔재 개수 확정 안 됨 (관측 위치 바꿔도)")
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
        if self.blade:
            # 제자리에서 돌면 블레이드 끝(원 지름 약 47 cm)이 옆 로봇과 닿으므로 돌지 않고 후진으로 시작선 앞까지 돌아감.
            # 블레이드가 줄 간격보다 넓게 겹쳐 있어 같은 줄로 다시 지나가도 됨 (이동 오차가 매번 달라 틈 위치가 바뀜)
            rids = self._all()
            goals = {rid: (self.w.robots[rid].x, start - 0.25 - self._stagger(rid)) for rid in rids}
            self.move(rids, goals, backward=True, noise="group")
            self._keep_line(rids, (0.0, 1.0), "P2-05b 재정렬")
            self.w.plank = (sum(self.w.robots[r].x for r in rids) / len(rids), start - 0.25)
            self.go("P2-02", "후진으로 시작선 앞까지 돌아옴 (제자리 회전 없음), 같은 줄로 다시")
            return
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
        slots = {rid: (x, y + P["dock_m"]) for rid, (x, y) in slots.items()}
        self.move(rids, slots, noise="nav")
        off = self._arrive(rids, slots)
        if off:
            self.operator(f"재작업 위치 도착 실패 {off}")
        self._keep_line(rids, (0.0, 1.0), "P2-05b 재정렬")
        self.go("P2-02", "다시 정렬·붙기 완료")

    # ---------- P3 판대기 반납
    def s_P3_01(self):
        if self.blade:
            self.go("P3-04", "블레이드 방식: 판 반납 없음 → 토공 결과 검증")
            return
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
        disp = (self.w.layout or {}).get("debris_disposal")
        if disp:   # 구역 밖으로 밀었다는 것만으로 완료 아님: 공이 배출 구역 안에 있는지 (가상 인식 = 현장 모델 위치)
            inside = [d for d in self.w.debris if disp["x"] <= d[0] <= disp["x"] + disp["w"] and disp["y"] <= d[1] <= disp["y"] + disp["h"]]
            stray = [d for d in self.w.debris if not self.w.earthwork.contains((d[0], d[1])) and d not in inside]
            self.debris_result = {"in_disposal": len(inside), "stray": len(stray), "in_zone": n or 0}
            self._park(self._all(), "토공 끝")
            if stray:
                self.operator(f"공 {len(stray)}개가 배출 구역 밖 (토공 구역 밖이지만 배출 위치 아님)", decision="P4 진행")
            self.go("P4-01", f"토공 결과 구역 안 ball {n}개, 배출 구역 안 {len(inside)}개 ({frames}프레임)")
            return
        self.go("P4-01", f"토공 결과 ball {n}개 ({frames}프레임)")

    # ---------- P4 배정 (구역마다)
    def s_P4_01(self):
        if not self.zone_queue:
            self.zone = None
            if self.hopper_queue is None:
                self.hopper_queue = list(self.w.hoppers)
            if self.hopper_queue:
                self.go("P7-01", f"자재 구역 끝 (완료 {self.zones_done}) → 호퍼 {len(self.hopper_queue)}개")
                return
            self.go("P6-01a", f"남은 구역 없음 (완료 {self.zones_done}, 호퍼 {self.hoppers_done})")
            return
        self.zone = self.zone_queue.pop(0)
        self.no_spotter, self.blocked, self._extra_push = set(), set(), False
        if self.parallel and self.zone_queue:
            z2 = self.zone_queue[0]
            view = self._pair_view(self.zone, z2)
            if view:
                self.zone_queue.pop(0)
                self.pair, self.pair_obs = (self.zone, z2), view
                self.go("P4-03", f"다음 구역 {self.zone}·{z2} 동시 후보 (관측 위치 "
                                 f"{tuple(round(v, 2) for v in view[0])} 한 곳에서 자재·구역 모두 보임)")
                return
            self.note(f"구역 {self.zone}·{z2}: 한 자리에서 둘 다 안 보임 → 하나씩")
        self.go("P4-03", f"다음 구역 {self.zone}")

    def _pair_view(self, z1: str, z2: str):
        """두 구역의 자재·목표 구역이 카메라 화각·거리 안에 모두 들어오는 관측 위치 (위치, 방향°) 또는 None."""
        pts = []
        for zid in (z1, z2):
            m = next(m for m in self.w.materials.values() if m.target_zone == zid)
            z = self.w.zones[zid]
            pts += [m.pos, (z.cx, z.cy)]
        cx = sum(p[0] for p in pts) / len(pts)
        cy = sum(p[1] for p in pts) / len(pts)
        y_min = min(p[1] for p in pts)
        for k in range(4, 30):
            pos = (cx, y_min - 0.1 * k)
            if not (0.1 - 1e-9 <= pos[1] <= FIELD_M - 0.1):
                continue
            head = math.degrees(math.atan2(cy - pos[1], cx - pos[0]))
            angs = [abs((math.degrees(math.atan2(p[1] - pos[1], p[0] - pos[0])) - head + 180) % 360 - 180)
                    for p in pts]
            if max(angs) <= P["cam_fov_deg"] / 2 and max(dist(pos, p) for p in pts) <= P["cam_range_m"]:
                return pos, head
        return None

    def s_P4_03(self):
        if len(self.avail()) < 2:
            self.t += P["robot_wait_s"]
            if len(self.avail()) < 2:
                self.operator("작업 가능 로봇 2대 미만")
        self.go("P4-04a", f"작업 가능 로봇 {len(self.avail())}대 (2대 이상)")

    def _obs_candidates(self) -> list[tuple[float, float]]:
        """스포터 관측 위치 후보: 구역 오른쪽 옆, 왼쪽 옆, 구역 아래 (현장 안인 것만).
        고정 배치(물체 크기 있음): 미는 길(물체 시작 → 목적지, 폭 = 물체+대형)에서 비켜선 목적지 옆·앞."""
        z = self.w.zones[self.zone]
        m = next((m for m in self.w.materials.values() if m.target_zone == self.zone), None)
        if self.w.layout and m is not None and m.w:
            d = dist(m.pos, (z.cx, z.cy)) or 1.0
            ux, uy = (z.cx - m.x) / d, (z.cy - m.y) / d
            px, py = -uy, ux
            half = 0.5 * FM.box_extent(m.w, m.h, (ux, uy))[1] + 0.35
            W = float((self.w.layout or {}).get("width_m") or FIELD_M)
            H = float((self.w.layout or {}).get("height_m") or FIELD_M)
            c = []
            for k in (1, -1):
                c.append((z.cx + px * k * (half + 0.15), z.cy + py * k * (half + 0.15)))
            c.append((z.cx + ux * (0.5 * FM.box_extent(m.w, m.h, (ux, uy))[0] + 0.45), z.cy + uy * (0.5 * FM.box_extent(m.w, m.h, (ux, uy))[0] + 0.45)))
            mg = FIELD_MARGIN_M
            return [q for q in c if mg <= q[0] <= W - mg and mg <= q[1] <= H - mg]
        c = [(z.cx + z.half + 0.25, z.cy - 0.3), (z.cx - z.half - 0.25, z.cy - 0.3), (z.cx, z.cy - 0.9)]
        return [q for q in c if 0.1 <= q[0] <= FIELD_M - 0.1 and 0.1 <= q[1] <= FIELD_M - 0.1]

    def _obs_target(self) -> tuple[float, float]:
        if self.pair:
            return self.pair_obs[0]
        return self._obs_candidates()[self.obs_try]

    def s_P4_04a(self):
        z = self.w.zones[self.zone]
        target = self.pair_obs[0] if self.pair else (z.cx, z.cy)
        cands = [r for r in self.avail() if r.rid not in self.no_spotter]
        if not cands:
            self.operator(f"스포터로 보낼 로봇 없음 (관측 위치에 못 간 로봇 {sorted(self.no_spotter)})")
        sp = min(cands, key=lambda r: (dist(r.pos, target), r.rid))
        sp.role = "spotter"
        self.spotter = sp.rid
        self.obs_try = 0
        self.responses([sp.rid])
        self.go("P4-04b", f"스포터 {sp.rid} (구역 {self.zone} 에 가장 가까움, 동점은 번호 작은 쪽)")

    def s_P4_04b(self):
        obs = self._obs_target()
        self.move([self.spotter], {self.spotter: obs}, noise="nav")
        if self._arrive([self.spotter], {self.spotter: obs}):
            self.no_spotter.add(self.spotter)
            self.w.robots[self.spotter].role = None
            self.go("P4-04a", f"스포터 {self.spotter} 관측 위치 도착 실패 (재요청 {P['nav_retry']}번) → 스포터 다시 고름")
            return
        if self.pair:   # 두 구역 가운데를 보도록 회전
            r = self.w.robots[self.spotter]
            self.t += abs((self.pair_obs[1] - r.heading_deg + 180) % 360 - 180) / P["turn_dps"]
            r.heading_deg = self.pair_obs[1]
        self.go("P4-02", f"스포터 관측 위치 {tuple(round(v, 2) for v in obs)} 도착")

    def s_P4_02(self):
        if self.pair:
            return self._pair_sizes()
        mat = next(m for m in self.w.materials.values() if m.target_zone == self.zone)
        self.mat = mat.mid
        size, frames = self.vision("material_size", self.spotter, mid=mat.mid)
        if size is None:   # 자재가 시야에 없음 (not_found)
            if self.obs_try + 1 < len(self._obs_candidates()):
                self.obs_try += 1
                self.go("P4-04b", f"{mat.mid} 안 보임 (not_found, {frames}프레임) → 관측 위치 후보 {self.obs_try + 1}")
                return
            self.operator(f"{mat.mid} 관측 위치 {len(self._obs_candidates())}곳에서 모두 안 보임 → 인식 실패")
        if mat.need:
            self.need = mat.need
            self.go("P4-05", f"{mat.name or mat.mid} 확인 ({frames}프레임) → 운반 {self.need}대 (시나리오 설정값)")
            return
        self.need = LABORERS[size]
        self.go("P4-05", f"{mat.mid} 크기 {size} → 레이버러 {self.need}대 ({frames}프레임)")

    def _pair_sizes(self):
        """두 자재 크기를 같은 자리에서 보고, 레이버러 합이 맞으면 동시 진행, 아니면 첫 구역만."""
        z1, z2 = self.pair
        jobs, why = [], []
        for zid in (z1, z2):
            m = next(m for m in self.w.materials.values() if m.target_zone == zid)
            size, frames = self.vision("material_size", self.spotter, mid=m.mid)
            if size is None:
                self.zone_queue.insert(0, z2)
                self.pair, self.pair_obs = None, None
                self.obs_try = 0
                self.go("P4-04b", f"{m.mid} 안 보임 → 동시 진행 취소, 구역 {z1} 만 관측 위치 후보 1 로")
                return
            jobs.append((zid, m.mid, LABORERS[size], []))
            why.append(f"{m.mid} {size}→{LABORERS[size]}대")
        free = len([r for r in self.avail() if r.rid != self.spotter])
        need = jobs[0][2] + jobs[1][2]
        if need <= free:
            self.jobs = jobs
            self.go("P4-05", f"{', '.join(why)}, 합 {need}대 ≤ 가능 {free}대 → 구역 {z1}·{z2} 동시")
            return
        self.zone_queue.insert(0, z2)
        self.pair = None
        self.mat, self.need = jobs[0][1], jobs[0][2]
        self.go("P4-05", f"{', '.join(why)}, 합 {need}대 > 가능 {free}대 → 구역 {z1} 만 (구역 {z2} 는 다음)")

    def _assign_jobs(self):
        """동시 진행: 구역마다 자재에 가까운 순으로, 겹치지 않게 레이버러를 고름 (레이버러가 많은 구역부터)."""
        taken: set[str] = set()
        for i in sorted(range(len(self.jobs)), key=lambda i: -self.jobs[i][2]):
            zid, mid, need, _ = self.jobs[i]
            mat = self.w.materials[mid]
            cands = sorted((r for r in self.avail() if r.rid != self.spotter and r.rid not in taken),
                           key=lambda r: (dist(r.pos, mat.pos), r.rid))
            labs = [r.rid for r in cands[:need]]
            taken.update(labs)
            self.jobs[i] = (zid, mid, need, labs)
            for rid in labs:
                self.w.robots[rid].role = "laborer"
        self.responses(sorted(taken))

    def _run_jobs(self):
        """동시 진행: 구역마다 P5 를 같은 시각 t0 에서 시작해 끝까지 돌리고, 끝 시각은 둘 중 늦은 쪽.
        (로봇이 겹치지 않으므로 서로 영향 없음. 스포터는 같은 자리에서 두 구역을 다 봄. 경로 겹침은 따지지 않음)"""
        t0, ends = self.t, []
        for zid, mid, need, labs in list(self.jobs):
            self.t = t0
            self.zone, self.mat, self.need, self.laborers = zid, mid, need, labs
            self.state = "P4-05"
            self.go("P5-02a", f"구역 {zid} 레이버러 {labs} (동시 진행)")
            while self.status == "running" and self.state != "P4-01":
                self.visits[self.state] = self.visits.get(self.state, 0) + 1
                self.tick()
                if self.inject():
                    continue
                getattr(self, "s_" + self.state.replace("-", "_"))()
            ends.append(self.t)
        self.t = max(ends)
        self.log.sort(key=lambda r: r["t"])
        self.jobs, self.pair, self.pair_obs = [], None, None
        self._release_roles()
        self.state = "P4-01"

    def s_P4_05(self):
        if self.jobs:
            self._assign_jobs()
            return self._run_jobs()
        mat = self.w.materials[self.mat]

        def cands():
            return sorted((r for r in self.avail() if r.rid != self.spotter and r.rid not in self.blocked),
                          key=lambda r: (dist(r.pos, mat.pos), r.rid))
        # 12-02 v2: 필요한 대수가 남은 로봇 전부인데 접근 실패로 뺀 로봇 때문에 모자라면 (박스 B 3대 = 스포터 뺀 전원)
        # 영영 못 채우므로 실패 로봇을 한 번 다시 넣고 관리자에게 알림 (같은 실패가 반복되면 그때는 대기)
        if len(cands()) < self.need and self.blocked and not getattr(self, "_unblocked", None) == self.zone:
            if len([r for r in self.avail() if r.rid != self.spotter]) >= self.need:
                self._unblocked = self.zone
                self.warnings.append(f"{self.state}: {self.need}대 필요 — 접근 실패 로봇 {sorted(self.blocked)} 을 다시 포함해 1회 재시도")
                self.note(f"관리자 알림: {self.need}대가 남은 로봇 전부라 접근 실패 로봇 {sorted(self.blocked)} 다시 포함 (1회)")
                self.blocked = set()
        # 레이버러가 모자라면 출발하지 않고 기다림. wait_s 가 지나면 관리자에게 알리되 대기는 계속 (스포터를 빼고 강행 안 함)
        t0, told = self.t, False
        while len(cands()) < self.need:
            if self.t - t0 >= P["laborer_wait_max_s"]:
                self.status = "waiting_robots"
                self.note(f"레이버러 {self.need}대 필요, 가능 {len(cands())}대 — {self.t - t0:.0f}s 대기, 시뮬레이션은 여기서 끝냄")
                raise Abort("레이버러 부족")
            if not told and self.t - t0 >= P["laborer_wait_s"]:
                told = True
                self.warnings.append(f"{self.state}: 레이버러 {self.need}대 필요, 가능 {len(cands())}대 (구역 {self.zone}) — 대기 계속")
                self.note(f"관리자 알림: 레이버러 {self.need}대 필요, 가능 {len(cands())}대 → 대기 계속")
            self.t += P["wait_step_s"]
            self.tick()
        if self.t > t0:
            self.note(f"레이버러 확보 ({self.t - t0:.0f}s 기다림)")
        cands = cands()
        self.laborers = [r.rid for r in cands[: self.need]]
        for rid in self.laborers:
            self.w.robots[rid].role = "laborer"
        self.responses(self.laborers)
        self.go("P5-02a", f"레이버러 {self.laborers}")

    # ---------- P5 이송
    def _push_dir(self) -> tuple[float, float]:
        """자재 → 목표 구역 방향 (단위 벡터)."""
        m = self.w.materials[self.mat]
        z = self.w.zones[m.target_zone]
        d = dist(m.pos, (z.cx, z.cy)) or 1.0
        return (z.cx - m.x) / d, (z.cy - m.y) / d

    def _mat_slots(self) -> dict[str, tuple[float, float]]:
        """자재 뒤(목표 구역 반대쪽) approach_m, 레이버러끼리 12 cm 간격."""
        m = self.w.materials[self.mat]
        ux, uy = self._push_dir()
        n = len(self.laborers)
        return {rid: (m.x - ux * P["approach_m"] - uy * 0.12 * (i - (n - 1) / 2),
                      m.y - uy * P["approach_m"] + ux * 0.12 * (i - (n - 1) / 2))
                for i, rid in enumerate(self.laborers)}

    def _formation(self) -> dict | None:
        """고정 배치(물체 크기 있음): 박스 뒤 대형 (formation.plan_formation) + 로봇 배정. 아니면 None (예전 방식)."""
        m = self.w.materials[self.mat]
        if not (self.w.layout and m.w):
            return None
        u = self._push_dir()
        W = float(self.w.layout.get("width_m") or FIELD_M)
        H = float(self.w.layout.get("height_m") or FIELD_M)
        cfg = FM.FormationCfg.from_layout(self.w.layout)
        obs = [{"name": o.get("name", "장애물"), "poly": FM.rect_poly(o)} for o in self._static_obstacles()]
        fm = FM.plan_formation({"x": m.x, "y": m.y, "w": m.w, "h": m.h}, u, len(self.laborers), cfg, (W, H), obs)
        slot_of = FM.assign({rid: self.w.robots[rid].pos for rid in self.laborers}, fm["staging"], u)
        fm["staging_of"] = {rid: fm["staging"][i] for rid, i in slot_of.items()}
        fm["contact_of"] = {rid: fm["contact"][i] for rid, i in slot_of.items()}
        fm["object"] = m.mid
        self.form = fm
        return fm

    def _static_obstacles(self) -> list[dict]:
        h = (self.w.layout or {}).get("hopper")
        if not h:
            return []
        g, bw = h["inner_gap_m"] / 2, h["side_box_w_m"]
        y0, y1 = h["side_box_y"]
        return [{"name": "호퍼 옆 상자", "x": h["x"] - g - bw, "y": y0, "w": bw, "h": y1 - y0},
                {"name": "호퍼 옆 상자", "x": h["x"] + g, "y": y0, "w": bw, "h": y1 - y0}]

    def s_P5_02a(self):
        fm = self._formation()
        if fm is not None and not fm["feasible"]:
            # 대형을 억지로 좁히지 않음: 이유를 알리고 관리자 판단
            self.operator(f"{self.w.materials[self.mat].name or self.mat} 운반 대형 불가: {'; '.join(fm['reasons'][:3])}")
        self.nav_plan(self.laborers)
        if fm is not None:
            self.go("P5-02b", f"{len(self.laborers)}대 대형 (뒤 면 {fm['face_m']:.2f} m ≥ 필요 {fm['need_face_m']:.2f} m), "
                              f"대기 자세 " + ", ".join(f"{r}→({p[0]:.2f}, {p[1]:.2f})" for r, p in fm["staging_of"].items()))
            return
        self.go("P5-02b", "레이버러 전원 경로 생성")

    def s_P5_02b(self):
        fm = getattr(self, "form", None) if self.w.layout else None
        slots = fm["staging_of"] if fm and fm.get("object") == self.mat else self._mat_slots()
        heads = {rid: fm["heading_deg"] for rid in self.laborers} if fm and fm.get("object") == self.mat else None
        missing = self.move(self.laborers, slots, noise="staging" if heads else "nav", headings=heads)
        if missing:
            return self._laborer_dropout(missing)
        off = self._arrive(self.laborers, slots)
        if off:
            self.blocked.update(off)
            for rid in self.laborers:
                self.w.robots[rid].role = None
            self.laborers = []
            if self.jobs:   # 동시 진행 중이면 이 구역만 다음 차례로 미룸 (다른 구역은 계속)
                self.zone_queue.insert(0, self.zone)
                self.go("P4-01", f"자재 앞 도착 실패 {off} → 구역 {self.zone} 다음 차례로")
                return
            self.go("P4-05", f"자재 앞 도착 실패 {off} (재요청 {P['nav_retry']}번) → 그 로봇 빼고 레이버러 다시 고름")
            return
        self.go("P5-02c", "레이버러 전원 대기 자세 도착" if heads else "레이버러 전원 자재 앞 10 cm 안")

    def s_P5_02c(self):
        fm = getattr(self, "form", None) if self.w.layout else None
        if fm and fm.get("object") == self.mat:
            # 대기 → 접촉: 모두 같은 방향(밀 방향)으로 짧은 직선. 다 도착해야 FORMATION_READY
            for rid in self.laborers:
                self.w.robots[rid].heading_deg = fm["heading_deg"]
            self.t += 2.0
            missing = self.move(self.laborers, dict(fm["contact_of"]), noise="dock",
                                headings={rid: fm["heading_deg"] for rid in self.laborers})
            if missing:
                return self._laborer_dropout(missing)
            off = self._arrive(self.laborers, dict(fm["contact_of"]))
            if off:
                self.operator(f"접촉 자세 도착 실패 {off} (대형 미완성 → 운반 시작 안 함)")
            self.go("P5-03", f"{len(self.laborers)}대 접촉 자세 도착 → 대형 준비 (FORMATION_READY)")
            return
        ux, uy = self._push_dir()
        want = math.degrees(math.atan2(uy, ux))
        turn = max(abs((want - self.w.robots[rid].heading_deg + 180) % 360 - 180) for rid in self.laborers)
        for rid in self.laborers:
            self.w.robots[rid].heading_deg = want
        self.t += 2.0 + turn / P["turn_dps"]   # 정렬 확인 + 회전 (동시, 가장 오래 도는 로봇)
        self._keep_line(self.laborers, (ux, uy), "P5-02c 자재 앞 정렬")
        missing = self.move(self.laborers, {rid: (self.w.robots[rid].x + ux * P["dock_m"],
                                                  self.w.robots[rid].y + uy * P["dock_m"]) for rid in self.laborers},
                            noise="dock")
        if missing:
            return self._laborer_dropout(missing)
        self.go("P5-03", "정렬 오차 안 3번 연속 → DOCK 완료")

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
        self.t += P["link_lost_s"] - P["resp_wait_s"]   # 신호 없음이 5초가 될 때까지
        for rid in missing:
            self.excluded.add(rid)
        self.note(f"레이버러 {missing} {P['link_lost_s']:.0f}초 동안 신호 없음 → 이탈 판정, 빼고 재배정")
        if self.jobs:   # 동시 진행 중: 이 구역 레이버러만 풀고 다른 구역은 계속
            for rid in self.laborers:
                self.w.robots[rid].role = None
        else:
            self._release_roles()
        self.zone_queue.insert(0, self.zone)
        self.go("P4-01", f"E3 로봇 이탈 {missing}")

    def s_P5_05a(self):
        m = self.w.materials[self.mat]
        z = self.w.zones[m.target_zone]
        d = dist(m.pos, (z.cx, z.cy))
        if z.contains(m.pos):
            self._stall = []
            self.go("P5-05b", "자재가 목표 구역 안")
            return
        st = getattr(self, "_stall", [])
        st = (st + [d])[-4:]
        self._stall = st
        if len(st) == 4 and st[0] - st[-1] < 0.05:   # 3구간 동안 5 cm 도 못 감 → 그룹 정지, 관리자 (RECOVERY_REQUIRED)
            self._stall = []
            self.operator(f"{m.name or m.mid} 운반 정체: 3구간 동안 {st[0] - st[-1]:.2f} m (남은 {d:.2f} m) — 그룹 정지, 앞 막힘 확인")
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
        if not ok and not self._extra_push:
            self._extra_push = True
            m = self.w.materials[self.mat]
            ux, uy = self._push_dir()
            before = {rid: self.w.robots[rid].pos for rid in self.laborers}
            self.move(self.laborers, {rid: (self.w.robots[rid].x + ux * 0.10, self.w.robots[rid].y + uy * 0.10)
                                      for rid in self.laborers}, noise="group")
            n = len(self.laborers)
            m.x += sum(self.w.robots[r].x - before[r][0] for r in self.laborers) / n
            m.y += sum(self.w.robots[r].y - before[r][1] for r in self.laborers) / n
            self.note("자재 도착 확인 안 됨 → PUSH_STEP 10 cm 더 밀고 다시 확인")
            ok, frames = self.vision("material_arrival", self.spotter, mid=self.mat)
        if not ok:
            self.operator("자재 도착 확인 실패 (더 밀어도)")
        self.go("P5-07", f"스포터 카메라 container 목표 구역 안 3번 연속 ({frames}프레임) → 완료 승인")

    def s_P5_07(self):
        self.zones_done.append(self.zone)
        if not self.jobs:
            self._park(list(self.laborers) + ([self.spotter] if self.spotter else []), f"구역 {self.zone} 운반 끝")
        if self.jobs:   # 동시 진행 중: 이 구역 레이버러만 풂 (스포터는 다른 구역을 계속 봄)
            for rid in self.laborers:
                self.w.robots[rid].role = None
        else:
            self._release_roles()
        self.go("P4-01", f"구역 {self.zone} 완료, 역할 해제")

    # ---------- P6 종료
    # ---------- P7 호퍼 (2026-11-30): 전역 이동은 각 로봇 자기 위치로 (move = 실물에선 nav/request),
    #            호퍼 앞 정밀 작업은 작업 로봇의 task controller (hopper_run) 가 한다. 코디네이터는 결과만 받는다.
    def s_P7_01(self):
        self.hopper = self.hopper_queue.pop(0)
        self.no_spotter, self.blocked = set(), set()
        def fmt(p):
            return None if p is None else tuple(round(v, 2) for v in p)

        self.go("P7-02", f"호퍼 {self.hopper['id']} (출발점 {fmt(self.hopper['staging'])}, "
                         f"관찰 위치 {fmt(self.hopper['spotter'])}"
                         + (f", 공급기 자세 {fmt(self.hopper['stand'])} 전진 진입 → 일어섬 → 후진 퇴장" if self.hopper.get("stand") else "")
                         + ")")

    def s_P7_02(self):
        h = self.hopper
        if h.get("problems"):
            self.operator(f"호퍼 {h['id']}: {', '.join(h['problems'])} — 지도에서 호퍼 위치·방향 확인 (출발점·관찰 위치를 "
                          f"만들 수 없음, 로봇을 보내지 않음)")
        cands = [r for r in self.avail() if r.rid not in self.no_spotter]
        if len(cands) < 2:
            self.operator(f"호퍼 {h['id']}: 작업 로봇 + 관찰 로봇 2대 필요, 가능한 로봇 {[r.rid for r in cands]}")
        sp = min(cands, key=lambda r: (dist(r.pos, h["spotter"]), r.rid))
        lab = min((r for r in cands if r.rid != sp.rid and r.rid not in self.blocked),
                  key=lambda r: (dist(r.pos, h["staging"]), r.rid), default=None)
        if lab is None:
            self.operator(f"호퍼 {h['id']}: 작업 로봇 없음 (출발점에 못 간 로봇 {sorted(self.blocked)})")
        sp.role, lab.role = "spotter", "laborer"
        self.spotter, self.laborers = sp.rid, [lab.rid]
        self.go("P7-03", f"스포터 {sp.rid} (관찰 위치에 가장 가까움), 레이버러 {lab.rid} (출발점에 가장 가까움)")

    def s_P7_03(self):
        h, sp, lab = self.hopper, self.spotter, self.laborers[0]
        goals = {sp: h["spotter"], lab: h["staging"]}
        heads = {sp: h["spotter_heading_deg"], lab: h["staging_heading_deg"]}
        self.move([sp, lab], goals, noise="nav", headings=heads)
        off = self._arrive([sp, lab], goals)
        if sp in off:
            self.no_spotter.add(sp)
            self._release_roles()
            self.go("P7-02", f"스포터 {sp} 관찰 위치 도착 실패 → 다시 고름")
            return
        if lab in off:
            self.blocked.add(lab)
            self._release_roles()
            self.go("P7-02", f"레이버러 {lab} 출발점 도착 실패 → 다시 고름")
            return
        self.go("P7-04", f"스포터·레이버러 도착 (전역 위치 기준, 정밀 정렬은 호퍼 controller 가 마커로)")

    def hopper_task(self, laborer: str, spotter: str, hopper: dict) -> dict:
        """시뮬레이터: 호퍼 작업을 성공으로 가정 (simulated). 실물은 process_mqtt.MqttEngine 이 task 토픽으로 보냄."""
        self.t += 60.0
        if self.sc == "hopper_fail":
            return {"status": "failed", "reason": "alignment failed (RECOVERY_REQUIRED)", "exit_code": 7,
                    "simulated": True}
        return {"status": "done", "actuation": "unverified", "simulated": True}

    def s_P7_04(self):
        self.hopper_result = self.hopper_task(self.laborers[0], self.spotter, self.hopper)
        self.go("P7-05", f"호퍼 작업 결과 {self.hopper_result.get('status')} ({self.hopper_result.get('reason', '')})")

    def s_P7_05(self):
        res, hid = self.hopper_result or {}, self.hopper["id"]
        if res.get("status") != "done":
            # 실패를 그대로 반복하지 않음: 관리자가 판단 (같은 로봇·같은 자리로 다시 보내는 루프 금지)
            self.operator(f"호퍼 {hid} 작업 실패: {res.get('reason')} (exit {res.get('exit_code')})")
        self.hoppers_done.append(hid)
        self._release_roles()
        self.go("P4-01", f"호퍼 {hid} 완료 (실제 작동 여부: {res.get('actuation', 'unverified')})")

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
                self.tick()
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
    eng = Engine(args.scenario, args.seed, verbose=True, drift=args.drift, parallel=args.parallel)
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
        eng = Engine(sc, args.seed, verbose=False, parallel=args.parallel)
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
        # 정상 흐름은 재작업(P2-05a·b) 빼고 모든 상태를 지나야 한다 (블레이드 방식은 판 전용 상태도 뺌)
        skip = {"P2-05a", "P2-05b"} | (PLANK_ONLY if P["earthwork"] == "blade" else set()) | {s for s, _ in STATES if s.startswith("P7")}
        unvisited = [sid for sid, _ in STATES if sid not in s["visits"] and sid not in skip] if sc == "normal" else []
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
        eng = Engine("normal", args.seed + k, verbose=False, drift=True, parallel=args.parallel)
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


def _random_debris(k):
    r = random.Random(1000 + k)   # 잔재 5개, 토공 구역(0.9~2.1 × 0.7~1.9) 안 아무 데나
    return [[r.uniform(0.95, 2.05), r.uniform(0.8, 1.8), 0] for _ in range(5)]


def plank_earthwork(k, comp):
    """긴 판 방식 토공 (P1-01 ~ P4-01 직전): (걸린 시간 s, 남은 잔재 수, 판대기 옆으로 옮겨야 했나)."""
    P["push_comp"], P["earthwork"] = comp, "plank"
    e = Engine("normal", 1 + k, verbose=False, drift=True)
    e.w.debris = _random_debris(k)
    P["earthwork"] = "blade"
    t0 = None
    try:
        for _ in range(3000):
            if e.state == "P1-01" and t0 is None:
                t0 = e.t
            if e.state == "P4-01" or e.status != "running":
                break
            e.visits[e.state] = e.visits.get(e.state, 0) + 1
            if e.inject():
                continue
            getattr(e, "s_" + e.state.replace("-", "_"))()
    except Abort:
        pass
    left = sum(1 for d in e.w.debris if e.w.earthwork.contains((d[0], d[1])))
    return e.t - (t0 or 0.0), left, any("옆으로" in w for w in e.warnings)


ROBOT_W = 0.14   # MechDog 몸 폭 (가정) - 옆 로봇과 이보다 가까워지면 부딪힘 위험


def blade_earthwork(k, blade_w, feedback):
    """로봇마다 블레이드 방식 토공: 판 가지러 가기·반납 없음, 4대가 각자 줄(30 cm 간격)을 밂.
    블레이드 폭 blade_w, 공 반지름 3 cm. 남으면 반 줄 옆으로 비켜서 다시 지나감 (최대 rework_max 번).
    (걸린 시간 s, 남은 잔재 수, 부딪힘 위험 횟수)"""
    rng = random.Random(1 + k)
    e = Engine("normal", 1 + k, verbose=False, drift=True)   # 로봇별 밀림(bias)을 긴 판과 같게 쓰려고 만듦
    bias = e.bias
    ew = e.w.earthwork
    debris = _random_debris(k)
    lanes = {rid: ew.cx - ew.half + 0.15 + 0.3 * i for i, rid in enumerate(sorted(bias))}
    y_start, y_end = ew.cy - ew.half, ew.cy + ew.half
    t, risk = 0.0, 0
    # 블레이드를 단 채 시작선까지 (출발 위치 = 시작선 25 cm 앞)
    t += 0.25 / P["speed_mps"]
    for attempt in range(P["rework_max"] + 1):
        offset = 0.0 if attempt == 0 else (blade_w / 2 if attempt % 2 else -blade_w / 2)
        xs = {rid: lanes[rid] + offset for rid in bias}
        y = y_start
        while y < y_end - 1e-6:
            seg = min(P["segment_m"], y_end - y)
            for rid in bias:
                target = lanes[rid] + offset
                corr = 0.0
                if feedback:
                    corr = target - (xs[rid] + rng.gauss(0, P["pose_err_m"]))
                x0 = xs[rid]
                x1 = x0 + corr - bias[rid] * seg + rng.gauss(0, P["lat_noise_m"])
                xm = (x0 + x1) / 2
                for d in debris:
                    if abs(d[0] - xm) <= blade_w / 2 + 0.03 and y <= d[1] <= y + seg:
                        d[1] = y_end + 0.15   # 구역 밖으로 밀려 나감
                xs[rid] = x1
            order = sorted(xs.values())
            risk += sum(1 for a, b in zip(order, order[1:]) if b - a < ROBOT_W)
            # 구간 시간: 직진 + 멈춰서 위치 확인 (각자 움직이므로 4대 맞춰 기다리는 시간·줄 맞춤 없음)
            t += seg / P["speed_mps"] + P["consec"] * 0.2
            y += seg
        t += 1.0 + 3 * P["frame_s"]   # 블레이드 들고 물러나지 않아도 됨, 잔재 판정
        left = sum(1 for d in debris if ew.contains((d[0], d[1])))
        if left == 0 or attempt == P["rework_max"]:
            return t, left, risk
        # 다시 지나가려면 시작선으로 돌아감: 180° 돌고 걸어서 돌아와 다시 180°
        t += 2 * 180 / P["turn_dps"] + (y_end - y_start) / P["speed_mps"]
    return t, left, risk


def cmd_bladecmp(args):
    """긴 판 하나(4대) vs 로봇마다 블레이드 — 토공 단계만 비교. 잔재 5개 아무 데나, 이동 오차 있음."""
    keep = {k: P[k] for k in ("push_comp",)}
    n = args.runs
    rows = []
    for label, comp in (("긴 판 (대책 없음)", "none"), ("긴 판 + 쏠림 대책", "both")):
        res = [plank_earthwork(k, comp) for k in range(n)]
        rows.append((label, sum(r[0] for r in res) / n, sum(r[1] == 0 for r in res), sum(r[1] for r in res) / n,
                     f"판 옆으로 옮겨야 함 {sum(r[2] for r in res)}번"))
    P.update(keep)
    for bw in (0.20, 0.25, 0.30):
        for fb in (False, True):
            res = [blade_earthwork(k, bw, fb) for k in range(n)]
            rows.append((f"블레이드 {bw * 100:.0f} cm" + (" + 줄 복귀" if fb else ""), sum(r[0] for r in res) / n,
                         sum(r[1] == 0 for r in res), sum(r[1] for r in res) / n,
                         f"옆 로봇과 {ROBOT_W * 100:.0f} cm 안으로 가까워짐 {sum(r[2] > 0 for r in res)}번"))
    print(f"토공 단계만 비교 ({n}번, 잔재 5개 아무 데나, 직진 1 m 당 왼쪽 12~20 cm 밀림)")
    print(f"{'방식':24s} {'토공 시간':>8s} {'잔재 다 치움':>10s} {'남은 잔재':>8s}  비고")
    for label, t, clean, left, note in rows:
        print(f"{label:24s} {t:7.0f}s {clean:7d}/{n} {left:9.2f}개  {note}")
    print("긴 판 시간 = 판 가지러 가기 ~ 반납·검증 (P1-01 ~ P3-04). 블레이드 시간 = 시작선 → 밀기 → 다시 지나가기 (판 가지러 가기·반납 없음).")
    print("블레이드 방식에서 블레이드가 초음파 앞을 가리는 문제는 따지지 않음.")


BALL_D = 0.06       # 공 지름 (가정) - 블레이드 사이 틈이 이보다 좁으면 공이 못 빠져나감
BLADE_FWD = 0.13    # 로봇 중심에서 블레이드까지 앞쪽 거리: 전체 길이 23.7 cm(이성민 실측)의 절반 + 1 cm (가정, 실물 확인 필요)
SPIN_R = 0.145      # 로봇 몸 제자리 회전 반경 (이규혁 Part B, P0-2 유도값)


def blade_gaps(k, blade_w, feedback):
    """블레이드 4대가 토공 구역을 한 번 지나가는 동안 옆 블레이드 사이 가장 좁은/넓은 틈 (m).
    로봇마다 밀림(bias)과 잡음은 시뮬레이터와 같게, 30 cm 구간을 10 cm 씩 쪼개 봄. 블레이드가 틀어진 각도도 반영."""
    rng = random.Random(7 + k)
    e = Engine("normal", 1 + k, verbose=False, drift=True)
    rids = sorted(e.bias)
    ew = e.w.earthwork
    lanes = [ew.cx - ew.half + 0.15 + 0.3 * i for i in range(4)]
    xs = list(lanes)
    gmin, gmax = 9.0, -9.0
    y, y_end = ew.cy - ew.half, ew.cy + ew.half
    while y < y_end - 1e-6:
        seg = min(P["segment_m"], y_end - y)
        corr = [(lanes[i] - (xs[i] + rng.gauss(0, P["pose_err_m"]))) if feedback else 0.0 for i in range(4)]
        noise = [rng.gauss(0, P["lat_noise_m"]) for _ in range(4)]
        for sub in range(3):   # 구간을 3조각으로
            f = seg / 3
            nx = [xs[i] + (corr[i] - e.bias[rids[i]] * seg + noise[i]) / 3 for i in range(4)]
            yaw = [math.atan2(nx[i] - xs[i], f) for i in range(4)]
            half = [blade_w / 2 * math.cos(a) + 0.02 * abs(math.sin(a)) for a in yaw]
            for i in range(3):
                g = (nx[i + 1] - half[i + 1]) - (nx[i] + half[i])
                gmin, gmax = min(gmin, g), max(gmax, g)
            xs = nx
        y += seg
    return gmin, gmax


def cmd_bladefit(args):
    """블레이드 폭 정하기: 옆 블레이드끼리 닿는지(틈 < 0), 공이 사이로 빠지는지(틈 > 공 지름)."""
    n = args.runs
    print(f"블레이드 폭별 ({n}번, 줄 간격 30 cm, 직진 1 m 당 왼쪽 12~20 cm 밀림, 공 지름 {BALL_D * 100:.0f} cm 가정)")
    print(f"{'블레이드 폭':10s} {'줄 복귀':6s} {'닿음(틈<0)':>10s} {'공 빠질 수 있음(틈>공)':>20s} {'가장 좁은 틈 평균':>14s}")
    for bw in (0.24, 0.25, 0.26, 0.27, 0.28, 0.30):
        for fb in (False, True):
            res = [blade_gaps(k, bw, fb) for k in range(n)]
            touch = sum(1 for g in res if g[0] < 0)
            leak = sum(1 for g in res if g[1] > BALL_D)
            print(f"{bw * 100:7.0f} cm  {'켬' if fb else '끔':6s} {touch:7d}/{n} {leak:17d}/{n} {sum(g[0] for g in res) / n * 100:12.1f} cm")
    print("\n지그재그 대형 (1·3번 앞줄, 2·4번 20 cm 뒷줄): 블레이드가 앞뒤로 엇갈려 옆과 닿지 않음 → 줄 간격보다 넓게 해서 겹침")
    print(f"{'블레이드 폭':10s} {'줄 복귀':6s} {'공 빠질 수 있음(틈>공)':>20s} {'가장 넓은 틈 평균':>14s}  같은 줄 옆 로봇(60 cm 간격)과 닿음")
    for bw in (0.30, 0.34, 0.36, 0.38, 0.40):
        for fb in (False, True):
            res = [blade_gaps(k, bw, fb) for k in range(n)]
            leak = sum(1 for g in res if g[1] > BALL_D)
            same_row_touch = sum(1 for g in res if g[0] + 0.30 < 0)   # 앞줄끼리(1·3), 뒷줄끼리(2·4) 거리 ≈ 이웃 틈 + 30 cm
            print(f"{bw * 100:7.0f} cm  {'켬' if fb else '끔':6s} {leak:17d}/{n} {sum(g[1] for g in res) / n * 100:12.1f} cm  {same_row_touch}/{n}")
    bw = P["blade_w"]
    r = max(SPIN_R, math.hypot(bw / 2, BLADE_FWD))
    st = P["blade_stagger_m"]
    diag = math.hypot(0.30, st)
    print(f"\n제자리 회전 (블레이드 {bw * 100:.0f} cm, 로봇 중심에서 블레이드까지 {BLADE_FWD * 100:.0f} cm 가정, 몸 회전 반경 {SPIN_R * 100:.1f} cm):")
    print(f"  블레이드 끝이 그리는 원 반지름 {r * 100:.0f} cm (지름 {2 * r * 100:.0f} cm)")
    print(f"  같은 줄 옆 로봇(60 cm)과: 둘 다 돌아도 {'안 닿음' if 2 * r < 0.60 else '닿음'} (필요 {2 * r * 100:.0f} cm)")
    print(f"  앞뒤 엇갈린 이웃(가로 30 cm, 앞뒤 {st * 100:.0f} cm → {diag * 100:.0f} cm)과: "
          f"둘 다 돌면 {'안 닿음' if 2 * r < diag else '닿음'}, 한쪽만 돌아도 {'안 닿음' if r + SPIN_R < diag else '닿을 수 있음'} "
          f"(블레이드 원 {r * 100:.0f} + 이웃 몸 {SPIN_R * 100:.1f} = {(r + SPIN_R) * 100:.0f} cm)")
    print("  → 붙어 있을 때는 돌지 않고 후진. 꼭 돌아야 하면 앞줄(1·3번)과 뒷줄(2·4번)을 따로, 지그재그 간격을 더 벌림.")


def cmd_plankfix(args):
    """판대기 쏠림 대책 비교: 실제 밀림이 예상과 다를 때도 버티는지. 잔재 5개를 토공 구역 안 아무 데나 뿌림."""
    keep = {k: P[k] for k in ("push_comp", "drift_per_m", "dock_drift_per_m", "earthwork")}
    P["earthwork"] = "plank"   # 판대기 쏠림은 긴 판 방식 문제
    cases = [("실제 밀림이 예상보다 작음 (1 m 당 5~10 cm)", (0.05, 0.10), 0.05),
             ("실제 밀림 예상대로 (12~20 cm)", (0.12, 0.20), 0.107),
             ("실제 밀림이 예상보다 큼 (25~35 cm)", (0.25, 0.35), 0.20),
             ("로봇마다 크게 다름 (0~30 cm)", (0.0, 0.30), 0.107)]
    comps = [("none", "대책 없음"), ("fleet", "① 미리"), ("feedback", "② 복귀"), ("both", "①+②")]
    print(f"{args.runs}번씩, 판대기를 옆으로 옮겨야 한 횟수 (예상 밀림 {P['drift_est_per_m'] * 100:.0f} cm/m, "
          f"위치 측정 오차 {P['pose_err_m'] * 100:.0f} cm)")
    print(f"{'실제 밀림':38s}" + "".join(f"{n:>10s}" for _, n in comps))
    for label, rng, dock in cases:
        P["drift_per_m"], P["dock_drift_per_m"] = rng, dock
        row = []
        for comp, _ in comps:
            P["push_comp"] = comp
            n = 0
            for k in range(args.runs):
                e = Engine("normal", args.seed + k, verbose=False, drift=True)
                r = random.Random(1000 + k)
                e.w.debris = [[r.uniform(0.95, 2.05), r.uniform(0.8, 1.8), 0] for _ in range(5)]
                n += any("옆으로" in w for w in e.run()["warnings"])
            row.append(n)
        print(f"{label:38s}" + "".join(f"{v:10d}" for v in row))
    P.update(keep)
    print("① 미리: 평균 밀림만큼 오른쪽으로 비스듬히 밂. ② 복귀: 구간마다 판대기 위치를 재서 처음 중심선으로 되돌아가게 비스듬히 밂.")


def main():
    ap = argparse.ArgumentParser(description="공정 상태 머신 흐름 테스트 (가짜 로봇 4대, P0~P6)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default="data/process_sim")
    ap.add_argument("--no-save", action="store_true", help="기록 파일을 남기지 않음")
    ap.add_argument("--parallel", action="store_true", help="두 구역 동시 진행 허용")
    ap.add_argument("--earthwork", choices=["blade", "plank"], default=None,
                    help="토공 방식 (기본 blade: 로봇마다 블레이드, plank: 긴 판 하나)")
    ap.add_argument("--push-comp", choices=["none", "fleet", "feedback", "both"], default=None,
                    help="판대기 쏠림 대책 (fleet 미리 보정, feedback 구간마다 중심선 복귀)")
    ap.add_argument("--cam-fov", type=float, default=None, help=f"스포터 카메라 화각 ° (기본 {P['cam_fov_deg']})")
    ap.add_argument("--cam-range", type=float, default=None, help=f"스포터 카메라 판정 거리 m (기본 {P['cam_range_m']})")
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
    pk = sub.add_parser("plankfix", help="판대기 쏠림 대책 비교 (미리 보정 / 구간마다 중심선 복귀)")
    pk.add_argument("--runs", type=int, default=100)
    pk.set_defaults(fn=cmd_plankfix)
    bc = sub.add_parser("bladecmp", help="긴 판 하나 vs 로봇마다 블레이드, 토공 단계 비교")
    bc.add_argument("--runs", type=int, default=100)
    bc.set_defaults(fn=cmd_bladecmp)
    bf = sub.add_parser("bladefit", help="블레이드 폭 정하기 (옆 블레이드와 닿음 / 공이 사이로 빠짐)")
    bf.add_argument("--runs", type=int, default=100)
    bf.set_defaults(fn=cmd_bladefit)
    args = ap.parse_args()
    if args.earthwork is not None:
        P["earthwork"] = args.earthwork
    if args.push_comp is not None:
        P["push_comp"] = args.push_comp
    if args.cam_fov is not None:
        P["cam_fov_deg"] = args.cam_fov
    if args.cam_range is not None:
        P["cam_range_m"] = args.cam_range
    args.fn(args)


if __name__ == "__main__":
    main()

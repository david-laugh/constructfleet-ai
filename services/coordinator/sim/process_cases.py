#!/usr/bin/env python3
"""상태 전이 시험 (Part D) — 상태마다 "조건이 맞으면 다음 상태로, 안 맞으면 정해진 실패 처리로" 가는지 하나씩 확인.

process_flow.py 의 `check` 는 시나리오 전체를 처음부터 끝까지 돌린다. 여기서는 정상 흐름을 원하는 상태까지 돌린 뒤
현장을 조금 바꿔서(로봇 끊김, 배터리 부족, 잔재 남음, 자재 안 보임 …) 그 상태 처리를 한 번만 실행하고 결과를 본다.
기대 결과는 상태 머신 문서(docs/reports/member-03/2026-11-15-process-state-machine.md)의 "넘어감 / 실패하면" 을 따른다.

    python process_cases.py            모든 경우 실행, 표 출력 (실패가 있으면 종료 코드 1)
    python process_cases.py P4         상태 번호가 P4 로 시작하는 경우만
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import process_flow as pf  # noqa: E402
from process_flow import Abort, Engine, P  # noqa: E402


# ---------------------------------------------------------------- 도구
def reach(state, scenario="normal", when=None, parallel=False, earthwork="blade", max_steps=3000) -> Engine:
    """정상 흐름(또는 scenario)을 state 에 처음 들어갈 때까지 돌림 (when 이 있으면 그것도 만족할 때까지).
    earthwork: blade(로봇마다 블레이드, 기본) 또는 plank(긴 판 하나)."""
    P["earthwork"] = earthwork
    e = Engine(scenario, 1, verbose=False, parallel=parallel)
    for _ in range(max_steps):
        if e.state == state and (when is None or when(e)):
            return e
        if e.status != "running":
            break
        e.visits[e.state] = e.visits.get(e.state, 0) + 1
        e.tick()
        if e.inject():
            continue
        getattr(e, "s_" + e.state.replace("-", "_"))()
    raise RuntimeError(f"{state} 에 못 감 (끝 {e.status}@{e.state})")


def step(e: Engine):
    """지금 상태 처리를 한 번 실행."""
    try:
        getattr(e, "s_" + e.state.replace("-", "_"))()
    except Abort:
        pass


def robot(e, rid="mechdog-03"):
    return e.w.robots[rid]


def fail_first_responses(e):
    """처음 한 번만 응답이 없고(1대), 다시 보내면 응답이 옴."""
    orig, n = e.responses, [0]

    def wrapped(rids):
        n[0] += 1
        if n[0] == 1:
            e.t += P["resp_wait_s"]
            return False, [rids[-1]], P["resp_wait_s"]
        return orig(rids)
    e.responses = wrapped


def flicker_once(e, kind):
    """첫 판정만 확정이 안 되고 다음 판정은 정상."""
    orig, n = e.vision, [0]

    def wrapped(k, cam, **kw):
        if k == kind:
            n[0] += 1
            if n[0] == 1:
                e.t += 40 * P["frame_s"]
                return None, 40
        return orig(k, cam, **kw)
    e.vision = wrapped


def recover_tracking(e, rid):
    r = e.w.robots[rid]
    r.tracking = False
    e.tick = lambda: setattr(r, "tracking", True)


def mat_of(e):
    return e.w.materials[e.mat]


def zone_of(e):
    m = mat_of(e)
    return e.w.zones[m.target_zone]


# ---------------------------------------------------------------- 경우
# (상태, 경우 설명, 도달 옵션 dict, 바꾸기 fn(e) 또는 None, 기대)
# 기대: ("go", 다음상태) 정상 전이 / ("warn", 다음상태) 관리자 알림 후 진행 / ("operator",) 관리자 판단 대기에서 멈춤
#       ("status", 값) 공정 상태 / 끝에 검사 fn(e)->bool 을 붙일 수 있음
def last_row(e):
    return len([y for y in e.sweep_rows if y > e.w.plank[1] + 1e-6]) == 1


PLANK = {"earthwork": "plank"}   # 긴 판 방식으로 시험하는 경우 (판 전용 상태 등)

CASES = [
    ("P0-01", "도면 받음", {}, None, ("go", "P0-02a")),
    ("P0-02a", "도면 정상", {}, None, ("go", "P0-03a")),
    ("P0-02a", "구역 A 가 지도 밖", {}, lambda e: setattr(e.w.zones["A"], "cx", 2.95), ("operator",)),
    ("P0-02a", "구역 B 가 구역 A 와 겹침", {}, lambda e: setattr(e.w.zones["B"], "cx", 0.7), ("operator",)),
    ("P0-03a", "4대 연결", {}, None, ("go", "P0-03b")),
    ("P0-03a", "1대 연결 안 됨 (10초 기다려도)", {}, lambda e: setattr(robot(e), "connected", False), ("operator",)),
    ("P0-03b", "4대 준비됨", {}, None, ("go", "P0-04")),
    ("P0-03b", "1대 비상정지 상태", {}, lambda e: setattr(robot(e), "estop", True), ("operator",)),
    ("P0-03b", "1대 배터리 20%", {}, lambda e: setattr(robot(e), "battery", 0.2), ("operator",)),
    ("P0-04", "4대 위치 추적됨", {}, None, ("go", "P0-02b")),
    ("P0-04", "1대 위치 놓침 → 다시 추정해서 찾음", {}, lambda e: recover_tracking(e, "mechdog-02"), ("go", "P0-02b")),
    ("P0-04", "1대 위치 놓침 → 다시 추정해도 못 찾음", {}, lambda e: setattr(robot(e), "tracking", False), ("operator",)),
    ("P0-02b", "현장 물체가 도면과 같음", {}, None, ("go", "P0-05")),
    ("P0-02b", "자재 B 가 도면보다 50 cm 옆", {}, lambda e: setattr(e.w.materials["mat-B"], "x", 2.0), ("operator",)),
    ("P0-05", "공정 계획 만듦", {}, None, ("go", "P0-06", lambda e: e.zone_queue == ["A", "B", "C"] and e.sweep_rows)),
    ("P0-06", "시작 지시 받음", {}, None, ("go", "P1-01")),

    ("P1-01", "블레이드 4대 장착·초음파 정상", {}, None, ("go", "P1-02")),
    ("P1-01", "1대 블레이드가 초음파를 가림", {}, lambda e: setattr(robot(e), "blade_ok", False), ("operator",)),
    ("P1-01", "[긴 판] 판대기 좌표 읽음", PLANK, None, ("go", "P1-02")),
    ("P1-02", "4개 줄 출발 위치", {}, None, ("go", "P1-03a", lambda e: len(e.goals) == 4)),
    ("P1-02", "[긴 판] 판대기 앞 접근 위치 4개", PLANK, None, ("go", "P1-03a", lambda e: len(e.goals) == 4)),
    ("P1-03a", "경로 생성", {}, None, ("go", "P1-03b")),
    ("P1-03b", "4대 접근 위치 도착", {}, None, ("go", "P1-04")),
    ("P1-03b", "1대가 30 cm 떨어져 있었지만 이동해서 도착", {}, lambda e: setattr(robot(e), "x", robot(e).x - 0.3), ("go", "P1-04")),
    ("P1-03b", "1대가 떨어진 채 길이 막힘 (재요청 2번)", {},
     lambda e: (setattr(robot(e), "x", robot(e).x - 0.3), setattr(robot(e), "stuck", True)), ("operator",)),
    ("P1-03b", "1대 통신 끊김", {}, lambda e: setattr(robot(e), "connected", False), ("operator",)),
    ("P1-04", "일렬 정렬 → 붙기 없이 작업 승인", {}, None, ("go", "P1-05b")),
    ("P1-04", "[긴 판] 일렬 정렬 → 판대기에 붙기", PLANK, None, ("go", "P1-05a")),
    ("P1-04", "1대가 10 cm 앞에 나와 있고 움직이지 못함 (재정렬 3번)", {},
     lambda e: (setattr(robot(e), "y", robot(e).y + 0.1), setattr(robot(e), "stuck", True)), ("operator",)),
    ("P1-05a", "[긴 판] 4대 DOCK", PLANK, None, ("go", "P1-05b")),
    ("P1-05a", "[긴 판] DOCK 중 1대 통신 끊김 → 전원 정지", PLANK, lambda e: setattr(robot(e), "connected", False),
     ("operator",)),
    ("P1-05b", "관리자 승인", {}, None, ("go", "P2-01")),

    ("P2-01", "시작선까지 밂", {}, None, ("go", "P2-02")),
    ("P2-01", "1대 통신 끊김", {}, lambda e: setattr(robot(e), "connected", False), ("operator",)),
    ("P2-02", "4대 구간 명령 받음", {}, None, ("go", "P2-03")),
    ("P2-02", "1대 응답 없음 → 1회 재발행에 응답", {}, fail_first_responses, ("go", "P2-03")),
    ("P2-02", "1대 응답 없음 (재발행해도)", {}, lambda e: setattr(robot(e), "connected", False), ("operator",)),
    ("P2-03", "구간 밀기, 경로 남음", {}, None, ("go", "P2-02")),
    ("P2-03", "마지막 구간", {"when": last_row}, None, ("go", "P2-04a")),
    ("P2-04a", "4대 후진", {}, None, ("go", "P2-04b")),
    ("P2-04b", "잔재 0개", {}, None, ("go", "P3-01")),
    ("P2-04b", "잔재 1개 남음", {}, lambda e: e.w.debris.append([1.5, 1.0, 0]), ("go", "P2-05a")),
    ("P2-04b", "개수 확정 안 됨 → 다른 카메라로 다시 봄", {}, lambda e: flicker_once(e, "debris_count"), ("go", "P3-01")),
    ("P2-04b", "개수 확정 안 됨 (다시 봐도)", {}, lambda e: e.force_vision.update(debris_count="flicker"), ("operator",)),
    ("P2-05a", "재작업 1번째", {"scenario": "debris_rework"}, None, ("go", "P2-05b")),
    ("P2-05a", "재작업 2번 했는데도 남음 → 관리자 결정으로 반납", {"scenario": "debris_rework"},
     lambda e: setattr(e, "rework", P["rework_max"]), ("warn", "P3-01")),
    ("P2-05b", "후진으로 시작선 앞까지 돌아와 다시 (제자리 회전 없음)", {"scenario": "debris_rework"}, None,
     ("go", "P2-02", lambda e: max(r.y for r in e.w.robots.values()) < e.w.earthwork.cy - e.w.earthwork.half)),
    ("P2-05b", "[긴 판] 판대기 옮겨 다시 붙기 (옆으로 옮기는 방법 미정 알림)", {"scenario": "debris_rework", "earthwork": "plank"},
     None, ("warn", "P2-02")),

    ("P3-01", "판 반납 없음 → 바로 결과 검증", {}, None, ("go", "P3-04")),
    ("P3-01", "[긴 판] 복귀 경로", PLANK, None, ("go", "P3-02")),
    ("P3-02", "[긴 판] 판대기 끌고 복귀", PLANK, None, ("go", "P3-03a")),
    ("P3-02", "[긴 판] 1대 통신 끊김", PLANK, lambda e: setattr(robot(e), "connected", False), ("operator",)),
    ("P3-03a", "[긴 판] 최종 정렬", PLANK, None, ("go", "P3-03b")),
    ("P3-03b", "[긴 판] 분리", PLANK, None, ("go", "P3-04")),
    ("P3-04", "토공 구역 잔재 0개", {}, None, ("go", "P4-01")),
    ("P3-04", "잔재 남음 → 관리자 결정으로 다음 단계", {}, lambda e: e.w.debris.append([1.5, 1.0, 0]), ("warn", "P4-01")),

    ("P4-01", "다음 구역 A", {}, None, ("go", "P4-03", lambda e: e.zone == "A")),
    ("P4-01", "남은 구역 없음", {}, lambda e: e.zone_queue.clear(), ("go", "P6-01a")),
    ("P4-01", "두 구역 동시 후보 (판정 거리 2.6 m)", {"parallel": True}, lambda e: P.update(cam_range_m=2.6),
     ("go", "P4-03", lambda e: e.pair == ("A", "B"))),
    ("P4-01", "두 구역이 한 자리에서 안 보임 → 하나씩", {"parallel": True}, lambda e: P.update(cam_range_m=1.5),
     ("go", "P4-03", lambda e: e.pair is None)),
    ("P4-03", "작업 가능 4대", {}, None, ("go", "P4-04a")),
    ("P4-03", "작업 가능 1대뿐 (30초 기다려도)", {},
     lambda e: [setattr(e.w.robots[r], "connected", False) for r in ("mechdog-01", "mechdog-02", "mechdog-03")],
     ("operator",)),
    ("P4-04a", "구역에 가장 가까운 로봇이 스포터", {}, None, ("go", "P4-04b", lambda e: e.spotter is not None)),
    ("P4-04a", "보낼 수 있는 스포터 없음", {}, lambda e: e.no_spotter.update(e.w.robots), ("operator",)),
    ("P4-04b", "스포터 관측 위치 도착", {}, None, ("go", "P4-02")),
    ("P4-04b", "스포터 길이 막힘 → 다른 스포터", {}, lambda e: setattr(e.w.robots[e.spotter], "stuck", True),
     ("go", "P4-04a", lambda e: len(e.no_spotter) == 1)),
    ("P4-02", "자재 크기 소형 → 레이버러 1대", {}, None, ("go", "P4-05", lambda e: e.need == 1)),
    ("P4-02", "자재가 안 보임 → 다른 관측 위치", {}, lambda e: e.force_vision.update(material_size=None),
     ("go", "P4-04b", lambda e: e.obs_try == 1)),
    ("P4-02", "마지막 관측 위치에서도 안 보임", {},
     lambda e: (e.force_vision.update(material_size=None), setattr(e, "obs_try", len(e._obs_candidates()) - 1)),
     ("operator",)),
    ("P4-05", "레이버러 확보", {}, None, ("go", "P5-02a", lambda e: len(e.laborers) == e.need)),
    ("P4-05", "대형 자재인데 레이버러 2대뿐 → 계속 대기", {"when": lambda e: e.zone == "C"},
     lambda e: setattr(robot(e, "mechdog-04"), "connected", False), ("status", "waiting_robots")),
    ("P4-05", "막힌 로봇은 빼고 고름", {}, lambda e: e.blocked.add("mechdog-04"),
     ("go", "P5-02a", lambda e: "mechdog-04" not in e.laborers)),

    ("P5-02a", "경로 생성", {}, None, ("go", "P5-02b")),
    ("P5-02b", "레이버러 자재 앞 도착", {}, None, ("go", "P5-02c")),
    ("P5-02b", "레이버러 통신 끊김 → 빼고 재배정", {}, lambda e: setattr(e.w.robots[e.laborers[0]], "connected", False),
     ("go", "P4-01")),
    ("P5-02b", "레이버러 길이 막힘 → 그 로봇 빼고 다시 고름", {}, lambda e: setattr(e.w.robots[e.laborers[0]], "stuck", True),
     ("go", "P4-05", lambda e: len(e.blocked) == 1)),
    ("P5-02c", "정렬 후 DOCK", {}, None, ("go", "P5-03")),
    ("P5-03", "경로 위 인형 없음", {}, None, ("go", "P5-04")),
    ("P5-03", "경로 위 인형이 계속 있음 (30초 넘게)", {}, lambda e: e.w.dolls.append((0.5, 2.3)), ("operator",)),
    ("P5-04", "레이버러 승인 확인", {}, None, ("go", "P5-05a")),
    ("P5-04", "레이버러 응답 없음 (재발행 2번) → 빼고 재배정", {},
     lambda e: setattr(e.w.robots[e.laborers[0]], "connected", False), ("go", "P4-01")),
    ("P5-05a", "구간 밀기, 남음", {}, None, ("go", "P5-05a")),
    ("P5-05a", "자재가 이미 목표 구역 안", {},
     lambda e: (setattr(mat_of(e), "x", zone_of(e).cx), setattr(mat_of(e), "y", zone_of(e).cy)), ("go", "P5-05b")),
    ("P5-05a", "레이버러 통신 끊김", {}, lambda e: setattr(e.w.robots[e.laborers[0]], "connected", False), ("go", "P4-01")),
    ("P5-05b", "도착", {}, None, ("go", "P5-06")),
    ("P5-06", "자재 도착 확인", {}, None, ("go", "P5-07")),
    ("P5-06", "5 cm 모자람 → 10 cm 더 밀어서 도착", {},
     lambda e: setattr(mat_of(e), "y", zone_of(e).cy - zone_of(e).half - 0.05), ("go", "P5-07")),
    ("P5-06", "80 cm 모자람 (더 밀어도)", {}, lambda e: setattr(mat_of(e), "y", zone_of(e).cy - 0.8), ("operator",)),
    ("P5-07", "구역 완료", {}, None, ("go", "P4-01", lambda e: e.zones_done == ["A"] and not e.laborers)),

    ("P6-01a", "토공·구역 모두 정상", {}, None, ("go", "P6-01b")),
    ("P6-01a", "구역 C 자재 없음 → 관리자 결정으로 기록 후 종료", {}, lambda e: setattr(e.w.materials["mat-C"], "y", 1.0),
     ("warn", "P6-01b")),
    ("P6-01b", "결과 확정", {}, None, ("go", "P6-02a")),
    ("P6-02a", "4대 정지", {}, None, ("go", "P6-02b")),
    ("P6-02b", "결과 저장", {}, None, ("status", "done")),
]


def run_case(state, opts, change, expect):
    keep = dict(P)
    try:
        e = reach(state, scenario=opts.get("scenario", "normal"), when=opts.get("when"), parallel=opts.get("parallel", False),
                  earthwork=opts.get("earthwork", "blade"))
        warn0 = len(e.warnings)
        if change:
            change(e)
        step(e)
        kind = expect[0]
        extra = expect[-1] if callable(expect[-1]) else None
        got = f"{e.status}@{e.state}" + (" +알림" if len(e.warnings) > warn0 else "")
        if kind == "go":
            ok = e.status == "running" and e.state == expect[1] and len(e.warnings) == warn0
            want = f"running@{expect[1]}"
        elif kind == "warn":
            ok = e.status == "running" and e.state == expect[1] and len(e.warnings) > warn0
            want = f"running@{expect[1]} +알림"
        elif kind == "operator":
            ok = e.status == "waiting_operator" and e.state == state
            want = f"waiting_operator@{state}"
        else:
            ok = e.status == expect[1]
            want = f"{expect[1]}@…"
        if ok and extra is not None and not extra(e):
            ok, got = False, got + " (추가 조건 틀림)"
        return ok, want, got
    except Exception as ex:  # noqa: BLE001
        return False, str(expect[:2]), f"오류: {ex}"
    finally:
        P.clear()
        P.update(keep)


def main():
    flt = sys.argv[1] if len(sys.argv) > 1 else ""
    cases = [c for c in CASES if c[0].startswith(flt)]
    print("토공 방식: 기본은 로봇마다 블레이드, [긴 판] 표시는 긴 판 하나 방식으로 시험")
    print(f"{'상태':7s} {'결과':4s} {'경우':44s} {'기대':28s} 실제")
    fails = 0
    for state, name, opts, change, expect in cases:
        ok, want, got = run_case(state, opts, change, expect)
        fails += not ok
        print(f"{state:7s} {'PASS' if ok else 'FAIL':4s} {name:44s} {want:28s} {'' if ok else got}")
    covered = {c[0] for c in cases}
    every = {sid for sid, _ in pf.STATES}
    print(f"\n{len(cases) - fails}/{len(cases)} PASS, 상태 {len(covered & every)}/{len(every)}개 시험"
          + (f" (빠진 상태 {sorted(every - covered)})" if not flt and every - covered else ""))
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()

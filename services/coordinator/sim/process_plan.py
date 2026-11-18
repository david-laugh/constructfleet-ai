#!/usr/bin/env python3
"""공정 상태 머신 → 로봇 4대 행동표 (Part D). 시나리오를 13단계로 나누고, 단계마다 4대에게 줄 기본 행동을 뽑는다.

상태 머신은 process_flow.py 의 P0~P6 (docs/reports/member-03/2026-11-15-process-state-machine.md) 를 그대로 쓰고,
그 위에 큰 단계 13개를 묶었다. 정상 흐름을 한 번 돌리면서 로봇 이동·관측·역할 수신을 기본 행동으로 기록한다.

기본 행동 (로봇 1대 기준):
  TURN_LEFT / TURN_RIGHT 각도   제자리 회전 (브리지 1번 최대 90°)
  FORWARD 거리                  일반 전진 (브리지 안전 제한 그대로: 앞 16.5 cm 안 거절)
  BACKWARD 거리                 후진 (브리지 1번 최대 1초 ≈ 6.8 cm, 여러 번 나눠 보냄)
  DOCK 거리                     판대기·자재에 붙기 (작업 전용 근접 이동, 브리지에 아직 없음)
  PUSH_STEP 거리                붙은 채 한 구간 밀기 (작업 전용, 브리지에 아직 없음)
  OBSERVE 대상                  제자리에서 카메라로 판정 (잔재 개수, 자재 크기, 도착, 경로 위 인형, 현장 물체)
  ROLE 역할 / ACK               역할·승인 수신 응답
  STOP                          정지·대기
  ·                             이번 단계에서 할 일 없음 (제자리 대기)

사용:
  python process_plan.py stages                 13단계와 각 단계에 든 상태
  python process_plan.py plan                   정상 흐름 행동표 출력 + 저장 (data/process_plan/)
  python process_plan.py plan --scenario debris_rework
  python process_plan.py plan --parallel --cam-range 1.8   두 구역 동시 진행 행동표
  python process_plan.py opt                    출발 위치·구역 동시 진행 방식별 시간 비교
  옵션: --out DIR, --no-save
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import process_flow as pf  # noqa: E402

BACK_PER_CMD_M = 0.068   # 후진 1번(1초) 이동 거리, 이성민 측정 step 50

STAGES = [
    (1, "도면 준비", ["P0-01", "P0-02a"]),
    (2, "로봇 점검", ["P0-03a", "P0-03b", "P0-04"]),
    (3, "현장 확인 (제자리)", ["P0-02b"]),
    (4, "계획·시작 승인", ["P0-05", "P0-06"]),
    (5, "토공 출발 정렬", ["P1-01", "P1-02", "P1-03a", "P1-03b", "P1-04"]),
    (6, "작업 승인 (긴 판: 붙기)", ["P1-05a", "P1-05b"]),
    (7, "토공 밀기", ["P2-01", "P2-02", "P2-03"]),
    (8, "잔재 확인·재작업", ["P2-04a", "P2-04b", "P2-05a", "P2-05b"]),
    (9, "토공 검증 (긴 판: 반납)", ["P3-01", "P3-02", "P3-03a", "P3-03b", "P3-04"]),
    (10, "역할 배정", ["P4-01", "P4-03", "P4-04a", "P4-04b", "P4-02", "P4-05"]),
    (11, "자재 접근·결합", ["P5-02a", "P5-02b", "P5-02c", "P5-03", "P5-04"]),
    (12, "공동 이송·도착", ["P5-05a", "P5-05b", "P5-06", "P5-07"]),
    (13, "최종 점검·종료", ["P6-01a", "P6-01b", "P6-02a", "P6-02b"]),
]
STAGE_OF = {sid: (n, name) for n, name, sids in STAGES for sid in sids}
assert set(STAGE_OF) == {sid for sid, _ in pf.STATES}, "13단계가 P0~P6 상태를 빠짐없이 덮어야 함"

DOCK_STATES = {"P1-05a", "P5-02c"}
PUSH_STATES = {"P2-01", "P2-03", "P5-05a"}
VISION_NAMES = {"debris_count": "잔재 개수", "material_size": "자재 크기", "material_arrival": "자재 도착",
                "path_clear": "경로 위 인형", "object_inventory": "현장 물체"}
ROLE_ACK = {"P4-04a": "ROLE 스포터", "P4-05": "ROLE 레이버러", "P5-04": "ACK 이송 승인", "P6-02a": "STOP"}


def cm(m):
    return f"{m * 100:.0f} cm"


class PlanEngine(pf.Engine):
    """process_flow.Engine 를 그대로 돌리면서 로봇별 기본 행동을 기록한다."""

    def __init__(self, scenario, seed=1, parallel=False):
        super().__init__(scenario, seed, verbose=False, drift=False, parallel=parallel)
        self.rows: list[dict] = []
        self._p2_05b_moves = 0

    def run(self, max_steps=2000):
        s = super().run(max_steps)
        self.rows.sort(key=lambda r: r["t"])   # 동시 진행이면 두 구역 행이 시간 순으로 섞임
        return s

    def _row(self, acts: dict[str, str], what: str):
        n, name = STAGE_OF[self.state]
        self.rows.append({"stage": n, "stage_name": name, "state": self.state,
                          "state_name": pf.STATE_NAMES[self.state], "t": round(self.t, 1), "what": what,
                          "zone": self.zone if self.state.startswith(("P4", "P5")) else None,
                          "actions": acts, "next": None})

    def go(self, nxt, why):
        # 이 상태에서 기록한 마지막 행에 넘어가는 조건을 붙임 (행동이 없던 상태는 조건만 있는 행)
        if not self.rows or self.rows[-1]["state"] != self.state or self.rows[-1]["next"] is not None:
            self._row({}, "")
        self.rows[-1]["next"] = f"→ {nxt} ({why})"
        super().go(nxt, why)

    # ---------- 이동 → 기본 행동
    def _kind(self, backward, noise):
        s = self.state
        if s == "P2-05b":
            self._p2_05b_moves += 1
        if backward:
            if s in ("P3-02",) or (s == "P2-05b" and noise == "group"):
                return "BACKWARD", "판대기 끌기"
            if noise == "fine":
                return "BACKWARD", "줄 맞춤"
            return "BACKWARD", "떨어지기"
        if s in DOCK_STATES or (s == "P2-05b" and self._p2_05b_moves == 1):
            return "DOCK", "붙기"
        if s in PUSH_STATES:
            if self.blade and s.startswith("P2"):   # 블레이드는 낮게 달아 초음파를 안 가림 → 일반 전진으로 밂
                return "FORWARD", "블레이드로 밀기"
            return "PUSH_STEP", "밀기"
        return "MOVE", "이동"

    def move(self, rids, goals, backward=False, noise=None):
        kind, what = self._kind(backward, noise)
        acts = {}
        for rid in rids:
            r = self.w.robots[rid]
            if not r.connected:
                acts[rid] = "(응답 없음)"
                continue
            gx, gy = goals[rid]
            d = pf.dist(r.pos, (gx, gy))
            if d < 0.005:
                continue
            if kind == "BACKWARD":
                n = math.ceil(d / BACK_PER_CMD_M)
                acts[rid] = f"BACKWARD {cm(d)} ({n}번)"
            elif kind in ("DOCK", "PUSH_STEP"):
                acts[rid] = f"{kind} {cm(d)}"
            elif kind == "FORWARD":
                acts[rid] = f"FORWARD {cm(d)} (블레이드)"
            else:
                want = math.degrees(math.atan2(gy - r.y, gx - r.x))
                turn = (want - r.heading_deg + 180) % 360 - 180
                parts = []
                if abs(turn) >= 3:
                    parts.append(f"{'TURN_LEFT' if turn > 0 else 'TURN_RIGHT'} {abs(turn):.0f}°")
                parts.append(f"FORWARD {cm(d)}")
                acts[rid] = " → ".join(parts)
                if self.state == "P2-05b" and self._p2_05b_moves >= 3:
                    acts[rid] = "(판대기 옆으로 옮기기, 방법 미정) " + acts[rid]
        if acts:
            self._row(acts, what)
        return super().move(rids, goals, backward, noise)

    def _turn_row(self, rids, want, what="방향 맞춤"):
        acts = {}
        for rid in rids:
            turn = (want - self.w.robots[rid].heading_deg + 180) % 360 - 180
            if abs(turn) >= 3:
                acts[rid] = f"{'TURN_LEFT' if turn > 0 else 'TURN_RIGHT'} {abs(turn):.0f}°"
        if acts:
            self._row(acts, what)

    def s_P1_04(self):
        self._turn_row(list(self.w.robots), 90.0)
        super().s_P1_04()

    def s_P5_02c(self):
        ux, uy = self._push_dir()
        self._turn_row(self.laborers, math.degrees(math.atan2(uy, ux)))
        super().s_P5_02c()

    def s_P4_04b(self):
        super().s_P4_04b()
        if self.pair_obs is not None and self.state == "P4-02":
            self.rows[-1]["actions"][self.spotter] += f" → 두 구역 가운데로 회전"

    # ---------- 관측·역할
    def vision(self, kind, cam, **kw):
        self._row({cam: f"OBSERVE {VISION_NAMES.get(kind, kind)}"}, "관측")
        return super().vision(kind, cam, **kw)

    def responses(self, rids):
        label = ROLE_ACK.get(self.state)
        if label:
            self._row({rid: label for rid in rids}, "응답")
        return super().responses(rids)

    def s_P6_01a(self):
        # 최종 점검: 현장 가운데에 가장 가까운 로봇 1대가 토공 구역과 구역 A·B·C 를 차례로 관측
        mid = (pf.FIELD_M / 2, pf.FIELD_M / 2)
        cam = min(self.avail(), key=lambda r: (pf.dist(r.pos, mid), r.rid)).rid
        self._row({cam: "OBSERVE 잔재 개수 (토공 구역) → 자재 도착 (구역 A·B·C)"}, "관측")
        super().s_P6_01a()


# ---------------------------------------------------------------- 최적화 비교
def stage_times(eng) -> dict[int, float]:
    tr = [r for r in eng.log if "to" in r]
    out: dict[int, float] = {}
    for a, b in zip(tr, tr[1:] + [{"t": eng.t}]):
        n = STAGE_OF[a["to"]][0]
        out[n] = out.get(n, 0.0) + max(0.0, b["t"] - a["t"])
    return out


def turn_total(rows) -> float:
    tot = 0.0
    for r in rows:
        for a in r["actions"].values():
            for part in a.split("→"):
                p = part.strip().split()
                if len(p) >= 2 and p[0].startswith("TURN_") and p[1].endswith("°"):
                    tot += float(p[1][:-1])
    return tot


def cmd_opt(args):
    """출발 위치(흩어짐 / 판대기 앞 일렬) × 구역 진행(하나씩 / 두 구역 동시) 비교. 동시 진행은 카메라 판정 거리에 따라 됨·안 됨."""
    fov, rng0 = pf.P["cam_fov_deg"], pf.P["cam_range_m"]
    variants = [("출발 흩어짐 · 하나씩 (예전)", False, False, rng0),
                ("출발 일렬 · 하나씩", True, False, rng0)]
    variants += [(f"출발 일렬 · 동시 허용 (판정 거리 {r} m)", True, True, r) for r in (1.5, 2.0, 2.6)]
    print(f"정상 흐름, 이동 오차 없음. 직진 16 cm/s, 회전 10 °/s (이성민 측정). 카메라 화각 {fov:.0f}° (실측)\n")
    print(f"{'방식':34s} {'총 시간':>7s} {'출발 정렬·결합':>9s} {'자재 이송':>7s} {'회전 합':>7s}  구역 진행")
    for name, inline, par, rng in variants:
        pf.P["cam_range_m"] = rng
        e = PlanEngine("normal", parallel=par)
        if not inline:   # 예전 출발 위치: 0.5 m 간격, 판대기에서 25 cm 아래
            for i, rid in enumerate(sorted(e.w.robots)):
                r = e.w.robots[rid]
                r.x, r.y, r.heading_deg = 0.6 + 0.5 * i, 0.2, 90.0
        s = e.run()
        st = stage_times(e)
        pair = [r["why"] for r in e.log if "to" in r and "동시 후보" in r.get("why", "")]
        how = "A·B 동시 → C" if pair else "A → B → C"
        print(f"{name:34s} {s['sim_time_s']:6.0f}s {st.get(5, 0) + st.get(6, 0):12.0f}s "
              f"{st.get(10, 0) + st.get(11, 0) + st.get(12, 0):9.0f}s {turn_total(e.rows):7.0f}°  {how}"
              + ("" if s["status"] == "done" else f"  ({s['status']}@{s['end_state']})"))
    pf.P["cam_range_m"] = rng0
    print("\n동시 진행 조건: 스포터 한 자리에서 두 구역의 자재·목표 구역이 화각·판정 거리 안에 모두 들어오고, "
          "레이버러 합(A 1 + B 2)이 스포터 뺀 로봇 수 이하. 두 구역 로봇의 길 겹침은 따지지 않음.")


# ---------------------------------------------------------------- 출력
def table_md(rows, rids):
    head = "| # | 단계 | 상태 | " + " | ".join(rids) + " | 넘어가는 조건 |"
    sep = "|" + "---|" * (len(rids) + 4)
    out = [head, sep]
    last_stage = None
    for i, r in enumerate(rows, 1):
        stage = f"{r['stage']}. {r['stage_name']}" if r["stage"] != last_stage else ""
        last_stage = r["stage"]
        cells = [r["actions"].get(rid, "·") for rid in rids]
        zone = f" [구역 {r['zone']}]" if r.get("zone") else ""
        out.append(f"| {i} | {stage} | {r['state']} {r['state_name']}{zone} | " + " | ".join(cells)
                   + f" | {r['next'] or ''} |")
    return "\n".join(out)


def counts(rows, rids):
    """단계별 로봇마다 기본 행동 개수."""
    res = {}
    for r in rows:
        for rid, a in r["actions"].items():
            k = a.split()[0]
            res.setdefault(r["stage"], {}).setdefault(rid, {}).setdefault(k, 0)
            res[r["stage"]][rid][k] += 1
    return res


def cmd_stages(args):
    for n, name, sids in STAGES:
        print(f"{n:2d}. {name:16s} {', '.join(sids)}")
    print(f"\n13단계, 상태 {sum(len(s) for _, _, s in STAGES)}개")


def cmd_plan(args):
    if args.scenario not in pf.SCENARIOS:
        sys.exit(f"시나리오 없음: {args.scenario}")
    if args.cam_range is not None:
        pf.P["cam_range_m"] = args.cam_range
    eng = PlanEngine(args.scenario, parallel=args.parallel)
    s = eng.run()
    rids = sorted(eng.w.robots)
    md = table_md(eng.rows, rids)
    print(f"[{args.scenario}] {pf.SCENARIOS[args.scenario]} — 결과 {s['status']}@{s['end_state']}, "
          f"흉내 시간 {s['sim_time_s'] / 60:.1f} 분, 행 {len(eng.rows)}개\n")
    print(md)
    c = counts(eng.rows, rids)
    print("\n단계별 로봇 행동 수")
    for n, name, _ in STAGES:
        if n in c:
            per = "; ".join(f"{rid[-2:]}: " + ", ".join(f"{k} {v}" for k, v in sorted(c[n][rid].items()))
                            for rid in rids if rid in c[n])
            print(f"  {n:2d}. {name:16s} {per}")
    if not args.no_save:
        od = Path(args.out) / datetime.now().strftime("%Y-%m-%d-%H%M%S")
        od.mkdir(parents=True, exist_ok=True)
        (od / f"{args.scenario}{"-parallel" if args.parallel else ""}.md").write_text(md + "\n", encoding="utf-8")
        with (od / f"{args.scenario}{"-parallel" if args.parallel else ""}.csv").open("w", encoding="utf-8-sig", newline="") as f:
            w = csv.writer(f)
            w.writerow(["no", "stage", "stage_name", "state", "state_name", "t_s", *rids, "next"])
            for i, r in enumerate(eng.rows, 1):
                w.writerow([i, r["stage"], r["stage_name"], r["state"], r["state_name"], r["t"],
                            *[r["actions"].get(rid, "") for rid in rids], r["next"] or ""])
        (od / f"{args.scenario}{"-parallel" if args.parallel else ""}.json").write_text(json.dumps({"summary": s, "rows": eng.rows}, ensure_ascii=False,
                                                             indent=1), encoding="utf-8")
        print(f"\n저장: {od}")


def main():
    ap = argparse.ArgumentParser(description="공정 상태 머신 → 로봇 4대 기본 행동표 (13단계)")
    ap.add_argument("--out", default="data/process_plan")
    ap.add_argument("--no-save", action="store_true")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("stages", help="13단계 목록").set_defaults(fn=cmd_stages)
    p = sub.add_parser("plan", help="행동표 출력")
    p.add_argument("--scenario", default="normal")
    p.add_argument("--parallel", action="store_true", help="두 구역 동시 진행 허용")
    p.add_argument("--cam-range", type=float, default=None, help="스포터 카메라 판정 거리 m")
    p.set_defaults(fn=cmd_plan)
    sub.add_parser("opt", help="출발 위치·구역 동시 진행 방식별 시간 비교").set_defaults(fn=cmd_opt)
    a = ap.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()

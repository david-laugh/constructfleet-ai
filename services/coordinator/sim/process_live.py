#!/usr/bin/env python3
"""공정 엔진을 실물 로봇 주행 노드에 붙이기 (2026-11-30) — process_flow 상태 머신 그대로, 이동·작업만 실물 계약으로.

process_mqtt.MqttEngine 은 가짜 로봇(bridge_robot.py)에 직접 동작 명령(FORWARD/TURN)을 보낸다. 실물 로봇은
localization 의 live fleet 노드(localization.nav.live_fleet)가 위치 추정·경로 계획·안전을 책임지므로, 코디네이터가
로봇에 직접 명령하면 명령 주체가 둘이 된다. 여기서는:
  * 이동      : dogistics/robots/<id>/nav/request {request_id, task_id, goal{x_m, y_m, heading_rad}} 를 보내고
                /nav/status 의 arrived | failed | blocked | rejected 를 기다린다 (같은 request_id).
  * 위치      : dogistics/robots/<id>/pose (robot-pose.v1, 각 로봇 자기 위치 추정) — sim 토픽 안 씀.
  * 연결 확인 : telemetry 또는 pose 가 3 s 안에 왔는지 (PING·HEARTBEAT 안 보냄: 로봇 세션은 live fleet 의 것).
  * 호퍼 작업 : dogistics/robots/<laborer>/task {task_id, kind: hopper, hopper, spotter_id} → /task/status
                accepted → running … → done | failed | rejected.
  * 토공·자재 단계는 실물 동작이 없으므로 지원하지 않는다: 지도가 호퍼 임무(호퍼만)가 아니면 관리자 알림 후 멈춤.
  * --sim (2026-12-02, 시뮬레이션 전용): 가상 로봇(localization.sim_site.robots)일 때만 토공·자재 단계도 진행.
      대열 이동(블레이드 밀기·공동 이송 구간·짧은 보정)은 nav/request 의 motion = straight | backward
      (AI 쪽 nav/work_motion: 선분 따라가기 + 경로 복귀), 일반 이동(출발 위치·자재 앞·관찰 위치)은 MAPPO+A* 경로.
      자재·잔재 위치는 공정 엔진의 현장 모델이 로봇의 실제 이동량으로 갱신 → dogistics/sim/world (대시보드 표시).
      판정(잔재 개수·자재 도착·경로 위 인형)은 그 현장 모델로 하는 '가상 인식' (카메라 YOLO 아님).

사용:
  python process_live.py --host 172.30.1.70 --port 1885 --robots mechdog-01,mechdog-02 --wait-orders
  (먼저 localization.nav.live_fleet 를 같은 브로커로 실행, 대시보드에서 지도 적용 → '작업 시작')
"""
from __future__ import annotations

import argparse
import json
import math
import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor

import paho.mqtt.client as mqtt

import process_flow as pf
from process_mqtt import Fleet, MqttEngine, now_iso
from site_link import T_BLUEPRINT, T_ORDER, SiteInbox

PREFIX = "dogistics/robots"
NAV_TERMINAL = ("arrived", "failed", "blocked", "rejected")
TASK_TERMINAL = ("done", "failed", "rejected")


class LiveLink(Fleet):
    """Fleet 의 자리를 대신함: 명령은 보내지 않고 nav/request · task 만 보내며 pose / status 를 받는다."""

    def __init__(self, host, port, rids, client_id="dogistics-coordinator-live"):
        self.rids, self.k = list(rids), 1.0
        self.cv = threading.Condition()
        self.tel = {r: None for r in rids}
        self.tel_rx = {r: 0.0 for r in rids}
        self.pose: dict = {}
        self.pose_rx: dict = {}
        self.pose_status: dict = {}
        self.status: dict = {}
        self.results: dict = {}
        self.nav: dict[str, list] = {}
        self.task: dict[str, list] = {}
        self.sent = 0
        self.rejected: list = []
        self.inbox = SiteInbox()
        self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
        self.c.on_message = self._on_msg
        ok = threading.Event()

        def on_conn(c, u, f, rc, p=None):
            for s in ("telemetry", "status", "pose", "nav/status", "task/status"):
                c.subscribe(f"{PREFIX}/+/{s}", 0)
            c.subscribe(T_BLUEPRINT, 1)
            c.subscribe(T_ORDER, 1)
            ok.set()

        self.c.on_connect = on_conn
        self.c.connect(host, port, keepalive=10)
        self.c.loop_start()
        if not ok.wait(5):
            raise RuntimeError(f"브로커 {host}:{port} 연결 실패")
        self._stop = threading.Event()

    def _on_msg(self, c, u, m):
        if self.inbox.on_message(m.topic, m.payload):
            return
        try:
            d = json.loads(m.payload)
        except Exception:
            return
        parts = m.topic.split("/")
        rid = parts[2] if len(parts) > 3 else None
        if rid not in self.rids:
            return
        with self.cv:
            if m.topic.endswith("/telemetry"):
                self.tel[rid], self.tel_rx[rid] = d, time.monotonic()
            elif m.topic.endswith("/nav/status"):
                self.nav.setdefault(d.get("request_id"), []).append(d)
            elif m.topic.endswith("/task/status"):
                self.task.setdefault(d.get("task_id"), []).append(d)
            elif m.topic.endswith("/pose"):
                if d.get("x_m") is not None and d.get("localization_status") in ("localized", "degraded"):
                    self.pose[rid] = (d["x_m"], d["y_m"], math.degrees(d.get("heading_rad") or 0.0))
                    self.pose_rx[rid] = time.monotonic()
                self.pose_status[rid] = d.get("localization_status")
            elif m.topic.endswith("/status"):
                self.status[rid] = d
            self.cv.notify_all()

    def fresh(self, rid) -> bool:
        now = time.monotonic()
        return now - self.tel_rx.get(rid, 0.0) < 3.0 or now - self.pose_rx.get(rid, 0.0) < 10.0

    def _hb_loop(self):
        return

    def _publish(self, topic, msg):
        self.sent += 1
        self.c.publish(topic, json.dumps(msg, ensure_ascii=False), qos=1)

    def _wait_list(self, store, key, terminal, timeout_s):
        end = time.monotonic() + timeout_s
        with self.cv:
            while True:
                for d in store.get(key, []):
                    if d.get("status") in terminal:
                        return d
                left = end - time.monotonic()
                if left <= 0:
                    return None
                self.cv.wait(left)

    def nav_go(self, rid, goal, heading_deg=None, task_id=None, timeout_s=300.0, motion=None) -> dict:
        req = f"nav-{rid}-{uuid.uuid4().hex[:8]}"
        g = {"x_m": round(goal[0], 4), "y_m": round(goal[1], 4)}
        if heading_deg is not None:
            g["heading_rad"] = round(math.radians(heading_deg), 5)
        msg = {"schema_version": "navigation-request.v1", "request_id": req, "task_id": task_id,
               "timestamp": now_iso(), "goal": g}
        if motion:
            msg["motion"] = motion                    # straight | backward: 대열 이동 (nav/work_motion)
        self._publish(f"{PREFIX}/{rid}/nav/request", msg)
        d = self._wait_list(self.nav, req, NAV_TERMINAL, timeout_s)
        return d or {"status": "failed", "reason": f"no nav/status in {timeout_s:.0f} s", "request_id": req}

    def run_task(self, rid, task: dict, timeout_s=900.0) -> dict:
        tid = task.setdefault("task_id", f"task-{uuid.uuid4().hex[:8]}")
        self._publish(f"{PREFIX}/{rid}/task", task)
        d = self._wait_list(self.task, tid, TASK_TERMINAL, timeout_s)
        return d or {"status": "failed", "reason": f"no task result in {timeout_s:.0f} s", "task_id": tid}

    def simple(self, rid, action, timeout_s=2.0):
        return None                                   # 직접 명령 없음 (STOP 은 live fleet / 대시보드가)


FORMATION_R = 0.5          # 다른 로봇(현재 위치·이번 목표) 이 거리 안의 목표 = 대열 자리 → motion straight (--sim)
SIM_DEBRIS = ((0.25, 0.35), (0.55, 0.6), (0.8, 0.45), (0.4, 0.8))   # 토공 구역 안 상대 위치 (구역 폭·높이 비율)


class LiveEngine(MqttEngine):
    def __init__(self, scenario, seed, verbose, fleet: LiveLink, wait_orders: bool = True, sim: bool = False):
        self.sim = sim
        self.move_log: list[dict] = []
        super().__init__(scenario, seed, verbose, fleet, wait_orders)
        if sim:
            # 실물·가상 로봇 모두 걸음 단위가 10 cm (FORWARD_10CM / BACKWARD_10CM): 줄 앞뒤 차이를 5 cm 안으로 맞출 수
            # 없으므로 판정 허용치를 걸음 단위에 맞춤 (process_flow 기본값 0.05 는 연속 이동 가정)
            pf.P["align_tol_m"] = 0.10
        live = set(fleet.rids)
        self.w.robots = {rid: r for rid, r in self.w.robots.items() if rid in live}
        for rid in live - set(self.w.robots):
            self.w.robots[rid] = pf.Robot(rid, 0.0, 0.0)
        self.nav_log: list[dict] = []
        self._sync_poses()

    def publish_world(self):
        if not getattr(self, "sim", False):
            return                                    # dogistics/sim/world 는 시뮬레이터 전용
        w = self.w
        e = w.earthwork
        d = {"t": now_iso(), "state": self.state, "zone": self.zone,
             "earthwork": {"cx": e.cx, "cy": e.cy, "half": e.half},
             "debris": [{"x": round(b[0], 3), "y": round(b[1], 3), "in_zone": e.contains((b[0], b[1]))} for b in w.debris],
             "materials": [{"id": m.mid, "x": round(m.x, 3), "y": round(m.y, 3), "size": m.size, "target": m.target_zone,
                            "arrived": m.target_zone in w.zones and w.zones[m.target_zone].contains(m.pos)}
                           for m in w.materials.values()],
             "zones": [{"id": z.zid, "cx": z.cx, "cy": z.cy, "half": z.half} for z in w.zones.values()],
             "roles": {r.rid: r.role for r in w.robots.values() if r.role},
             "formation": self._form_view(), "blade": {rid: {"slot": v["slot"], "mount": v["mount"]}
                                                      for rid, v in (getattr(self, "blade_plan", None) or {}).items()},
             "debris_result": getattr(self, "debris_result", None), "need": getattr(self, "need", None),
             "laborers": list(self.laborers), "spotter": self.spotter,
             "lanes": getattr(self, "lanes", None), "zones_done": list(self.zones_done),
             "moves": self.move_log[-12:]}
        self.f.c.publish("dogistics/sim/world", json.dumps(d, ensure_ascii=False), qos=1, retain=True)

    def _form_view(self):
        fm = getattr(self, "form", None)
        if not fm or fm.get("object") != self.mat or not self.state.startswith("P5"):
            return None
        r3 = lambda p: [round(p[0], 3), round(p[1], 3)]  # noqa: E731
        return {"object": fm["object"], "feasible": fm["feasible"], "reasons": fm["reasons"], "heading_deg": round(fm["heading_deg"], 1),
                "face_m": fm["face_m"], "need_face_m": fm["need_face_m"],
                "staging": {r: r3(p) for r, p in fm["staging_of"].items()}, "contact": {r: r3(p) for r, p in fm["contact_of"].items()},
                "combined": [r3(p) for p in fm["combined"]]}

    def go(self, nxt, why):
        super().go(nxt, why)
        self.publish_world()

    def _apply(self, bp):
        super()._apply(bp)
        if self.sim:
            e = self.w.earthwork
            x0, y0 = e.cx - e.half, e.cy - e.half
            self.w.debris = [[x0 + fx * 2 * e.half, y0 + fy * 2 * e.half, 0] for fx, fy in SIM_DEBRIS]
            self.note(f"(시뮬레이션) 토공 구역 안 잔재 {len(self.w.debris)}개 배치")
            self.publish_world()

    def _kill_new(self):
        return

    def _sync_poses(self):
        time.sleep(0.1)
        with self.f.cv:
            for rid, p in self.f.pose.items():
                if rid in getattr(self.w, "robots", {}):
                    r = self.w.robots[rid]
                    r.x, r.y, r.heading_deg = p
        for rid, r in getattr(self.w, "robots", {}).items():
            r.connected = self.f.fresh(rid)
            r.tracking = self.f.pose_status.get(rid) in ("localized", "degraded")

    def responses(self, rids):
        self._sync_poses()
        missing = [rid for rid in rids if not self.f.fresh(rid)]
        return (not missing, missing, 0.0)

    def _obs_candidates(self):
        # process_flow 는 현장을 정사각형(FIELD_M)으로 봄 → 가로·세로가 다른 지도(시연장 2.44×2.73)에서는 지도 밖 후보를 거름
        site = self.site or {}
        W, H = float(site.get("width_m") or pf.FIELD_M), float(site.get("height_m") or pf.FIELD_M)
        m = pf.FIELD_MARGIN_M
        return [q for q in super()._obs_candidates() if m <= q[0] <= W - m and m <= q[1] <= H - m]

    def s_P1_01(self):
        if self.w.mission != "hopper" and not self.sim:
            self.operator("실물 모드는 지금 호퍼 임무만 지원 (토공·자재 이송은 실물 동작이 없음) — 지도에 호퍼만 두고 다시")
        super().s_P1_01()

    def move(self, rids, goals, backward=False, noise=None, headings=None):
        if backward and not self.sim:
            self.operator("실물 모드: 뒷걸음 이동 요청은 nav 계약에 없음")
        # 대열 이동은 선분 따라가기(경로 복귀 포함), 그 밖은 경로 계획 (--sim 일 때만 motion 을 붙임)
        motion = None
        self._sync_poses()
        formation = False
        if self.sim:
            motion = "backward" if backward else ("straight" if noise in ("group", "fine", "dock") else None)
            if noise == "staging":
                # 12-02 v2: 공정 엔진이 계산한 대기 자세 (거치대 접근·운반 대형 대기) → 언제나 경로 계획 (직선으로 바꾸지 않음)
                others = {}
            # 12-02 run 2: 대열 자리(줄 간격 0.3 m, 지그재그 0.2 m)는 경로 계획기의 로봇 간 여유(몸 반지름 0.16 m +
            # 팽창)보다 좁아 GOAL_BLOCKED / START_BLOCKED → 다른 로봇 0.5 m 안의 목표는 공정 엔진이 정한 대열 이동
            # 다른 로봇의 '지금 위치' 기준 (같이 가는 로봇의 목표는 넣지 않음: 짝 레이버러 자리가 0.3 m 라고 먼 길을
            # 직선으로 가면 자재를 뚫고 감 → 12-02 run 3 P5-02b 초음파 정지)
            else:
                others = {o: r.pos for o, r in self.w.robots.items()}
            formation = any(pf.dist(goals[rid], p) < FORMATION_R for rid in rids for o, p in others.items() if o != rid)
            if motion is None and formation:
                motion = "straight"
        live = [rid for rid in rids if self.f.fresh(rid)]
        missing = [rid for rid in rids if rid not in live]
        t0 = time.monotonic()
        tid = f"{self.state}-{self.hopper['id'] if self.hopper else self.zone}"

        def one(rid):
            d = self.f.nav_go(rid, goals[rid], (headings or {}).get(rid), tid, motion=motion)
            if self.sim and motion is None and d.get("status") in ("failed", "blocked", "rejected"):
                why = str(d.get("reason") or "")
                near = pf.dist(self.f.pose.get(rid, (1e3, 1e3))[:2], goals[rid]) < 0.6
                m2 = "straight" if near and ("START_BLOCKED" in why or "GOAL_BLOCKED" in why) else None
                self.note(f"nav {rid} → {d.get('status')} ({why[:90]}) → 같은 목표로 1회 다시"
                          + (" (대열 이동: 다른 로봇 여유 안이라 경로 계획 불가)" if m2 else ""))
                time.sleep(1.0)
                d = self.f.nav_go(rid, goals[rid], (headings or {}).get(rid), tid, motion=m2)
            return rid, d
        with ThreadPoolExecutor(max_workers=max(1, len(live))) as ex:
            outs = list(ex.map(one, live))
        self.t += time.monotonic() - t0
        self._sync_poses()
        for rid, d in outs:
            r = self.w.robots[rid]
            err = pf.dist(r.pos, goals[rid])
            self.nav_log.append({"state": self.state, "robot": rid, "goal": goals[rid], "status": d.get("status"),
                                 "reason": d.get("reason"), "motion": motion or "plan", "end_error_m": round(err, 3)})
            self.move_log.append({"state": self.state, "robot": rid, "motion": motion or "plan",
                                  "status": d.get("status"), "end_error_m": round(err, 3)})
            if d.get("status") != "arrived":
                self.note(f"nav {rid} → {d.get('status')} ({d.get('reason')})")
                if not self.sim:
                    self.w.robots[rid].x, self.w.robots[rid].y = 1e3, 1e3   # 도착 판정에서 확실히 '못 감'으로
                # --sim: 실제로 잰 위치를 그대로 둠 (12-02 run 4: 1e3 이 _keep_line 줄 계산에 들어가 998 m 후진 목표가 됨).
                # 도착 여부는 _arrive 가 거리로 판정
        return missing

    def _simulated(self) -> bool:
        return bool(self.sim)

    def _arrive(self, rids, goals):
        # 도착 판단은 각 로봇 nav 노드가 함 (arrived). 위치 오차 허용 재시도는 nav 쪽 follower 가 이미 함 → 여기서 반복 안 함
        self._sync_poses()
        return [rid for rid in rids if pf.dist(self.w.robots[rid].pos, goals[rid]) > max(pf.P["arrive_tol_m"], 0.15)]

    def hopper_task(self, laborer, spotter, hopper):
        if getattr(self, "hopper_local", None) is not None:
            return self._hopper_local(laborer, spotter, hopper)
        task = {"kind": "hopper", "hopper_id": hopper["id"], "spotter_id": spotter,
                "hopper": {k: hopper.get(k) for k in ("x", "y", "heading_deg", "width_m")},
                "stand": list(hopper["stand"]) if hopper.get("stand") else None,      # 전진 진입 → 일어섬 → 후진 퇴장
                "staging": list(hopper["staging"])}
        d = self.f.run_task(laborer, task)
        return {k: d.get(k) for k in ("status", "reason", "exit_code", "actuation", "simulated", "task_id")}

    def _hopper_local(self, laborer, spotter, hopper):
        """12-02 실물: 호퍼 제어기(localization.robot.hopper_run)를 이 Bridge 에서 직접 실행. AI 서버는 정지 외 직접 명령을
        Bridge 로 보낼 수 없고(remote/protocol.REMOTE_COMMANDS_ALLOWED) 실물 ai-fleet 에는 호퍼 처리기가 없으므로,
        로봇 브로커·카메라 중계를 가진 Bridge 가 실행한다. 종료 코드 → 상태는 live_fleet.hopper_task_handler 와 같음."""
        import os
        import shlex
        import subprocess
        import sys
        from pathlib import Path
        loc = Path(__file__).resolve().parents[2] / "localization"
        argv = [sys.executable, "-m", "localization.robot.hopper_run", "--robot-id", laborer, "--host", self.f_host]
        if spotter:
            argv += ["--spotter", spotter]
        argv += shlex.split(self.hopper_local or "")
        env = dict(os.environ, PYTHONPATH=str(loc / "src"), PYTHONIOENCODING="utf-8")
        self.note(f"호퍼 제어기 실행 (Bridge): {' '.join(argv[3:])}")
        t0 = time.monotonic()
        try:
            p = subprocess.run(argv, cwd=str(loc), env=env, timeout=900, capture_output=True, text=True,
                               encoding="utf-8", errors="replace")
            code = p.returncode
            tail = (p.stdout or "").strip().splitlines()[-3:]
        except subprocess.TimeoutExpired:
            code, tail = -1, ["timeout 900 s"]
        self.t += time.monotonic() - t0
        status = "done" if code == 0 else "failed"
        reason = {0: "hopper cycle commands completed", 5: "alignment timeout", 6: "spotter unavailable",
                  7: "alignment failed (RECOVERY_REQUIRED)", 8: "no observation during entry: stopped/backed out",
                  2: "camera not found", -1: "timeout"}.get(code, f"exit {code}")
        self.note(f"호퍼 제어기 종료 {code} ({reason}) {' | '.join(tail)[:200]}")
        return {"status": status, "reason": reason, "exit_code": code, "actuation": "unverified", "simulated": False}

    def inject(self):
        return pf.Engine.inject(self)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="공정 엔진 + 실물 live fleet (nav/request, task)")
    ap.add_argument("--host", required=True)
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--robots", required=True)
    ap.add_argument("--wait-orders", action="store_true", default=True)
    ap.add_argument("--out", default="data/process_live")
    ap.add_argument("--hopper-local", default=None, metavar="ARGS",
                    help="실물 호퍼: hopper_run 을 이 Bridge 에서 실행 (추가 인자, 예 \"--wall-id 10 --wall-m 0.12 --wall-offset-guess 0.15 --fresh\")")
    ap.add_argument("--sim", action="store_true",
                    help="시뮬레이션 (가상 로봇 sim_site.robots): 토공·자재 단계도 진행, 대열 이동은 motion straight/backward")
    a = ap.parse_args(argv)
    rids = [r.strip() for r in a.robots.split(",") if r.strip()]
    link = LiveLink(a.host, a.port, rids)
    try:
        t_end = time.monotonic() + 15
        while time.monotonic() < t_end and not all(link.fresh(r) for r in rids):
            time.sleep(0.2)
        print(f"[live] 로봇 {[r for r in rids if link.fresh(r)]} 연결 / 요청 {rids}", flush=True)
        if a.sim:
            t_end = time.monotonic() + 10
            while time.monotonic() < t_end and not all((link.tel.get(r) or {}).get("sim") for r in rids):
                time.sleep(0.2)                       # 위치(pose)가 텔레메트리보다 먼저 올 수 있음
            sim_ok = [r for r in rids if (link.tel.get(r) or {}).get("sim")]
            if set(sim_ok) != set(rids):
                raise SystemExit(f"--sim 인데 가상 로봇 텔레메트리(sim=true)가 아닌 로봇이 있음: "
                                 f"{sorted(set(rids) - set(sim_ok))} — 실물 로봇에는 --sim 을 쓰지 않음")
            print(f"[live] 시뮬레이션: 가상 로봇 {sim_ok}, 토공·자재 단계 진행", flush=True)
        eng = LiveEngine("normal", 1, verbose=True, fleet=link, wait_orders=a.wait_orders, sim=a.sim)
        eng.hopper_local, eng.f_host = a.hopper_local, a.host
        s = eng.run()
        s["nav_log"] = eng.nav_log
        print(json.dumps({k: s.get(k) for k in ("status", "end_state", "warnings")}, ensure_ascii=False))
        from pathlib import Path
        from datetime import datetime
        od = Path(a.out) / datetime.now().strftime("%Y-%m-%d-%H%M%S")
        pf.save(od, eng, s)
    finally:
        link.c.loop_stop()
        link.c.disconnect()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

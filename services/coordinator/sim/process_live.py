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

    def nav_go(self, rid, goal, heading_deg=None, task_id=None, timeout_s=300.0) -> dict:
        req = f"nav-{rid}-{uuid.uuid4().hex[:8]}"
        g = {"x_m": round(goal[0], 4), "y_m": round(goal[1], 4)}
        if heading_deg is not None:
            g["heading_rad"] = round(math.radians(heading_deg), 5)
        self._publish(f"{PREFIX}/{rid}/nav/request", {"schema_version": "navigation-request.v1", "request_id": req,
                                                      "task_id": task_id, "timestamp": now_iso(), "goal": g})
        d = self._wait_list(self.nav, req, NAV_TERMINAL, timeout_s)
        return d or {"status": "failed", "reason": f"no nav/status in {timeout_s:.0f} s", "request_id": req}

    def run_task(self, rid, task: dict, timeout_s=900.0) -> dict:
        tid = task.setdefault("task_id", f"task-{uuid.uuid4().hex[:8]}")
        self._publish(f"{PREFIX}/{rid}/task", task)
        d = self._wait_list(self.task, tid, TASK_TERMINAL, timeout_s)
        return d or {"status": "failed", "reason": f"no task result in {timeout_s:.0f} s", "task_id": tid}

    def simple(self, rid, action, timeout_s=2.0):
        return None                                   # 직접 명령 없음 (STOP 은 live fleet / 대시보드가)


class LiveEngine(MqttEngine):
    def __init__(self, scenario, seed, verbose, fleet: LiveLink, wait_orders: bool = True):
        super().__init__(scenario, seed, verbose, fleet, wait_orders)
        live = set(fleet.rids)
        self.w.robots = {rid: r for rid, r in self.w.robots.items() if rid in live}
        for rid in live - set(self.w.robots):
            self.w.robots[rid] = pf.Robot(rid, 0.0, 0.0)
        self.nav_log: list[dict] = []
        self._sync_poses()

    def publish_world(self):
        return                                        # dogistics/sim/world 는 시뮬레이터 전용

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

    def s_P1_01(self):
        if self.w.mission != "hopper":
            self.operator("실물 모드는 지금 호퍼 임무만 지원 (토공·자재 이송은 실물 동작이 없음) — 지도에 호퍼만 두고 다시")
        super().s_P1_01()

    def move(self, rids, goals, backward=False, noise=None, headings=None):
        if backward:
            self.operator("실물 모드: 뒷걸음 이동 요청은 nav 계약에 없음")
        self._sync_poses()
        live = [rid for rid in rids if self.f.fresh(rid)]
        missing = [rid for rid in rids if rid not in live]
        t0 = time.monotonic()
        tid = f"{self.state}-{self.hopper['id'] if self.hopper else self.zone}"
        with ThreadPoolExecutor(max_workers=max(1, len(live))) as ex:
            outs = list(ex.map(lambda rid: (rid, self.f.nav_go(rid, goals[rid], (headings or {}).get(rid), tid)), live))
        self.t += time.monotonic() - t0
        self._sync_poses()
        for rid, d in outs:
            self.nav_log.append({"state": self.state, "robot": rid, "goal": goals[rid], "status": d.get("status"),
                                 "reason": d.get("reason")})
            if d.get("status") != "arrived":
                self.note(f"nav {rid} → {d.get('status')} ({d.get('reason')})")
                self.w.robots[rid].x, self.w.robots[rid].y = 1e3, 1e3   # 도착 판정에서 확실히 '못 감'으로
        return missing

    def _arrive(self, rids, goals):
        # 도착 판단은 각 로봇 nav 노드가 함 (arrived). 위치 오차 허용 재시도는 nav 쪽 follower 가 이미 함 → 여기서 반복 안 함
        self._sync_poses()
        return [rid for rid in rids if pf.dist(self.w.robots[rid].pos, goals[rid]) > max(pf.P["arrive_tol_m"], 0.15)]

    def hopper_task(self, laborer, spotter, hopper):
        task = {"kind": "hopper", "hopper_id": hopper["id"], "spotter_id": spotter,
                "hopper": {k: hopper.get(k) for k in ("x", "y", "heading_deg", "width_m")}}
        d = self.f.run_task(laborer, task)
        return {k: d.get(k) for k in ("status", "reason", "exit_code", "actuation", "simulated", "task_id")}

    def inject(self):
        return pf.Engine.inject(self)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="공정 엔진 + 실물 live fleet (nav/request, task)")
    ap.add_argument("--host", required=True)
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--robots", required=True)
    ap.add_argument("--wait-orders", action="store_true", default=True)
    ap.add_argument("--out", default="data/process_live")
    a = ap.parse_args(argv)
    rids = [r.strip() for r in a.robots.split(",") if r.strip()]
    link = LiveLink(a.host, a.port, rids)
    try:
        t_end = time.monotonic() + 15
        while time.monotonic() < t_end and not all(link.fresh(r) for r in rids):
            time.sleep(0.2)
        print(f"[live] 로봇 {[r for r in rids if link.fresh(r)]} 연결 / 요청 {rids}", flush=True)
        eng = LiveEngine("normal", 1, verbose=True, fleet=link, wait_orders=a.wait_orders)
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

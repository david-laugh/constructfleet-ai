#!/usr/bin/env python3
"""공정 엔진을 MQTT 로 로봇에 붙여 보기 (Part D, D-03) — process_flow.py 의 상태 머신 그대로, 로봇 이동만 MQTT.

process_flow.py 는 로봇을 한 프로세스 안에서 흉내 냈다. 여기서는 로봇 이동을 팀장님 브리지 명령으로 바꿔
`dogistics/robots/<id>/command` 로 보내고, `command_result` · `telemetry` 를 받아 다음 상태로 간다.
로봇은 bridge_robot.py 4개 (팀장님 로봇 코드 dgbridge.py + dgmqtt.py 를 PC 에서 그대로 실행).

메시지 형식 (팀장님 mqtt_link.py `_send` 와 같음):
  {"command_id","session_id","boot_id","sequence","action","parameters","max_duration_ms","robot_t_ms","ttl_ms","timestamp"}
  FORWARD/BACKWARD {step_mm, duration_ms}, TURN_LEFT/RIGHT {angle_deg ≤ 90}, PING, EMERGENCY_STOP, CLEAR_ESTOP
  하트비트 5 Hz. 후진은 로봇이 1번에 1초까지만 받음 → 여러 번 나눠 보냄. 전진은 1번에 3초까지.
공정 상태는 `dogistics/process/state` (마지막 값 유지) 로 바뀔 때마다 보냄 (MQTT 초안 6장 형식).

MQTT 로 안 바꾼 것 (아직 흉내): 비전 판정(vision/check), 경로 생성(nav), 배터리 값.
--wait-orders (2026-11-29): 대시보드와 연결. 지도·목적지는 site/blueprint 로 받고 (site_link.apply_blueprint),
  P0-06 은 site/order start (음성 "작업 시작" 등), P1-05b 는 site/order approve 가 올 때까지 기다린다.
  pause 가 오면 다음 상태로 넘어가기 전에 멈춰 기다리고, resume 이 오면 그 상태부터 이어서 한다.
  없으면 예전처럼 흉내 (1~2 s 뒤 저절로 넘어감).
현장 시험용 토픽 `dogistics/sim/...` 은 시뮬레이터 전용 (실제 시스템에 없음).

사용 (Mosquitto 설치 필요, 브로커·로봇 4대는 자동으로 띄우고 끝나면 닫음):
  python process_mqtt.py run normal                       지금 브리지 규칙 그대로
  python process_mqtt.py run normal --bridge-cfg '{"stop_cm": -100, "near_cm": 0}'
                                                           밀기용으로 초음파 거절을 끈다고 가정 (팀장님 확인 필요)
  python process_mqtt.py --wait-orders run normal          대시보드 지도·음성 지시를 기다림
  옵션: --speed 5 (배속), --host 127.0.0.1 --port 18831, --no-spawn (브로커·로봇을 따로 띄운 경우)
"""
from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from pathlib import Path

import paho.mqtt.client as mqtt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import process_flow as pf  # noqa: E402
from site_link import T_BLUEPRINT, T_ORDER, SiteInbox, apply_blueprint  # noqa: E402

PREFIX = "dogistics/robots"
SESSION = "sim-session"
STEP_FWD = 80             # 브리지 최대 step (step_max_mm 80)
STEP_BACK = 50            # 후진 step 50 (step 100 후진 사용 금지, 이성민 측정)
MAX_FWD_MS = 3000         # 브리지 max_move_ms
MAX_BACK_MS = 1000        # 브리지 max_back_ms
MAX_TURN_DEG = 90         # 브리지 max_turn_deg
TURN_MIN_DEG = 3.0        # 이보다 작은 방향 차이는 돌지 않음
MOVE_MIN_M = 0.007        # 이보다 짧은 이동은 보내지 않음 (후진 최소 100 ms ≈ 0.7 cm)


def v_fwd(step):          # bridge_robot.py 와 같은 속도 가정 (m/s)
    return (9.1 + (step - 50) * 0.13) / 100.0


V_BACK = 0.068


def now_iso():
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"


def wrap(deg):
    return (deg + 180) % 360 - 180


class Fleet:
    """PC 쪽 MQTT 연결 하나로 로봇 여러 대와 주고받기 (명령 형식은 팀장님 mqtt_link.py 와 같음)."""

    def __init__(self, host, port, rids, speed):
        self.rids, self.k = rids, speed
        self.cv = threading.Condition()
        self.tel = {r: None for r in rids}
        self.tel_rx = {r: 0.0 for r in rids}
        self.pose = {}
        self.status = {}
        self.results: dict[str, list] = {}
        self.seq = {r: int(time.time() * 10) % 1_000_000_000 for r in rids}
        self.n = 0
        self.sent = 0
        self.rejected: list[dict] = []
        self.inbox = SiteInbox()      # 대시보드 site/blueprint · site/order
        self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="dogistics-coordinator-sim")
        self.c.on_message = self._on_msg
        ok = threading.Event()

        def on_conn(c, u, f, rc, p=None):
            for s in ("telemetry", "status", "command_result"):
                c.subscribe(f"{PREFIX}/+/{s}", 0)
            c.subscribe("dogistics/sim/robots/+/pose", 0)
            c.subscribe(T_BLUEPRINT, 1)
            c.subscribe(T_ORDER, 1)
            ok.set()

        self.c.on_connect = on_conn
        self.c.connect(host, port, keepalive=10)
        self.c.loop_start()
        if not ok.wait(5):
            raise RuntimeError(f"브로커 {host}:{port} 연결 실패")
        self._stop = threading.Event()
        threading.Thread(target=self._hb_loop, daemon=True).start()

    def _on_msg(self, c, u, m):
        if self.inbox.on_message(m.topic, m.payload):
            return
        try:
            d = json.loads(m.payload)
        except Exception:
            return
        parts = m.topic.split("/")
        rid = parts[2] if len(parts) > 3 else None
        with self.cv:
            if m.topic.endswith("/telemetry"):
                self.tel[rid], self.tel_rx[rid] = d, time.monotonic()
            elif m.topic.endswith("/pose"):
                self.pose[d["robot_id"]] = (d["x"], d["y"], d["heading_deg"])
            elif m.topic.endswith("/status"):
                self.status[rid] = d
            elif m.topic.endswith("/command_result"):
                self.results.setdefault(d.get("command_id"), []).append(d)
            self.cv.notify_all()

    def fresh(self, rid) -> bool:
        return self.tel.get(rid) is not None and time.monotonic() - self.tel_rx[rid] < 3.0 / self.k + 0.5

    def send(self, rid, action, params=None, max_ms=None, motion=False) -> str:
        tel = self.tel.get(rid) or {}
        self.n += 1
        cid = f"c-{rid[-2:]}-{self.n}"
        seq = None
        if motion:
            self.seq[rid] += 1
            seq = self.seq[rid]
        msg = {"command_id": cid, "session_id": SESSION, "boot_id": tel.get("boot_id"), "sequence": seq,
               "action": action, "parameters": params or {}, "max_duration_ms": max_ms,
               "robot_t_ms": tel.get("t_ms"), "ttl_ms": 1000, "timestamp": now_iso()}
        if action != "HEARTBEAT":
            self.sent += 1
        self.c.publish(f"{PREFIX}/{rid}/command", json.dumps(msg, separators=(",", ":")),
                       qos=0 if action == "HEARTBEAT" else 1)
        return cid

    def _hb_loop(self):
        while not self._stop.wait(0.2 / self.k):
            for rid in self.rids:
                if self.fresh(rid):
                    self.send(rid, "HEARTBEAT")

    def wait(self, cid, pred, timeout_s):
        end = time.monotonic() + timeout_s
        with self.cv:
            while True:
                for r in self.results.get(cid, []):
                    if pred(r):
                        return r
                left = end - time.monotonic()
                if left <= 0:
                    return None
                self.cv.wait(left)

    def motion(self, rid, action, params, max_ms=None) -> dict:
        """명령 1개: accepted 를 기다리고, 끝(completed/stopped)까지 기다림."""
        if not self.fresh(rid):
            return {"status": "lost", "reason": "no_telemetry", "action": action}
        cid = self.send(rid, action, params, max_ms, motion=True)
        ack = self.wait(cid, lambda r: r.get("status") in ("accepted", "rejected"), 2.5)
        if ack is None:
            return {"status": "lost", "reason": "no_ack", "action": action}
        if ack["status"] == "rejected":
            r = dict(ack, action=action, robot_id=rid)
            self.rejected.append(r)
            return r
        robot_ms = params.get("duration_ms") or abs(params.get("angle_deg", 0)) * 100 + 9000
        fin = self.wait(cid, lambda r: r.get("status") in ("completed", "stopped"), robot_ms / 1000 / self.k + 3.0)
        if fin is None:
            self.send(rid, "STOP")
            return {"status": "lost", "reason": "no_final", "action": action}
        return dict(fin, action=action)

    def simple(self, rid, action, timeout_s=2.0):
        cid = self.send(rid, action)
        return self.wait(cid, lambda r: True, timeout_s)

    def close(self):
        self._stop.set()
        self.c.loop_stop()
        self.c.disconnect()


class MqttEngine(pf.Engine):
    """process_flow.Engine 그대로, 로봇 이동·응답 확인·연결 확인·비상정지만 MQTT 로."""

    def __init__(self, scenario, seed, verbose, fleet: Fleet, wait_orders: bool = False):
        super().__init__(scenario, seed, verbose, drift=False)
        self.f = fleet
        self.wait_orders = wait_orders
        self.paused = False
        self.pending: dict[str, dict | None] = {"start": None, "approve": None}
        self.site: dict | None = None        # 대시보드 지도의 목적지 (자재 구역·투하 구역·호퍼)
        self.blueprint_id: str | None = None
        self.killed: set[str] = set()
        self.cmd_log: list[dict] = []
        self.publish_world()
        self._sync_poses()

    # ---------- 시험용 현장 공유
    def publish_world(self):
        w = self.w
        d = {"plank": None if self.blade else {"cx": w.plank[0], "cy": w.plank[1], "len": w.plank_len},
             "materials": [{"id": m.mid, "x": m.x, "y": m.y, "r": 0.07} for m in w.materials.values()],
             "dolls": list(w.dolls)}
        self.f.c.publish("dogistics/sim/world", json.dumps(d), qos=1, retain=True)

    def _sync_poses(self):
        time.sleep(0.15)
        for rid, r in self.w.robots.items():
            p = self.f.pose.get(rid)
            if p and rid not in self.killed:
                r.x, r.y, r.heading_deg = p

    def _kill_new(self):
        for rid, r in self.w.robots.items():
            if not r.connected and rid not in self.killed:
                self.killed.add(rid)
                self.f.c.publish(f"dogistics/sim/robots/{rid}/kill", "{}", qos=1)
                self.note(f"(시험) {rid} 프로세스 종료 → 통신 끊김")
        time.sleep(0.2)

    # ---------- 공정 상태 발행
    def go(self, nxt, why):
        prev = self.state
        super().go(nxt, why)
        self._publish_state(nxt, prev, self.status, why)

    def _publish_state(self, state, prev, status, why):
        msg = {"schema_version": "process-state.v1", "message_id": f"ps-{len(self.log):04d}", "timestamp": now_iso(),
               "process_id": "sim", "state_id": state, "previous_state_id": prev, "zone_id": self.zone,
               "status": status, "reason": why,
               "roles": {r.rid: r.role for r in self.w.robots.values() if r.role},
               "zones_done": self.zones_done, "retry_count": self.retries,
               # 12-02 대시보드 표시용 (상태 이름은 process_flow.STATES 하나에서만 정의)
               "state_name": pf.STATE_NAMES.get(state), "previous_state_name": pf.STATE_NAMES.get(prev),
               "stage_states": [[sid, name] for sid, name in pf.STATES if sid[:2] == (state or "")[:2]
                                and not (self.blade and sid in pf.PLANK_ONLY)],
               "mission": getattr(self.w, "mission", None),
               "zones_total": sorted(getattr(self.w, "zones", {}) or {}),
               "hoppers_total": len(getattr(self.w, "hoppers", []) or []),
               "rework": getattr(self, "rework", 0)}
        if self.blueprint_id:
            msg["blueprint_id"] = self.blueprint_id
        self.f.c.publish("dogistics/process/state", json.dumps(msg, ensure_ascii=False), qos=1, retain=True)

    # ---------- 대시보드 지시 (site/order) · 지도 (site/blueprint) — --wait-orders 일 때만
    def _drain_orders(self):
        while True:
            try:
                o = self.f.inbox.orders.get_nowait()
            except Exception:
                return
            who = f"{o.get('source', '?')}" + (f" \"{o['text']}\"" if o.get("text") else "")
            if o.get("robot_ids") and o["order"] in ("pause", "resume"):
                self.note(f"site/order {o['order']} ({who}) 로봇 {o['robot_ids']} — 그 로봇만 (대시보드가 정지/해제를 직접 보냄)")
                continue
            if o["order"] == "pause":
                if not self.paused:
                    self.paused = True
                    self.note(f"site/order pause ({who}) → 이 상태 앞에서 멈춤")
                    self._publish_state(self.state, self.state, "paused", f"관리자 일시정지 ({who})")
            elif o["order"] == "resume":
                if self.paused:
                    self.paused = False
                    self.note(f"site/order resume ({who}) → 이어서")
                    self._publish_state(self.state, self.state, "running", f"관리자 재개 ({who})")
            else:
                self.pending[o["order"]] = o
                self.note(f"site/order {o['order']} 받음 ({who})")

    def _wait(self, cond, what, every_s=10.0):
        """cond() 가 참이 될 때까지 실제 시간으로 기다린다 (지시는 계속 받음). 기다린 만큼 흉내 시간도 흐름."""
        t0 = time.monotonic()
        last = -every_s
        self._publish_state(self.state, self.state, "waiting_order", what)
        was_paused = self.paused
        while True:
            self._drain_orders()
            if not self.paused and cond():
                break
            if was_paused and not self.paused:          # 기다리는 중에 재개됨 → 다시 '지시 기다림' 으로 알림
                self._publish_state(self.state, self.state, "waiting_order", what)
            was_paused = self.paused
            el = time.monotonic() - t0
            if el - last >= every_s:
                last = el
                self.note(f"{what} — 기다리는 중 ({el:.0f} s)")
            time.sleep(0.1)
        self.t += time.monotonic() - t0

    def tick(self):
        super().tick()
        if self.wait_orders:
            self._drain_orders()
            if self.paused:
                self._wait(lambda: True, "일시정지 중 — site/order resume 기다림")

    def _apply(self, bp):
        res = apply_blueprint(self.w, bp, pf)
        self.site, self.blueprint_id = res["site"], bp.get("blueprint_id")
        self.blueprint_mats = {m.mid: m.pos for m in self.w.materials.values()}
        for n in res["notes"]:
            self.note("도면: " + n)
        for w in res["warnings"]:
            self.warnings.append(f"{self.state}: {w}")
            self.note("도면 경고: " + w)
        self.publish_world()

    def s_P0_01(self):
        if not self.wait_orders:
            return super().s_P0_01()
        self._wait(lambda: self.f.inbox.latest_blueprint() is not None,
                   "site/blueprint 기다림 (대시보드 현장 트윈의 '지도 입력')")
        bp = self.f.inbox.latest_blueprint()
        self._apply(bp)
        self.go("P0-02a", f"site/blueprint 수신 ({bp.get('blueprint_id')})")

    def s_P0_06(self):
        if not self.wait_orders:
            return super().s_P0_06()
        self._wait(lambda: self.pending["start"] is not None, "시작 지시 기다림 (음성 \"작업 시작\" 또는 버튼)")
        o = self.pending["start"]
        want = o.get("blueprint_id")
        if want and want != self.blueprint_id:
            bp = self.f.inbox.latest_blueprint()
            if bp and bp.get("blueprint_id") == want:
                self.note(f"시작 지시의 지도 {want} ≠ 지금 공정 지도 {self.blueprint_id} → 새 지도로 다시 검사")
                self._apply(bp)
                self.go("P0-02a", f"site/order start 의 지도 {want}")   # pending start 는 남겨 둠 → P0-06 에서 바로 통과
                return
            self.operator(f"시작 지시의 지도 {want} 를 받지 못함 (지금 {self.blueprint_id}) — 지도를 다시 적용하세요")
        self.pending["start"] = None
        self.go("P1-01", f"site/order start 수신 ({o.get('source')}: {o.get('text') or '-'})")

    def s_P1_05b(self):
        if not self.wait_orders:
            return super().s_P1_05b()
        self._wait(lambda: self.pending["approve"] is not None, "작업 승인 기다림 (음성 \"승인\" 또는 버튼)")
        o = self.pending["approve"]
        self.pending["approve"] = None
        self.go("P2-01", f"관리자 승인 site/order approve ({o.get('source')}: {o.get('text') or '-'})")

    # ---------- 연결·응답 (PING)
    def _check_links(self, rids):
        self._kill_new()
        return [rid for rid in rids if not self.f.fresh(rid)]

    def responses(self, rids):
        self._kill_new()
        t0 = time.monotonic()
        cids = {rid: self.f.send(rid, "PING") for rid in rids if self.f.fresh(rid)}
        missing = [rid for rid in rids if rid not in cids]
        for rid, cid in cids.items():
            left = pf.P["resp_wait_s"] - (time.monotonic() - t0)
            if self.f.wait(cid, lambda r: r.get("reason") == "pong", max(left, 0.0)) is None:
                missing.append(rid)
        waited = time.monotonic() - t0
        self.t += waited
        return (not missing, missing, waited)

    # ---------- 이동 → 브리지 명령
    def _drive(self, rid, goal, backward) -> dict:
        x, y, h = self.f.pose[rid]
        dx, dy = goal[0] - x, goal[1] - y
        d = math.hypot(dx, dy)
        out = {"rid": rid, "cmds": 0, "result": "ok", "reason": None}
        if d < MOVE_MIN_M:
            return out
        want = math.degrees(math.atan2(-dy, -dx) if backward else math.atan2(dy, dx))
        dh = wrap(want - h)
        while abs(dh) > TURN_MIN_DEG:
            a = max(-MAX_TURN_DEG, min(MAX_TURN_DEG, dh))
            r = self.f.motion(rid, "TURN_LEFT" if a > 0 else "TURN_RIGHT", {"angle_deg": round(abs(a), 1)})
            out["cmds"] += 1
            if r["status"] not in ("completed", "stopped"):
                return dict(out, result=r["status"], reason=f"{r['action']} {r.get('reason')}")
            time.sleep(0.1)
            dh = wrap(want - self.f.pose[rid][2])
        if backward:
            total_ms = d / V_BACK * 1000
            n = max(1, math.ceil(total_ms / MAX_BACK_MS))
            act, step, per = "BACKWARD", STEP_BACK, max(100, int(total_ms / n))
        else:
            total_ms = d / v_fwd(STEP_FWD) * 1000
            n = max(1, math.ceil(total_ms / MAX_FWD_MS))
            act, step, per = "FORWARD", STEP_FWD, max(100, int(total_ms / n))
        for _ in range(n):
            r = self.f.motion(rid, act, {"step_mm": step, "duration_ms": per}, per)
            out["cmds"] += 1
            if r["status"] == "stopped":       # 초음파로 일찍 멈춤: 도착 판단은 위치로
                return dict(out, result="stopped", reason=f"{act} {r.get('reason')}")
            if r["status"] != "completed":
                return dict(out, result=r["status"], reason=f"{act} {r.get('reason')}")
        return out

    def move(self, rids, goals, backward=False, noise=None):
        self._kill_new()
        self.publish_world()
        live = [rid for rid in rids if self.f.fresh(rid)]
        missing = [rid for rid in rids if rid not in live]
        t0 = time.monotonic()
        with ThreadPoolExecutor(max_workers=max(1, len(live))) as ex:
            outs = list(ex.map(lambda rid: self._drive(rid, goals[rid], backward), live))
        self.t += (time.monotonic() - t0) * self.f.k
        self._sync_poses()
        for o in outs:
            self.cmd_log.append(dict(o, state=self.state))
            if o["result"] == "lost":
                missing.append(o["rid"])
        rej = [o for o in outs if o["result"] == "rejected"]
        stopped = [o for o in outs if o["result"] == "stopped"]
        if stopped:
            self.note("초음파로 일찍 멈춤: " + ", ".join(f"{o['rid']} {o['reason']}" for o in stopped))
        if rej:
            self.operator("브리지가 명령 거절: " + ", ".join(f"{o['rid']} {o['reason']}" for o in rej))
        return missing

    def _group_dropout(self, missing):
        live = [rid for rid in self.w.robots if rid not in missing and self.f.fresh(rid)]
        ok = sum(1 for rid in live if self.f.simple(rid, "STOP"))
        self.note(f"MQTT: 남은 {len(live)}대에 STOP → 응답 {ok}/{len(live)}")
        super()._group_dropout(missing)

    # ---------- 비상정지 시나리오: 실제로 EMERGENCY_STOP → CLEAR_ESTOP
    def inject(self):
        if self.sc == "estop" and self.state == "P5-05a" and self.zone == "B" and "estop" not in self.fired:
            live = [rid for rid in self.w.robots if self.f.fresh(rid)]
            res = {rid: self.f.simple(rid, "EMERGENCY_STOP") for rid in live}
            time.sleep(0.5)
            latched = [rid for rid in live if (self.f.tel[rid] or {}).get("estop")]
            res2 = {rid: self.f.simple(rid, "CLEAR_ESTOP") for rid in live}
            time.sleep(0.5)
            still = [rid for rid in live if (self.f.tel[rid] or {}).get("estop")]
            self.note(f"MQTT: EMERGENCY_STOP 응답 {sum(1 for r in res.values() if r)}/{len(live)}, "
                      f"정지 잠김 {len(latched)}대 → CLEAR_ESTOP 응답 {sum(1 for r in res2.values() if r)}/{len(live)}, "
                      f"남은 잠김 {still}")
        return super().inject()


# ---------------------------------------------------------------- 브로커·로봇 띄우기
def find_mosquitto():
    p = shutil.which("mosquitto")
    if p:
        return p
    for c in (r"C:\Program Files\mosquitto\mosquitto.exe", r"C:\Program Files (x86)\mosquitto\mosquitto.exe"):
        if os.path.isfile(c):
            return c
    sys.exit("mosquitto 를 찾지 못함 (설치하거나 --no-spawn 으로 직접 띄우기)")


def spawn(args, world: pf.World, logdir: Path):
    procs = []
    logdir.mkdir(parents=True, exist_ok=True)
    procs.append(subprocess.Popen([find_mosquitto(), "-p", str(args.port)], stdout=subprocess.DEVNULL,
                                  stderr=subprocess.DEVNULL))
    time.sleep(0.8)
    for rid, r in sorted(world.robots.items()):
        log = open(logdir / f"{rid}.log", "w", encoding="utf-8")
        procs.append(subprocess.Popen(
            [sys.executable, "-X", "utf8", str(HERE / "bridge_robot.py"), "--id", rid, "--x", str(r.x), "--y", str(r.y),
             "--heading", str(r.heading_deg), "--port", str(args.port), "--session", SESSION,
             "--speed", str(args.speed), "--cfg", args.bridge_cfg], stdout=log, stderr=subprocess.STDOUT))
    return procs


def cmd_run(args):
    if args.scenario not in pf.SCENARIOS:
        sys.exit(f"시나리오 없음: {args.scenario}")
    od = None if args.no_save else Path(args.out) / datetime.now().strftime("%Y-%m-%d-%H%M%S")
    logdir = (od or Path(args.out) / "last") / "robots"
    world0 = pf.make_world()
    procs = spawn(args, world0, logdir) if not args.no_spawn else []
    fleet = None
    try:
        fleet = Fleet(args.host, args.port, sorted(world0.robots), args.speed)
        end = time.monotonic() + 15
        while time.monotonic() < end and not all(fleet.fresh(r) and r in fleet.pose for r in fleet.rids):
            time.sleep(0.1)
        # 로봇 코드는 켜질 때 자이로 보정(1.5 s 로봇 시계)을 함 → ready 까지 기다림
        while time.monotonic() < end and not all((fleet.tel[r] or {}).get("ready") for r in fleet.rids):
            time.sleep(0.1)
        up = [r for r in fleet.rids if fleet.fresh(r)]
        print(f"[{args.scenario}] {pf.SCENARIOS[args.scenario]} — MQTT, 로봇 {len(up)}/4 연결, 배속 {args.speed}, "
              f"브리지 설정 {args.bridge_cfg}")
        eng = MqttEngine(args.scenario, args.seed, verbose=True, fleet=fleet, wait_orders=args.wait_orders)
        t0 = time.monotonic()
        s = eng.run()
        wall = time.monotonic() - t0
        s.update(mqtt=True, speed=args.speed, bridge_cfg=json.loads(args.bridge_cfg), wall_s=round(wall, 1),
                 commands_sent=fleet.sent, rejected=fleet.rejected)
        acts: dict[str, int] = {}
        for o in eng.cmd_log:
            acts[o["state"]] = acts.get(o["state"], 0) + o["cmds"]
        s["motion_cmds_by_state"] = acts
        print(f"\n결과: {s['status']} @ {s['end_state']}, 흉내 시간 {s['sim_time_s'] / 60:.1f} 분 "
              f"(실제 {wall:.0f} s), 완료 구역 {s['zones_done']}")
        print(f"보낸 명령 {fleet.sent}개 (하트비트 제외), 거절 {len(fleet.rejected)}개")
        for r in fleet.rejected:
            print(f"  거절: {r['robot_id']} {r['action']} → {r.get('reason')}")
        for w in s["warnings"]:
            print(f"  관리자 알림: {w}")
        top = sorted(acts.items(), key=lambda kv: -kv[1])[:6]
        print("이동 명령 많은 상태: " + ", ".join(f"{k} {v}개" for k, v in top))
        if od:
            p = pf.save(od, eng, s)
            print(f"기록: {p}")
    finally:
        if fleet:
            fleet.close()
        for p in reversed(procs):
            p.terminate()
        for p in procs:
            try:
                p.wait(5)
            except subprocess.TimeoutExpired:
                p.kill()


def main():
    ap = argparse.ArgumentParser(description="공정 엔진 + MQTT + 가짜 로봇 4대 (팀장님 로봇 코드)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default="data/process_sim_mqtt")
    ap.add_argument("--no-save", action="store_true")
    ap.add_argument("--host", default="127.0.0.1", help="브로커 주소 (--no-spawn 으로 대시보드와 같은 브로커를 쓸 때)")
    ap.add_argument("--port", type=int, default=18831)
    ap.add_argument("--wait-orders", action="store_true",
                    help="대시보드 site/blueprint 로 지도를 받고 site/order start·approve·pause·resume 을 기다림")
    ap.add_argument("--speed", type=float, default=5.0, help="배속 (로봇 시계와 하트비트 주기)")
    ap.add_argument("--bridge-cfg", default="{}", help="가짜 로봇의 dgbridge CFG 바꿀 값 (JSON)")
    ap.add_argument("--no-spawn", action="store_true", help="브로커·로봇을 따로 띄운 경우")
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("scenario", nargs="?", default="normal")
    r.set_defaults(fn=cmd_run)
    a = ap.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()

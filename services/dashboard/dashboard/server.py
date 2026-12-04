"""Dogistics 관제 대시보드 서버 — MQTT ↔ 브라우저(WebSocket) 중계 + 음성 명령 해석.

    python -m dashboard.server                       # 브로커 127.0.0.1:1883 (익명), http://localhost:8095/
    python -m dashboard.server --host <브로커 IP> --user pc --password-env DASHBOARD_MQTT_PASSWORD
    python -m dashboard.server --scenario scenario.json   # 시험 동작 모드 (음성 → 로봇 1대 동작 순서, dashboard/scenario.py)

로봇 토픽은 팀 로봇 브리지(firmware/mechdog/dogistics_bridge/dgmqtt.py) 형식을 그대로 쓴다.
  받음  dogistics/robots/<id>/telemetry, status, command_result, dogistics/process/state
  보냄  dogistics/robots/<id>/command (EMERGENCY_STOP, CLEAR_ESTOP), dogistics/site/order
"""
from __future__ import annotations

import argparse
import asyncio
import itertools
import json
import logging
import os
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

import paho.mqtt.client as mqtt
from aiohttp import WSMsgType, web

from dashboard.fall import FALL_DEG, RECOVER_DEG, FallWatch
from dashboard import scenario as scn
from dashboard.maps import MapStore, to_message, validate
from dashboard.planner import GeminiPlanner, decode_image
from dashboard import site_flow
from dashboard.voice import LABELS, interpret, make_llm

HERE = Path(__file__).resolve().parent
STATIC = HERE / "static"
DEFAULT_ROBOTS = HERE.parent / "robots.json"

ROBOT_PREFIX = "dogistics/robots"
T_PROCESS = "dogistics/process/state"
T_ORDER = "dogistics/site/order"          # Part D MQTT 초안 기준 (계약 확정 시 맞춤)
T_BLUEPRINT = "dogistics/site/blueprint"  # 도면(기준 지도). retained — 늦게 붙은 프로그램도 최신 도면을 받음
DATA = HERE.parent / "data"                 # 지도 저장 위치 (git 에 올리지 않음)

log = logging.getLogger("dashboard")


def now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


class Dashboard:
    def __init__(self, cfg: dict, args):
        self.cfg = cfg
        self.args = args
        self.robot_ids = [r["robot_id"] for r in cfg["robots"]]
        self.robots: dict[str, dict] = {rid: {"telemetry": None, "status": None, "last_seen": None,
                                              "last_result": None, "fallen": False, "tilt_deg": None}
                                        for rid in self.robot_ids}
        fall_deg = float(cfg.get("fall_deg", FALL_DEG))   # robots.json 에서 바꿀 수 있음
        self.falls = {rid: FallWatch(fall_deg, min(RECOVER_DEG, fall_deg - 10)) for rid in self.robot_ids}
        self.process: dict | None = None
        self.process_log: list[dict] = []          # 공정 상태 전이 기록 (상태가 바뀐 메시지만, 최근 60개)
        self.poses: dict[str, dict] = {}
        self.sim: dict = {"world": None, "truth": None}   # 시뮬레이션 (localization.sim_site / process_live --sim)
        self.maps = MapStore(DATA / "maps")
        # 12-02 도면 입력 흐름: 서버가 켜진 뒤 '지도 입력' 으로 올린 도면만 현장 트윈에 보인다 (처음엔 빈 화면)
        self.site = site_flow.load_site()
        self.site_map: dict | None = None          # {"map_id", "v", "planned"}
        self.site_busy = False                     # Gemini 분석 중 (중복 시작 막기)
        self.clients: set[web.WebSocketResponse] = set()
        self.history: list[dict] = []
        self.mqtt_ok = False
        self.loop: asyncio.AbstractEventLoop | None = None
        self.seq = itertools.count(1)
        self.acks: dict[str, tuple[str, float]] = {}   # command_id → (음성 측정 uid, 보낸 시각) — 지연 측정용
        self.llm = None if args.no_llm else make_llm(args.llm)
        self.planner: GeminiPlanner | None = None   # 도면 자재 배치 — 처음 요청할 때 만든다
        # 시험 동작 모드 (--scenario): 시작·멈춤·재개·짧은 동작을 로봇 1대의 동작 순서로 보낸다
        self.scn: scn.Runner | None = None
        if getattr(args, "scenario", None):
            s, self.scn_title, self.scn_steps, self.scn_quick = scn.load(Path(args.scenario))
            self.scn = scn.Runner(s, lambda topic, msg: self.publish(topic, msg),
                                  on_note=self.note, on_state=lambda st: self.broadcast({"type": "scenario", "data": st}))
            c, crawl, stand = scn.load_clearance(Path(args.scenario))
            if crawl is not None:
                self.scn_clearance = scn.clearance_text(scn.clearance(c, crawl, stand))
                print(("" if "OK" in self.scn_clearance else "[경고] ") + self.scn_clearance, flush=True)
        from .runs import RunStore
        self.runs = RunStore(DATA / "runs.sqlite")
        self.mission: dict = {"state": None, "preflight": None, "world": None, "start_result": None}
        self.mqtt = self._make_mqtt()

    # ------------------------------------------------------------ MQTT (paho 스레드 → asyncio)
    def _make_mqtt(self) -> mqtt.Client:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"dashboard-{os.getpid()}")
        if self.args.user:
            c.username_pw_set(self.args.user, os.environ.get(self.args.password_env or "", "") or None)
        c.on_connect = self._on_connect
        c.on_disconnect = self._on_disconnect
        c.on_message = self._on_message
        c.reconnect_delay_set(1, 5)
        return c

    def _on_connect(self, c, _ud, _flags, rc, _props=None):
        ok = not rc.is_failure
        if ok:
            c.subscribe([(f"{ROBOT_PREFIX}/+/telemetry", 0), (f"{ROBOT_PREFIX}/+/status", 0),
                         (f"{ROBOT_PREFIX}/+/command_result", 0), (T_PROCESS, 1),
                         (f"{ROBOT_PREFIX}/+/pose", 0), ("dogistics/v1/robots/+/pose", 0),
                         ("dogistics/runs/+/event", 1), ("dogistics/runs/+/track", 0), ("dogistics/runs/+/meta", 1),
                         ("dogistics/mission/state", 1), ("dogistics/mission/preflight", 1),
                         ("dogistics/mission/world", 0), ("dogistics/mission/start_result", 1),
                         (f"{ROBOT_PREFIX}/+/detections", 0),
                         ("dogistics/sim/world", 1), ("dogistics/sim/truth", 0)]
                        + ([(f"{self.scn.settings.topic_prefix}/{self.scn.settings.robot_id}/command/result", 0)] if self.scn else []))
        self._call(self._set_mqtt, ok, str(rc))

    def _on_disconnect(self, _c, _ud, _flags, rc, _props=None):
        self._call(self._set_mqtt, False, str(rc))

    def _on_message(self, _c, _ud, msg):
        try:
            data = json.loads(msg.payload.decode("utf-8"))
        except (UnicodeDecodeError, ValueError):
            return
        self._call(self._handle, msg.topic, data)

    def _call(self, fn, *a):
        if self.loop:
            self.loop.call_soon_threadsafe(fn, *a)

    def _set_mqtt(self, ok: bool, why: str):
        if ok != self.mqtt_ok:
            self.note("info" if ok else "warn", "MQTT 연결됨" if ok else f"MQTT 끊김 ({why})")
        self.mqtt_ok = ok
        self.broadcast({"type": "mqtt", "ok": ok})

    def _handle(self, topic: str, data: dict):
        if topic.startswith("dogistics/sim/"):            # 시뮬레이션 전용: 가상 현장 (자재·잔재) · 실제 위치
            key = topic.rsplit("/", 1)[-1]
            self.sim[key] = data
            self.broadcast({"type": f"sim_{key}", "data": data})
            return
        if topic.endswith("/detections"):                # YOLO worker (object-detection.v1, one object per message)
            self.broadcast({"type": "detection", "data": data})
            return
        if topic.startswith("dogistics/runs/"):          # mission run records -> SQLite + live page
            kind = topic.rsplit("/", 1)[-1]
            try:
                {"event": self.runs.event, "track": self.runs.track, "meta": self.runs.meta}[kind](data)
            except Exception as e:  # noqa: BLE001  (a bad record must not stop the dashboard)
                log.warning("run record %s: %s", kind, e)
            self.broadcast({"type": f"run_{kind}", "data": data})
            return
        if topic.startswith("dogistics/mission/"):
            key = topic.rsplit("/", 1)[-1]
            self.mission[key] = data
            self.broadcast({"type": f"mission_{key}", "data": data})
            return
        if topic == T_PROCESS:
            prev = self.process or {}
            if data.get("state_id") != prev.get("state_id") or data.get("status") != prev.get("status"):
                self.process_log = (self.process_log + [{k: data.get(k) for k in (
                    "timestamp", "state_id", "state_name", "previous_state_id", "status", "reason", "zone_id", "roles")}])[-60:]
            self.process = data
            self.broadcast({"type": "process", "data": data})
            return
        if self.scn and topic == f"{self.scn.settings.topic_prefix}/{self.scn.settings.robot_id}/command/result":
            self.scn.on_result(data)
            cid = str(data.get("command_id", ""))
            if cid in self.acks:   # 음성 → 시험 동작 첫 응답 시간 (지연 측정)
                uid, t0 = self.acks.pop(cid)
                self.broadcast({"type": "ack", "uid": uid, "robot_id": self.scn.settings.robot_id,
                                "status": data.get("status"), "ms": round((time.perf_counter() - t0) * 1000)})
            return
        parts = topic.split("/")
        if parts[-1] == "pose" and len(parts) >= 4 and parts[-2] in self.robots:   # RobotPose (Part B), v1 토픽 포함
            self.poses[parts[-2]] = data
            self.broadcast({"type": "pose", "robot_id": parts[-2], "data": data})
            return
        if len(parts) != 4 or parts[2] not in self.robots:
            return
        rid, kind = parts[2], parts[3]
        r = self.robots[rid]
        if kind == "telemetry":
            r["telemetry"] = data
            r["last_seen"] = time.time()
            fw = self.falls[rid]
            change = fw.update(data)
            r["fallen"], r["tilt_deg"] = fw.fallen, None if fw.tilt is None else round(fw.tilt)
            if change == "fell":
                self.note("alarm", f"⚠ {self.name(rid)} 넘어짐 — 기울기 {r['tilt_deg']}°. 주변 확인 후 로봇을 세워 주세요")
            elif change == "recovered":
                self.note("info", f"{self.name(rid)} 다시 섰음 (기울기 {r['tilt_deg']}°)")
        elif kind == "status":
            r["status"] = data
            if data.get("connection") == "online":
                r["last_seen"] = time.time()
        elif kind == "command_result":
            r["last_result"] = data
            cid = str(data.get("command_id", ""))
            if cid in self.acks:   # 음성 명령 → 로봇 응답 시간 (지연 측정)
                uid, t0 = self.acks.pop(cid)
                self.broadcast({"type": "ack", "uid": uid, "robot_id": rid, "status": data.get("status"),
                                "ms": round((time.perf_counter() - t0) * 1000)})
            if cid.startswith("dash-"):
                self.note("info", f"{rid} 응답: {data.get('status')} {data.get('reason') or ''}".strip())
        self.broadcast({"type": "robot", "robot_id": rid, "data": self._robot_view(rid)})

    def _robot_view(self, rid: str) -> dict:
        r = self.robots[rid]
        age = None if r["last_seen"] is None else round(time.time() - r["last_seen"], 1)
        return {**r, "age_s": age}

    # ------------------------------------------------------------ 보내기
    def publish(self, topic: str, payload: dict, qos: int = 1, retain: bool = False) -> bool:
        if not self.mqtt_ok:
            return False
        info = self.mqtt.publish(topic, json.dumps(payload, ensure_ascii=False), qos=qos, retain=retain)
        return info.rc == mqtt.MQTT_ERR_SUCCESS

    def robot_command(self, rid: str, action: str, uid: str | None = None) -> bool:
        r = self.robots[rid]
        tel, st = r["telemetry"] or {}, r["status"] or {}
        msg = {"command_id": f"dash-{int(time.time() * 1000)}-{next(self.seq)}", "action": action,
               "parameters": {}, "timestamp": now_iso(), "ttl_ms": 1000}
        if action not in ("EMERGENCY_STOP", "STOP"):
            # 브리지는 정지 외 명령에 현재 세션·부팅 번호를 요구한다 (로봇이 status/telemetry 로 알려 준 값)
            if not st.get("session_id") or not (tel.get("boot_id") or st.get("boot_id")):
                return False
            msg["session_id"] = st["session_id"]
            msg["boot_id"] = tel.get("boot_id") or st.get("boot_id")
        if uid:
            self.acks[msg["command_id"]] = (uid, time.perf_counter())
            if len(self.acks) > 200:
                self.acks.pop(next(iter(self.acks)))
        return self.publish(f"{ROBOT_PREFIX}/{rid}/command", msg)

    def site_order(self, order: str, source: str, text: str | None, robots: list[str] | None = None) -> bool:
        msg = {"schema_version": "site-order.v1", "message_id": f"so-{next(self.seq)}",
               "timestamp": now_iso(), "order": order, "source": source, "text": text}
        if robots:   # 일부 로봇만 (없으면 현장 전체)
            msg["robot_ids"] = robots
        if order == "start":
            # 11-29: 어떤 지도로 시작하는지 같이 보낸다 → 공정 엔진은 이 blueprint_id 의 site/blueprint
            # (지도 편집·Gemini 배치로 정한 목적지) 로 공정을 짠다. 지도는 '현재 지도로 적용' 때 retained 로 나가 있다.
            act = self.maps.active()
            if act:
                msg.update(blueprint_id=f"{act['map_id']}@v{act['v']}", map_id=act["map_id"], map_version=act["v"])
            else:
                self.note("warn", "작업 시작: 적용된 지도가 없습니다 — 지도 편집에서 '현재 지도로 적용' 을 먼저 하세요")
        return self.publish(T_ORDER, msg)

    def name(self, rid: str) -> str:
        return next((r.get("name") or rid for r in self.cfg["robots"] if r["robot_id"] == rid), rid)

    def _ack_cb(self, uid: str | None):
        if not uid:
            return None
        return lambda cid: self.acks.__setitem__(cid, (uid, time.perf_counter()))

    def scenario_execute(self, command: str, who: str, uid: str | None) -> bool:
        """시험 동작 모드에서 이 명령을 처리했으면 True (상태 질문·승인 등은 False → 원래대로)."""
        r = self.scn
        if command in ("stop", "pause"):   # 그 자리에서 멈춤 (로봇에 stop), '다시 시작' 으로 이어서
            r.pause(f"{who} {LABELS.get(command, command)}", self._ack_cb(uid))
            return True
        if command == "start":
            r.start(self.scn_title, self.scn_steps, self._ack_cb(uid))
            return True
        if command == "resume":
            r.resume(self._ack_cb(uid))
            return True
        if command == "cancel":
            r.cancel()
            return True
        if command in self.scn_quick:
            if r.busy:
                self.note("warn", f"[{who}] {LABELS.get(command, command)}: 시험 동작 '{r.title}' 이(가) 진행/멈춤 중 — "
                                  "'다시 시작' 또는 '취소' 먼저")
            else:
                r.start(LABELS.get(command, command), self.scn_quick[command], self._ack_cb(uid))
            return True
        return False

    def execute(self, command: str, source: str, text: str | None = None, uid: str | None = None,
                robots: list[str] | None = None) -> None:
        label = LABELS.get(command, command)
        who = "음성" if source == "voice" else "버튼"
        robots = [r for r in (robots or []) if r in self.robots]
        if self.scn and self.scenario_execute(command, who, uid):
            return
        if robots and command in ("stop", "pause"):
            # 로봇별 일시정지: 그 로봇만 정지 상태로 잡아 둔다 (재개할 때까지 공정 엔진이 다시 움직이지 못함)
            names = "·".join(self.name(r) for r in robots)
            sent = [rid for rid in robots if self.robot_command(rid, "EMERGENCY_STOP", uid)]
            self.site_order("pause", source, text, robots)
            if sent:
                self.note("alarm", f"[{who}] {names} 일시정지 → EMERGENCY_STOP 전송 ({self.reach(sent, robots)}) (나머지 로봇은 계속)")
                if not any(self.is_online(r) for r in sent):
                    self.note("alarm", f"[{who}] {names} 연결 안 됨 — 명령이 로봇에 닿지 않습니다. 로봇 전원 스위치로 멈추세요")
            else:
                self.note("alarm", f"[{who}] {names} 정지 전송 실패 — MQTT 연결 확인! 로봇 전원 스위치로 멈추세요")
        elif robots and command == "resume":
            names = "·".join(self.name(r) for r in robots)
            cleared = [rid for rid in robots if self.robot_command(rid, "CLEAR_ESTOP", uid)]
            ok = self.site_order("resume", source, text, robots)
            self.note("info" if ok else "warn",
                      f"[{who}] {names} 재개 → 지시 {'전송' if ok else '실패'}, 정지 해제 {len(cleared)}/{len(robots)}대"
                      + ("" if all(self.is_online(r) for r in robots) else
                         f" · 연결 안 됨: {'·'.join(self.name(r) for r in robots if not self.is_online(r))}"))
        elif robots and command == "status":
            self.note("info", f"[{who}] 로봇 상태: " + self.status_summary(robots))
        elif command == "stop":
            sent = [rid for rid in self.robot_ids if self.robot_command(rid, "EMERGENCY_STOP", uid)]
            self.site_order("pause", source, text)
            if sent:
                self.note("alarm", f"[{who}] 정지 → EMERGENCY_STOP 전송 ({self.reach(sent, self.robot_ids)})")
            else:
                self.note("alarm", f"[{who}] 정지 전송 실패 — MQTT 연결 확인! 로봇 전원 스위치로 멈추세요")
        elif command == "resume":
            cleared = [rid for rid in self.robot_ids if self.robot_command(rid, "CLEAR_ESTOP", uid)]
            ok = self.site_order("resume", source, text)
            self.note("info" if ok else "warn",
                      f"[{who}] 재개 → 지시 {'전송' if ok else '실패'}, 정지 해제 {len(cleared)}/{len(self.robot_ids)}대"
                      + ("" if all(self.is_online(r) for r in self.robot_ids) else
                         f" · 연결 안 됨: {'·'.join(self.name(r) for r in self.robot_ids if not self.is_online(r))}"))
        elif command == "start" and not self.site_map:
            self.note("warn", f"[{who}] 작업 시작: 도면이 없습니다 — 현장 트윈의 '지도 입력' 으로 도면을 먼저 올리세요")
        elif command == "start" and not self.site_map.get("planned"):
            asyncio.ensure_future(self.plan_then_start(source, text, who))
        elif command in ("start", "approve", "pause"):
            ok = self.site_order(command, source, text)
            self.note("info" if ok else "warn", f"[{who}] {label} → {'전송' if ok else '전송 실패 (MQTT 끊김)'}")
        elif command == "status":
            self.note("info", f"[{who}] 로봇 상태: " + self.status_summary())
        elif command == "warmup":
            if not self.cfg.get("warmup_enabled"):
                self.note("warn", f"[{who}] 준비운동: 아직 로봇 브리지가 내장 동작 명령을 받지 않습니다 "
                                  "(run_preset_action 추가 협의 중)")
            else:
                self.note("warn", f"[{who}] 준비운동: 브리지 명령 형식이 정해지면 연결합니다")
        else:
            self.note("warn", f"알 수 없는 명령: {command}")

    def is_online(self, rid: str) -> bool:
        """로봇이 지금 브로커에 붙어 있나: status 가 online 이고 10초 안에 소식이 있었다."""
        r = self.robots[rid]
        return ((r["status"] or {}).get("connection") == "online" and r["last_seen"] is not None
                and time.time() - r["last_seen"] < 10)

    def reach(self, sent: list[str], robots: list[str]) -> str:
        """전송 결과 문구. 브로커로 보낸 것과 로봇이 실제로 받을 수 있는 것(연결됨)을 나눠 적는다."""
        live = [r for r in sent if self.is_online(r)]
        txt = f"{len(live)}/{len(robots)}대 연결됨"
        off = [self.name(r) for r in robots if not self.is_online(r)]
        if off:
            txt += f" · 연결 안 됨: {'·'.join(off)}"
        return txt

    def status_summary(self, only: list[str] | None = None) -> str:
        parts = []
        for rid in only or self.robot_ids:
            v = self._robot_view(rid)
            tel = v["telemetry"] or {}
            online = self.is_online(rid)
            mv = tel.get("battery_mv")
            bat = f"{mv / 1000:.2f} V" if isinstance(mv, (int, float)) else "배터리 ?"
            est = " 정지중" if tel.get("estop") else ""
            parts.append(f"{rid} {'연결' if online else '끊김'} {bat}{est}")
        return ", ".join(parts)

    # ------------------------------------------------------------ 브라우저
    def note(self, level: str, text: str):
        item = {"t": now_iso(), "level": level, "text": text}
        self.history = (self.history + [item])[-200:]
        log.info("%s %s", level, text)
        self.broadcast({"type": "log", **item})

    def broadcast(self, msg: dict):
        if not self.clients:
            return
        data = json.dumps(msg, ensure_ascii=False)
        for ws in list(self.clients):
            if ws.closed:
                self.clients.discard(ws)
                continue
            asyncio.ensure_future(ws.send_str(data))

    def snapshot(self) -> dict:
        return {"type": "hello", "config": {k: v for k, v in self.cfg.items()},
                "llm": bool(self.llm and self.llm.available), "mqtt": self.mqtt_ok,
                "robots": {rid: self._robot_view(rid) for rid in self.robot_ids},
                "process": self.process, "process_log": self.process_log, "poses": self.poses, "sim": self.sim,
                "site": self.site_view(), "map": self.display_map(), "log": self.history[-50:],
                "scenario": self.scn.view() if self.scn else None}

    async def ws_handler(self, request: web.Request) -> web.WebSocketResponse:
        ws = web.WebSocketResponse(heartbeat=15)
        await ws.prepare(request)
        self.clients.add(ws)
        await ws.send_str(json.dumps(self.snapshot(), ensure_ascii=False))
        async for m in ws:
            if m.type != WSMsgType.TEXT:
                continue
            try:
                req = json.loads(m.data)
            except ValueError:
                continue
            await self.on_client(ws, req)
        self.clients.discard(ws)
        return ws

    async def on_client(self, ws, req: dict):
        kind = req.get("type")
        if kind == "command":
            rb = req.get("robots")
            self.execute(str(req.get("command")), req.get("source", "button"), req.get("text"), req.get("uid"),
                         [str(x) for x in rb] if isinstance(rb, list) else None)
        elif kind == "latency":
            self.record_latency(req)
        elif kind == "voice":
            text = str(req.get("text", ""))[:200]
            uid = str(req.get("uid") or "")[:40] or None
            t0 = time.perf_counter()
            it = await interpret(text, self.llm, {rid: self.name(rid) for rid in self.robot_ids}, quick=bool(self.scn))
            if self.scn and it.command and (it.command in ("start", "resume", "cancel") or it.command in self.scn_quick):
                it.force_immediate = True   # 시험 동작 모드: 말하면 바로 (멈춤은 늘 바로)
            ms = round((time.perf_counter() - t0) * 1000, 1)
            d = it.to_dict()
            src = "입력" if req.get("input") == "text" else "음성"
            what = d["label"] or ""
            if d.get("query_label"):
                what = (what + " + " if what else "") + d["query_label"] + " (화면만, 로봇 명령 아님)"
            self.note("voice", f"{src} \"{text}\" → {what or '명령 아님'} ({it.via}"
                               f"{', ' + it.note if it.note else ''})")
            await ws.send_str(json.dumps({"type": "interpretation", **it.to_dict(), "uid": uid, "ms": ms}, ensure_ascii=False))
            if it.command and it.immediate:
                self.execute(it.command, "voice", text, uid, it.robots)

    def record_latency(self, req: dict) -> None:
        """브라우저가 잰 음성 지연 한 건을 data/latency.jsonl 에 한 줄로 남긴다 (tools/latency_report.py 로 요약)."""
        row = {"t": now_iso(), **{k: req.get(k) for k in ("uid", "text", "command", "via", "label", "segments", "total_ms", "ref")}}
        try:
            DATA.mkdir(parents=True, exist_ok=True)
            with open(DATA / "latency.jsonl", "a", encoding="utf-8") as f:
                f.write(json.dumps(row, ensure_ascii=False) + "\n")
        except OSError as e:
            log.warning("latency 기록 실패: %s", e)

    async def tick(self):
        """1 s 마다 '마지막 응답 몇 초 전' 갱신 (끊김 표시용)."""
        while True:
            await asyncio.sleep(1.0)
            for rid in self.robot_ids:
                self.broadcast({"type": "robot", "robot_id": rid, "data": self._robot_view(rid)})

    # ------------------------------------------------------------ 지도 관리 (여러 지도 + 버전)
    def display_map(self) -> dict | None:
        """현장 트윈에 보일 지도: '지도 입력' 으로 올린 도면 지도 (없으면 None = 빈 화면)."""
        if not self.site_map:
            return None
        try:
            got = self.maps.get(self.site_map["map_id"], self.site_map["v"])
            return {"map_id": got["map_id"], "v": got["v"], "doc": got["doc"]}
        except KeyError:
            return None

    def site_view(self) -> dict:
        return {"loaded": bool(self.site_map), "planned": bool(self.site_map and self.site_map.get("planned")),
                "busy": self.site_busy, "width_m": self.site["width_m"], "height_m": self.site["height_m"],
                "success_radius_m": self.site["success_radius_m"]}

    def process_running(self) -> bool:
        p = self.process or {}
        sid = str(p.get("state_id") or "")
        return sid[:2] in ("P1", "P2", "P3", "P4", "P5", "P7") and p.get("status") not in ("done", "waiting_operator")

    def _apply_site(self, map_id: str, v: int, planned: bool) -> bool:
        got = self.maps.apply(map_id, v)
        if not got["check"]["ok"]:
            self.note("warn", "도면 지도 적용 거절: " + "; ".join(got["check"]["errors"]))
            return False
        sent = self.publish(T_BLUEPRINT, to_message(got["map_id"], got["v"], got["doc"]), qos=1, retain=True)
        self.site_map = {"map_id": map_id, "v": v, "planned": planned}
        self.broadcast({"type": "map", "map": self.display_map()})
        self.broadcast({"type": "site", "data": self.site_view()})
        if not sent:
            self.note("warn", "도면 지도 전송 실패 (MQTT 끊김) — 다시 입력하세요")
        return sent

    async def api_site_drawing(self, r: web.Request) -> web.Response:
        """'지도 입력': 도면 이미지(테두리 = 현장 크기) → 도면 지도 만들고 적용. 로봇 출발 위치는 넣지 않는다."""
        if self.process_running():
            return web.json_response({"ok": False, "error": "작업 중에는 도면을 바꿀 수 없습니다 (정지·종료 후 다시)"}, status=409)
        try:
            b = await r.json()
            image = str(b["image"])
            decode_image(image)                                   # 형식·크기 검사 (PNG/JPEG, 15 MB 이하)
            name = str(b.get("name") or "현장 도면")[:40]
        except (KeyError, ValueError, TypeError) as e:
            return web.json_response({"ok": False, "error": f"도면 파일 형식 오류: {e}"}, status=400)
        m = self.maps.create(name, self.site["width_m"], self.site["height_m"])
        saved = self.maps.save(m["map_id"], site_flow.drawing_doc(self.site, name), image=image, note="지도 입력 (도면)")
        self._apply_site(saved["map_id"], saved["v"], planned=False)
        self.note("info", f"지도 입력: {name} ({self.site['width_m']} × {self.site['height_m']} m). '작업 시작' 때 Gemini 가 자재 목적지를 정합니다")
        return web.json_response({"ok": True, "map_id": saved["map_id"], "v": saved["v"]})

    async def api_site_replan(self, r: web.Request) -> web.Response:
        """12-03 '도면 다시 만들기': 지금 도면 이미지로 고정 배치(site.json: 스포터·로봇 시작 자리·박스 1개)를 새로 깔고
        Gemini 목적지를 다시 받아 적용한다. 작업 시작 명령은 보내지 않는다 (로봇 이동 없음)."""
        if self.process_running():
            return web.json_response({"ok": False, "error": "작업 중에는 도면을 바꿀 수 없습니다 (정지·종료 후 다시)"}, status=409)
        if not self.site_map:                             # 대시보드 재시작 뒤: 적용 중인 도면 지도를 씀
            act = self.active_map()
            if act and act["doc"].get("background_kind") == "drawing" and act["doc"].get("background"):
                self.site_map = {"map_id": act["map_id"], "v": act["v"], "planned": True}
        if not self.site_map:
            return web.json_response({"ok": False, "error": "먼저 '지도 입력'으로 도면을 넣어 주세요"}, status=400)
        self.site = site_flow.load_site()                 # site.json 변경(스포터·시작 자리·박스 1개) 반영
        sm = self.site_map
        old = self.maps.get(sm["map_id"], sm["v"])["doc"]
        doc = site_flow.drawing_doc(self.site, old.get("name") or "현장 도면")
        doc["background"] = old.get("background")
        saved = self.maps.save(sm["map_id"], doc, note="도면 다시 만들기 (고정 배치 새로)")
        if not self._apply_site(saved["map_id"], saved["v"], planned=False):
            return web.json_response({"ok": False, "error": "도면 지도 적용 거절"}, status=400)
        asyncio.get_running_loop().create_task(self.plan_then_start("replan", None, "도면 다시 만들기", start=False))
        return web.json_response({"ok": True, "map_id": saved["map_id"], "v": saved["v"], "note": "Gemini 분석 시작 (시작 명령 없음)"})

    async def plan_then_start(self, source: str, text: str | None, who: str, start: bool = True):
        """작업 시작 (도면 지도, 목적지 아직 없음): Gemini → 목적지·자재 → 새 버전 적용 → 시작 지시."""
        if self.site_busy:
            self.note("warn", f"[{who}] 작업 시작: 이미 도면을 분석하고 있습니다")
            return
        self.site_busy = True
        self.broadcast({"type": "site", "data": self.site_view()})
        try:
            sm = self.site_map
            got = self.maps.get(sm["map_id"], sm["v"])
            base = got["doc"]
            self.note("info", f"[{who}] 작업 시작 → 도면을 Gemini 로 분석 중 (자재 목적지 정하기)")
            if self.planner is None:
                self.planner = GeminiPlanner()
            if not self.planner.available:
                self.note("warn", f"[{who}] 작업 시작 실패: {self.planner.error} — 시작하지 않았습니다")
                return
            img = self.maps.background(sm["map_id"], base["background"]).read_bytes()
            t0 = time.monotonic()
            try:
                plan = await self.planner.plan(img, "image/png", base["width_m"], base["height_m"], [],
                                               extra=site_flow.gemini_hint(self.site))
            except RuntimeError as e:
                self.note("warn", f"[{who}] 작업 시작 실패: 도면 분석 실패 ({e}) — 시작하지 않았습니다")
                return
            doc, warns = site_flow.planned_doc(self.site, base, plan)
            goals = [i for i in doc["items"] if i["kind"] == "target"]
            if not goals:
                self.note("warn", f"[{who}] 작업 시작 실패: Gemini 가 쓸 수 있는 목적지를 주지 않음 ({'; '.join(warns[:3])})")
                return
            saved = self.maps.save(sm["map_id"], doc, note=f"Gemini 목적지 {len(goals)}개 ({plan.get('model')})")
            if not self._apply_site(saved["map_id"], saved["v"], planned=True):
                return
            self.note("info", f"도면 분석 완료 ({plan.get('model')}, {time.monotonic() - t0:.1f} s): 목적지 {len(goals)}개 — "
                              + ", ".join(f"{g['name']} ({g['x'] + g['w'] / 2:.2f}, {g['y'] + g['h'] / 2:.2f}) m" for g in goals)
                              + f" · 성공 = 목적지 반경 {self.site['success_radius_m']:.2f} m 안")
            for w in warns[:5]:
                self.note("warn", f"도면 분석: {w}")
            if not start:
                self.note("info", f"[{who}] 도면 교체 완료 — 작업 시작 명령은 보내지 않았습니다")
                return
            await asyncio.sleep(1.0)                       # site/blueprint 가 공정 엔진에 먼저 닿게
            ok = self.site_order("start", source, text)
            self.note("info" if ok else "warn", f"[{who}] 작업 시작 → {'전송' if ok else '전송 실패 (MQTT 끊김)'}")
        finally:
            self.site_busy = False
            self.broadcast({"type": "site", "data": self.site_view()})

    def active_map(self) -> dict | None:
        act = self.maps.active()
        if not act:
            return None
        try:
            got = self.maps.get(act["map_id"], act["v"])
            return {"map_id": got["map_id"], "v": got["v"], "doc": got["doc"]}
        except KeyError:
            return None

    async def api_maps(self, _r: web.Request) -> web.Response:
        return web.json_response({"maps": self.maps.list(), "active": self.maps.active()})

    async def api_map_create(self, r: web.Request) -> web.Response:
        b = await r.json()
        try:
            got = self.maps.create(str(b.get("name") or "새 지도"), float(b.get("width_m", 3)), float(b.get("height_m", 2)))
        except (ValueError, TypeError) as e:
            return web.json_response({"ok": False, "error": str(e)}, status=400)
        self.note("info", f"지도 만듦: {got['meta']['name']}")
        return web.json_response({"ok": True, **got})

    async def api_map_get(self, r: web.Request) -> web.Response:
        try:
            v = int(r.query["v"]) if "v" in r.query else None
            got = self.maps.get(r.match_info["map_id"], v)
        except (KeyError, ValueError):
            raise web.HTTPNotFound()
        return web.json_response({"ok": True, **got, "check": validate(got["doc"])})

    async def api_map_save(self, r: web.Request) -> web.Response:
        b = await r.json()
        try:
            got = self.maps.save(r.match_info["map_id"], b["doc"], b.get("image"), b.get("note", ""))
        except KeyError:
            raise web.HTTPNotFound()
        except (ValueError, TypeError) as e:
            return web.json_response({"ok": False, "error": str(e)}, status=400)
        self.note("info", f"지도 저장: {got['doc']['name']} v{got['v']} ({len(got['doc']['items'])}개 항목)")
        return web.json_response({"ok": True, **got})

    async def api_map_rename(self, r: web.Request) -> web.Response:
        b = await r.json()
        try:
            self.maps.rename(r.match_info["map_id"], str(b.get("name", "")))
        except KeyError:
            raise web.HTTPNotFound()
        return web.json_response({"ok": True})

    async def api_map_apply(self, r: web.Request) -> web.Response:
        b = await r.json()
        try:
            got = self.maps.apply(r.match_info["map_id"], int(b["v"]))
        except (KeyError, ValueError, TypeError):
            raise web.HTTPNotFound()
        if not got["check"]["ok"]:
            self.note("warn", f"현재 지도 적용 거절 — {got['doc']['name']} v{got['v']}: " + "; ".join(got["check"]["errors"]))
            return web.json_response({"ok": False, "check": got["check"]})
        sent = self.publish(T_BLUEPRINT, to_message(got["map_id"], got["v"], got["doc"]), qos=1, retain=True)
        self.note("info" if sent else "warn",
                  f"현재 지도 적용: {got['doc']['name']} v{got['v']} — 팀 전송 {'완료' if sent else '실패 (MQTT 끊김, 다시 적용하세요)'}")
        self.broadcast({"type": "map", "map": self.active_map()})
        return web.json_response({"ok": True, "published": sent, "check": got["check"]})

    async def api_map_bg(self, r: web.Request) -> web.StreamResponse:
        try:
            p = self.maps.background(r.match_info["map_id"], r.match_info["name"])
        except KeyError:
            raise web.HTTPNotFound()
        return web.FileResponse(p)

    async def api_active(self, _r: web.Request) -> web.Response:
        return web.json_response({"map": self.active_map()})

    async def api_plan(self, r: web.Request) -> web.Response:
        """건물 도면 → 자재 배치 초안 (planner.py, Gemini). 저장·적용은 하지 않는다 (편집기에서 사람이 확인)."""
        b = await r.json()
        try:
            if b.get("image"):
                image, mime = decode_image(str(b["image"]))
            else:  # 저장된 배경 PNG
                image, mime = self.maps.background(str(b["map_id"]), str(b["background"])).read_bytes(), "image/png"
            W, H = float(b["width_m"]), float(b["height_m"])
            items = list(b.get("items") or [])
        except (KeyError, ValueError, TypeError, OSError) as e:
            return web.json_response({"ok": False, "error": f"도면 없음/형식 오류: {e}"}, status=400)
        if self.planner is None:
            self.planner = GeminiPlanner()
        if not self.planner.available:
            return web.json_response({"ok": False, "error": self.planner.error}, status=503)
        t0 = time.monotonic()
        try:
            got = await self.planner.plan(image, mime, W, H, items)
        except RuntimeError as e:
            self.note("warn", f"도면 자재 배치 실패: {e}")
            return web.json_response({"ok": False, "error": str(e)}, status=502)
        got["elapsed_s"] = round(time.monotonic() - t0, 1)
        self.note("info", f"도면 자재 배치 초안 ({got['model']}, {got['elapsed_s']} s): "
                          + ", ".join(n["name"] for n in got["notes"]))
        return web.json_response({"ok": True, **got})

    # ------------------------------------------------------------ 시작
    async def on_startup(self, _app):
        self.loop = asyncio.get_running_loop()
        self.mqtt.connect_async(self.args.host, self.args.port, keepalive=15)
        self.mqtt.loop_start()
        self._tick = asyncio.create_task(self.tick())
        self._hb = asyncio.create_task(self.scenario_heartbeat()) if self.scn else None
        if self.scn:
            s = self.scn.settings
            self.note("warn", f"시험 동작 모드 — {s.robot_id} ({s.topic_prefix}), '{self.scn_title}' {len(self.scn_steps)}단계. "
                              "'작업 시작'·'다시 시작'·짧은 동작은 말하면 확인 없이 바로 움직입니다")
        self.note("info", f"대시보드 시작 — 브로커 {self.args.host}:{self.args.port}, 로봇 {len(self.robot_ids)}대, "
                          f"LLM {'켜짐 (' + self.llm.model + ')' if self.llm and self.llm.available else '꺼짐'}")

    # ------------------------------------------------------------ mission runs / control
    async def api_runs(self, request: web.Request) -> web.Response:
        return web.json_response(self.runs.runs(int(request.query.get("limit", 100))))

    async def api_run(self, request: web.Request) -> web.Response:
        d = self.runs.run(request.match_info["run_id"])
        return web.json_response(d) if d else web.json_response({"error": "unknown run"}, status=404)

    async def api_run_csv(self, request: web.Request) -> web.Response:
        rid = request.match_info["run_id"]
        return web.Response(text=self.runs.events_csv(rid), content_type="text/csv",
                            headers={"Content-Disposition": f'attachment; filename="{rid}-events.csv"'})

    async def api_sim_reset(self, _r: web.Request) -> web.Response:
        """시뮬레이션 전용: 가상 로봇을 지도의 출발 위치로 되돌림 (실물 로봇은 이 토픽을 듣지 않음)."""
        ok = self.publish("dogistics/sim/control", {"cmd": "reset", "timestamp": now_iso()})
        self.note("info", "시뮬레이션: 가상 로봇을 출발 위치로 되돌림" if ok else "시뮬레이션 초기화 실패 (MQTT 끊김)")
        return web.json_response({"ok": ok})

    async def api_mission(self, _r: web.Request) -> web.Response:
        return web.json_response({k: v for k, v in self.mission.items() if k != "world"} | {"mqtt": self.mqtt_ok})

    async def api_mission_control(self, request: web.Request) -> web.Response:
        from .runs import T_MISSION_CONTROL, control_message
        body = await request.json()
        try:
            msg = control_message(body.get("cmd"), body.get("mode"), bool(body.get("confirm")),
                                  **{k: v for k, v in body.items() if k in ("why", "by", "evidence", "params")})
        except ValueError as e:
            return web.json_response({"ok": False, "why": str(e)}, status=400)
        sent = self.publish(T_MISSION_CONTROL, msg, qos=1)
        self.note("warn" if msg["cmd"] in ("start", "estop") else "info",
                  f"미션 제어: {msg['cmd']} {msg.get('mode', '')} {'(실물 확인)' if msg.get('confirm') else ''}")
        return web.json_response({"ok": bool(sent), "sent": msg})

    async def scenario_heartbeat(self):
        """로봇(mqtt_robot)은 PC 하트비트가 2 s 끊기면 멈추고, 한 번도 못 받았으면 움직이는 명령을 거부한다."""
        while True:
            if self.mqtt_ok:
                self.scn.heartbeat()
            await asyncio.sleep(self.scn.settings.heartbeat_s)

    async def on_cleanup(self, _app):
        self._tick.cancel()
        if self._hb:
            self._hb.cancel()
        self.mqtt.loop_stop()
        self.mqtt.disconnect()


@web.middleware
async def no_stale(request: web.Request, handler):
    """화면 파일(/, /static)은 브라우저가 매번 바뀌었는지 확인하게 한다 — 휴대폰이 옛 app.js 를 계속 쓰는 것 방지."""
    resp = await handler(request)
    if request.path == "/" or request.path.startswith("/static/"):
        resp.headers["Cache-Control"] = "no-cache"
    return resp


def make_app(args) -> web.Application:
    cfg = json.loads(Path(args.robots).read_text(encoding="utf-8"))
    dash = Dashboard(cfg, args)
    app = web.Application(client_max_size=20 * 1024 * 1024, middlewares=[no_stale])  # 도면 PNG 업로드
    app["dash"] = dash
    app.router.add_get("/ws", dash.ws_handler)
    app.router.add_get("/", lambda _r: web.FileResponse(STATIC / "index.html"))
    app.router.add_static("/static", STATIC)
    app.router.add_get("/api/maps", dash.api_maps)
    app.router.add_post("/api/maps", dash.api_map_create)
    app.router.add_get("/api/maps/{map_id}", dash.api_map_get)
    app.router.add_post("/api/maps/{map_id}/versions", dash.api_map_save)
    app.router.add_post("/api/maps/{map_id}/rename", dash.api_map_rename)
    app.router.add_post("/api/maps/{map_id}/apply", dash.api_map_apply)
    app.router.add_get("/api/maps/{map_id}/bg/{name}", dash.api_map_bg)
    app.router.add_get("/api/active", dash.api_active)
    app.router.add_post("/api/plan", dash.api_plan)
    app.router.add_post("/api/site/drawing", dash.api_site_drawing)
    app.router.add_post("/api/site/replan", dash.api_site_replan)
    app.router.add_get("/mission", lambda _r: web.FileResponse(STATIC / "mission.html"))
    # ConstructFleet AI release: top tabs (static/nav.js) + cameras & perception + AI infrastructure
    app.router.add_get("/cameras", lambda _r: web.FileResponse(STATIC / "cameras.html"))
    app.router.add_get("/infra", lambda _r: web.FileResponse(STATIC / "infra.html"))
    app.router.add_get("/api/infra", api_infra)
    app.router.add_get("/cam/{rid}/stream", cam_proxy)
    app.router.add_get("/api/runs", dash.api_runs)
    app.router.add_get("/api/runs/{run_id}", dash.api_run)
    app.router.add_get("/api/runs/{run_id}/events.csv", dash.api_run_csv)
    app.router.add_get("/api/mission", dash.api_mission)
    app.router.add_post("/api/sim/reset", dash.api_sim_reset)
    app.router.add_post("/api/mission/control", dash.api_mission_control)
    app.on_startup.append(dash.on_startup)
    app.on_cleanup.append(dash.on_cleanup)
    return app


# ------------------------------------------------------------------ ConstructFleet AI: infrastructure + cameras
def _infra_sources() -> dict:
    """Metric endpoints (env, comma lists). Local default = the single-PC setup (camera relay / live_fleet view)."""
    env = os.environ.get
    return {"gateway": env("CF_GATEWAY_URL", "http://127.0.0.1:8180").rstrip("/"),
            "yolo": [u for u in env("CF_YOLO_METRICS", "").split(",") if u.strip()],
            "fleet": env("CF_FLEET_URL", "http://127.0.0.1:8099").rstrip("/")}


async def api_infra(_r: web.Request) -> web.Response:
    import aiohttp
    src = _infra_sources()
    out = {"t": time.time(), "sources": src}
    tmo = aiohttp.ClientTimeout(total=2.0)

    async def get(sess, url):
        t0 = time.time()
        try:
            async with sess.get(url) as resp:
                return {"ok": resp.status == 200, "ms": round((time.time() - t0) * 1000, 1), "data": await resp.json()}
        except Exception as e:  # noqa: BLE001
            return {"ok": False, "ms": round((time.time() - t0) * 1000, 1), "error": str(e)[:120]}
    async with aiohttp.ClientSession(timeout=tmo) as sess:   # in parallel: a missing service costs one timeout
        res = await asyncio.gather(get(sess, src["gateway"] + "/status"), get(sess, src["fleet"] + "/world.json"),
                                   *[get(sess, u) for u in src["yolo"]])
        out["gateway"], fl, out["yolo"] = res[0], res[1], list(res[2:])
        if fl.get("ok"):                                   # keep only the robot panel part (the grid is large)
            fl["data"] = {"robots": [{"id": r.get("id"), "pose": r.get("pose"), "panel": r.get("panel")}
                                     for r in fl["data"].get("robots", [])],
                          "map": (fl["data"].get("map") or {}).get("version")}
        out["fleet"] = fl
    out["containers"] = {"collected": False, "why": "container CPU/RAM/GPU needs the docker socket or cAdvisor on the "
                                                     "AI server (not mounted in this release)"}
    return web.json_response(out, dumps=lambda o: json.dumps(o, default=str))


async def cam_proxy(r: web.Request) -> web.StreamResponse:
    """Camera MJPEG through the dashboard (gateway on the AI server, or the local camera relay)."""
    import aiohttp
    rid = r.match_info["rid"]
    if not rid.replace("-", "").isalnum():
        raise web.HTTPBadRequest()
    url = f"{_infra_sources()['gateway']}/{rid}/stream"
    resp = web.StreamResponse()
    try:
        async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=None, sock_connect=3)) as sess:
            async with sess.get(url) as up:
                resp.content_type = up.headers.get("Content-Type", "multipart/x-mixed-replace").split(";")[0]
                resp.headers["Content-Type"] = up.headers.get("Content-Type", "multipart/x-mixed-replace")
                await resp.prepare(r)
                async for chunk in up.content.iter_chunked(16384):
                    await resp.write(chunk)
    except (ConnectionResetError, aiohttp.ClientError, asyncio.CancelledError):
        pass
    return resp


def main():
    ap = argparse.ArgumentParser(description="Dogistics 관제 대시보드")
    ap.add_argument("--host", default=os.environ.get("MQTT_HOST", "127.0.0.1"), help="MQTT 브로커 주소")
    ap.add_argument("--port", type=int, default=int(os.environ.get("MQTT_PORT", "1883")))
    ap.add_argument("--user", default=os.environ.get("MQTT_USER"), help="브로커 사용자 (LAN 리스너)")
    ap.add_argument("--password-env", default="DASHBOARD_MQTT_PASSWORD",
                    help="브로커 비밀번호를 담은 환경변수 이름 (비밀번호를 명령줄에 쓰지 않기 위함)")
    ap.add_argument("--robots", default=str(DEFAULT_ROBOTS), help="로봇 목록 JSON")
    ap.add_argument("--web-port", type=int, default=8095)
    ap.add_argument("--web-host", default="127.0.0.1",
                    help="화면을 열 주소. 같은 와이파이의 팀원도 보게 하려면 0.0.0.0 (로그인 없음, 시연장 와이파이에서만)")
    ap.add_argument("--no-llm", action="store_true", help="LLM 해석 끄기 (규칙만)")
    ap.add_argument("--scenario", default=None,
                    help="시험 동작 모드: 동작 순서 JSON (예: scenario.json). 음성 '작업 시작' → 로봇 1대가 순서대로 움직임")
    ap.add_argument("--llm", choices=["gemini", "claude"], default=None,
                    help="LLM 종류 (기본: Gemini 키가 있으면 gemini, 아니면 claude)")
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s", datefmt="%H:%M:%S")
    web.run_app(make_app(args), host=args.web_host, port=args.web_port, print=lambda *_: print(
        f"대시보드: http://localhost:{args.web_port}/  (Chrome 으로 여세요)"
        + (f"  · 같은 와이파이: http://<이 노트북 IP>:{args.web_port}/" if args.web_host != "127.0.0.1" else "")))


if __name__ == "__main__":
    main()

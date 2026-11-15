"""P0-3 인식-판단-제어 주기: PC 측 MQTT 명령 송신·왕복 시간 측정 CLI (v0.1).

로봇(firmware/mechdog/control_timing/mqtt_robot.py)에 RobotCommand(v1)를 보내고,
CommandResult(v1)의 accepted(=ack), completed 등 최종 상태(=done)가 돌아오는 시간을 PC 시계로 잰다.
로봇과 PC 시계는 맞지 않으므로 지연은 모두 PC 기준 왕복 시간이다.

서브커맨드:
  send ACTION [VALUE]     명령 하나 (forward/backward VALUE=cm, left/right VALUE=deg, stop)
  ping                    명령을 N번 보내며 ack 왕복 시간 측정 (하나씩, 응답 받고 다음)
  interval                정해진 간격으로 연속 전송 (응답 안 기다림) → 누락·지연·중첩 기록
  estop                   all/emergency-stop 발행 (모든 로봇 즉시 정지)
  follow                  E2E: perception 공 검출(MQTT)을 받아 공 쪽으로 걷기, 단계별 지연 기록
  (그 밖에 trial, approach, transport, frame-cmd, camera-fps — -h 참고)

실행 중에는 1초마다 all/heartbeat 를 자동 발행한다 (로봇은 2초간 없으면 스스로 정지).
결과 CSV: <repo>/data/control_timing/<날짜>/<서브커맨드>-<시각>.csv  (data/ 는 Git 제외)

예:
  python control_timing.py send forward 10
  python control_timing.py ping -n 20
  python control_timing.py interval --intervals 0.5 1 2 -n 10
  python control_timing.py ping -n 50 --action left --value 10 --host 192.168.0.10
  (공통 옵션 --host, --robot 등은 서브커맨드 뒤에 쓴다)

필요 패키지: paho-mqtt (2.x)
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import statistics
import sys
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime, timedelta, timezone
from pathlib import Path

try:
    import paho.mqtt.client as mqtt
except ImportError:  # pragma: no cover
    sys.exit("paho-mqtt 가 필요합니다:  pip install paho-mqtt")

VERSION = "0.1"
REPO_ROOT = Path(__file__).resolve().parents[3]
ACTIONS = ("forward", "backward", "left", "right", "stop", "kick-left", "kick-right", "posture")
DEFAULT_VALUE = {"forward": 10.0, "backward": 10.0, "left": 30.0, "right": 30.0, "stop": None,
                 "kick-left": None, "kick-right": None, "posture": 0.0}
PRESETS = {"kick-left": "left_foot_kick", "kick-right": "right_foot_kick"}   # SDK 내장 동작 이름
UNITS = {"forward": "cm", "backward": "cm", "left": "deg", "right": "deg"}
FINAL = {"completed", "failed", "cancelled", "superseded", "rejected", "expired"}
ACK = {"accepted", "rejected"}

CSV_FIELDS = [
    "pc_time", "robot_id", "mode", "interval_s", "action", "value", "command_id", "sequence",
    "sent_at", "ack_at", "done_at", "ack_rtt_ms", "done_ms", "ack_status", "final_status",
    "ack_missing", "done_missing", "extra_results", "error_code", "error_message", "robot_timestamp",
    "frames_per_cmd", "frame_seq", "trial", "measured", "unit", "note",
]


def utc_iso(dt: datetime | None = None) -> str:
    dt = dt or datetime.now(timezone.utc)
    return dt.isoformat(timespec="milliseconds").replace("+00:00", "Z")


@dataclass
class Record:
    command_id: str
    sequence: int
    action: str
    value: float | None
    mode: str
    interval_s: float | None
    sent_perf: float = 0.0
    sent_wall: datetime | None = None
    ack_perf: float | None = None
    done_perf: float | None = None
    ack_status: str = ""
    final_status: str = ""
    error_code: str = ""
    error_message: str = ""
    robot_timestamp: str = ""
    extra_results: int = 0          # 최종 상태 뒤에 또 온 응답 수 (중복 검출)
    exec_perf: float | None = None  # executing 수신 (로봇이 실제로 움직이기 시작, ④-3)
    frames_per_cmd: int | None = None   # frame-cmd: 몇 프레임마다 보냈는지
    frame_seq: int | None = None        # frame-cmd: 이 명령을 보낸 프레임 번호
    trial: int | None = None            # trial: 회차
    measured: str = ""                  # trial: 사람이 잰 값 (줄자 등)
    unit: str = ""
    note: str = ""
    acked: threading.Event = field(default_factory=threading.Event)
    done: threading.Event = field(default_factory=threading.Event)

    def wall_at(self, perf: float | None) -> str:
        if perf is None or self.sent_wall is None:
            return ""
        return utc_iso(self.sent_wall + timedelta(seconds=perf - self.sent_perf))

    def ms(self, perf: float | None) -> str:
        return "" if perf is None else f"{(perf - self.sent_perf) * 1000:.1f}"

    def row(self, robot_id: str) -> dict:
        return {
            "pc_time": utc_iso(self.sent_wall), "robot_id": robot_id, "mode": self.mode,
            "interval_s": "" if self.interval_s is None else self.interval_s,
            "action": self.action, "value": "" if self.value is None else self.value,
            "command_id": self.command_id, "sequence": self.sequence,
            "sent_at": utc_iso(self.sent_wall), "ack_at": self.wall_at(self.ack_perf),
            "done_at": self.wall_at(self.done_perf),
            "ack_rtt_ms": self.ms(self.ack_perf), "done_ms": self.ms(self.done_perf),
            "ack_status": self.ack_status, "final_status": self.final_status,
            "ack_missing": int(self.ack_perf is None), "done_missing": int(self.done_perf is None),
            "extra_results": self.extra_results,
            "error_code": self.error_code, "error_message": self.error_message,
            "robot_timestamp": self.robot_timestamp,
            "frames_per_cmd": "" if self.frames_per_cmd is None else self.frames_per_cmd,
            "frame_seq": "" if self.frame_seq is None else self.frame_seq,
            "trial": "" if self.trial is None else self.trial,
            "measured": self.measured, "unit": self.unit, "note": self.note,
        }


class Session:
    """브로커 연결, 하트비트, 명령 송신, 결과 수신."""

    def __init__(self, a: argparse.Namespace):
        self.a = a
        self.robot_id = a.robot
        self.t_cmd = f"{a.prefix}/{a.robot}/command"
        self.t_res = f"{a.prefix}/{a.robot}/command/result"
        self.t_hb = f"{a.prefix}/all/heartbeat"
        self.t_estop = f"{a.prefix}/all/emergency-stop"
        self.pending: dict[str, Record] = {}
        self.lock = threading.Lock()
        self.unknown_results = 0
        self.seq = int(time.time()) * 1000   # 실행마다 커지도록 (로봇이 이전 순번 이하를 거부함)
        self.run_tag = datetime.now().strftime("%H%M%S")
        self.n = 0
        self._stop = threading.Event()
        self._connected = threading.Event()
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                                  client_id=f"ct-pc-{a.robot}-{self.run_tag}")
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message

    # -- 연결 --
    def __enter__(self):
        try:
            self.client.connect(self.a.host, self.a.port, keepalive=30)
        except OSError as e:
            sys.exit(f"브로커 {self.a.host}:{self.a.port} 에 연결 실패: {e}\n"
                     f"  Mosquitto 가 실행 중인지, 주소·포트가 맞는지 확인하세요.")
        self.client.loop_start()
        if not self._connected.wait(5):
            self.client.loop_stop()
            sys.exit("브로커 연결 응답(CONNACK)이 5초 안에 오지 않았습니다.")
        if not self.a.no_heartbeat:
            threading.Thread(target=self._heartbeat, daemon=True).start()
            time.sleep(0.3)  # 로봇이 첫 하트비트를 받은 뒤에 명령 (하트비트 전 move/turn 은 거부됨)
        return self

    def __exit__(self, *exc):
        self._stop.set()
        time.sleep(0.05)
        self.client.loop_stop()
        self.client.disconnect()

    def _on_connect(self, client, userdata, flags, reason_code, properties):
        if reason_code.is_failure:
            print(f"브로커 연결 거부: {reason_code}", file=sys.stderr)
            return
        client.subscribe(self.t_res, qos=1)
        self._connected.set()

    def _heartbeat(self):
        k = 0
        while not self._stop.is_set():
            self.client.publish(self.t_hb, json.dumps({"timestamp": utc_iso(), "seq": k}), qos=0)
            k += 1
            self._stop.wait(1.0)

    def _on_message(self, client, userdata, msg):
        t = time.perf_counter()
        try:
            res = json.loads(msg.payload)
        except ValueError:
            return
        status = res.get("status", "")
        with self.lock:
            r = self.pending.get(res.get("command_id"))
            if r is None:
                self.unknown_results += 1
                return
            if r.done.is_set():
                r.extra_results += 1
                return
            if status == "executing" and r.exec_perf is None:
                r.exec_perf = t
            if status in ACK and r.ack_perf is None:
                r.ack_perf, r.ack_status = t, status
                r.acked.set()
            if status in FINAL:
                r.done_perf, r.final_status = t, status
                err = res.get("error") or {}
                r.error_code, r.error_message = err.get("code", ""), err.get("message", "")
                r.robot_timestamp = res.get("timestamp", "")
                r.done.set()

    # -- 명령 --
    def command(self, action: str, value: float | None) -> dict:
        self.seq += 1
        self.n += 1
        if action in ("forward", "backward"):
            d = (value or 0) / 100.0
            body = ("move", {"distance_m": d if action == "forward" else -d})
        elif action in ("left", "right"):
            r = math.radians(value or 0)
            body = ("turn", {"angle_rad": r if action == "left" else -r})
        elif action in PRESETS:
            body = ("run_preset_action", {"preset_name": PRESETS[action]})
        elif action == "head-down":
            # value = 머리 숙임 [deg] (pitch + = 숙임, 11-11 관찰), 높이는 그대로. 0 = 기본 자세
            body = ("set_posture", {"height_mm": 0, "pitch_deg": value or 0})
        elif action == "posture":
            # value = 몸 높이 변화 [mm] (음수 = 낮춤), --pitch = 앞뒤 기울기 [deg]. 0, 0 = 기본 자세
            pitch = getattr(self.a, "pitch", 0.0) if value else 0.0
            body = ("set_posture", {"height_mm": value or 0, "pitch_deg": pitch})
        else:
            body = ("stop", {})
        return {
            "schema_version": "robot-command.v1",
            "command_id": f"cmd-{self.robot_id}-{self.run_tag}-{self.n:05d}",
            "robot_id": self.robot_id,
            "action": body[0],
            "parameters": body[1],
            "timestamp": utc_iso(),
            "ttl_ms": self.a.ttl_ms,
            "trace_id": None,
            "sequence": self.seq,
            "replace_active": True,
        }

    def send(self, action: str, value: float | None, mode: str, interval_s=None) -> Record:
        cmd = self.command(action, value)
        r = Record(cmd["command_id"], cmd["sequence"], action, value, mode, interval_s)
        payload = json.dumps(cmd)
        with self.lock:
            self.pending[r.command_id] = r
            r.sent_wall = datetime.now(timezone.utc)
            r.sent_perf = time.perf_counter()
        self.client.publish(self.t_cmd, payload, qos=self.a.qos)
        return r

    def estop(self):
        self.client.publish(self.t_estop, json.dumps({"timestamp": utc_iso()}), qos=1).wait_for_publish(2)


# ---- 출력 -----------------------------------------------------------------------
def csv_path(a: argparse.Namespace, mode: str) -> Path:
    if a.out:
        return Path(a.out)
    now = datetime.now()
    return REPO_ROOT / "data" / "control_timing" / now.strftime("%Y-%m-%d") / f"{mode}-{now:%H%M%S}.csv"


def write_csv(path: Path, rows: list[dict]):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        w.writeheader()
        w.writerows(rows)
    print(f"CSV 저장: {path}  ({len(rows)}행)")


def pct(xs: list[float], p: float) -> float:
    xs = sorted(xs)
    k = (len(xs) - 1) * p / 100
    lo, hi = math.floor(k), math.ceil(k)
    return xs[lo] + (xs[hi] - xs[lo]) * (k - lo)


def summarize(label: str, recs: list[Record]):
    ack = [(r.ack_perf - r.sent_perf) * 1000 for r in recs if r.ack_perf is not None]
    done = [(r.done_perf - r.sent_perf) * 1000 for r in recs if r.done_perf is not None]
    n = len(recs)
    statuses: dict[str, int] = {}
    for r in recs:
        statuses[r.final_status or "(없음)"] = statuses.get(r.final_status or "(없음)", 0) + 1
    print(f"[{label}] 보냄 {n}, ack 누락 {n - len(ack)}, done 누락 {n - len(done)}, "
          f"최종 상태 {statuses}")
    for name, xs in (("ack 왕복", ack), ("done", done)):
        if xs:
            print(f"    {name} ms: 평균 {statistics.mean(xs):.1f}, p50 {pct(xs, 50):.1f}, "
                  f"p95 {pct(xs, 95):.1f}, 최소 {min(xs):.1f}, 최대 {max(xs):.1f}")
    dup = sum(r.extra_results for r in recs)
    if dup:
        print(f"    최종 상태 뒤 추가 응답(중복 의심) {dup}건")


# ---- 서브커맨드 -------------------------------------------------------------------
def resolve_value(action: str, value: float | None) -> float | None:
    if DEFAULT_VALUE[action] is None:   # stop, kick
        return None
    return DEFAULT_VALUE[action] if value is None else value


def cmd_send(a) -> int:
    value = resolve_value(a.action, a.value)
    with Session(a) as s:
        r = s.send(a.action, value, "send")
        print(f"보냄 {r.command_id} ({a.action} {'' if value is None else value})")
        if not r.acked.wait(a.ack_timeout):
            print(f"ack 없음 ({a.ack_timeout}s)")
        else:
            print(f"ack: {r.ack_status}  {r.ms(r.ack_perf)} ms")
        if r.ack_status != "rejected" and not r.done.wait(a.done_timeout):
            print(f"done 없음 ({a.done_timeout}s)")
        elif r.done.is_set():
            err = f"  [{r.error_code}] {r.error_message}" if r.error_code else ""
            print(f"done: {r.final_status}  {r.ms(r.done_perf)} ms{err}")
    write_csv(csv_path(a, "send"), [r.row(a.robot)])
    return 0 if r.final_status == "completed" else 1


def cmd_ping(a) -> int:
    value = resolve_value(a.action, a.value)
    recs: list[Record] = []
    with Session(a) as s:
        for i in range(a.count):
            r = s.send(a.action, value, "ping")
            recs.append(r)
            ok = r.acked.wait(a.ack_timeout)
            if ok and not a.no_wait_done:
                r.done.wait(a.done_timeout)
            print(f"{i + 1:>4}/{a.count}  ack {r.ms(r.ack_perf) or '누락':>8} ms"
                  f"  done {r.ms(r.done_perf) or '-':>8} ms  {r.final_status or r.ack_status}")
            time.sleep(a.gap)
        # 늦게 도착하는 응답까지 반영
        time.sleep(min(a.done_timeout, 1.0))
    summarize(f"ping {a.action}", recs)
    write_csv(csv_path(a, "ping"), [r.row(a.robot) for r in recs])
    return 0


def cmd_interval(a) -> int:
    value = resolve_value(a.action, a.value)
    all_recs: list[Record] = []
    groups: list[tuple[float, list[Record]]] = []
    with Session(a) as s:
        for iv in a.intervals:
            recs: list[Record] = []
            print(f"간격 {iv}s × {a.count}회 전송 ({a.action} {'' if value is None else value})")
            t_next = time.perf_counter()
            for _ in range(a.count):
                recs.append(s.send(a.action, value, "interval", iv))
                t_next += iv
                time.sleep(max(0.0, t_next - time.perf_counter()))
            # 마지막 명령의 응답을 기다린 뒤 다음 간격으로
            deadline = time.perf_counter() + a.done_timeout
            for r in recs:
                r.done.wait(max(0.0, deadline - time.perf_counter()))
            if a.action != "stop":
                s.send("stop", None, "interval-stop", iv).done.wait(a.done_timeout)
            time.sleep(a.pause)
            groups.append((iv, recs))
            all_recs += recs
    for iv, recs in groups:
        summarize(f"interval {iv}s", recs)
    write_csv(csv_path(a, "interval"), [r.row(a.robot) for r in all_recs])
    return 0


def iter_mjpeg(url: str, timeout: float):
    """MJPEG 스트림에서 JPEG 한 장씩 (수신 perf 시각, 바이트 수) 를 낸다. JPEG SOI/EOI 마커로 자른다."""
    import urllib.request
    with urllib.request.urlopen(url, timeout=timeout) as r:
        buf = b""
        while True:
            chunk = r.read(4096)
            if not chunk:
                return
            buf += chunk
            while True:
                s = buf.find(b"\xff\xd8")
                if s < 0:
                    buf = buf[-1:]
                    break
                e = buf.find(b"\xff\xd9", s + 2)
                if e < 0:
                    buf = buf[s:]
                    break
                yield time.perf_counter(), e + 2 - s
                buf = buf[e + 2:]


def cmd_camera_fps(a) -> int:
    rows, t_first, t_prev = [], None, None
    wall0, perf0 = datetime.now(timezone.utc), time.perf_counter()
    print(f"수신: {a.url}  ({a.seconds}s)")
    try:
        for t, size in iter_mjpeg(a.url, a.timeout):
            if t_first is None:
                t_first = t
            rows.append({
                "frame_seq": len(rows),
                "pc_time": utc_iso(wall0 + timedelta(seconds=t - perf0)),
                "interval_ms": "" if t_prev is None else f"{(t - t_prev) * 1000:.1f}",
                "bytes": size,
            })
            t_prev = t
            if t - t_first >= a.seconds:
                break
    except OSError as e:
        print(f"스트림 오류: {e}\n  PC 가 카메라 와이파이(HW_ESP32S3CAM)에 연결돼 있는지 확인하세요.")
        if not rows:
            return 1
    if len(rows) < 2:
        print("프레임이 2장 미만입니다.")
        return 1
    iv = [float(r["interval_ms"]) for r in rows[1:]]
    span = (t_prev - t_first)
    print(f"[camera-fps] 프레임 {len(rows)}장 / {span:.1f}s = {(len(rows) - 1) / span:.2f} fps")
    print(f"    프레임 간격 ms: 평균 {statistics.mean(iv):.1f}, p50 {pct(iv, 50):.1f}, "
          f"p95 {pct(iv, 95):.1f}, 최소 {min(iv):.1f}, 최대 {max(iv):.1f}")
    print(f"    프레임 크기: 평균 {statistics.mean(r['bytes'] for r in rows) / 1024:.1f} KB")
    path = Path(a.out) if a.out else (REPO_ROOT / "data" / "control_timing" /
                                      datetime.now().strftime("%Y-%m-%d") /
                                      f"camera-fps-{datetime.now():%H%M%S}.csv")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["frame_seq", "pc_time", "interval_ms", "bytes"])
        w.writeheader()
        w.writerows(rows)
    print(f"CSV 저장: {path}  ({len(rows)}행)")
    return 0


def cmd_frame_cmd(a) -> int:
    """카메라 프레임 N장마다 명령 1개. 명령마다 walk_ms 동안 움직이게 한다.
    다음 명령이 앞 명령이 끝나기 전에 오면 로봇은 멈추지 않고 이어서 움직인다 (앞 명령 superseded).
    늦게 오면 로봇이 한 번 멈춘다 (앞 명령 completed) -> 끊김."""
    if a.action in ("left", "right"):
        value = a.rate * a.walk_ms / 1000.0          # deg
    elif a.action in ("forward", "backward"):
        value = a.speed * a.walk_ms / 1000.0         # cm
    else:
        sys.exit("frame-cmd 는 forward/backward/left/right 만 지원합니다")
    all_recs: list[Record] = []
    summary = []
    with Session(a) as s:
        for n in a.every:
            recs: list[Record] = []
            frame_iv: list[float] = []
            frames, t_prev, t_end = 0, None, time.perf_counter() + a.seconds
            print(f"{n}프레임마다 {a.action} {value:.1f} ({a.walk_ms} ms 분량), {a.seconds}s")
            try:
                for t, _size in iter_mjpeg(a.url, a.timeout):
                    if t_prev is not None:
                        frame_iv.append((t - t_prev) * 1000)
                    t_prev = t
                    if frames % n == 0:
                        r = s.send(a.action, value, "frame-cmd")
                        r.frames_per_cmd, r.frame_seq = n, frames
                        recs.append(r)
                    frames += 1
                    if t >= t_end:
                        break
            except OSError as e:
                print(f"  스트림 오류: {e}")
            deadline = time.perf_counter() + a.done_timeout
            for r in recs:
                r.done.wait(max(0.0, deadline - time.perf_counter()))
            s.send("stop", None, "frame-cmd-stop").done.wait(a.done_timeout)
            time.sleep(a.pause)
            all_recs += recs
            # 마지막 명령은 다음 명령이 없으니 끊김 판정에서 뺀다
            judged = recs[:-1]
            cont = sum(1 for r in judged if r.final_status == "superseded")
            stop = sum(1 for r in judged if r.final_status == "completed")
            other = len(judged) - cont - stop
            fps = (1000.0 / statistics.mean(frame_iv)) if frame_iv else 0.0
            summary.append((n, len(recs), cont, stop, other, fps, recs))
    print()
    for n, sent, cont, stop, other, fps, recs in summary:
        judged = max(1, sent - 1)
        print(f"[{n}프레임마다] 명령 {sent}개, 이어짐 {cont} / 끊김(멈춤) {stop} / 기타 {other}"
              f"  → 끊김 {stop / judged * 100:.0f}%,  카메라 {fps:.2f} fps")
        summarize(f"{n}프레임마다", recs)
    write_csv(csv_path(a, "frame-cmd"), [r.row(a.robot) for r in all_recs])
    return 0


# ---- E2E: 공 검출(perception) → 판단 → 명령 → 로봇 ack -------------------------------
# perception(services/perception/src/ball_bench.py --mqtt-host) 이 프레임마다
#   {prefix}/{robot}/detections        ObjectDetection v1 (공 1개당 1개, 공이 있을 때만)
#   dogistics/v1/metrics/pipeline-timing  PipelineTiming v1 (receive / perception_completed 만 채움)
# 을 보낸다. 같은 PC 에서 돌리면 두 프로그램 시계가 같아 단계별 시간을 바로 뺄 수 있다.
FOLLOW_FIELDS = [
    "frame_id", "command_id", "decision", "value", "reason", "ball_conf", "ball_cx", "ball_bottom", "ball_w",
    "receive_ts", "perception_ts", "coord_rx_ts", "decision_ts", "sent_ts", "ack_ts",
    "perception_ms", "transit_ms", "decision_ms", "send_ms", "ack_rtt_ms", "receive_to_ack_ms",
    "final_status", "error", "skipped_stale",
]


def parse_iso(s: str | None) -> datetime | None:
    if not s:
        return None
    return datetime.fromisoformat(s.replace("Z", "+00:00"))


def ms_between(a: datetime | None, b: datetime | None) -> float | None:
    return None if a is None or b is None else (b - a).total_seconds() * 1000


def area_px(d: dict) -> float:
    bb = d.get("bounding_box") or {}
    return bb.get("width_px", 0) * bb.get("height_px", 0)


def decide_follow(det: dict | None, a) -> tuple[str, float | None, str]:
    """검출 1개(가장 확실한 공)로 다음 명령을 정한다. 반환 (action, value, 이유).
    명령 크기는 walk_ms 동안 움직일 만큼으로 고정 (frame-cmd 결과: 명령 간격 + 지연 < 명령 길이 이면 안 끊김)."""
    if det is None:
        return "stop", None, "no_ball"
    bb, img = det["bounding_box"], det.get("image_size") or {"width_px": 320, "height_px": 240}
    W, H = img["width_px"], img["height_px"]
    off = (bb["x_px"] + bb["width_px"] / 2 - W / 2) / (W / 2)      # -1 왼쪽 끝 ~ +1 오른쪽 끝
    off -= getattr(a, "aim_off", 0.0)          # 차기: 공을 화면 가운데가 아니라 차는 발 앞에 맞춤
    bottom = (bb["y_px"] + bb["height_px"]) / H
    tol = a.center_tol
    if getattr(a, "final_tol", 0) and bottom >= a.final_zone:
        tol = a.final_tol      # 가까이서는 좌우를 더 정확히 맞춤 (차기: 발 앞에 공이 와야 함, 11-15 실기 2번 빗나감)
    if abs(off) > tol:
        deg = a.rate * a.walk_ms / 1000
        if getattr(a, "turn_gain", 0):
            # 비례 회전: 공까지 각도(off × 화면 반폭 각도)의 일부만 돌아 좌우로 왔다갔다 하지 않게 (11-15 실기)
            deg = min(deg, max(3.0, abs(off) * a.half_fov * a.turn_gain))
        return ("left" if off < 0 else "right"), round(deg, 1), f"off={off:+.2f}"
    if bottom >= a.near_bottom:
        return "stop", None, "arrived"         # 공이 가운데에서 화면 아래에 닿음 = 코 앞 (더 가까우면 화면에서 잘림)
    return "forward", round(a.speed * a.walk_ms / 1000, 1), f"off={off:+.2f}"


def cmd_follow(a) -> int:
    """perception 검출을 받아 공 쪽으로 걷는다 (공을 화면 가운데에 두고 다가감). 단계별 시각을 기록해 E2E 지연을 잰다."""
    import queue
    t_det = f"{a.prefix}/{a.robot}/detections"
    dets: dict[str, list[dict]] = {}
    dets_lock = threading.Lock()
    frames: "queue.Queue[tuple[dict, datetime]]" = queue.Queue()
    stats = {"frames": 0, "stale": 0}

    def on_det(client, userdata, msg):
        try:
            d = json.loads(msg.payload)
        except ValueError:
            return
        with dets_lock:
            dets.setdefault(d.get("frame_id", ""), []).append(d)

    def on_timing(client, userdata, msg):
        rx = datetime.now(timezone.utc)
        try:
            t = json.loads(msg.payload)
        except ValueError:
            return
        # 우리 로봇의 perception 단계 기록만 (판단까지 채워진 건 다른 coordinator 것)
        if t.get("robot_id") != a.robot or t.get("decision_completed_timestamp"):
            return
        frames.put((t, rx))

    rows: list[dict] = []
    recs: list[tuple[Record, dict]] = []
    jsonl: list[dict] = []
    session = f"follow-{datetime.now():%H%M%S}"
    with Session(a) as s:
        s.client.message_callback_add(t_det, on_det)
        s.client.message_callback_add(a.timing_topic, on_timing)
        s.client.subscribe([(t_det, 1), (a.timing_topic, 0)])
        print(f"검출 대기: {t_det} , {a.timing_topic}")
        print(f"{a.every}프레임마다 판단, 명령 하나 {a.walk_ms} ms 분량. 최대 {a.seconds}s, Ctrl+C 로 정지")
        if a.head_down:
            # 카메라가 바닥 공을 보도록 머리를 숙인 채 걷는다 (17° 에서 걷기 정상, 11-11 실기)
            hr = s.send("head-down", a.head_down, "follow-posture")
            hr.done.wait(a.done_timeout)
            print(f"머리 숙임 {a.head_down}° → {hr.final_status or '응답 없음'}")
            time.sleep(0.5)
            while not frames.empty():       # 숙이기 전 장면은 버림
                frames.get_nowait()
        t_end = time.perf_counter() + a.seconds
        k, lost, last_action, kicks = 0, 0, None, 0
        searched, last_side, last_best = 0.0, "left", None
        try:
            while time.perf_counter() < t_end:
                try:
                    t, rx = frames.get(timeout=a.frame_timeout)
                except queue.Empty:
                    print(f"\n{a.frame_timeout}s 동안 프레임 없음 (perception 실행 중인지 확인) → 정지")
                    break
                # 판단이 밀렸으면 최신 프레임만 쓴다
                while not frames.empty():
                    t, rx = frames.get_nowait()
                    stats["stale"] += 1
                stats["frames"] += 1
                k += 1
                if (k - 1) % a.every:
                    continue
                fid = t["frame_id"]
                with dets_lock:
                    cand = dets.pop(fid, [])
                    for old in [f for f in dets if f < fid]:   # 지난 프레임 검출 정리 (frame_id 는 0 채운 번호)
                        dets.pop(old, None)
                cand = [d for d in cand if area_px(d) >= a.min_area]
                if a.pick == "largest":     # 색 검출: confidence 는 원형도라 잘린 공이 낮음 → 가장 큰 덩어리
                    best = max(cand, key=area_px) if cand else None
                else:
                    best = max(cand, key=lambda d: d.get("confidence", 0)) if cand else None
                action, value, reason = decide_follow(best, a)
                lost = lost + 1 if best is None else 0
                if best is not None:
                    bb = best["bounding_box"]
                    last_side = "left" if bb["x_px"] + bb["width_px"] / 2 < 160 else "right"
                    last_best = best
                elif (a.kick != "none" and a.near_w and last_best is not None and lost > a.miss_ok
                        and last_best["bounding_box"]["width_px"] / 320 >= a.near_w):
                    # 가까이 있던 공이 사라짐 = 카메라 아래로 들어감 (11-15: 이때 한 바퀴 돌며 찾아버림)
                    # → 마지막으로 본 공 크기로 거리를 잡고 걸은 뒤 차기
                    best, action, value, reason = last_best, "stop", None, "arrived"
                    lost, last_best = 0, None
                if a.search_deg and best is None and lost >= a.search_after:
                    # 공을 놓치면 (차기 뒤 멀리 감 등) 마지막으로 본 쪽으로 조금씩 돌며 찾기, 한 바퀴 돌면 포기
                    if searched >= 360:
                        print("\n한 바퀴 돌아도 공이 없음 → 정지")
                        break
                    sr = s.send(last_side, a.search_deg, "follow-search")
                    sr.done.wait(a.done_timeout)
                    searched += a.search_deg
                    print(f"\n공 찾는 중: {last_side} {a.search_deg}° (누적 {searched:.0f}°)")
                    time.sleep(0.3)
                    while not frames.empty():
                        frames.get_nowait()
                    k, lost, last_action = 0, 0, None
                    t_end = max(t_end, time.perf_counter() + 5)
                    continue
                if lost >= a.lost_stop:
                    print(f"\n공이 {lost}번 연속 안 보임 → 정지")
                    break
                if reason == "no_ball" and (lost < a.miss_ok + 1 or last_action == "stop"):
                    continue    # 한두 번 놓친 건 앞 명령을 계속 (P0-1 검출률 약 90%), 이미 멈췄으면 stop 반복 안 함
                kicking = reason == "arrived" and a.kick != "none"
                decided = datetime.now(timezone.utc)
                if kicking:
                    action, reason = a.kick, "arrived_kick"     # ③ 차기 → 다시 다가가기 → 차기
                    if a.focal_px and best:
                        # 공이 화면 아래 끝에 닿은 뒤로는 안 보임 → 보이는 공 너비로 거리 추정, 그만큼 걸은 뒤 차기
                        w = best["bounding_box"]["width_px"]
                        dist = a.focal_px * a.ball_cm / max(w, 1)
                        fwd = round(dist - a.kick_gap_cm, 1)
                        print(f"\n공 너비 {w:.0f}px → 약 {dist:.0f} cm, 앞으로 {max(fwd, 0)} cm 걸은 뒤 차기")
                        if fwd >= 2:
                            fr = s.send("forward", fwd, "follow-blind")
                            fr.note = f"blind {dist:.0f}cm"
                            fr.done.wait(a.done_timeout)
                r = s.send(action, value, "follow")
                r.note = reason
                last_action = action
                row = {"frame_id": fid, "command_id": r.command_id, "decision": action,
                       "value": "" if value is None else value, "reason": reason,
                       "ball_conf": "", "ball_cx": "", "ball_bottom": "", "ball_w": "",
                       "skipped_stale": stats["stale"]}
                if best:
                    bb, img = best["bounding_box"], best.get("image_size") or {"width_px": 320, "height_px": 240}
                    row.update(ball_conf=round(best["confidence"], 3),
                               ball_cx=round((bb["x_px"] + bb["width_px"] / 2) / img["width_px"], 3),
                               ball_bottom=round((bb["y_px"] + bb["height_px"]) / img["height_px"], 3),
                               ball_w=round(bb["width_px"] / img["width_px"], 3))
                recs.append((r, {"t": t, "rx": rx, "decided": decided, "row": row}))
                print(f"\r{fid} {reason:>10} → {action} {'' if value is None else value}   ", end="")
                if a.turn_wait and action in ("left", "right"):
                    # 회전은 끝까지 기다린 뒤 다시 본다: 계속 덮어쓰면 돌기 시작도 전에 취소돼 좌우로 흔들림 (11-15 실기)
                    r.done.wait(a.done_timeout)
                    time.sleep(0.2)
                    while not frames.empty():
                        frames.get_nowait()
                    k = 0
                    continue
                if kicking:
                    # 차기는 끝날 때까지 기다린다 (약 2.5 s). 그동안 쌓인 프레임은 차기 전 장면이라 버림
                    r.done.wait(a.done_timeout)
                    kicks += 1
                    print(f"\n차기 {kicks}/{a.kicks}: {r.final_status or '응답 없음'}"
                          + (f" [{r.error_code}] {r.error_message}" if r.error_code else ""))
                    with dets_lock:
                        dets.clear()
                    while not frames.empty():
                        frames.get_nowait()
                    k, lost, last_action = 0, 0, None
                    searched = 0.0      # 찾기 한도(한 바퀴)는 차기마다 새로 (공을 잠깐 봤다 놓쳐도 리셋 안 함: 11-15 계속 돎)
                    if r.final_status != "completed" or kicks >= a.kicks:
                        break
                    if a.head_down:     # 차기 동작이 자세를 기본으로 되돌리므로 다시 숙임
                        s.send("head-down", a.head_down, "follow-posture").done.wait(a.done_timeout)
                        time.sleep(0.5)
                        while not frames.empty():
                            frames.get_nowait()
                    t_end = max(t_end, time.perf_counter() + a.seconds_per_kick)
                    continue
                if reason == "arrived" and a.stop_on_arrive:
                    print("\n공 앞에 도착 → 종료")
                    break
        except KeyboardInterrupt:
            print("\nCtrl+C → 정지")
        s.send("stop", None, "follow-stop").done.wait(a.done_timeout)
        if a.head_down:
            s.send("head-down", 0.0, "follow-posture").done.wait(a.done_timeout)
        deadline = time.perf_counter() + a.done_timeout
        for r, _ in recs:
            r.done.wait(max(0.0, deadline - time.perf_counter()))

    for r, x in recs:
        t, row = x["t"], x["row"]
        recv, perc = parse_iso(t.get("receive_timestamp")), parse_iso(t.get("perception_completed_timestamp"))
        sent = r.sent_wall
        ack = None if r.ack_perf is None else r.sent_wall + timedelta(seconds=r.ack_perf - r.sent_perf)
        row.update(
            receive_ts=t.get("receive_timestamp") or "", perception_ts=t.get("perception_completed_timestamp") or "",
            coord_rx_ts=utc_iso(x["rx"]), decision_ts=utc_iso(x["decided"]), sent_ts=utc_iso(sent),
            ack_ts="" if ack is None else utc_iso(ack), final_status=r.final_status,
            error=f"{r.error_code} {r.error_message}".strip())
        for key, (p, q) in {"perception_ms": (recv, perc), "transit_ms": (perc, x["rx"]),
                            "decision_ms": (x["rx"], x["decided"]), "send_ms": (x["decided"], sent),
                            "ack_rtt_ms": (sent, ack), "receive_to_ack_ms": (recv, ack)}.items():
            v = ms_between(p, q)
            row[key] = "" if v is None else round(v, 1)
        rows.append(row)
        jsonl.append({
            "schema_version": "pipeline-timing.v1", "trace_id": t.get("trace_id") or f"{session}-{row['frame_id']}",
            "session_id": session, "robot_id": a.robot, "frame_id": row["frame_id"], "command_id": r.command_id,
            "capture_timestamp": None, "receive_timestamp": t.get("receive_timestamp"),
            "perception_completed_timestamp": t.get("perception_completed_timestamp"),
            "decision_completed_timestamp": utc_iso(x["decided"]), "command_sent_timestamp": utc_iso(sent),
            "robot_response_timestamp": None if ack is None else utc_iso(ack),
            "robot_response_kind": None if ack is None else "ack",
            # 계약: E2E = robot_response - capture. 카메라가 촬영 시각을 주지 않아 null (receive→ack 는 CSV 에 기록)
            "end_to_end_latency_ms": None,
            "stage_quality": {"capture": "unmeasured", "receive": "measured", "perception": "measured",
                              "decision": "measured", "command_sent": "measured",
                              "robot_response": "measured" if ack else "unmeasured"},
            "clock_offset_uncertainty_ms": None,
        })

    print(f"\n프레임 {stats['frames']}장 받음 (밀려서 건너뜀 {stats['stale']}), 명령 {len(rows)}개")
    for key, label in (("perception_ms", "인식 (수신→인식 완료)"), ("transit_ms", "인식 → 판단 프로그램 전달"),
                       ("decision_ms", "판단"), ("ack_rtt_ms", "명령 → 로봇 ack"),
                       ("receive_to_ack_ms", "합계: 영상 수신 → 로봇 ack")):
        xs = [row[key] for row in rows if row[key] != ""]
        if xs:
            print(f"    {label:<26} p50 {pct(xs, 50):7.1f}  p95 {pct(xs, 95):7.1f}  최대 {max(xs):7.1f} ms")
    if a.kick != "none":
        print(f"    차기 {kicks}번 (최대 {a.kicks})")
    moving = [r for r, _ in recs if r.action not in ("stop", "kick-left", "kick-right")][:-1]
    if moving:
        cut = sum(1 for r in moving if r.final_status == "completed")
        print(f"    움직임 끊김: {cut}/{len(moving)} (앞 명령이 끝나 멈춘 뒤 다음 명령이 옴)")
    path = csv_path(a, "follow")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=FOLLOW_FIELDS)
        w.writeheader()
        w.writerows(rows)
    jpath = path.with_suffix(".pipeline-timing.jsonl")
    jpath.write_text("".join(json.dumps(j) + "\n" for j in jsonl), encoding="utf-8")
    print(f"CSV 저장: {path}  ({len(rows)}행), PipelineTiming: {jpath.name}")
    return 0


# ---- 공 다가가기 / 운반 (③, 예시 상황 C) -----------------------------------------
# 좌표: 로봇 기준. dx = 로봇 코(카메라 앞면)에서 앞쪽 [cm], dy = 몸 가운데 선에서 왼쪽 + [cm].
# 회전은 몸 중심 기준으로 가정한다. 코 ~ 몸 중심 약 12 cm (전체 길이 약 237 mm, Member 01 실측의 절반).
NOSE_TO_CENTER_CM = 12.0


def plan_approach(dx: float, dy: float, min_dist: float, stop_offset: float,
                  aim_dy: float = 0.0, min_turn: float = 3.0) -> list[tuple[str, float]]:
    """공이 (dx, dy) 에 있을 때 공 바로 앞(코 앞 stop_offset cm)까지 가는 동작 목록.
    1) 공이 코에서 min_dist 보다 가까우면 먼저 뒤로 (회전할 공간 확보)
    2) 몸 중심 기준으로 공 쪽으로 회전 (aim_dy: 공을 몸 가운데가 아니라 왼쪽 aim_dy cm 에 두고 싶을 때, 예: 왼발 차기)
    3) 공 앞 stop_offset 까지 전진"""
    steps: list[tuple[str, float]] = []
    if dx < min_dist:
        back = min_dist - dx
        steps.append(("backward", round(back, 1)))
        dx = min_dist
    cx = dx + NOSE_TO_CENTER_CM
    r = math.hypot(cx, dy)
    # 회전 후 공이 몸 가운데 선에서 aim_dy 만큼 왼쪽에 오도록
    theta = math.degrees(math.atan2(dy, cx) - math.asin(max(-1.0, min(1.0, aim_dy / r))))
    if abs(theta) >= min_turn:
        steps.append(("left" if theta > 0 else "right", round(abs(theta), 1)))
    along = math.sqrt(max(0.0, r * r - aim_dy * aim_dy))
    fwd = along - NOSE_TO_CENTER_CM - stop_offset
    # 로봇은 한 명령 1 m 넘으면 거절(max_distance_m) → 나눠 보냄 (11-15: 공이 170–200 cm 가서 다가가기가 거절됨)
    while fwd >= 1.0:
        step = min(fwd, 90.0)
        steps.append(("forward", round(step, 1)))
        fwd -= step
    return steps


def run_steps(s: "Session", steps: list[tuple[str, float | None]], mode: str, a) -> tuple[bool, list[Record]]:
    """동작을 하나씩: 앞 동작의 완료(completed) 보고를 받은 뒤 다음 동작 (④ 규칙)."""
    recs: list[Record] = []
    for act, val in steps:
        r = s.send(act, val, mode)
        r.note = f"{act} {'' if val is None else val}".strip()
        recs.append(r)
        r.done.wait(a.done_timeout)
        print(f"    {r.note:<16} -> {r.final_status or '응답 없음'} ({r.ms(r.done_perf) or '-'} ms)"
              + (f" [{r.error_code}] {r.error_message}" if r.error_code else ""))
        if r.final_status != "completed":
            return False, recs
    return True, recs


HANGUL_KEYS = {"ㅛ": "y", "ㅜ": "n", "ㅂ": "q", "ㅎ": "g", "ㅌ": "x"}   # 한글 자판 상태로 친 y/n/q/g/x


def ask(prompt: str) -> str:
    ans = input(prompt).strip()
    if len(ans) == 1 and ans in HANGUL_KEYS:
        ans = HANGUL_KEYS[ans]
    if ans.lower() == "q":
        raise KeyboardInterrupt
    return ans


def ask_xy(prompt: str) -> tuple[float, float] | str:
    """'dx dy' 숫자 두 개, 또는 다른 키워드(g 등) 를 그대로 돌려준다."""
    while True:
        ans = ask(prompt)
        parts = ans.replace(",", " ").split()
        if len(parts) == 2:
            try:
                return float(parts[0]), float(parts[1])
            except ValueError:
                pass
        if len(parts) == 1 and leading_number(parts[0]) is None:
            return parts[0].lower()
        print("    '앞cm 왼cm' 숫자 두 개로 입력 (오른쪽은 음수). 예: 5 -3")


def cmd_approach(a) -> int:
    then = {"none": [], "push": [("forward", a.push_cm)], "kick-left": [("kick-left", None)],
            "kick-right": [("kick-right", None)]}[a.then]
    steps = plan_approach(a.dx, a.dy, a.min_dist, a.stop_offset, a.aim_dy) + then
    print(f"공 위치: 코 앞 {a.dx} cm, 왼쪽 {a.dy} cm  ->  계획: "
          + " -> ".join(f"{k} {'' if v is None else v}".strip() for k, v in steps))
    if a.dry_run or not steps:
        return 0
    t0 = time.perf_counter()
    with Session(a) as s:
        ok, recs = run_steps(s, steps, "approach", a)
    print(f"{'완료' if ok else '중단'}: 동작 {len(recs)}개, 총 {(time.perf_counter() - t0) * 1000:.0f} ms")
    write_csv(csv_path(a, "approach"), [r.row(a.robot) for r in recs])
    return 0 if ok else 1


TRANSPORT_FIELDS = ["pc_time", "robot_id", "method", "trial", "round", "ball_dx_cm", "ball_dy_cm",
                    "back_cm", "turn_deg", "forward_cm", "action", "round_ms", "round_ok",
                    "trial_total_ms", "success", "lost_count", "error_cm", "note"]


def cmd_transport(a) -> int:
    """③ 운반 비교. push: 공을 코 앞에 두고 목표 거리만큼 밀며 전진 (공 위치 확인 없이 한 번에).
    kick: 차기 -> 사람이 공 위치(로봇 B 역할)를 입력 -> 공 앞으로 다가가기 -> 차기 ... 목표선 넘으면 'g'."""
    rows: list[dict] = []
    all_recs: list[Record] = []
    kick = "kick-left" if a.method == "kick" else None
    print(f"[transport] {a.method}, 목표 {a.goal_cm} cm, {a.count}회. 'q' 종료.")
    if a.method == "push":
        print("  매 회차: 로봇 뒷발을 출발선에, 공을 왼쪽 앞발 바로 앞(1~2 cm)에 두고 Enter. 로봇이 목표 거리만큼 걸으며 발로 공을 몰고 갑니다.")
        print("  (공 지름 약 5 cm 는 몸 아래로 지나가서 몸으로는 밀 수 없다 - 2026-11-11 실기)")
    else:
        print("  매 회차: 공을 로봇 왼발 앞에 두고 Enter. 찬 뒤 공 위치를 '앞cm 왼cm' 로 입력 (오른쪽은 음수).")
        print("  공이 목표선을 넘었으면 g, 공을 놓쳐 포기하면 x.")
    with Session(a) as s:
        try:
            for k in range(1, a.count + 1):
                ask(f"\n#{k}: 준비되면 Enter > ")
                t0 = time.perf_counter()
                rnd, ok_all, gave_up = 0, True, False
                if a.method == "push":
                    rnd = 1
                    tr = time.perf_counter()
                    seq = [("forward", a.goal_cm)]
                    if a.posture_mm:
                        # 자세를 낮춘 채로 밀고, 끝나면 기본 자세로
                        seq = [("posture", a.posture_mm)] + seq + [("posture", 0.0)]
                    ok, recs = run_steps(s, seq, "transport", a)
                    all_recs += recs
                    ok_all = ok
                    rows.append({"method": "push", "trial": k, "round": 1, "ball_dx_cm": 0, "ball_dy_cm": 0,
                                 "back_cm": "", "turn_deg": "", "forward_cm": a.goal_cm, "action": "push",
                                 "round_ms": f"{(time.perf_counter() - tr) * 1000:.0f}", "round_ok": int(ok)})
                else:
                    steps: list[tuple[str, float | None]] = [(kick, None)]
                    ball = (0.0, 0.0)
                    while True:
                        rnd += 1
                        tr = time.perf_counter()
                        ok, recs = run_steps(s, steps, "transport", a)
                        all_recs += recs
                        ok_all = ok_all and ok
                        plan = {kk: vv for kk, vv in steps if kk != kick}
                        rows.append({"method": "kick", "trial": k, "round": rnd,
                                     "ball_dx_cm": ball[0], "ball_dy_cm": ball[1],
                                     "back_cm": plan.get("backward", ""),
                                     "turn_deg": plan.get("left", -plan["right"] if "right" in plan else ""),
                                     "forward_cm": plan.get("forward", ""), "action": kick,
                                     "round_ms": f"{(time.perf_counter() - tr) * 1000:.0f}", "round_ok": int(ok)})
                        if not ok or rnd >= a.max_rounds:
                            break
                        ans = ask_xy("    공 위치 = 로봇 코(얼굴 앞면) 기준 '앞으로 cm  왼쪽 cm' 두 숫자 (오른쪽은 -, 예: 15 -3)\n"
                                     "    / 공이 목표선을 넘었으면 g / 포기 x > ")
                        if ans == "g":
                            break
                        if ans == "x" or isinstance(ans, str):
                            gave_up = True
                            break
                        ball = ans
                        steps = plan_approach(ball[0], ball[1], a.min_dist, a.stop_offset, a.aim_dy) + [(kick, None)]
                        print("    계획: " + " -> ".join(f"{kk} {'' if vv is None else vv}".strip() for kk, vv in steps))
                total = (time.perf_counter() - t0) * 1000
                print(f"  #{k} 동작 끝: {total / 1000:.1f} s, 라운드 {rnd}")
                if a.method == "push":
                    # 목표선 없이: 공이 처음 자리에서 앞으로 몇 cm 갔는지 -> 오차 = 목표 거리 - 그 값
                    moved = ask(f"    공이 처음 자리에서 앞으로 몇 cm 갔나요? (로봇은 {a.goal_cm:g} cm 걸음, 모르면 Enter) > ")
                    mv = leading_number(moved)
                    succ = ask("    공이 끝까지 로봇과 같이 갔나요? (y/n) > ").lower()[:1]
                    lost = "0" if succ == "y" else (ask("    공이 몇 번 빠졌나요? (Enter = 1) > ") or "1")
                    err = "" if mv is None else f"{a.goal_cm - mv:g}"
                    note = ask("    메모 (Enter 생략) > ")
                    note = (f"공 이동 {moved} cm; " if moved else "") + note
                else:
                    succ = "" if gave_up else ask("    목표 도착? (y/n) > ").lower()[:1]
                    lost = ask("    공을 놓친 횟수 (엉뚱한 데로 감, 로봇이 공을 지나침 등) > ") or "0"
                    err = ask("    목표선에서 공까지 거리 cm (넘었으면 -, 모르면 Enter) > ")
                    note = ask("    메모 (Enter 생략) > ")
                for row in rows:
                    if row.get("trial") == k and "success" not in row:
                        row.update({"trial_total_ms": f"{total:.0f}",
                                    "success": "n" if gave_up else succ, "lost_count": lost,
                                    "error_cm": err, "note": note})
        except (KeyboardInterrupt, EOFError):
            print("\n  중단")
            s.send("stop", None, "transport-stop").done.wait(2)
    if not rows:
        return 1
    now = utc_iso()
    for row in rows:
        row.setdefault("pc_time", now)
        row["robot_id"] = a.robot
    trials = {}
    for row in rows:
        trials.setdefault(row["trial"], row)
    succ = sum(1 for t in trials.values() if t.get("success") == "y")
    times = [float(t["trial_total_ms"]) for t in trials.values() if t.get("trial_total_ms")]
    errs = [x for x in (leading_number(t.get("error_cm", "")) for t in trials.values()) if x is not None]
    lost = [x for x in (leading_number(t.get("lost_count", "")) for t in trials.values()) if x is not None]
    print(f"\n[transport {a.method}] {len(trials)}회, 성공 {succ}"
          + (f", 평균 시간 {statistics.mean(times) / 1000:.1f} s" if times else "")
          + (f", 놓친 횟수 합 {sum(lost):.0f}" if lost else "")
          + (f", 도착 오차 평균 {statistics.mean(errs):.1f} cm" if errs else ""))
    path = csv_path(a, f"transport-{a.method}")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=TRANSPORT_FIELDS)
        w.writeheader()
        w.writerows(rows)
    print(f"CSV 저장: {path}  ({len(rows)}행, 라운드별)")
    write_csv(path.with_name(path.stem + "-commands.csv"), [r.row(a.robot) for r in all_recs])
    return 0


def leading_number(s: str) -> float | None:
    """'10도', '30도(눈대중)', '9.5cm' 처럼 단위·메모가 붙어 있어도 앞의 숫자를 읽는다."""
    m = re.match(r"\s*([-+]?\d+(?:\.\d+)?)", s or "")
    return float(m.group(1)) if m else None


def cmd_trial(a) -> int:
    """반복 측정: 매 회차 사람이 로봇을 출발 위치에 두고 Enter → 명령 1개 → 완료 후 잰 값을 입력.
    값을 여러 개 주면(--values) 명령값 정상 범위(최소·최대) 확인에도 쓴다."""
    values = a.values if a.values else [resolve_value(a.action, None)]
    if DEFAULT_VALUE[a.action] is None:
        values = [None]
    unit = a.unit or UNITS.get(a.action, "")
    recs: list[Record] = []
    print(f"[trial] {a.action}, 값 {values}, 값마다 {a.count}회. 측정 단위: {unit or '(자유)'}")
    print("  매 회차: 로봇을 출발 위치에 두고 Enter.  완료 후 잰 값 입력 (예: 9.5 / 9.5 옆으로밀림).")
    print("  빈칸 Enter = 값 없음,  q = 종료.  위험하면 로봇 스위치를 끄세요.\n")
    with Session(a) as s:
        try:
            for v in values:
                for k in range(1, a.count + 1):
                    label = f"{a.action} {'' if v is None else v} #{k}"
                    if input(f"{label}: 준비되면 Enter (q 종료) > ").strip().lower() == "q":
                        raise KeyboardInterrupt
                    r = s.send(a.action, v, "trial")
                    r.trial, r.unit = k, unit
                    recs.append(r)
                    r.acked.wait(a.ack_timeout)
                    r.done.wait(a.done_timeout)
                    err = f" [{r.error_code}] {r.error_message}" if r.error_code else ""
                    print(f"    ack {r.ms(r.ack_perf) or '누락'} ms, done {r.ms(r.done_perf) or '누락'} ms, "
                          f"{r.final_status or r.ack_status or '응답 없음'}{err}")
                    ans = input(f"    잰 값 [{unit}] (메모 가능) > ").strip()
                    if ans.lower() == "q":
                        raise KeyboardInterrupt
                    parts = ans.split(maxsplit=1)
                    r.measured = parts[0] if parts else ""
                    r.note = parts[1] if len(parts) > 1 else ""
        except (KeyboardInterrupt, EOFError):
            print("\n  중단")
            s.send("stop", None, "trial-stop").done.wait(2)
    if not recs:
        return 1
    print()
    for v in values:
        rs = [r for r in recs if r.value == v]
        nums = [x for x in (leading_number(r.measured) for r in rs) if x is not None]
        done = [(r.done_perf - r.sent_perf) * 1000 for r in rs if r.done_perf is not None]
        line = f"[{a.action} {'' if v is None else v}] {len(rs)}회"
        if done:
            line += f", done 평균 {statistics.mean(done):.0f} ms"
        if nums:
            sd = statistics.stdev(nums) if len(nums) > 1 else 0.0
            line += (f", 잰 값 평균 {statistics.mean(nums):.2f} {unit} (표준편차 {sd:.2f}, "
                     f"최소 {min(nums)}, 최대 {max(nums)}, n={len(nums)})")
        print(line)
    write_csv(csv_path(a, f"trial-{a.action}"), [r.row(a.robot) for r in recs])
    return 0


def cmd_start_latency(a) -> int:
    """④-3 명령을 받고 로봇이 실제로 움직이기 시작하는 시간.
    로봇이 자이로로 움직임 시작을 감지하면 executing 을 보낸다 (mqtt_robot.py motion_gyro_dps).
    PC 시계만 쓴다: 보냄 → accepted 수신 (왕복), 보냄 → executing 수신, accepted → executing (≈ 로봇 안 움직임 시작 지연)."""
    plan = []
    for i in range(a.count):
        plan.append(("forward", a.cm))
        plan.append(("left" if i % 2 == 0 else "right", a.deg))
    recs: list[Record] = []
    with Session(a) as s:
        for act, val in plan:
            r = s.send(act, val, "start-latency")
            recs.append(r)
            r.done.wait(a.done_timeout)
            print(f"  {act:<7} {val:>5}  ack {r.ms(r.ack_perf) or '-':>7}  executing {r.ms(r.exec_perf) or '없음':>7} ms"
                  f"  {r.final_status or '응답 없음'}")
            time.sleep(a.gap)
    rows = []
    for r in recs:
        row = r.row(a.robot)
        row["note"] = "" if r.exec_perf is None else f"exec_ms={(r.exec_perf - r.sent_perf) * 1000:.1f}"
        rows.append(row)
    for act in ("forward", "turn"):
        rs = [r for r in recs if (r.action == "forward") == (act == "forward")]
        ex = [(r.exec_perf - r.sent_perf) * 1000 for r in rs if r.exec_perf]
        ae = [(r.exec_perf - r.ack_perf) * 1000 for r in rs if r.exec_perf and r.ack_perf]
        print(f"[{act}] {len(rs)}회, executing 받음 {len(ex)}")
        if ex:
            print(f"    보냄 → 움직이기 시작 보고: p50 {pct(ex, 50):.0f}, p95 {pct(ex, 95):.0f}, 최대 {max(ex):.0f} ms")
            print(f"    accepted → 움직이기 시작 (로봇 안 지연 근사): p50 {pct(ae, 50):.0f}, p95 {pct(ae, 95):.0f} ms")
    write_csv(csv_path(a, "start-latency"), rows)
    return 0


def cmd_estop(a) -> int:
    a.no_heartbeat = True
    with Session(a) as s:
        s.estop()
    print(f"발행: {s.t_estop}")
    return 0


# ---- CLI -------------------------------------------------------------------------
def build_parser() -> argparse.ArgumentParser:
    common = argparse.ArgumentParser(add_help=False)
    g = common.add_argument_group("공통 옵션")
    g.add_argument("--host", default="127.0.0.1", help="MQTT 브로커 주소 (기본 127.0.0.1)")
    g.add_argument("--port", type=int, default=1883)
    g.add_argument("--robot", default="mechdog-01", help="로봇 ID (기본 mechdog-01)")
    g.add_argument("--prefix", default="dogistics/v1/robots", help="토픽 prefix")
    g.add_argument("--qos", type=int, choices=(0, 1, 2), default=1, help="명령 QoS (기본 1)")
    g.add_argument("--ttl-ms", type=int, default=1000, help="RobotCommand.ttl_ms (로봇은 아직 검사 안 함)")
    g.add_argument("--ack-timeout", type=float, default=2.0, help="ack 대기 [s]")
    g.add_argument("--done-timeout", type=float, default=15.0, help="done 대기 [s]")
    g.add_argument("--out", help="CSV 경로 (기본 data/control_timing/<날짜>/...)")
    g.add_argument("--no-heartbeat", action="store_true", help="하트비트를 보내지 않음 (정지 시험용)")
    g.add_argument("--pitch", type=float, default=0.0, help="posture 명령의 앞뒤 기울기 [deg] (부호 미확인)")

    # 공통 옵션은 서브커맨드 뒤에 쓴다 (상위 파서에도 붙이면 서브파서 기본값이 덮어씀)
    ap = argparse.ArgumentParser(prog="control_timing", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="sub", required=True)

    p = sub.add_parser("send", parents=[common], help="명령 하나 보내기")
    p.add_argument("action", choices=ACTIONS)
    p.add_argument("value", nargs="?", type=float, help="forward/backward: cm (기본 10), left/right: deg (기본 30)")
    p.set_defaults(fn=cmd_send)

    p = sub.add_parser("ping", parents=[common], help="N번 보내고 ack 왕복 시간 측정")
    p.add_argument("-n", "--count", type=int, default=20)
    p.add_argument("--action", choices=ACTIONS, default="stop", help="보낼 명령 (기본 stop: 로봇이 안 움직임)")
    p.add_argument("--value", type=float)
    p.add_argument("--gap", type=float, default=0.2, help="응답 후 다음 전송까지 쉬는 시간 [s]")
    p.add_argument("--no-wait-done", action="store_true",
                   help="done 을 기다리지 않고 ack 만 받으면 다음 전송 (기본: done 까지 기다림)")
    p.set_defaults(fn=cmd_ping)

    p = sub.add_parser("interval", parents=[common], help="정해진 간격으로 연속 전송")
    p.add_argument("--intervals", type=float, nargs="+", default=[0.5, 1.0, 2.0])
    p.add_argument("-n", "--count", type=int, default=10, help="간격마다 보낼 횟수")
    p.add_argument("--action", choices=ACTIONS, default="stop")
    p.add_argument("--value", type=float)
    p.add_argument("--pause", type=float, default=1.0, help="간격 사이 쉬는 시간 [s]")
    p.set_defaults(fn=cmd_interval)

    p = sub.add_parser("estop", parents=[common], help="all/emergency-stop 발행")
    p.set_defaults(fn=cmd_estop)

    p = sub.add_parser("trial", parents=[common],
                       help="반복 측정: 매 회차 Enter → 명령 → 잰 값 입력 (동작별 이동량·편차, 명령값 범위)")
    p.add_argument("action", choices=ACTIONS)
    p.add_argument("--values", type=float, nargs="+",
                   help="명령값 목록 (forward/backward cm, left/right deg). 생략하면 기본값 1개")
    p.add_argument("-n", "--count", type=int, default=5, help="값마다 반복 횟수")
    p.add_argument("--unit", help="잰 값 단위 (기본: forward/backward cm, left/right deg)")
    p.set_defaults(fn=cmd_trial)

    approach_opts = argparse.ArgumentParser(add_help=False)
    g2 = approach_opts.add_argument_group("공 다가가기 옵션")
    g2.add_argument("--min-dist", type=float, default=8.0,
                    help="공이 코에서 이보다 가까우면 먼저 뒤로 [cm] (회전 공간 확보)")
    g2.add_argument("--stop-offset", type=float, default=2.0, help="다가간 뒤 코와 공 사이 간격 [cm]")
    g2.add_argument("--aim-dy", type=float, default=0.0,
                    help="공을 몸 가운데 선에서 왼쪽 몇 cm 에 두고 멈출지 (왼발 차기면 3 정도)")

    p = sub.add_parser("approach", parents=[common, approach_opts],
                       help="공 위치(로봇 B 역할)를 받아 뒤로/회전/전진/밀기·차기 연속 동작 (예시 상황 C)")
    p.add_argument("--dx", type=float, required=True, help="공: 로봇 코에서 앞쪽 [cm] (음수 = 코보다 뒤)")
    p.add_argument("--dy", type=float, required=True, help="공: 몸 가운데 선에서 왼쪽 + [cm]")
    p.add_argument("--then", choices=("none", "push", "kick-left", "kick-right"), default="none")
    p.add_argument("--push-cm", type=float, default=20.0, help="--then push 일 때 밀며 전진할 거리")
    p.add_argument("--dry-run", action="store_true", help="계획만 출력 (로봇에 안 보냄)")
    p.set_defaults(fn=cmd_approach)

    p = sub.add_parser("transport", parents=[common, approach_opts],
                       help="③ 공 운반 비교: push(밀며 전진) / kick(차기 + 다가가기 반복)")
    p.add_argument("method", choices=("push", "kick"))
    p.add_argument("--goal-cm", type=float, default=50.0, help="출발 위치에서 목표선까지 [cm]")
    p.add_argument("-n", "--count", type=int, default=5)
    p.add_argument("--max-rounds", type=int, default=8, help="kick: 회차당 최대 차기 횟수")
    p.add_argument("--posture-mm", type=float, default=0.0,
                   help="push: 이만큼 몸을 낮춘 자세로 밀기 (예: -15). posture_sweep.py 결과로 정한다")
    p.set_defaults(fn=cmd_transport)

    p = sub.add_parser("frame-cmd", parents=[common],
                       help="카메라 N프레임마다 명령 1개 → 동작 끊김 비율 측정")
    p.add_argument("--every", type=int, nargs="+", default=[1, 2, 4, 8, 16], help="N 목록 (프레임)")
    p.add_argument("--action", choices=("forward", "backward", "left", "right"), default="left",
                   help="기본 left: 제자리 회전이라 공간이 덜 필요")
    p.add_argument("--walk-ms", type=int, default=500, help="명령 하나가 움직이게 하는 시간 [ms]")
    p.add_argument("--rate", type=float, default=11.0, help="회전 속도 [deg/s] (로봇 설정과 같게)")
    p.add_argument("--speed", type=float, default=9.1, help="전진 속도 [cm/s] (로봇 설정과 같게)")
    p.add_argument("--seconds", type=float, default=8.0, help="N 마다 시험 시간 [s]")
    p.add_argument("--pause", type=float, default=1.5, help="N 사이 쉬는 시간 [s]")
    p.add_argument("--url", default="http://192.168.5.1:81/stream")
    p.add_argument("--timeout", type=float, default=5.0, help="스트림 수신 타임아웃 [s]")
    p.set_defaults(fn=cmd_frame_cmd)

    p = sub.add_parser("follow", parents=[common],
                       help="E2E: perception 공 검출을 받아 공 쪽으로 걷고, 수신→인식→판단→명령→ack 시간 기록")
    p.add_argument("--every", type=int, default=2, help="N 프레임마다 판단 (기본 2, frame-cmd 결과)")
    p.add_argument("--walk-ms", type=int, default=500, help="명령 하나가 움직이게 하는 시간 [ms]")
    p.add_argument("--rate", type=float, default=11.0, help="회전 속도 [deg/s] (로봇 설정과 같게)")
    p.add_argument("--speed", type=float, default=9.1, help="전진 속도 [cm/s] (로봇 설정과 같게)")
    p.add_argument("--center-tol", type=float, default=0.25,
                   help="공 중심이 화면 가운데에서 이 비율(반폭 기준)보다 벗어나면 회전")
    p.add_argument("--near-bottom", type=float, default=0.92,
                   help="공 아래 끝이 화면 높이의 이 비율에 닿으면 도착 (P0-1: 약 15 cm 보다 가까우면 잘림)")
    p.add_argument("--keep-going", dest="stop_on_arrive", action="store_false", help="도착해도 끝내지 않음")
    p.add_argument("--miss-ok", type=int, default=1,
                   help="공을 이 횟수까지 연속으로 놓쳐도 멈추지 않고 앞 명령을 계속 (그 다음엔 stop)")
    p.add_argument("--lost-stop", type=int, default=10, help="판단 N번 연속 공이 없으면 종료")
    p.add_argument("--seconds", type=float, default=30.0, help="최대 실행 시간 [s]")
    p.add_argument("--frame-timeout", type=float, default=3.0, help="이 시간 동안 프레임 기록이 없으면 종료 [s]")
    p.add_argument("--timing-topic", default="dogistics/v1/metrics/pipeline-timing")
    p.add_argument("--focal-px", type=float, default=0.0,
                   help="--kick: 0 이 아니면, 도착(공이 화면 아래 끝) 때 공 너비로 거리를 추정해 그만큼 걸은 뒤 참. "
                        "카메라 초점거리 [px] (어림값 약 500: 7 cm 공이 약 50 cm 에서 64–74 px, 11-13·11-15 사진)")
    p.add_argument("--ball-cm", type=float, default=7.0, help="공 지름 [cm]")
    p.add_argument("--kick-gap-cm", type=float, default=8.0, help="걸은 뒤 카메라와 공 사이에 남길 거리 [cm]")
    p.add_argument("--near-w", type=float, default=0.4,
                   help="--kick: 이 너비(화면 대비) 이상이던 공이 사라지면 카메라 아래로 들어간 것으로 보고 걸은 뒤 참")
    p.add_argument("--turn-wait", action="store_true",
                   help="회전 명령은 끝날 때까지 기다린 뒤 다음 판단 (좌우 흔들림 방지)")
    p.add_argument("--search-deg", type=float, default=0.0,
                   help="0 이 아니면, 공을 놓쳤을 때 마지막으로 본 쪽으로 이 각도씩 돌며 찾음 (한 바퀴까지)")
    p.add_argument("--search-after", type=int, default=4, help="--search-deg: 판단 N번 연속 공이 없으면 찾기 시작")
    p.add_argument("--final-tol", type=float, default=0.0,
                   help="0 이 아니면, 공 아래쪽이 --final-zone 이상일 때 쓰는 좌우 허용 범위 (예: 0.1)")
    p.add_argument("--final-zone", type=float, default=0.75, help="--final-tol 을 쓰기 시작하는 공 아래쪽 위치 (0~1)")
    p.add_argument("--turn-gain", type=float, default=0.0,
                   help="0 이 아니면 비례 회전: |off| × --half-fov × 이 값 [deg] (3° ~ 명령 하나 최대). 0 = 고정 각도")
    p.add_argument("--half-fov", type=float, default=17.7, help="카메라 화면 반폭 각도 [deg] (초점 약 500 px 기준)")
    p.add_argument("--pick", choices=("conf", "largest"), default="conf",
                   help="검출이 여럿일 때 고르는 기준: conf(YOLO) / largest(색 검출, 화면 끝에 잘린 공도 잡힘)")
    p.add_argument("--min-area", type=float, default=0.0, help="이보다 작은 검출 무시 [px²] (색 검출 잡음 거르기)")
    p.add_argument("--head-down", type=float, default=0.0,
                   help="시작할 때 머리를 숙일 각도 [deg] (카메라로 바닥 공 보기, 최대 17), 끝나면 기본 자세")
    p.add_argument("--kick", choices=("none", "kick-left", "kick-right"), default="none",
                   help="③ 공 앞에 도착하면 차고 다시 따라감 (기본 none = 도착하면 멈춤)")
    p.add_argument("--kicks", type=int, default=3, help="--kick: 최대 차기 횟수")
    p.add_argument("--seconds-per-kick", type=float, default=20.0,
                   help="--kick: 차기 뒤 다시 공까지 가는 데 주는 시간 [s] (--seconds 를 늘려 줌)")
    p.add_argument("--aim-off", type=float, default=0.0,
                   help="공을 맞출 화면 가로 위치 (-1 왼쪽 ~ +1 오른쪽, 기본 0 가운데). "
                        "kick-left 는 왼발 앞이라 음수 (값 미측정)")
    p.set_defaults(fn=cmd_follow)

    p = sub.add_parser("start-latency", parents=[common],
                       help="④-3 명령 → 로봇이 실제로 움직이기 시작하는 시간 (자이로 감지, executing)")
    p.add_argument("-n", "--count", type=int, default=10, help="전진·회전 각 N번 (회전은 좌우 번갈아)")
    p.add_argument("--cm", type=float, default=5.0)
    p.add_argument("--deg", type=float, default=15.0)
    p.add_argument("--gap", type=float, default=0.8, help="완료 뒤 다음 명령까지 [s] (멈춘 상태에서 시작)")
    p.set_defaults(fn=cmd_start_latency)

    p = sub.add_parser("camera-fps", help="로봇 카메라 MJPEG 수신 FPS 측정 (MQTT 불필요)")
    p.add_argument("--url", default="http://192.168.5.1:81/stream",
                   help="MJPEG 주소 (기본: 카메라 AP 192.168.5.1:81/stream, Member 03 확인값)")
    p.add_argument("--seconds", type=float, default=30.0)
    p.add_argument("--timeout", type=float, default=5.0, help="수신 타임아웃 [s]")
    p.add_argument("--out", help="CSV 경로")
    p.set_defaults(fn=cmd_camera_fps)
    return ap


def main(argv=None) -> int:
    # 한국어 Windows 콘솔(cp949)에 없는 문자가 있어도 멈추지 않게
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(errors="replace")
        except AttributeError:
            pass
    a = build_parser().parse_args(argv)
    return a.fn(a)


if __name__ == "__main__":
    raise SystemExit(main())

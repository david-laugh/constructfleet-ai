"""시험 동작 — 음성으로 로봇 1대에 정해 둔 동작 순서를 시키고, 멈췄다가 이어서 하기.

공정 엔진(Part D)이 생기기 전에 "음성 → 로봇 → 움직임" 이 끝까지 되는지 확인하려는 임시 기능이다.
로봇 쪽은 Member 03 의 `firmware/mechdog/control_timing/mqtt_robot.py` (RobotCommand v1) 를 그대로 쓴다.

    보냄  <prefix>/<robot_id>/command        robot-command.v1  (move, turn, set_posture, run_preset_action, stop)
    보냄  <prefix>/all/heartbeat              0.5 s 마다 (로봇은 2 s 동안 못 받으면 스스로 멈춘다)
    받음  <prefix>/<robot_id>/command/result  command-result.v1 (accepted → completed / failed / rejected / ...)

순서는 scenario.json 의 steps 로 정한다. 단계 종류:
    posture  {"height_mm": -15}            몸 높이 (0 = 기본 자세). 걷는 동안 유지된다 (Member 03 11-11 실측)
    move     {"distance_m": 0.4, "crouched": true}   + 앞 / − 뒤. crouched 면 낮춘 자세 속도 비율로 요청 거리를 늘린다
    turn     {"deg": 180}                  + 왼쪽 / − 오른쪽. 90° 씩 나눠 보낸다 (로봇 한 번 최대 10 s)
    wait     {"s": 4}                      제자리에서 기다리기 (재료 받기 등)
    action   {"preset": "stand_two_legs"}  내장 동작. 로봇 ct_config.json 의 presets 에 있어야 한다

멈춤 → 지금 단계에서 로봇에 stop. 다시 시작 → 그 단계를 남은 만큼만 다시 보낸다
(move·turn·wait 는 지난 시간으로 남은 양을 어림, posture·action 은 처음부터 다시).
"""
from __future__ import annotations

import asyncio
import json
import math
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable

KINDS = ("posture", "move", "turn", "wait", "action")
DONE = {"completed"}
BAD = {"failed", "rejected", "cancelled", "superseded"}


def now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


@dataclass
class Settings:
    robot_id: str = "mechdog-01"
    topic_prefix: str = "dogistics/v1/robots"
    speed_forward_cm_s: float = 9.1      # 로봇 mqtt_robot 기본값과 같게 (거리 → 시간 어림용)
    speed_backward_cm_s: float = 6.8
    rate_turn_deg_s: float = 10.5
    crawl_speed_ratio: float = 0.73      # 15 mm 낮춤 걷기 / 기본 걷기 (Member 03 11-11: 2 s 에 12.3 cm vs 15.4–18.3 cm)
    max_move_m: float = 0.8              # 한 번에 보내는 최대 거리 (로봇 한계 1.0 m, 10 s)
    max_turn_deg: float = 90.0
    action_timeout_s: float = 8.0
    heartbeat_s: float = 0.5


@dataclass
class Clearance:
    """호퍼 통과 높이 규칙: **기어갈 때 로봇 최고점 < 막대 끝 < 일어섰을 때 버켓 바닥**.
    (기어가며 막대 밑을 지나고, 일어서면 버켓이 막대를 밀어 올려 호퍼가 열린다.)"""
    stand_top_cm: float = 14.8      # 네 발로 섰을 때 최고점 = 세운 카메라 꼭대기 (실측 11-24)
    stand_bucket_cm: float = 11.5   # 네 발로 섰을 때 버켓 바닥 (실측 11-20)
    bounce_cm: float = 0.0          # 기어갈 때 위로 들썩이는 양 (crawl_sweep 로 실측해 채운다)
    margin_cm: float = 0.5          # 막대와 최고점 사이 여유
    push_cm: float = 0.5            # 일어설 때 막대를 밀어 올려야 하는 최소량 (공이 들리는 높이, 미측정)


def clearance(c: Clearance, crawl_mm: float, stand_mm: float = 0.0) -> dict:
    """crawl_mm 로 기어가 막대 밑에 서고, stand_mm 로 일어서 막대를 밀 때 규칙을 지키는지.
    자세를 바꾼 만큼 몸 전체(카메라·버켓)가 같이 오르내린다고 가정 (추정).
    기어갈 때는 카메라와 버켓이 **둘 다** 막대 밑을 지나므로 둘 중 높은 쪽이 최고점이다.
    → 버켓을 카메라보다 높이 올려도 여유는 늘지 않는다. 여유 = 자세 차이(stand_mm − crawl_mm) − 여유 − 밀기 − 들썩임."""
    top = max(c.stand_top_cm, c.stand_bucket_cm) + crawl_mm / 10.0 + c.bounce_cm
    bar_min, bar_max = top + c.margin_cm, c.stand_bucket_cm + stand_mm / 10.0 - c.push_cm
    short = bar_min - bar_max
    room = (stand_mm - crawl_mm) / 10.0 - c.margin_cm - c.push_cm      # 버켓이 최고점일 때 허용 들썩임
    return {"crawl_mm": crawl_mm, "stand_mm": stand_mm, "crawl_top_cm": round(top, 1), "bar_min_cm": round(bar_min, 1),
            "bar_max_cm": round(bar_max, 1), "ok": short <= 0, "raise_bucket_cm": round(max(short, 0.0), 1),
            "bounce_allowed_cm": round(room, 1)}


def clearance_text(r: dict) -> str:
    if r["ok"]:
        return (f"호퍼 높이 규칙 OK — 기어갈 때({r['crawl_mm']} mm) 최고점 {r['crawl_top_cm']} cm, "
                f"막대 끝을 {r['bar_min_cm']}–{r['bar_max_cm']} cm 에 두면 된다 (일어서기 {r['stand_mm']:+.0f} mm)")
    return (f"호퍼 높이 규칙 위반 — 기어갈 때({r['crawl_mm']} mm) 최고점 {r['crawl_top_cm']} cm, "
            f"일어섰을 때({r['stand_mm']:+.0f} mm) 버켓 바닥으로 밀 수 있는 막대 끝은 {r['bar_max_cm']} cm 까지 "
            f"→ 버켓 바닥을 {r['raise_bucket_cm']} cm 더 올려야 한다 (들썩임 허용 최대 {r['bounce_allowed_cm']} cm)")


def load_clearance(path: Path) -> tuple[Clearance, float | None, float]:
    """scenario.json 의 "robot" 칸 → (규격, 가장 덜 낮춘 기어가기 자세 mm, 호퍼 밑에서 일어서는 자세 mm)."""
    raw = json.loads(path.read_text(encoding="utf-8"))
    c = Clearance(**{k: v for k, v in raw.get("robot", {}).items() if k in Clearance.__dataclass_fields__})
    crawl, h = [], 0
    for x in raw.get("steps", []):
        if x.get("do") == "posture":
            h = x["height_mm"]
        elif x.get("do") == "move" and x.get("crouched"):
            crawl.append(h)
    return c, (max(crawl) if crawl else None), raw.get("robot", {}).get("hopper_stand_mm", 0)


def load(path: Path) -> tuple[Settings, str, list[dict], dict[str, list[dict]]]:
    """scenario.json → (설정, 제목, 순서, 음성 단축 동작). 형식이 틀리면 ValueError."""
    raw = json.loads(path.read_text(encoding="utf-8"))
    s = Settings(**{k: v for k, v in raw.get("settings", {}).items() if k in Settings.__dataclass_fields__})
    steps = [check_step(x) for x in raw.get("steps", [])]
    if not steps:
        raise ValueError("steps 가 비어 있음")
    quick = {k: [check_step(x) for x in v] for k, v in raw.get("quick", {}).items()}
    return s, str(raw.get("title") or "시험 동작"), steps, quick


def check_step(x: dict) -> dict:
    k = x.get("do")
    if k not in KINDS:
        raise ValueError(f"알 수 없는 단계: {k}")
    need = {"posture": "height_mm", "move": "distance_m", "turn": "deg", "wait": "s", "action": "preset"}[k]
    if need not in x:
        raise ValueError(f"{k} 단계에 {need} 가 없음")
    if k == "posture" and not -25 <= x["height_mm"] <= 15:
        raise ValueError("height_mm 는 -25 ~ 15")
    if k in ("move", "turn", "wait") and not isinstance(x[need], (int, float)):
        raise ValueError(f"{need} 는 숫자")
    return {"name": x.get("name") or k, **x}


class LinkLost(Exception):
    """로봇과 연결이 끊김 (와이파이). 순서를 실패가 아니라 멈춤으로 둔다."""


@dataclass
class Cmd:
    """로봇에 보낼 명령 하나 (단계를 나눈 조각)."""
    action: str
    params: dict
    expect_s: float          # 어림 시간 (멈췄을 때 남은 양 계산용)
    amount: float = 0.0      # move: 실제 거리 m, turn: 각도 deg (남은 양 계산용)


@dataclass
class Runner:
    """한 번에 순서 하나만 돈다. publish(topic, payload) 는 MQTT 발행 (성공 여부)."""
    settings: Settings
    publish: Callable[[str, dict], bool]
    on_note: Callable[[str, str], None] = lambda level, text: None
    on_state: Callable[[dict], None] = lambda st: None
    state: str = "idle"              # idle | running | paused | done | failed | cancelled
    title: str = ""
    steps: list[dict] = field(default_factory=list)
    index: int = 0
    remaining: float | None = None   # 멈춘 단계에서 남은 양 (move m, turn deg, wait s). None = 처음부터
    _task: asyncio.Task | None = None
    _waiters: dict[str, asyncio.Future] = field(default_factory=dict)
    _seq: int = 0
    _cur: Cmd | None = None
    _cur_t0: float = 0.0
    remaining_after_cur: float | None = None   # 지금 조각 뒤에 남은 같은 단계 조각들의 양

    # ------------------------------------------------------------ 바깥에서 부르는 것
    @property
    def busy(self) -> bool:
        return self.state in ("running", "paused")

    def start(self, title: str, steps: list[dict], uid_cb: Callable[[str], None] | None = None) -> bool:
        if self.busy:
            self.on_note("warn", f"시험 동작: 이미 '{self.title}' {self._label()} — 먼저 '취소' 하세요")
            return False
        self.title, self.steps, self.index, self.remaining = title, list(steps), 0, None
        self._go(uid_cb)
        return True

    def pause(self, why: str, uid_cb: Callable[[str], None] | None = None) -> bool:
        """지금 단계에서 멈춘다. 실행 중이 아니어도 로봇에는 stop 을 보낸다 (안전 쪽)."""
        cid = self._send("stop", {})
        if uid_cb and cid:
            uid_cb(cid)
        if self.state != "running":
            return False
        self._mark_paused()
        if self._task:
            self._task.cancel()
        self.on_note("alarm", f"시험 동작 멈춤 ({why}) — {self._label()}"
                     + (f", 남은 {self._fmt_left()}" if self.remaining is not None else "")
                     + " · '다시 시작' 하면 이어서")
        self._emit()
        return True

    def resume(self, uid_cb: Callable[[str], None] | None = None) -> bool:
        if self.state != "paused":
            self.on_note("warn", "시험 동작: 멈춘 순서가 없습니다" + (" ('작업 시작' 으로 시작)" if self.state != "running" else ""))
            return False
        self.on_note("info", f"시험 동작 다시 시작 — {self._label()}")
        self._go(uid_cb)
        return True

    def cancel(self) -> None:
        if self._task:
            self._task.cancel()
        self._send("stop", {})
        if self.busy:
            self.on_note("warn", f"시험 동작 취소 — {self._label()} 에서 끝냄")
        self.state = "cancelled"
        self._emit()

    def on_result(self, data: dict) -> None:
        """command/result 한 건. 기다리는 명령이면 깨운다."""
        cid = str(data.get("command_id", ""))
        st = data.get("status")
        f = self._waiters.get(cid)
        if f and not f.done() and (st in DONE or st in BAD):
            f.set_result(data)

    def heartbeat(self) -> None:
        self.publish(f"{self.settings.topic_prefix}/all/heartbeat", {"t": now_iso()})

    def view(self) -> dict:
        return {"state": self.state, "title": self.title, "index": self.index,
                "steps": [s["name"] for s in self.steps], "remaining": self.remaining, "robot_id": self.settings.robot_id}

    # ------------------------------------------------------------ 안쪽
    def _mark_paused(self) -> None:
        """지금 단계에서 남은 양을 어림해 두고 paused 로 (move·turn·wait 는 지난 시간 비율, 나머지는 처음부터)."""
        if self._cur is not None:
            frac = min(1.0, (time.monotonic() - self._cur_t0) / max(self._cur.expect_s, 0.1))
            step = self.steps[self.index]
            if step["do"] in ("move", "turn", "wait"):
                left_now = self._cur.amount * (1 - frac) if step["do"] != "wait" else self._cur.expect_s * (1 - frac)
                self.remaining = (self.remaining_after_cur or 0.0) + left_now
        self.state = "paused"


    def _label(self) -> str:
        if not self.steps:
            return ""
        i = min(self.index, len(self.steps) - 1)
        return f"{i + 1}/{len(self.steps)} {self.steps[i]['name']}"

    def _fmt_left(self) -> str:
        k = self.steps[self.index]["do"]
        r = self.remaining or 0.0
        return {"move": f"{r * 100:.0f} cm", "turn": f"{r:.0f}°", "wait": f"{r:.1f} s"}.get(k, "")

    def _emit(self) -> None:
        self.on_state(self.view())

    def _go(self, uid_cb) -> None:
        self.state = "running"
        self._emit()
        self._task = asyncio.ensure_future(self._run(uid_cb))

    def _send(self, action: str, params: dict) -> str | None:
        self._seq = max(self._seq + 1, int(time.time() * 1000))   # 대시보드를 다시 켜도 계속 커지게
        cid = f"scn-{self._seq}"
        msg = {"schema_version": "robot-command.v1", "command_id": cid, "robot_id": self.settings.robot_id,
               "sequence": self._seq, "action": action, "parameters": params, "timestamp": now_iso(),
               "trace_id": "scenario"}
        ok = self.publish(f"{self.settings.topic_prefix}/{self.settings.robot_id}/command", msg)
        return cid if ok else None

    def plan(self, step: dict, remaining: float | None) -> list[Cmd]:
        """단계 → 로봇 명령 조각들. remaining 이 있으면 그만큼만."""
        s, k = self.settings, step["do"]
        if k == "posture":
            return [Cmd("set_posture", {"height_mm": step["height_mm"], "pitch_deg": 0,
                                        "duration_ms": int(step.get("ms", 800))}, step.get("ms", 800) / 1000 + 0.5)]
        if k == "action":
            return [Cmd("run_preset_action", {"preset_name": step["preset"]}, s.action_timeout_s)]
        if k == "wait":
            return [Cmd("wait", {}, remaining if remaining is not None else float(step["s"]))]
        if k == "move":
            d = remaining if remaining is not None else float(step["distance_m"])
            ratio = s.crawl_speed_ratio if step.get("crouched") else 1.0
            speed = (s.speed_forward_cm_s if d > 0 else s.speed_backward_cm_s) * ratio
            n = max(1, math.ceil(abs(d) / ratio / s.max_move_m - 1e-9))
            part = d / n
            # 로봇은 기본 속도로 시간을 계산하므로, 낮춘 자세에서는 요청 거리를 늘려야 실제로 part 만큼 간다
            return [Cmd("move", {"distance_m": round(part / ratio, 3)}, abs(part) * 100 / speed, part) for _ in range(n)]
        if k == "turn":
            deg = remaining if remaining is not None else float(step["deg"])
            n = max(1, math.ceil(abs(deg) / s.max_turn_deg - 1e-9))
            part = deg / n
            return [Cmd("turn", {"angle_rad": round(math.radians(part), 4)}, abs(part) / s.rate_turn_deg_s, part)
                    for _ in range(n)]
        raise ValueError(k)

    async def _run(self, uid_cb) -> None:
        first = True
        try:
            while self.index < len(self.steps):
                step = self.steps[self.index]
                cmds = self.plan(step, self.remaining)
                self.remaining = None
                self.on_note("info", f"▶ 시험 동작 {self._label()}" + self._describe(step, cmds))
                self._emit()
                for j, c in enumerate(cmds):
                    self.remaining_after_cur = sum(x.amount if step["do"] != "wait" else x.expect_s for x in cmds[j + 1:])
                    self._cur, self._cur_t0 = c, time.monotonic()
                    if c.action == "wait":
                        await asyncio.sleep(c.expect_s)
                        continue
                    cid = self._send(c.action, c.params)
                    if not cid:
                        raise RuntimeError("MQTT 로 보내지 못함 (브로커 연결 확인)")
                    if first and uid_cb:
                        uid_cb(cid)
                    first = False
                    res = await self._wait(cid, c.expect_s + 6.0)
                    st = res.get("status")
                    if st != "completed":
                        err = res.get("error") or {}
                        if err.get("code") in ("robot_unreachable", "timeout"):
                            raise LinkLost(err.get("message") or "로봇 연결 끊김")
                        raise RuntimeError(f"로봇 응답 {st}: {err.get('code', '')} {err.get('message', '')}".strip())
                self._cur = None
                self.index += 1
            self.state = "done"
            self.on_note("info", f"✔ 시험 동작 '{self.title}' 끝 ({len(self.steps)}단계)")
        except asyncio.CancelledError:
            raise
        except LinkLost as e:   # 와이파이 끊김: 실패로 끝내지 않고 멈춤 → 다시 붙으면 '다시 시작' 으로 이어서
            self._send("stop", {})
            self._mark_paused()
            self.on_note("alarm", f"시험 동작 멈춤 (로봇 연결 끊김) — {self._label()}"
                         + (f", 남은 {self._fmt_left()}" if self.remaining is not None else "")
                         + f" · 로봇이 다시 붙으면 '다시 시작' ({e})")
        except Exception as e:  # 로봇 거부 등 → 멈추고 알린다
            self._send("stop", {})
            self.state = "failed"
            self.on_note("alarm", f"✖ 시험 동작 실패 — {self._label()}: {e}")
        finally:
            self._cur = None
            self._emit()

    async def _wait(self, cid: str, timeout: float) -> dict:
        f = asyncio.get_running_loop().create_future()
        self._waiters[cid] = f
        try:
            return await asyncio.wait_for(f, timeout)
        except asyncio.TimeoutError:
            return {"status": "timeout", "error": {"code": "timeout", "message": f"{timeout:.0f} s 동안 응답 없음 (로봇 켜짐·연결 확인)"}}
        finally:
            self._waiters.pop(cid, None)

    def _describe(self, step: dict, cmds: list[Cmd]) -> str:
        k = step["do"]
        if k == "move":
            d = sum(c.amount for c in cmds)
            return f" — {'앞' if d > 0 else '뒤'}으로 {abs(d) * 100:.0f} cm" + (" (낮춘 자세)" if step.get("crouched") else "") \
                + (f", {len(cmds)}번에 나눠" if len(cmds) > 1 else "")
        if k == "turn":
            d = sum(c.amount for c in cmds)
            return f" — {'왼' if d > 0 else '오른'}쪽 {abs(d):.0f}°"
        if k == "wait":
            return f" — {cmds[0].expect_s:.1f} s 기다림"
        if k == "posture":
            return f" — 몸 높이 {step['height_mm']} mm" if step["height_mm"] else " — 기본 자세"
        return f" — 내장 동작 {cmds[0].params['preset_name']}"

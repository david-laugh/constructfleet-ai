"""음성 문장 → 대시보드 명령 해석 (2026-11-29: LLM 먼저, 규칙은 정지 빠른 길과 LLM 실패 때 대신).

명령은 COMMANDS 6개뿐이다. LLM 도 이 중 하나 또는 "none" 만 낼 수 있다 (structured output).
LLM 이 비슷한 말·돌려 말하기·음성 인식 오타("작업 시자캐", "1억이")까지 명령으로 바꾸고, 말한 로봇 번호도 낸다.
"정지" 계열("멈", "정지", "스톱" …)은 안전 때문에 LLM 을 기다리지 않고 규칙으로 바로 잡는다 (LLM 은 ~1 s 걸림).
LLM 이 꺼져 있거나 실패하면 (키 없음·시간 초과·오류) 예전처럼 규칙으로 해석한다.
"""
from __future__ import annotations

import asyncio
import os
import re
from pathlib import Path
from dataclasses import dataclass, field

COMMANDS = ("start", "approve", "pause", "resume", "stop", "status")
# 12-02 조회·화면 요청 (AI Copilot): 로봇을 움직이지 않는다. 서버는 아무 MQTT 도 보내지 않고, 브라우저가 대시보드
# 화면(지도 강조·카메라·진척·기록)을 바꾸고 답한다. 제어 명령(COMMANDS)과 따로 분류한다.
QUERIES = ("robot_status", "robot_location", "robot_camera", "progress", "lowest_sonar", "recent_errors")
QUERY_LABELS = {"robot_status": "로봇 상태 조회", "robot_location": "로봇 위치 보기", "robot_camera": "로봇 카메라 보기",
                "progress": "작업 진척 조회", "lowest_sonar": "초음파 최저 로봇 찾기", "recent_errors": "최근 오류 기록 보기"}
# LLM 이 꺼졌거나 실패했을 때의 조회 규칙 (순서 중요: 앞에서 맞으면 끝)
QUERY_RULES: list[tuple[str, tuple[str, ...]]] = [
    ("lowest_sonar", ("초음파", "거리센서", "가장가까", "제일가까")),
    ("recent_errors", ("오류", "에러", "경고", "알림기록", "문제있")),
    ("robot_camera", ("카메라", "영상", "화면보여", "캠")),
    ("robot_location", ("위치", "어디있", "어디야", "어디에", "지도에")),
    ("progress", ("진척", "진행상황", "어디까지", "공정", "몇단계", "진행률")),
    ("robot_status", ("상태", "배터리", "괜찮")),
]

LABELS = {
    "start": "작업 시작",
    "approve": "승인",
    "pause": "일시정지",
    "resume": "재개",
    "stop": "정지",
    "status": "로봇 상태",
    "warmup": "준비운동",
    # 시험 동작 모드(--scenario)에서만 쓰는 짧은 동작
    "crouch": "엎드리기", "standup": "일어서기", "forward": "앞으로", "back": "뒤로",
    "left": "왼쪽으로 돌기", "right": "오른쪽으로 돌기", "dump": "붓기 (뒷다리로 서기)",
    "sit": "앉기", "greet": "인사", "cancel": "시험 동작 취소",
}

# 시험 동작 모드에서만 보는 규칙 (RULES 다음, LLM 전). 정지·재개·시작이 먼저 잡히므로 "멈" 이 들어가면 늘 정지다.
QUICK_RULES: list[tuple[str, tuple[str, ...]]] = [
    ("cancel", ("취소", "처음으로")),
    ("dump", ("부어", "부워", "쏟아", "붓기", "비워")),
    ("crouch", ("엎드려", "엎드리", "엎드", "숙여", "낮춰")),
    ("standup", ("일어서", "일어나", "일어서기", "똑바로서")),
    ("forward", ("앞으로", "전진")),
    ("back", ("뒤로", "후진")),
    ("left", ("왼쪽", "좌회전")),
    ("right", ("오른쪽", "우회전")),
    ("sit", ("앉아", "앉기")),
    ("greet", ("인사",)),
]

# 확인 없이 바로 실행하는 명령. 나머지(start, approve, resume)는 화면 확인 후 실행.
IMMEDIATE = {"stop", "pause", "status"}

# 순서가 중요하다: 앞의 규칙이 먼저 맞으면 끝.
# - "일시정지" 는 "정지" 를 포함하므로 pause 를 stop 보다 먼저 본다.
# - "다시 시작" 은 "시작" 을 포함하므로 resume 을 start 보다 먼저 본다.
# - "잠깐 멈춰" 처럼 '멈' 이 들어가면 안전하게 stop 으로 본다.
RULES: list[tuple[str, tuple[str, ...]]] = [
    ("pause", ("일시정지", "일시중지", "잠깐대기", "잠시대기", "대기해")),
    # '멈' 하나만 들려도 stop ("1호기 멈" 처럼 말끝이 잘려 인식될 때가 있다 — 안전 쪽으로)
    ("stop", ("비상정지", "정지", "멈", "스톱", "스탑", "stop", "그만")),
    ("resume", ("재개", "다시시작", "다시해", "계속해", "계속진행", "이어서")),
    ("start", ("작업시작", "현장시작", "시작해", "시작")),
    ("approve", ("승인", "진행해", "좋아진행", "허가")),
    ("status", ("상태", "배터리", "어때")),
]


def _norm(text: str) -> str:
    return re.sub(r"[\s\.\,\!\?~]", "", text).lower()


@dataclass
class Interpretation:
    text: str
    command: str | None      # COMMANDS 중 하나 또는 None(모름)
    via: str                 # "rule" | "llm" | "none"
    note: str = ""
    robots: list[str] = field(default_factory=list)   # 말한 로봇만 (비면 전체)
    names: dict[str, str] = field(default_factory=dict)
    force_immediate: bool = False    # 시험 동작 모드: 시작·재개·짧은 동작도 확인 없이 바로
    query: str | None = None         # 조회·화면 요청 (QUERIES) — 로봇 명령 아님, 브라우저가 처리
    query_robots: list[str] = field(default_factory=list)

    @property
    def immediate(self) -> bool:
        return self.force_immediate or self.command in IMMEDIATE

    def to_dict(self) -> dict:
        label = LABELS.get(self.command or "", "")
        if label and self.robots:
            label = "·".join(self.names.get(r, r) for r in self.robots) + " " + label
        return {"text": self.text, "command": self.command, "via": self.via, "note": self.note,
                "label": label, "immediate": self.immediate, "robots": self.robots,
                "query": self.query, "query_label": QUERY_LABELS.get(self.query or "", ""),
                "query_robots": self.query_robots}


def match_query(text: str) -> str | None:
    t = _norm(text)
    return next((q for q, words in QUERY_RULES if any(w in t for w in words)), None) if t else None


def match_rules(text: str) -> str | None:
    t = _norm(text)
    if not t:
        return None
    for cmd, words in RULES:
        if any(w in t for w in words):
            return cmd
    # "1호기 다시" 처럼 '다시' 로 끝나면 재개 (재개는 화면에서 한 번 더 확인하므로 넓게 받아도 안전)
    if t.endswith("다시"):
        return "resume"
    return None


# ------------------------------------------------------------------ 로봇 지정 ("2호기 멈춰")
# 로봇별로 할 수 있는 명령. 시작·승인은 공정 전체 지시라 로봇을 말해도 전체로 본다.
PER_ROBOT = {"stop", "pause", "resume", "status"}
_NUM = {"일": 1, "이": 2, "삼": 3, "사": 4, "오": 5, "육": 6, "칠": 7, "팔": 8, "구": 9,
        "하나": 1, "한": 1, "둘": 2, "두": 2, "셋": 3, "세": 3, "넷": 4, "네": 4}
# "2호기", "이호기", "2번", "2번로봇", "로봇2", "mechdog-02". 한글 숫자 + '번' 은 "이번에" 와 헷갈려 쓰지 않는다.
# 크롬 음성 인식이 "1호기" 를 "1억이"·"1역이"·"1호이" 로 적는 일이 잦아 (실측 10번 중 4번) 같은 말로 받는다.
_HOGI = r"(?:호기|호이|억이|억기|역이|역기|어기)"
# "N번" 도 "N호기" 와 같게 받는다: "1번 멈춰" = "일번 멈춰" = "1번 로봇 멈춰" = "로봇 1번 멈춰" = "1호기 멈춰".
# 단 한글 숫자 + 번 은 횟수·"이번에" 와 헷갈리므로 일·삼~구 만 받고 (한·두·세·네 번 = 횟수),
# "이번" 은 뒤에 '로봇'·'호기' 가 붙을 때만 2번으로 본다. 뒤에 에·엔·째·주·달 이 오면 번호가 아니다.
_TARGET = re.compile(r"(\d{1,2}|하나|한|둘|두|셋|세|넷|네|[일이삼사오육칠팔구])" + _HOGI +
                     r"|(\d{1,2})번(?!째)|([일삼사오육칠팔구])번(?![에엔째주달])|(이)번(?=로봇)"
                     r"|로봇(\d{1,2})|mechdog-?(\d{1,2})")


def find_robots(text: str, robot_ids: list[str]) -> list[str]:
    """문장에서 말한 로봇 id 들 (말한 순서, 중복 없음). 모르는 번호는 버린다."""
    out: list[str] = []
    for m in _TARGET.finditer(_norm(text)):
        tok = next(g for g in m.groups() if g)
        n = int(tok) if tok.isdigit() else _NUM.get(tok)
        rid = next((r for r in robot_ids if r.endswith(f"{n:02d}") or r.endswith(f"-{n}")), None) if n else None
        if rid and rid not in out:
            out.append(rid)
    return out


# ------------------------------------------------------------------ LLM
LLM_SYSTEM = """너는 건설현장 로봇 관제 대시보드의 음성 명령 분류기다.
현장 관리자가 한국어로 말한 문장을 아래 명령 중 하나로 분류한다. 문장은 음성 인식 결과라 띄어쓰기·받침이 틀리거나
비슷한 소리의 다른 단어로 적혀 있을 수 있다 ("시작해" → "시자캐"·"시작 해", "1호기" → "1억이"·"일호기"·"1번").
글자가 아니라 말한 사람의 뜻으로 고른다. 명령어를 그대로 말하지 않아도 뜻이 같으면 그 명령이다.

- start: 전체 작업(공정)을 처음 시작하라는 지시.
  예) 작업 시작, 시작하자, 일 시작해, 작업 개시, 출발해, 가동해, 돌려, 투입해, 이제 해 보자, 고고, 스타트, 레츠 고
- approve: 로봇이 기다리는 단계를 승인·허가하는 지시 (이미 시작된 작업에서 "해도 된다").
  예) 승인, 허가, 오케이 진행, 좋아 해, 그래 진행해, 확인했어 가, 통과, 괜찮아 들어가, 진행시켜
- pause: 작업을 잠시 멈추고 그 자리에서 기다리라는 지시 (위험하지 않음, 곧 이어서 함).
  예) 일시정지, 잠시 대기, 대기해, 홀드, 기다려 봐, 잠깐 쉬어, 숨 좀 돌려, 애들 좀 쉬게 해
- resume: 멈춘 작업을 다시 이어서 하라는 지시.
  예) 재개, 다시 해, 계속해, 이어서 해, 하던 거 마저 해, 다시 가, 다시 움직여
- stop: 로봇을 당장 멈추라는 지시 (위험, 비상, 사람이 다가감, 부딪칠 것 같음).
  예) 멈춰, 정지, 스톱, 그만, 서, 위험해, 브레이크, 비상, 사람 있어, 부딪힌다
- status: 로봇 상태·배터리·진행 상황을 알려 달라는 질문.
  예) 상태 어때, 배터리 몇이야, 잘 되고 있어, 어디까지 했어, 다들 괜찮아
- none: 위 어느 것도 아님 (잡담, 혼잣말, 다른 사람과의 대화, 뜻을 알 수 없음).

규칙:
- 멈추라는 뜻이 조금이라도 있으면 stop 을 고른다 (pause 와 헷갈리면 stop).
- start 와 resume 이 헷갈리면: "다시"·"계속"·"이어서" 가 있으면 resume, 처음 시작이면 start.
- 확실하지 않으면 none 을 고른다. 잡담을 명령으로 만들지 마라.
- robots: 문장에서 특정 로봇을 말했으면 그 번호(정수) 목록, 말하지 않았거나 "다들"·"전부" 면 빈 목록.
  "2호기"·"이호기"·"2번"·"두 번째 로봇"·"로봇 2" 는 2. 모르는 번호는 넣지 않는다.
- reason 에 왜 그 명령인지 한국어 한 문장.

조회(query): 로봇을 움직이지 않고 대시보드에서 정보를 보여 달라는 요청이면 command 는 none, query 에 종류를 고른다.
- robot_status: 특정 로봇(또는 전체)의 상태·배터리·센서 값을 알려 달라. 예) 3호기 상태 알려줘, 다들 괜찮아?
- robot_location: 로봇이 지도에서 어디 있는지 보여 달라. 예) 1호기 위치 보여줘, 2호기 어디 있어
- robot_camera: 로봇 카메라 영상을 보여 달라. 예) 2호기 카메라 보여줘, 3호기 화면 띄워
- progress: 작업(공정) 진척·단계를 알려 달라. 예) 지금 어디까지 했어, 작업 진척 상황 알려줘
- lowest_sonar: 초음파(앞 거리) 값이 가장 낮은(장애물에 가장 가까운) 로봇. 예) 초음파 값이 제일 낮은 로봇은?
- recent_errors: 최근 오류·경고·알림 기록을 보여 달라. 예) 최근 오류 기록 보여줘, 문제 생긴 거 있어?
- none: 조회가 아님.
조회와 제어가 함께 있으면(예: "2호기 멈추고 위치 보여줘") command 와 query 를 둘 다 채운다.
조회일 때도 말한 로봇 번호를 robots 에 넣는다."""

LLM_SCHEMA = {
    "type": "object",
    "properties": {
        "command": {"type": "string", "enum": [*COMMANDS, "none"]},
        "query": {"type": "string", "enum": [*QUERIES, "none"]},
        "robots": {"type": "array", "items": {"type": "integer"}},
        "reason": {"type": "string"},
    },
    "required": ["command", "query", "robots", "reason"],
    "additionalProperties": False,
}


@dataclass
class LlmResult:
    ok: bool                         # LLM 이 답했음 (False = 키 없음·시간 초과·오류 → 규칙으로 대신)
    command: str | None = None       # COMMANDS 중 하나, 또는 None ("none" = 명령 아님)
    robots: list[int] = field(default_factory=list)
    reason: str = ""
    query: str | None = None         # QUERIES 중 하나, 또는 None (조회 아님) — 기존 위치 인자 호환 위해 맨 뒤


def _llm_user(text: str, robots: dict[str, str] | None) -> str:
    if not robots:
        return text
    names = ", ".join(f"{i}번={name}" for i, name in enumerate(robots.values(), 1))
    return f"현장 로봇: {names}\n문장: {text}"


def _parse_llm(data: dict) -> LlmResult:
    cmd = data.get("command")
    q = data.get("query")
    nums = [int(n) for n in (data.get("robots") or []) if isinstance(n, (int, float)) and 0 < int(n) < 100]
    reason = str(data.get("reason", ""))[:120]
    return LlmResult(True, cmd if cmd in COMMANDS else None, nums, reason or ("" if cmd in COMMANDS else "명령 아님"),
                     q if q in QUERIES else None)


class LlmInterpreter:
    """문장을 Claude 로 분류한다. 키가 없거나 실패하면 LlmResult(ok=False) → 규칙으로 대신."""

    def __init__(self, model: str | None = None, timeout_s: float = 8.0):
        self.model = model or os.environ.get("DASHBOARD_LLM_MODEL", "claude-opus-5-5")
        self.timeout_s = timeout_s
        self.client = None
        self.error = ""
        if not (os.environ.get("ANTHROPIC_API_KEY") or os.environ.get("ANTHROPIC_AUTH_TOKEN")):
            self.error = "LLM 키 없음 (ANTHROPIC_API_KEY 환경변수)"
            return
        try:
            import anthropic
            self._anthropic = anthropic
            self.client = anthropic.AsyncAnthropic(timeout=timeout_s, max_retries=1)
        except Exception as e:  # 패키지 없음 등
            self.error = f"LLM 사용 불가: {e}"

    @property
    def available(self) -> bool:
        return self.client is not None

    async def classify(self, text: str, robots: dict[str, str] | None = None) -> LlmResult:
        if not self.client:
            return LlmResult(False, reason=self.error or "LLM 없음")
        import json
        anthropic = self._anthropic
        try:
            resp = await self.client.beta.messages.create(
                model=self.model,
                max_tokens=1024,
                system=LLM_SYSTEM,
                messages=[{"role": "user", "content": _llm_user(text, robots)}],
                output_config={"effort": "low",
                               "format": {"type": "json_schema", "schema": LLM_SCHEMA}},
                betas=["server-side-fallback-2026-07-01"],
                fallbacks="default",
            )
        except anthropic.AuthenticationError:
            return LlmResult(False, reason="LLM 키 없음/틀림 (ANTHROPIC_API_KEY)")
        except anthropic.RateLimitError:
            return LlmResult(False, reason="LLM 요청 한도 초과")
        except anthropic.APIStatusError as e:
            return LlmResult(False, reason=f"LLM 오류 {e.status_code}")
        except anthropic.APIConnectionError:
            return LlmResult(False, reason="LLM 연결 실패 (인터넷 확인)")
        except Exception as e:  # 인증 정보 형식 오류 등 — 음성 해석 실패가 서버를 멈추지 않게
            return LlmResult(False, reason=f"LLM 실패 ({type(e).__name__})")
        if resp.stop_reason == "refusal":
            return LlmResult(False, reason="LLM 이 분류를 거절함")
        try:
            body = next(b.text for b in resp.content if b.type == "text")
            data = json.loads(body)
        except (StopIteration, ValueError):
            return LlmResult(False, reason="LLM 응답 해석 실패")
        return _parse_llm(data)


class GeminiInterpreter:
    """문장을 Gemini 로 분류한다 (LlmInterpreter 와 같은 모양). 키가 없거나 실패하면 LlmResult(ok=False).

    키: 환경변수 GEMINI_API_KEY (또는 GOOGLE_API_KEY), 없으면 data/secrets/gemini.json {"api_key": "..."}
    (data/ 는 git 에 안 올라감). 모델: DASHBOARD_LLM_MODEL, 기본 gemini-3.5-flash-lite (2026-11 실측: flash 계열은 기한 초과·503, lite 는 0.8~1.7 s).
    음성 명령 분류는 빨라야 하므로 생각(thinking)은 LOW (이 모델은 MINIMAL 미지원), 온도 0, 출력은 JSON 스키마로 고정.
    """

    KEY_FILE = Path(__file__).resolve().parents[1] / "data" / "secrets" / "gemini.json"

    def __init__(self, model: str | None = None, timeout_s: float = 8.0):
        self.model = model or os.environ.get("DASHBOARD_LLM_MODEL", "gemini-3.5-flash-lite")
        self.timeout_s = timeout_s
        self.client = None
        self.error = ""
        key = gemini_key(self.KEY_FILE)
        if not key:
            self.error = "LLM 키 없음 (GEMINI_API_KEY 환경변수 또는 data/secrets/gemini.json)"
            return
        try:
            from google import genai
            from google.genai import errors, types
            self._errors, self._types = errors, types
            # Gemini 서버는 요청 기한을 10초 미만으로 주면 400 을 낸다 → HTTP 기한은 10초 이상, 실제 대기는 classify 에서 자른다
            self.client = genai.Client(api_key=key, http_options=types.HttpOptions(timeout=int(max(10.0, timeout_s) * 1000)))
        except Exception as e:  # 패키지 없음 등
            self.error = f"LLM 사용 불가: {e}"

    @property
    def available(self) -> bool:
        return self.client is not None

    async def classify(self, text: str, robots: dict[str, str] | None = None) -> LlmResult:
        """503 (서버 혼잡) 이면 0.3 s 뒤 한 번 더 묻는다 (2026-11-29 실측: 12번 중 1번 503)."""
        r = await self._classify(text, robots)
        if not r.ok and ("503" in r.reason or "429" in r.reason or "한도" in r.reason):
            await asyncio.sleep(0.3)
            r2 = await self._classify(text, robots)
            if r2.ok:
                return r2
        return r

    async def _classify(self, text: str, robots: dict[str, str] | None = None) -> LlmResult:
        if not self.client:
            return LlmResult(False, reason=self.error or "LLM 없음")
        import json
        errors, types = self._errors, self._types
        try:
            resp = await asyncio.wait_for(self.client.aio.models.generate_content(
                model=self.model,
                contents=_llm_user(text, robots),
                config=types.GenerateContentConfig(
                    system_instruction=LLM_SYSTEM,
                    temperature=0,
                    max_output_tokens=256,
                    response_mime_type="application/json",
                    response_json_schema={k: v for k, v in LLM_SCHEMA.items() if k != "additionalProperties"},
                    thinking_config=types.ThinkingConfig(thinking_level=types.ThinkingLevel.LOW),
                ),
            ), self.timeout_s)
        except errors.ClientError as e:
            if e.code in (401, 403) or "API_KEY" in str(e).upper():
                return LlmResult(False, reason="LLM 키 없음/틀림 (GEMINI_API_KEY)")
            if e.code == 429:
                return LlmResult(False, reason="LLM 요청 한도 초과")
            return LlmResult(False, reason=f"LLM 오류 {e.code}: {str(getattr(e, 'message', '') or '')[:80]}")
        except asyncio.TimeoutError:
            return LlmResult(False, reason=f"LLM 시간 초과 ({self.timeout_s:.0f} s)")
        except errors.APIError as e:
            return LlmResult(False, reason=f"LLM 오류 {e.code}")
        except Exception as e:  # 연결 실패·시간 초과 등 — 음성 해석 실패가 서버를 멈추지 않게
            return LlmResult(False, reason=f"LLM 실패 ({type(e).__name__})")
        try:
            data = json.loads(resp.text or "")
        except ValueError:
            return LlmResult(False, reason="LLM 응답 해석 실패")
        return _parse_llm(data)


def gemini_key(key_file: Path) -> str:
    key = os.environ.get("GEMINI_API_KEY") or os.environ.get("GOOGLE_API_KEY") or ""
    if not key and key_file.is_file():
        import json
        try:
            key = str(json.loads(key_file.read_text(encoding="utf-8")).get("api_key", ""))
        except (ValueError, OSError):
            key = ""
    return key.strip()


def make_llm(provider: str | None = None):
    """DASHBOARD_LLM_PROVIDER = gemini | claude. 비우면 Gemini 키가 있으면 Gemini, 아니면 Claude."""
    provider = (provider or os.environ.get("DASHBOARD_LLM_PROVIDER", "")).lower()
    if provider == "claude":
        return LlmInterpreter()
    if provider == "gemini" or gemini_key(GeminiInterpreter.KEY_FILE):
        return GeminiInterpreter()
    return LlmInterpreter()


def match_quick(text: str) -> str | None:
    t = _norm(text)
    return next((cmd for cmd, words in QUICK_RULES if any(w in t for w in words)), None) if t else None


async def interpret(text: str, llm: LlmInterpreter | GeminiInterpreter | None, robots: dict[str, str] | None = None,
                    quick: bool = False) -> Interpretation:
    """robots: {robot_id: 이름}. 주면 "2호기 멈춰" 처럼 말한 로봇만 대상으로 잡는다.
    quick: 시험 동작 모드 — 짧은 동작 규칙(QUICK_RULES)도 본다 (LLM 은 짧은 동작을 내지 않는다).

    순서: ① 정지 규칙이 맞으면 LLM 없이 바로 stop (안전) ② LLM 이 뜻으로 분류 (비슷한 말·오타·로봇 번호)
          ③ LLM 이 없거나 실패하면 규칙. 시험 동작 모드에서 LLM 이 none 이면 짧은 동작 규칙을 한 번 더 본다."""
    text = (text or "").strip()
    names = dict(robots or {})
    rule = match_rules(text)
    robot_list: list[str] | None = None
    query: str | None = None
    if rule == "stop":
        cmd, via, note = "stop", "rule", "정지는 LLM 없이 바로"
    elif llm is not None and llm.available and text:
        r = await llm.classify(text, names or None)
        if r.ok:
            cmd, via, note = r.command, ("llm" if (r.command or r.query) else "none"), r.reason
            query = r.query
            if (r.command or r.query) and r.robots and names:
                ids = list(names)
                robot_list = [ids[n - 1] for n in r.robots if 0 < n <= len(ids)]
            if not cmd and quick:
                cmd = match_quick(text)
                via = "rule" if cmd else "none"
        else:   # LLM 실패 → 규칙
            cmd = rule or (match_quick(text) if quick else None)
            query = match_query(text)
            via, note = ("rule" if (cmd or query) else "none"), f"{r.reason} → 규칙으로 해석"
    else:
        cmd = rule or (match_quick(text) if quick else None)
        query = match_query(text)
        via = "rule" if (cmd or query) else "none"
        note = "" if (cmd or query) else "규칙에 없는 말 (LLM 꺼짐)"
    # 상태를 묻는 말은 조회(화면에 자세히)로 답한다: 'status' 제어 명령(기록 한 줄)과 겹치면 조회만
    if query and cmd == "status":
        cmd = None
    it = Interpretation(text, cmd, via, note, names=names, query=query)
    if query and names:
        it.query_robots = robot_list if robot_list else find_robots(text, list(names))
    if cmd in PER_ROBOT and names:
        it.robots = robot_list if robot_list else find_robots(text, list(names))
    return it

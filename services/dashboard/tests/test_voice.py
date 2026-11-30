import asyncio

from dashboard.voice import find_robots, interpret, match_rules


def test_rules():
    cases = {
        "작업 시작": "start", "현장 시작해": "start",
        "승인": "approve", "좋아 진행해": "approve",
        "일시정지": "pause", "잠깐 대기해": "pause",
        "재개": "resume", "다시 시작": "resume", "계속해": "resume",
        "정지": "stop", "멈춰!": "stop", "잠깐 멈춰": "stop", "비상 정지": "stop", "스톱": "stop",
        "로봇 상태": "status", "배터리 확인": "status",
    }
    for text, want in cases.items():
        assert match_rules(text) == want, text


def test_unknown_without_llm():
    for text in ["오늘 점심 뭐 먹지", "", "음"]:
        it = asyncio.run(interpret(text, None))
        assert it.command is None and it.via == "none"


def test_immediate():
    assert asyncio.run(interpret("정지", None)).immediate
    assert not asyncio.run(interpret("작업 시작", None)).immediate


IDS = ["mechdog-01", "mechdog-02", "mechdog-03", "mechdog-04"]
NAMES = {r: f"{int(r[-2:])}호기" for r in IDS}


def test_find_robots():
    cases = {
        "2호기 멈춰": ["mechdog-02"], "이호기 멈춰": ["mechdog-02"], "삼 호기 정지": ["mechdog-03"],
        "1호기랑 4호기 멈춰": ["mechdog-01", "mechdog-04"], "3번 로봇 멈춰": ["mechdog-03"], "로봇 2 재개": ["mechdog-02"],
        "멈춰": [], "모두 멈춰": [], "이번에는 멈춰": [], "7호기 멈춰": [], "일시정지": [],
    }
    for text, want in cases.items():
        assert find_robots(text, IDS) == want, text


def test_per_robot_interpret():
    it = asyncio.run(interpret("2호기 멈춰", None, NAMES))
    assert it.command == "stop" and it.robots == ["mechdog-02"] and it.to_dict()["label"] == "2호기 정지"
    it = asyncio.run(interpret("4호기 일시정지", None, NAMES))
    assert it.command == "pause" and it.robots == ["mechdog-04"]
    it = asyncio.run(interpret("2호기 작업 시작", None, NAMES))   # 시작은 공정 전체
    assert it.command == "start" and it.robots == []


def test_misheard_robot_names():
    # 크롬 음성 인식 실측 오인식: "1호기" → "1억이"/"1역이", 말끝 잘림 "멈", "1호기 다시"
    ids = ["mechdog-01", "mechdog-02", "mechdog-03", "mechdog-04"]
    assert find_robots("1억이 멈춰", ids) == ["mechdog-01"]
    assert find_robots("이역이 멈춰", ids) == ["mechdog-02"]
    assert find_robots("3호이 정지", ids) == ["mechdog-03"]
    it = asyncio.run(interpret("1억이 멈", None, {r: r for r in ids}))
    assert it.command == "stop" and it.robots == ["mechdog-01"]
    it = asyncio.run(interpret("1호기 다시", None, {r: r for r in ids}))
    assert it.command == "resume" and it.robots == ["mechdog-01"]
    assert match_rules("다시 말해 봐") is None      # '다시' 로 끝날 때만 재개
    assert match_rules("일시정지") == "pause"       # '멈'·'정지' 보다 일시정지가 먼저


def test_beon_same_as_hogi():
    # "1번 멈춰" 류는 모두 "1호기 멈춰" 와 같은 결과
    ids = ["mechdog-01", "mechdog-02", "mechdog-03", "mechdog-04"]
    names = {r: r for r in ids}
    want = asyncio.run(interpret("1호기 멈춰", None, names)).to_dict()
    for t in ("1번 멈춰", "일번 멈춰", "1번 로봇 멈춰", "로봇 1번 멈춰", "1 번 멈춰", "일 번 멈춰"):
        got = asyncio.run(interpret(t, None, names)).to_dict()
        assert (got["command"], got["robots"], got["label"]) == (want["command"], want["robots"], want["label"]), t
    assert find_robots("3번 정지", ids) == ["mechdog-03"]
    assert find_robots("이번 로봇 멈춰", ids) == ["mechdog-02"]
    assert find_robots("1번 2번 멈춰", ids) == ["mechdog-01", "mechdog-02"]
    # 번호가 아닌 '번' 은 로봇으로 보지 않음 → 전체 정지
    for t in ("이번에 멈춰", "두 번 멈춰", "한번 멈춰", "세 번째 멈춰", "1번째 멈춰"):
        assert find_robots(t, ids) == [], t


def test_gemini_selected_and_parsed(monkeypatch):
    from types import SimpleNamespace
    from dashboard import voice
    monkeypatch.setenv("GEMINI_API_KEY", "test-not-a-real-key")
    monkeypatch.delenv("DASHBOARD_LLM_PROVIDER", raising=False)
    llm = voice.make_llm()
    assert isinstance(llm, voice.GeminiInterpreter) and llm.available and llm.model.startswith("gemini")
    assert isinstance(voice.make_llm("claude"), voice.LlmInterpreter)

    async def fake_generate(**kw):   # 네트워크 없이 응답 모양만 흉내
        assert kw["config"].response_mime_type == "application/json"
        return SimpleNamespace(text='{"command": "pause", "robots": [], "reason": "쉬게 하라는 말"}')
    llm.client = SimpleNamespace(aio=SimpleNamespace(models=SimpleNamespace(generate_content=fake_generate)))
    it = asyncio.run(interpret("애들 좀 쉬게 해", llm))
    assert (it.command, it.via) == ("pause", "llm")
    assert asyncio.run(interpret("2호기 멈춰", llm)).via == "rule"   # 정지는 LLM 을 거치지 않음


class FakeLlm:
    """classify 를 흉내: 정해 둔 답을 돌려주고, 받은 문장을 기록."""
    available = True

    def __init__(self, result):
        from dashboard.voice import LlmResult
        self.result = result if isinstance(result, LlmResult) else LlmResult(*result)
        self.calls = []

    async def classify(self, text, robots=None):
        self.calls.append((text, robots))
        return self.result


def test_llm_first_even_when_rule_matches():
    """11-29: 규칙에 맞는 말도 LLM 이 먼저 본다 (비슷한 말을 같은 명령으로)."""
    llm = FakeLlm((True, "start", [], "작업을 시작하라는 말"))
    it = asyncio.run(interpret("자 이제 일 시작해 보자", llm))
    assert (it.command, it.via) == ("start", "llm") and llm.calls
    llm = FakeLlm((True, None, [], "잡담"))
    it = asyncio.run(interpret("시작이 반이라던데", llm))   # 규칙은 start 로 잡지만 LLM 이 잡담으로 봄
    assert (it.command, it.via) == (None, "none")


def test_stop_skips_llm():
    llm = FakeLlm((True, "status", [], "틀린 답"))
    it = asyncio.run(interpret("잠깐 멈춰", llm))
    assert (it.command, it.via) == ("stop", "rule") and not llm.calls and it.immediate


def test_llm_failure_falls_back_to_rules():
    llm = FakeLlm((False, None, [], "LLM 시간 초과 (8 s)"))
    it = asyncio.run(interpret("작업 시작", llm))
    assert (it.command, it.via) == ("start", "rule") and "규칙" in it.note
    it = asyncio.run(interpret("오늘 점심 뭐 먹지", llm))
    assert it.command is None


def test_llm_robot_numbers():
    llm = FakeLlm((True, "pause", [2, 9], "2호기를 잠시 세우라는 말"))
    it = asyncio.run(interpret("두 번째 녀석 잠깐 쉬게 해", llm, NAMES))
    assert it.robots == ["mechdog-02"]          # 없는 9번은 버림
    assert llm.calls[0][1] == NAMES             # LLM 에 로봇 이름표를 같이 줌
    llm = FakeLlm((True, "start", [2], "시작"))
    assert asyncio.run(interpret("2호기 작업 시작", llm, NAMES)).robots == []   # 시작은 공정 전체

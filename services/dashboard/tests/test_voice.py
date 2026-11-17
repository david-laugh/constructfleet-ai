import asyncio

from dashboard.voice import interpret, match_rules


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

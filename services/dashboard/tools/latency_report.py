"""음성 지연 측정 요약: data/latency.jsonl → 명령별 횟수·중앙값·p90·최대 (ms).

    python tools/latency_report.py            # 전체
    python tools/latency_report.py --since 2026-11-18T09:00
"""
from __future__ import annotations

import argparse
import json
import statistics
from collections import defaultdict
from pathlib import Path

DEFAULT = Path(__file__).resolve().parent.parent / "data" / "latency.jsonl"
SEGS = [("total_ms", "총(말 끝→결과)"), ("finalize", "말 끝→확정(STT)"), ("interpret", "해석(왕복)"),
        ("server_ms", "해석(서버)"), ("robot_ack", "로봇 응답"), ("first_text", "말 시작→첫 글자"), ("mic_open", "마이크 열림")]


def pct(xs: list[float], p: float) -> float:
    xs = sorted(xs)
    k = (len(xs) - 1) * p
    lo, hi = int(k), min(int(k) + 1, len(xs) - 1)
    return xs[lo] + (xs[hi] - xs[lo]) * (k - lo)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--file", default=str(DEFAULT))
    ap.add_argument("--since", default="", help="이 시각(ISO, UTC) 이후 기록만")
    a = ap.parse_args()
    rows = [json.loads(l) for l in Path(a.file).read_text(encoding="utf-8").splitlines() if l.strip()]
    rows = [r for r in rows if r.get("t", "") >= a.since]
    if not rows:
        print("기록 없음")
        return
    groups: dict[str, list[dict]] = defaultdict(list)
    for r in rows:
        groups[(r.get("label") or "명령 아님") + (" (말 도중 전송)" if r.get("ref") == "speech" else "")].append(r)
    groups["전체"] = rows
    for name, rs in groups.items():
        print(f"\n[{name}] {len(rs)}회 · 인식 경로: " +
              ", ".join(f"{k} {sum(1 for r in rs if r.get('via') == k)}" for k in ("rule", "llm", "none")))
        print(f"  {'구간':<18}{'중앙값':>8}{'p90':>8}{'최대':>8}  (ms)")
        for key, label in SEGS:
            xs = [v for r in rs if (v := (r if key == "total_ms" else r.get("segments") or {}).get(key)) is not None]
            if xs:
                print(f"  {label:<18}{statistics.median(xs):>8.0f}{pct(xs, .9):>8.0f}{max(xs):>8.0f}  (n={len(xs)})")


if __name__ == "__main__":
    main()

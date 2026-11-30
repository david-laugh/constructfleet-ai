"""yolo26 도구 공통 설정 — 경로, 클래스, Edge Impulse 프로젝트.

데이터는 Git 밖(`data/` 는 .gitignore)에 둔다. 위치를 바꾸려면 환경변수 DG_VISION_DIR 을 준다.
"""
from __future__ import annotations

import json
import os
import urllib.error
import urllib.request
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
VISION = Path(os.environ.get("DG_VISION_DIR", REPO / "data" / "vision"))
EI_DIR = VISION / "ei-dataset"      # Edge Impulse 에서 내려받은 사진 + meta.json
DS_DIR = VISION / "yolo-ds"         # 전처리별 YOLO 데이터셋
RUNS_DIR = VISION / "yolo-runs"     # 학습 결과, summary.json
STUDY_DIR = VISION / "prep-study"   # 16가지 전처리 비교 결과

# 기본은 blade 제외 6클래스 (11/27 팀장님 결정: 마커로 대체 예정).
# DG_WITH_BLADE=1 이면 blade 를 넣은 7클래스 — 데이터셋/결과 이름에 "_blade" 가 붙어 6클래스 결과와 섞이지 않는다.
WITH_BLADE = os.environ.get("DG_WITH_BLADE") == "1"
CLASSES = ["ball", "doll", "robot", "material", "cone", "box"] + (["blade"] if WITH_BLADE else [])
CLS_TAG = "_blade" if WITH_BLADE else ""

EI_PROJECT = 1164947
EI_BASE = "https://studio.edgeimpulse.com/v1"
EI_KEY_FILE = REPO / "data" / "secrets" / "edge_impulse.key"  # Git 에 올리지 않는다. 내용을 출력하지 않는다


def ei_key() -> str:
    k = EI_KEY_FILE.read_text(encoding="utf-8").strip()
    if not k:
        raise SystemExit(f"API key 가 비어 있음: {EI_KEY_FILE}")
    return k


def ei_get(path: str, timeout: int = 60) -> dict:
    """Edge Impulse API GET (읽기 전용)."""
    req = urllib.request.Request(EI_BASE + path, headers={"x-api-key": ei_key(), "Accept": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.load(r)
    except urllib.error.HTTPError as e:
        return {"success": False, "http": e.code, "error": e.read().decode(errors="replace")[:300]}


def f1(tp: int, fp: int, fn: int) -> tuple[float, float, float]:
    p = tp / (tp + fp) if tp + fp else 0.0
    r = tp / (tp + fn) if tp + fn else 0.0
    return (round(2 * p * r / (p + r), 3) if p + r else 0.0), round(p, 3), round(r, 3)

"""건물 도면 이미지 → 자재 배치 초안 (Gemini). 2026-11-29.

흐름: 지도 편집의 배경 PNG(건물 도면)를 Gemini 에 보내면, 정해진 수량 안에서 "어느 위치에 어떤 자재를 가져다 둘지"와
"호퍼에서 받은 자재를 떨굴 구역"을 고른다. 결과는 편집기에 **초안**으로 올라가고, 사람이 고친 뒤 저장·적용한다.
Gemini 는 위치를 고르기만 한다: 좌표 변환·수량 제한·지도 밖/장애물 검사는 여기(parse_plan)와 maps.validate 가 한다.

수량 (최대, 다 쓰지 않아도 됨): 나무 자재(wood) 3 · 나무 자재 박스(box) 2 · 투하 구역(drop) 2
좌표: Gemini 는 도면 이미지 기준 비율 좌표 u, v (0~1, 왼쪽 위 원점, v 아래로) 를 준다. 배경 PNG 는 지도 가로×세로에
맞춰 늘려 그리므로 (editor.js), 지도 좌표는 x = u·W, y = (1 − v)·H.
만드는 항목:
    wood / box → target(목표 시공 구역) 사각형, material_type = wood | box   (자재를 가져다 둘 곳)
    drop       → storage(Stockpile Area) 자세, heading = 입구 방향          (호퍼에서 받은 자재를 붓는 곳)
id 는 모두 "ai-" 로 시작한다 (다시 돌리면 이전 초안만 바꾼다).
"""
from __future__ import annotations

import asyncio
import base64
import json
import os
import re
from pathlib import Path

from dashboard.maps import POSE_WIDTH, clean_item, overlap, polygon_of, pose_corners
from dashboard.voice import gemini_key

LIMITS = {"wood": 3, "box": 2, "drop": 2}
SIZE_M = {"wood": (0.20, 0.10), "box": (0.20, 0.20)}     # 가로·세로 [m], 놓는 자리 크기 (임시값)
NAMES = {"wood": "나무 자재", "box": "자재 박스", "drop": "투하 구역"}
AI_PREFIX = "ai-"

SYSTEM = f"""너는 소형 건설 현장 시연의 자재 배치 담당이다. 입력은 실제 건물 도면 이미지 한 장이다.
로봇들이 호퍼에서 자재를 받아 옮긴다. 도면을 보고 다음을 정하라.

- wood: 나무 자재를 가져다 둘 위치. 최대 {LIMITS['wood']}개.
- box: 나무 자재 박스(여러 로봇이 함께 옮기는 큰 짐)를 가져다 둘 위치. 최대 {LIMITS['box']}개.
- drop: 호퍼에서 받은 자재를 떨굴 구역. 최대 {LIMITS['drop']}개. 로봇이 드나들 수 있는 넓은 빈 곳.

규칙:
- 수량은 최대값이다. 도면에 필요 없으면 적게 써도 된다. 필요 없는 것을 억지로 채우지 마라.
- 위치는 도면 이미지 기준 비율 좌표 u, v (0~1, 왼쪽 위가 0,0, u 오른쪽, v 아래쪽) 로, 놓을 자리의 가운데를 준다.
- 벽, 기둥, 계단, 문 열리는 자리 위에 두지 마라. 방 안이나 복도의 빈 바닥에 둔다.
- 자재는 그 자재가 쓰일 만한 공간(시공할 방, 벽 공사 위치 등) 가까이에 둔다. 자리끼리 겹치지 않게 떨어뜨린다.
- drop 의 heading_deg 는 로봇이 들어오는 입구 쪽 방향이다 (이미지 오른쪽 0, 위쪽 90, 반시계).
- reason 에 왜 그 자리인지 한 문장(한국어)으로 적는다. summary 에 전체 배치 생각을 두세 문장으로 적는다.
"""

SCHEMA = {
    "type": "object",
    "properties": {
        "summary": {"type": "string"},
        "placements": {
            "type": "array",
            "items": {
                "type": "object",
                "properties": {
                    "type": {"type": "string", "enum": ["wood", "box", "drop"]},
                    "u": {"type": "number"},
                    "v": {"type": "number"},
                    "heading_deg": {"type": "number"},
                    "reason": {"type": "string"},
                },
                "required": ["type", "u", "v", "reason"],
            },
        },
    },
    "required": ["summary", "placements"],
}


# ------------------------------------------------------------------ 순수 변환 (테스트 대상)
def parse_plan(data: dict, width_m: float, height_m: float, existing: list[dict] | None = None) -> dict:
    """Gemini JSON → 편집기 항목. 수량 초과분은 버리고, 지도 밖으로 나가는 자리는 안으로 밀어 넣는다.
    반환 {"items", "summary", "notes"(자리별 이유), "warnings"}. existing: 지도에 이미 있는 항목 (장애물 검사)."""
    W, H = float(width_m), float(height_m)
    obstacles = [polygon_of(i) for i in (existing or []) if i.get("kind") == "obstacle" and polygon_of(i)]
    items, notes, warnings = [], [], []
    count = {k: 0 for k in LIMITS}
    for p in data.get("placements") or []:
        t = p.get("type")
        if t not in LIMITS:
            warnings.append(f"알 수 없는 종류 무시: {t}")
            continue
        if count[t] >= LIMITS[t]:
            warnings.append(f"{NAMES[t]} 최대 {LIMITS[t]}개 초과분 버림")
            continue
        try:
            u, v = float(p["u"]), float(p["v"])
        except (KeyError, TypeError, ValueError):
            warnings.append(f"{NAMES[t]} 좌표 없음 — 버림")
            continue
        if not (-0.05 <= u <= 1.05 and -0.05 <= v <= 1.05):
            warnings.append(f"{NAMES[t]} 좌표가 도면 밖 ({u:.2f}, {v:.2f}) — 버림")
            continue
        count[t] += 1
        n = count[t]
        x, y = u * W, (1.0 - v) * H
        name = f"{NAMES[t]} {n}"
        if t == "drop":
            half = POSE_WIDTH["storage"] / 2
            x, y = min(max(x, half), W - half), min(max(y, half), H - half)
            it = {"id": f"{AI_PREFIX}drop-{n}", "kind": "storage", "name": name, "shape": "pose", "x": x, "y": y,
                  "heading_deg": float(p.get("heading_deg") or 0.0) % 360, "width_m": POSE_WIDTH["storage"]}
        else:
            w, h = SIZE_M[t]
            x, y = min(max(x - w / 2, 0.0), W - w), min(max(y - h / 2, 0.0), H - h)
            it = {"id": f"{AI_PREFIX}{t}-{n}", "kind": "target", "name": name, "shape": "rect", "x": x, "y": y,
                  "w": w, "h": h, "material_type": t}
        it = clean_item(it)
        shape = pose_corners(it) if it["shape"] == "pose" else polygon_of(it)
        if any(overlap(shape, o) for o in obstacles):
            warnings.append(f"{name} 이(가) 장애물과 겹침 — 편집기에서 옮겨 주세요")
        for prev in items:
            if overlap(shape, pose_corners(prev) if prev["shape"] == "pose" else polygon_of(prev)):
                warnings.append(f"{name} 이(가) {prev['name']} 와 겹침")
        items.append(it)
        notes.append({"id": it["id"], "name": name, "reason": str(p.get("reason", ""))[:160]})
    if not items:
        warnings.append("배치된 자리가 없음")
    return {"items": items, "summary": str(data.get("summary", ""))[:400], "notes": notes, "warnings": warnings}


def merge_items(current: list[dict], new: list[dict]) -> list[dict]:
    """이전 AI 초안(id ai-*)만 새 초안으로 바꾸고, 사람이 그린 항목은 그대로 둔다."""
    return [i for i in current if not str(i.get("id", "")).startswith(AI_PREFIX)] + new


def decode_image(data_url_or_b64: str) -> tuple[bytes, str]:
    m = re.match(r"^data:(image/(?:png|jpeg));base64,(.*)$", data_url_or_b64 or "", re.S)
    mime, b64 = (m.group(1), m.group(2)) if m else ("image/png", data_url_or_b64 or "")
    raw = base64.b64decode(b64, validate=False)
    if len(raw) < 100:
        raise ValueError("도면 이미지가 없음")
    if len(raw) > 15 * 1024 * 1024:
        raise ValueError("도면 이미지가 너무 큼 (15 MB 이하)")
    return raw, mime


# ------------------------------------------------------------------ Gemini 호출
class GeminiPlanner:
    """키: voice.GeminiInterpreter 와 같음 (GEMINI_API_KEY 또는 data/secrets/gemini.json).
    모델: DASHBOARD_PLAN_MODEL, 기본 gemini-3.5-flash (도면 읽기라 lite 보다 큰 모델). 실패하면 FALLBACK 으로 한 번 더."""

    KEY_FILE = Path(__file__).resolve().parents[1] / "data" / "secrets" / "gemini.json"
    FALLBACK = "gemini-3.5-flash-lite"
    RETRY_WAIT_S = (3.0, 8.0)   # 503 / 429 일 때 같은 모델로 다시 묻기 전 대기 (2026-11-29: 두 모델 모두 503 high demand 를 냄)

    def __init__(self, model: str | None = None, timeout_s: float = 90.0):
        self.model = model or os.environ.get("DASHBOARD_PLAN_MODEL", "gemini-3.5-flash")
        self.timeout_s = timeout_s
        self.client = None
        self.error = ""
        key = gemini_key(self.KEY_FILE)
        if not key:
            self.error = "Gemini 키 없음 (GEMINI_API_KEY 환경변수 또는 data/secrets/gemini.json)"
            return
        try:
            from google import genai
            from google.genai import types
            self._types = types
            self.client = genai.Client(api_key=key, http_options=types.HttpOptions(timeout=int(timeout_s * 1000)))
        except Exception as e:  # 패키지 없음 등
            self.error = f"Gemini 사용 불가: {e}"

    @property
    def available(self) -> bool:
        return self.client is not None

    async def _ask(self, model: str, image: bytes, mime: str, width_m: float, height_m: float, extra: str = "") -> dict:
        types = self._types
        text = (f"도면은 현장 지도 가로 {width_m:.2f} m × 세로 {height_m:.2f} m 에 맞춰 깔린다 "
                f"(도면 비율이 달라도 늘려서 맞춘다). 자재 배치를 JSON 으로 답하라.") + (("\n" + extra) if extra else "")
        resp = await asyncio.wait_for(self.client.aio.models.generate_content(
            model=model,
            contents=[types.Part.from_bytes(data=image, mime_type=mime), text],
            config=types.GenerateContentConfig(system_instruction=SYSTEM, temperature=0,
                                               response_mime_type="application/json", response_json_schema=SCHEMA),
        ), self.timeout_s)
        return json.loads(resp.text or "")

    async def plan(self, image: bytes, mime: str, width_m: float, height_m: float,
                   existing: list[dict] | None = None, extra: str = "") -> dict:
        if not self.client:
            raise RuntimeError(self.error or "Gemini 없음")
        fails = []
        for model in dict.fromkeys([self.model, self.FALLBACK]):
            for wait in self.RETRY_WAIT_S + (None,):
                try:
                    data = await self._ask(model, image, mime, width_m, height_m, extra)
                    return parse_plan(data, width_m, height_m, existing) | {"model": model, "tried": fails}
                except asyncio.TimeoutError:
                    fails.append(f"{model} 시간 초과 ({self.timeout_s:.0f} s)")
                    break
                except ValueError:
                    fails.append(f"{model} 응답 해석 실패")
                    break
                except Exception as e:  # noqa: BLE001
                    msg = str(e)
                    fails.append(f"{model}: {msg[:100]}")
                    busy = "503" in msg or "UNAVAILABLE" in msg or "429" in msg
                    if not busy or wait is None:   # 키 오류 등은 다시 해도 같음 → 다음 모델
                        break
                    await asyncio.sleep(wait)      # 503 "high demand": 잠깐 뒤 다시
        raise RuntimeError(" / ".join(fails) or "Gemini 실패")

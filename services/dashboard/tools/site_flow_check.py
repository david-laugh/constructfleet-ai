"""도면 입력 흐름 점검 (12-02). 헤드리스 Chrome, 폭 390 px.

    1. 첫 화면: 현장 트윈이 비어 있고 '지도 입력' 버튼, 로봇 없음
    2. 시험 도면(SVG, 2.44 × 2.74 m, 고정 배치 + 목재 1·박스 2 설치 표시)을 올림 → 트윈에 도면, 목적지 없음
    3. --start: '작업 시작' → Gemini 도면 분석 → 목적지 원(반경 30 cm) → 공정 시작 (공정 상태 P0-06 이후로 넘어감)

    python tools/site_flow_check.py [--url http://127.0.0.1:8095/] [--start]
주의: --start 는 실제로 '작업 시작' 지시를 보낸다 (시뮬레이션 스택에서만 쓴다).
"""
from __future__ import annotations

import argparse
import asyncio
import json
import os
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from copilot_check import CHROME, Page  # noqa: E402

W, H = 2440, 2740   # mm


def test_svg() -> str:
    """시험 도면: 현장 테두리 = 2.44 × 2.74 m, 토공 구역·적치장·대기 구역과 자재 설치 표시 4개."""
    Y = lambda y: H - y  # noqa: E731  (도면은 위가 +y)
    def rect(x, y, w, h, fill, label):
        return (f'<rect x="{x}" y="{Y(y + h)}" width="{w}" height="{h}" fill="{fill}" stroke="#333" stroke-width="8"/>'
                f'<text x="{x + w / 2}" y="{Y(y + h / 2)}" font-size="90" text-anchor="middle" font-family="sans-serif">{label}</text>')
    def mark(x, y, kind):
        col = "#8d5524" if kind == "목재" else "#1f6feb"
        return (f'<circle cx="{x}" cy="{Y(y)}" r="70" fill="none" stroke="{col}" stroke-width="16"/>'
                f'<line x1="{x - 60}" y1="{Y(y) - 60}" x2="{x + 60}" y2="{Y(y) + 60}" stroke="{col}" stroke-width="16"/>'
                f'<line x1="{x - 60}" y1="{Y(y) + 60}" x2="{x + 60}" y2="{Y(y) - 60}" stroke="{col}" stroke-width="16"/>'
                f'<text x="{x}" y="{Y(y) - 100}" font-size="80" text-anchor="middle" fill="{col}" font-family="sans-serif">{kind} 설치</text>')
    body = [f'<rect x="0" y="0" width="{W}" height="{H}" fill="#fff" stroke="#000" stroke-width="20"/>',
            rect(200, 1100, 1200, 1200, "#f3e3c3", "토공 구역 (정리 후 자재 설치)"),
            rect(200, 2350, 1200, 300, "#eeeeee", "공 배출"),
            rect(100, 50, 1400, 450, "#eef6ee", "로봇 대기·블레이드"),
            rect(1880, 150, 440, 400, "#dde7f3", "호퍼"),
            rect(1500, 950, 850, 1600, "#f5f5f5", "자재·박스 적치"),
            mark(350, 2000, "목재"), mark(650, 1350, "박스"), mark(1100, 1950, "박스")]
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W // 2}" height="{H // 2}" viewBox="0 0 {W} {H}">'
            + "".join(body) + "</svg>")


async def run(url, out: Path, start: bool):
    import websockets
    out.mkdir(parents=True, exist_ok=True)
    (out / "test_drawing.svg").write_text(test_svg(), encoding="utf-8")
    exe = next(x for x in CHROME if os.path.exists(x))
    proc = subprocess.Popen([exe, "--headless=new", "--disable-gpu", "--remote-debugging-port=9339",
                             f"--user-data-dir={tempfile.mkdtemp(prefix='cf-site-')}", "about:blank"],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    r = {}
    try:
        for _ in range(50):
            try:
                tabs = json.loads(urllib.request.urlopen("http://127.0.0.1:9339/json", timeout=1).read())
                break
            except OSError:
                time.sleep(0.2)
        ws_url = next(t["webSocketDebuggerUrl"] for t in tabs if t.get("type") == "page")
        async with websockets.connect(ws_url, max_size=2 ** 26) as ws:
            p = Page(ws)
            await p.cmd("Page.enable")
            await p.cmd("Emulation.setDeviceMetricsOverride", width=390, height=844, deviceScaleFactor=2, mobile=True)
            await p.cmd("Page.navigate", url=url)
            await p.wait("!!window.__cfHello")
            await asyncio.sleep(1.0)
            r["editor_removed"] = await p.js("!document.querySelector('.modes') && !document.getElementById('editor')")
            r["empty_upload_button"] = await p.js("!!document.getElementById('siteUp') && !document.getElementById('twinMsg').classList.contains('hidden')")
            r["empty_no_robots"] = await p.js("document.querySelectorAll('#twinSvg .tw-robot').length === 0")
            await p.js("document.getElementById('twinView').scrollIntoView({block: 'center'})")
            await p.shot(out / "1_empty.png")
            svg = json.dumps(test_svg())
            await p.js(f"window.CFSiteUpload(new File([{svg}], '시험 도면.svg', {{type: 'image/svg+xml'}}))")
            await p.wait("!!document.querySelector('#twinSvg image')", timeout=20)
            await asyncio.sleep(1.0)
            r["drawing_shown"] = await p.js("!!document.querySelector('#twinSvg image') && document.getElementById('twinMsg').classList.contains('hidden')")
            r["no_goals_yet"] = await p.js("document.querySelectorAll('#twinSvg .tw-goal').length === 0")
            r["robots_localized_drawn"] = await p.js("document.querySelectorAll('#twinSvg .tw-robot').length")
            r["info"] = await p.js("document.getElementById('twinInfo').innerText")
            await p.shot(out / "2_drawing.png")
            if start:
                await p.js("document.querySelector('[data-cmd=start]').click()")
                await asyncio.sleep(0.4)
                await p.js("document.getElementById('yes').click()")
                t0 = time.time()
                await p.wait("document.querySelectorAll('#twinSvg .tw-goal').length > 0", timeout=120)
                r["gemini_s"] = round(time.time() - t0, 1)
                r["goals"] = await p.js("document.querySelectorAll('#twinSvg .tw-goal').length")
                r["plan_rows"] = await p.js("[...document.querySelectorAll('#planView li')].map(l => l.innerText.replace(/\\s+/g, ' '))")
                await p.wait("(() => { const s = (window.CFDash && CFDash.process && CFDash.process()) || {}; return s.state_id && !String(s.state_id).startsWith('P0'); })()", timeout=60)
                r["process_after"] = await p.js("JSON.stringify(((window.CFDash && CFDash.process && CFDash.process()) || {}).state_id)")
                await asyncio.sleep(1.0)
                await p.shot(out / "3_planned.png")
            r["log"] = await p.js("[...document.querySelectorAll('#log li, #log div')].slice(0, 14).map(l => l.innerText.replace(/\\s+/g, ' '))")
    finally:
        proc.terminate()
    print(json.dumps(r, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:8095/")
    ap.add_argument("--out", default=str(Path(__file__).resolve().parents[1] / "data" / "site_flow_check"))
    ap.add_argument("--start", action="store_true")
    a = ap.parse_args()
    asyncio.run(run(a.url, Path(a.out), a.start))

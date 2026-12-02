"""대시보드 휴대폰 화면 캡처 (디자인 변경 전후 비교용, 12-02). 헤드리스 Chrome, 390×844 터치 화면.

    python tools/ui_snap.py OUT_DIR [--width 390] [--url http://127.0.0.1:8095/]
남기는 것: page.png (페이지 전체), top.png (첫 화면), sheet_half.png (Copilot 반), sheet_card.png (텍스트 조회 응답)
조회만 보낸다 (로봇 명령 없음).
"""
from __future__ import annotations

import argparse
import asyncio
import base64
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


async def run(url, out: Path, width: int):
    import websockets
    out.mkdir(parents=True, exist_ok=True)
    exe = next(p for p in CHROME if os.path.exists(p))
    proc = subprocess.Popen([exe, "--headless=new", "--disable-gpu", "--remote-debugging-port=9334",
                             f"--user-data-dir={tempfile.mkdtemp(prefix='cf-snap-')}", "about:blank"],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        for _ in range(50):
            try:
                tabs = json.loads(urllib.request.urlopen("http://127.0.0.1:9334/json", timeout=1).read())
                break
            except OSError:
                time.sleep(0.2)
        wsurl = next(t["webSocketDebuggerUrl"] for t in tabs if t.get("type") == "page")
        async with websockets.connect(wsurl, max_size=2 ** 26) as ws:
            p = Page(ws)
            await p.cmd("Page.enable")
            await p.cmd("Emulation.setDeviceMetricsOverride", width=width, height=844, deviceScaleFactor=2, mobile=True)
            await p.cmd("Emulation.setTouchEmulationEnabled", enabled=True, maxTouchPoints=5)
            await p.cmd("Page.navigate", url=url)
            await p.wait("!!window.__cfHello && document.getElementById('wsBadge').classList.contains('ok')")
            await asyncio.sleep(2.0)
            await p.shot(out / "top.png")
            h = await p.js("Math.ceil(document.documentElement.scrollHeight)")
            r = await p.cmd("Page.captureScreenshot", format="png", captureBeyondViewport=True,
                            clip={"x": 0, "y": 0, "width": width, "height": h, "scale": 1})
            (out / "page.png").write_bytes(base64.b64decode(r["data"]))
            if await p.js("!!window.CFAssistant"):
                await p.tap("#cfFab")
                await asyncio.sleep(0.6)
                await p.shot(out / "sheet_half.png")
                await p.tap("#cfKbdBtn")
                await p.js("(() => { const i = document.getElementById('cfInput'); i.value = '3호기 상태 알려줘'; document.getElementById('cfSend').click(); })()")
                await p.wait("document.querySelectorAll('#cfHistory .cf-h.ai').length > 0", 20)
                await asyncio.sleep(0.8)
                await p.shot(out / "sheet_card.png")
            print(json.dumps({"out": str(out), "page_height": h, "hscroll": await p.js("document.documentElement.scrollWidth > innerWidth + 1")}))
    finally:
        proc.terminate()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--width", type=int, default=390)
    ap.add_argument("--url", default="http://127.0.0.1:8095/")
    a = ap.parse_args()
    asyncio.run(run(a.url, Path(a.out), a.width))


if __name__ == "__main__":
    main()

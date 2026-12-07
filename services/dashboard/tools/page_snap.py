"""대시보드 하위 페이지 휴대폰 캡처 (12-02 디자인 통일 전후 비교). 헤드리스 Chrome, 폭 390 px 터치 화면.

    python tools/page_snap.py OUT_DIR [--width 390] [--base http://127.0.0.1:8095]
페이지마다 전체 길이 캡처 (mission.png, cameras.png, infra.png) + 가로 스크롤 여부. 아무 명령도 보내지 않음.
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

PAGES = {"mission": "/mission", "cameras": "/cameras", "infra": "/infra"}


async def run(base, out: Path, width: int):
    import websockets
    out.mkdir(parents=True, exist_ok=True)
    exe = next(p for p in CHROME if os.path.exists(p))
    proc = subprocess.Popen([exe, "--headless=new", "--disable-gpu", "--remote-debugging-port=9335",
                             f"--user-data-dir={tempfile.mkdtemp(prefix='cf-pages-')}", "about:blank"],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    res = {}
    try:
        for _ in range(50):
            try:
                tabs = json.loads(urllib.request.urlopen("http://127.0.0.1:9335/json", timeout=1).read())
                break
            except OSError:
                time.sleep(0.2)
        wsurl = next(t["webSocketDebuggerUrl"] for t in tabs if t.get("type") == "page")
        async with websockets.connect(wsurl, max_size=2 ** 26) as ws:
            p = Page(ws)
            await p.cmd("Page.enable")
            await p.cmd("Runtime.enable")
            await p.cmd("Emulation.setDeviceMetricsOverride", width=width, height=844, deviceScaleFactor=2, mobile=True)
            for name, path in PAGES.items():
                await p.cmd("Page.navigate", url=base + path)
                await asyncio.sleep(4.0)
                h = await p.js("Math.ceil(document.documentElement.scrollHeight)")
                r = await p.cmd("Page.captureScreenshot", format="png", captureBeyondViewport=True,
                                clip={"x": 0, "y": 0, "width": width, "height": min(h, 6000), "scale": 1})
                (out / f"{name}.png").write_bytes(base64.b64decode(r["data"]))
                res[name] = {"height": h, "hscroll": await p.js("document.documentElement.scrollWidth > innerWidth + 1")}
        print(json.dumps(res))
    finally:
        proc.terminate()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--width", type=int, default=390)
    ap.add_argument("--base", default="http://127.0.0.1:8095")
    a = ap.parse_args()
    asyncio.run(run(a.base, Path(a.out), a.width))


if __name__ == "__main__":
    main()

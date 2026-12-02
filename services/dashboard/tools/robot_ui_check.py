"""로봇 상태 1×4 버튼 + 상세 팝업 검증 (12-02). 헤드리스 Chrome, 폭 320 / 390 px 터치 화면. 조회만 (명령 없음).

    python tools/robot_ui_check.py [--url http://127.0.0.1:8095/] [--out DIR]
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


async def one(p: Page, url, width, out: Path):
    r = {}
    await p.cmd("Emulation.setDeviceMetricsOverride", width=width, height=844, deviceScaleFactor=2, mobile=True)
    await p.cmd("Page.navigate", url=url)
    await p.wait("!!window.__cfHello && document.querySelectorAll('#robots .rbtn').length === 4")
    await asyncio.sleep(1.5)
    r["one_row"] = await p.js("""(() => { const b = [...document.querySelectorAll('#robots .rbtn')].map(e => e.getBoundingClientRect());
        return b.every(x => Math.abs(x.top - b[0].top) < 1) && b.every(x => Math.abs(x.width - b[0].width) < 1); })()""")
    r["button_h_w"] = await p.js("(() => { const x = document.querySelector('#robots .rbtn').getBoundingClientRect(); return [Math.round(x.height), Math.round(x.width)]; })()")
    r["labels"] = await p.js("[...document.querySelectorAll('#robots .rbtn')].map(e => e.innerText.trim())")
    r["no_hscroll"] = await p.js("document.documentElement.scrollWidth <= innerWidth + 1")
    r["name_not_clipped"] = await p.js("[...document.querySelectorAll('#robots .rb-name')].every(e => e.scrollWidth <= e.clientWidth + 1)")
    await p.js("document.getElementById('robots').scrollIntoView({block: 'center'})")
    await asyncio.sleep(0.3)
    await p.shot(out / f"robots_{width}.png")
    await p.tap("#r-mechdog-03")
    await asyncio.sleep(0.6)
    r["popup_open"] = await p.js("!document.getElementById('rdBack').classList.contains('hidden')")
    r["popup_width_ratio"] = await p.js("Math.round(document.querySelector('.rd').getBoundingClientRect().width / innerWidth * 100)")
    r["selected"] = await p.js("document.getElementById('r-mechdog-03').classList.contains('sel')")
    r["popup_title"] = await p.js("document.getElementById('rdTitle').innerText + ' / ' + document.getElementById('rdId').innerText")
    a1 = await p.js("[...document.querySelectorAll('#rdBody .rd-row')].map(x => x.innerText.replace(/\\s+/g, ' ')).join(' | ')")
    await asyncio.sleep(2.5)
    a2 = await p.js("[...document.querySelectorAll('#rdBody .rd-row')].map(x => x.innerText.replace(/\\s+/g, ' ')).join(' | ')")
    r["popup_rows"] = a2
    r["live_updates"] = a1 != a2
    r["stop_reachable_with_popup"] = await p.js("""(() => { const b = document.getElementById('btnStop').getBoundingClientRect();
        const e = document.elementFromPoint(b.left + b.width / 2, b.top + b.height / 2); return !!e && !!e.closest('#btnStop'); })()""")
    await p.shot(out / f"popup_{width}.png")
    await p.js("document.getElementById('rdBack').dispatchEvent(new MouseEvent('click', {bubbles: true}))")
    await asyncio.sleep(0.3)
    r["outside_tap_closes"] = await p.js("document.getElementById('rdBack').classList.contains('hidden')")
    await p.tap("#r-mechdog-01")
    await asyncio.sleep(0.3)
    await p.js("document.getElementById('rdDone').click()")
    await asyncio.sleep(0.3)
    r["close_button_closes"] = await p.js("document.getElementById('rdBack').classList.contains('hidden')")
    r["selection_moved"] = await p.js("document.getElementById('r-mechdog-01').classList.contains('sel') && !document.getElementById('r-mechdog-03').classList.contains('sel')")
    return r


async def run(url, out: Path):
    import websockets
    out.mkdir(parents=True, exist_ok=True)
    exe = next(x for x in CHROME if os.path.exists(x))
    proc = subprocess.Popen([exe, "--headless=new", "--disable-gpu", "--remote-debugging-port=9338",
                             f"--user-data-dir={tempfile.mkdtemp(prefix='cf-rui-')}", "about:blank"],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        for _ in range(50):
            try:
                tabs = json.loads(urllib.request.urlopen("http://127.0.0.1:9338/json", timeout=1).read())
                break
            except OSError:
                time.sleep(0.2)
        ws_url = next(t["webSocketDebuggerUrl"] for t in tabs if t.get("type") == "page")
        async with websockets.connect(ws_url, max_size=2 ** 26) as ws:
            p = Page(ws)
            await p.cmd("Page.enable")
            await p.cmd("Emulation.setTouchEmulationEnabled", enabled=True, maxTouchPoints=5)
            res = {w: await one(p, url, w, out) for w in (320, 390)}
        print(json.dumps(res, ensure_ascii=False, indent=1))
    finally:
        proc.terminate()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:8095/")
    ap.add_argument("--out", default=str(Path(__file__).resolve().parents[1] / "data" / "robot_ui_check"))
    a = ap.parse_args()
    asyncio.run(run(a.url, Path(a.out)))

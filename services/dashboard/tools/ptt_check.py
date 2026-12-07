"""누르고 말하기 연속 사용 검증 (12-02, iPhone 두 번째 말 인식 안 됨 수정 확인).

헤드리스 Chrome 에 가짜 SpeechRecognition 을 넣는다: start() 하면 onstart, stop() 하면 정해 둔 문장을 결과로 주고 onend.
같은 객체를 두 번 start() 하면 실패하게 만들어 (iOS WebKit 과 같은 조건) 매번 새 객체를 쓰는지 확인한다.
조회 문장만 보낸다 (로봇 명령 없음).

    python tools/ptt_check.py [--url http://127.0.0.1:8095/]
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

FAKE_SR = r"""
(() => {
  window.__said = [];
  class FakeSR {
    constructor() { this.used = false; this.lang = ""; this.interimResults = false; this.continuous = false; }
    start() {
      if (this.used) throw new Error("InvalidStateError: already used (WebKit-like)");
      this.used = true; this.on = true;
      setTimeout(() => this.onaudiostart && this.onaudiostart(), 10);
    }
    stop() {
      if (!this.on) return; this.on = false;
      const text = window.__said.shift() || "";
      setTimeout(() => {
        if (text && this.onresult) this.onresult({ results: [Object.assign([{ transcript: text }], { isFinal: true })] });
        this.onend && this.onend();
      }, 30);
    }
    abort() { this.on = false; setTimeout(() => this.onend && this.onend(), 10); }
  }
  window.SpeechRecognition = FakeSR; window.webkitSpeechRecognition = FakeSR;
})();
"""


async def run(url):
    import websockets
    exe = next(p for p in CHROME if os.path.exists(p))
    proc = subprocess.Popen([exe, "--headless=new", "--disable-gpu", "--remote-debugging-port=9337",
                             f"--user-data-dir={tempfile.mkdtemp(prefix='cf-ptt-')}", "about:blank"],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    res = {}
    try:
        for _ in range(50):
            try:
                tabs = json.loads(urllib.request.urlopen("http://127.0.0.1:9337/json", timeout=1).read())
                break
            except OSError:
                time.sleep(0.2)
        ws_url = next(t["webSocketDebuggerUrl"] for t in tabs if t.get("type") == "page")
        async with websockets.connect(ws_url, max_size=2 ** 25) as ws:
            p = Page(ws)
            await p.cmd("Page.enable")
            await p.cmd("Page.addScriptToEvaluateOnNewDocument", source=FAKE_SR)
            await p.cmd("Emulation.setDeviceMetricsOverride", width=390, height=844, deviceScaleFactor=2, mobile=True)
            await p.cmd("Page.navigate", url=url)
            await p.wait("!!window.CFAssistant && !!window.__cfHello")
            await asyncio.sleep(1)
            await p.tap("#cfFab")
            for i, text in enumerate(["3호기 상태 알려줘", "최근 오류 기록 보여줘", "1호기 위치 보여줘"]):
                n = await p.js("document.querySelectorAll('#cfHistory .cf-h.user').length")
                await p.js(f"window.__said.push({json.dumps(text)})")
                await p.js("""(() => { const b = document.getElementById('cfMic'), r = b.getBoundingClientRect();
                    b.dispatchEvent(new PointerEvent('pointerdown', {bubbles:true, clientX:r.left+30, clientY:r.top+30, pointerId:%d, pointerType:'touch'})); })()""" % (20 + i))
                await asyncio.sleep(0.4)
                listening = await p.js("document.getElementById('cfSheet').dataset.vstate")
                await p.js("""(() => { const b = document.getElementById('cfMic'), r = b.getBoundingClientRect();
                    b.dispatchEvent(new PointerEvent('pointerup', {bubbles:true, clientX:r.left+30, clientY:r.top+30, pointerId:%d, pointerType:'touch'})); })()""" % (20 + i))
                got = await p.wait(f"document.querySelectorAll('#cfHistory .cf-h.user').length > {n} && "
                                   "[...document.querySelectorAll('#cfHistory .cf-h.user')].pop().innerText", 20)
                res[f"say{i + 1}"] = {"text": text, "state_while_pressed": listening, "arrived": bool(got),
                                      "reply": await p.js("[...document.querySelectorAll('#cfHistory .cf-h.ai')].pop()?.innerText || ''")}
        print(json.dumps(res, ensure_ascii=False, indent=1))
    finally:
        proc.terminate()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:8095/")
    asyncio.run(run(ap.parse_args().url))

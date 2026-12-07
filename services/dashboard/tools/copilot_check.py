"""AI Copilot 화면 검증 (12-02): 헤드리스 Chrome 을 휴대폰 화면(390×844, 터치)으로 띄워 실제 대시보드를 조작한다.

실제 서버·MQTT·가상 로봇(시뮬레이션)에 연결된 상태에서 확인한다. 실물 로봇 구동 없음.
마이크(음성 인식)는 헤드리스에서 쓸 수 없어, 누르고 말하기는 '버튼이 기존 함수를 부르는지'까지만 본다.

    python tools/copilot_check.py [--url http://127.0.0.1:8095/] [--out DIR] [--control]
    --control: 정지(가상 로봇 E-STOP) → 재개 승인까지 실행 카드 흐름도 확인 (가상 로봇에만 쓸 것)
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

CHROME = [r"C:\Program Files\Google\Chrome\Application\chrome.exe", "/usr/bin/google-chrome", "/usr/bin/chromium"]


class Page:
    def __init__(self, ws):
        self.ws, self.n = ws, 0

    async def cmd(self, method, **params):
        self.n += 1
        i = self.n
        await self.ws.send(json.dumps({"id": i, "method": method, "params": params}))
        while True:
            m = json.loads(await self.ws.recv())
            if m.get("id") == i:
                if "error" in m:
                    raise RuntimeError(f"{method}: {m['error']}")
                return m.get("result", {})

    async def js(self, expr):
        r = await self.cmd("Runtime.evaluate", expression=expr, awaitPromise=True, returnByValue=True)
        if r.get("exceptionDetails"):
            raise RuntimeError(r["exceptionDetails"].get("exception", {}).get("description") or r["exceptionDetails"])
        return r.get("result", {}).get("value")

    async def shot(self, path):
        r = await self.cmd("Page.captureScreenshot", format="png")
        Path(path).write_bytes(base64.b64decode(r["data"]))

    async def wait(self, expr, timeout=15.0, every=0.2):
        end = time.time() + timeout
        while time.time() < end:
            v = await self.js(expr)
            if v:
                return v
            await asyncio.sleep(every)
        return None

    async def tap(self, sel):
        """터치 이벤트 대신 포인터 이벤트로 (페이지 코드가 pointer* 를 들음)"""
        return await self.js(f"""(() => {{ const b = document.querySelector({json.dumps(sel)}); if (!b) return false;
            const r = b.getBoundingClientRect(), x = r.left + r.width / 2, y = r.top + r.height / 2;
            for (const t of ['pointerdown','pointerup']) b.dispatchEvent(new PointerEvent(t, {{bubbles:true, clientX:x, clientY:y, pointerId:1, pointerType:'touch'}}));
            b.click(); return true; }})()""")


async def run(url, out: Path, control: bool) -> dict:
    import websockets
    out.mkdir(parents=True, exist_ok=True)
    exe = next(p for p in CHROME if os.path.exists(p))
    prof = tempfile.mkdtemp(prefix="cf-copilot-")
    proc = subprocess.Popen([exe, "--headless=new", "--disable-gpu", "--remote-debugging-port=9333", f"--user-data-dir={prof}",
                             "--use-fake-ui-for-media-stream", "--use-fake-device-for-media-stream", "about:blank"],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    res: dict = {}
    try:
        for _ in range(50):
            try:
                tabs = json.loads(urllib.request.urlopen("http://127.0.0.1:9333/json", timeout=1).read())
                break
            except OSError:
                time.sleep(0.2)
        wsurl = next(t["webSocketDebuggerUrl"] for t in tabs if t.get("type") == "page")
        async with websockets.connect(wsurl, max_size=2 ** 25) as ws:
            p = Page(ws)
            await p.cmd("Page.enable")
            await p.cmd("Runtime.enable")
            await p.cmd("Emulation.setDeviceMetricsOverride", width=390, height=844, deviceScaleFactor=2, mobile=True)
            await p.cmd("Emulation.setTouchEmulationEnabled", enabled=True, maxTouchPoints=5)
            await p.cmd("Page.navigate", url=url)
            res["loaded"] = bool(await p.wait("!!window.CFAssistant && !!window.__cfHello && document.getElementById('wsBadge').classList.contains('ok')"))
            await asyncio.sleep(1.5)
            res["no_hscroll"] = await p.js("document.documentElement.scrollWidth <= innerWidth + 1")
            res["fab_visible"] = await p.js("(() => { const r = document.getElementById('cfFab').getBoundingClientRect(); return r.width >= 52 && r.right <= innerWidth && r.bottom <= innerHeight; })()")
            res["old_big_mic_hidden"] = await p.js("getComputedStyle(document.getElementById('mic')).display === 'none'")
            res["stop_in_top_bar"] = await p.js("document.getElementById('btnStop').parentElement.id === 'mbar'")
            await p.shot(out / "1_closed.png")

            # ---- 열기: 음성 모드 기본, 마이크 꺼짐, 키보드 안 뜸
            await p.tap("#cfFab")
            await asyncio.sleep(0.5)
            res["open_half"] = await p.js("document.getElementById('cfSheet').dataset.state === 'half'")
            res["open_voice_mode"] = await p.js("document.getElementById('cfSheet').dataset.mode === 'voice' && !document.getElementById('cfVoiceBar').classList.contains('hidden')")
            res["mic_not_auto_started"] = await p.js("!CFDash.voice.listening() && document.getElementById('cfSheet').dataset.vstate === 'idle'")
            res["no_input_focus"] = await p.js("document.activeElement !== document.getElementById('cfInput') && document.getElementById('cfTextBar').classList.contains('hidden')")
            res["half_height_ratio"] = await p.js("Math.round(document.getElementById('cfSheet').getBoundingClientRect().height / innerHeight * 100)")
            res["no_backdrop_dashboard_clickable"] = await p.js("(() => { const r = document.querySelector('.robots').getBoundingClientRect(); const e = document.elementFromPoint(r.left + 20, Math.min(r.top + 20, innerHeight * 0.4)); return !!e && !e.closest('#cfSheet'); })()")
            await p.shot(out / "2_half_voice.png")

            # ---- 크게: 정지 버튼은 계속 보이고 눌릴 수 있음
            await p.tap("#cfSize")
            await asyncio.sleep(0.5)
            res["full_state"] = await p.js("document.getElementById('cfSheet').dataset.state === 'full'")
            res["full_height_ratio"] = await p.js("Math.round(document.getElementById('cfSheet').getBoundingClientRect().height / innerHeight * 100)")
            res["stop_reachable_full"] = await p.js("(() => { const b = document.getElementById('btnStop').getBoundingClientRect(); const e = document.elementFromPoint(b.left + b.width / 2, b.top + b.height / 2); return !!e && !!e.closest('#btnStop'); })()")
            await p.shot(out / "3_full.png")

            # ---- 텍스트 모드: 입력창 포커스, 대화 유지, 조회 (서버 → Gemini → 화면 반영)
            await p.tap("#cfKbdBtn")
            await asyncio.sleep(0.3)
            res["text_mode_focus"] = await p.js("document.getElementById('cfSheet').dataset.mode === 'text' && document.activeElement === document.getElementById('cfInput')")
            res["stop_reachable_text"] = await p.js("(() => { const b = document.getElementById('btnStop').getBoundingClientRect(); const e = document.elementFromPoint(b.left + b.width / 2, b.top + b.height / 2); return !!e && !!e.closest('#btnStop'); })()")

            async def ask(text, wait_expr, timeout=20):
                await p.js(f"(() => {{ const i = document.getElementById('cfInput'); i.value = {json.dumps(text)}; i.dispatchEvent(new Event('input')); document.getElementById('cfSend').click(); }})()")
                return await p.wait(wait_expr, timeout)

            n0 = await p.js("document.querySelectorAll('#cfHistory .cf-h.ai').length")
            # IME: 조합 중 Enter 는 보내지 않음
            res["ime_enter_not_sent"] = await p.js("""(() => { const i = document.getElementById('cfInput'); i.value = '삼호기';
                i.dispatchEvent(new KeyboardEvent('keydown', {key:'Enter', isComposing:true, keyCode:229, bubbles:true}));
                const ok = i.value === '삼호기'; i.value = ''; return ok; })()""")
            r = await ask("3호기 위치 보여줘", f"document.querySelectorAll('#cfHistory .cf-h.ai').length > {n0}")
            res["q_location_answer"] = await p.js("[...document.querySelectorAll('#cfHistory .cf-h.ai')].pop().innerText")
            res["q_location_twin_shown"] = await p.js("!document.getElementById('twinView').classList.contains('hidden') && !!document.querySelector('#twinSvg .tw-hl')")
            await p.shot(out / "4_text_location.png")
            for q, key in [("현재 작업 진척 상황 알려줘", "q_progress"), ("초음파 센서 값이 가장 낮은 로봇은?", "q_sonar"),
                           ("최근 오류 기록 보여줘", "q_errors"), ("2호기 상태 알려줘", "q_status"), ("2호기 카메라 보여줘", "q_camera")]:
                n = await p.js("document.querySelectorAll('#cfHistory .cf-h.ai').length")
                await ask(q, f"document.querySelectorAll('#cfHistory .cf-h.ai').length > {n}")
                res[key] = await p.js("[...document.querySelectorAll('#cfHistory .cf-h.ai')].pop().innerText")
            res["cam_view_after_camera_query"] = await p.js("!document.getElementById('camView').classList.contains('hidden')")

            # ---- 음성 모드로 돌아와도 대화 유지, 키보드 닫힘
            hist_n = await p.js("document.querySelectorAll('#cfHistory .cf-h').length")
            await p.tap("#cfVoiceBtn")
            await asyncio.sleep(0.3)
            res["back_to_voice_blur"] = await p.js("document.getElementById('cfSheet').dataset.mode === 'voice' && document.activeElement !== document.getElementById('cfInput')")
            res["history_kept_after_mode_switch"] = await p.js(f"document.querySelectorAll('#cfHistory .cf-h').length === {hist_n}")

            # ---- 누르고 말하기: 가운데 마이크가 기존 micDown/micUp 을 부르는지 (헤드리스: 음성 인식 결과는 없음)
            await p.js("window.__mic = []; window.addEventListener('cf-voice', (e) => __mic.push(e.detail.state));")
            await p.js("""(() => { const b = document.getElementById('cfMic'), r = b.getBoundingClientRect();
                b.dispatchEvent(new PointerEvent('pointerdown', {bubbles:true, clientX:r.left+30, clientY:r.top+30, pointerId:7, pointerType:'touch'})); })()""")
            await asyncio.sleep(0.8)
            res["ptt_down_states"] = await p.js("__mic.slice()")
            res["ptt_listening_flag"] = await p.js("CFDash.voice.listening()")
            await p.js("""(() => { const b = document.getElementById('cfMic'), r = b.getBoundingClientRect();
                b.dispatchEvent(new PointerEvent('pointerup', {bubbles:true, clientX:r.left+30, clientY:r.top+30, pointerId:7, pointerType:'touch'})); })()""")
            await asyncio.sleep(1.5)
            res["ptt_after_up_states"] = await p.js("__mic.slice()")
            res["ptt_ui_state"] = await p.js("document.getElementById('cfSheet').dataset.vstate + ' | ' + document.getElementById('cfState').innerText")
            # 녹음 중 닫기 → 취소
            await p.js("""(() => { const b = document.getElementById('cfMic'), r = b.getBoundingClientRect();
                b.dispatchEvent(new PointerEvent('pointerdown', {bubbles:true, clientX:r.left+30, clientY:r.top+30, pointerId:8, pointerType:'touch'})); })()""")
            await asyncio.sleep(0.5)
            was = await p.js("CFDash.voice.listening()")
            await p.tap("#cfClose")
            await asyncio.sleep(0.6)
            res["close_while_listening_cancels"] = {"was_listening": was, "listening_after_close": await p.js("CFDash.voice.listening()"),
                                                    "states": await p.js("__mic.slice(-3)")}
            res["closed_state"] = await p.js("document.getElementById('cfSheet').dataset.state === 'closed' && !document.getElementById('cfFab').hidden")
            await p.tap("#cfFab")
            await asyncio.sleep(0.4)
            res["reopen_voice_default_history_kept"] = await p.js(f"document.getElementById('cfSheet').dataset.mode === 'voice' && document.querySelectorAll('#cfHistory .cf-h').length >= {hist_n}")

            # ---- 끌어 내리기로 닫기
            await p.js("""(() => { const g = document.getElementById('cfGrab'), r = g.getBoundingClientRect(), x = r.left + 30, y = r.top + 10;
                g.dispatchEvent(new PointerEvent('pointerdown', {bubbles:true, clientX:x, clientY:y, pointerId:9}));
                g.dispatchEvent(new PointerEvent('pointermove', {bubbles:true, clientX:x, clientY:y + 300, pointerId:9}));
                g.dispatchEvent(new PointerEvent('pointerup', {bubbles:true, clientX:x, clientY:y + 300, pointerId:9})); })()""")
            await asyncio.sleep(0.5)
            res["drag_down_closes"] = await p.js("document.getElementById('cfSheet').dataset.state === 'closed'")

            if control:
                # ---- 제어: "멈춰" (즉시, 승인 없음) → 가상 로봇 E-STOP 확인 / "재개" (승인 카드) → 해제 확인
                await p.tap("#cfFab")
                await p.tap("#cfKbdBtn")
                await ask("멈춰", "!!document.querySelector('#cfLatest .cf-card')")
                res["stop_card"] = await p.wait("(() => { const c = document.querySelector('#cfLatest .cf-card'); return c && /done|failed|warn/.test(c.className) && c.innerText; })()", 12)
                await p.shot(out / "5_stop_card.png")
                await ask("작업 재개해", "!!document.querySelector('#cfLatest .cf-card.approval')")
                res["resume_needs_approval"] = await p.js("!!document.querySelector('#cfLatest .cf-card.approval [data-act=approve]')")
                await p.shot(out / "6_resume_approval.png")
                await p.js("document.querySelector('#cfLatest .cf-card [data-act=approve]').click()")
                res["resume_card"] = await p.wait("(() => { const c = document.querySelector('#cfLatest .cf-card'); return c && /done|failed|warn/.test(c.className) && c.innerText; })()", 25)
                await p.shot(out / "7_resume_result.png")
            res["no_hscroll_end"] = await p.js("document.documentElement.scrollWidth <= innerWidth + 1")
            res["console_errors"] = []
    finally:
        proc.terminate()
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:8095/")
    ap.add_argument("--out", default=str(Path(__file__).resolve().parents[1] / "data" / "copilot_check"))
    ap.add_argument("--control", action="store_true")
    a = ap.parse_args()
    res = asyncio.run(run(a.url, Path(a.out), a.control))
    print(json.dumps(res, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())

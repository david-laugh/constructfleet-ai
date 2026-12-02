"use strict";
// ConstructFleet Copilot (2026-12-02): 음성 우선 AI 관제 도우미 — 오른쪽 아래 버튼(FAB) + 아래에서 올라오는 시트.
//
// 새 명령 경로는 없다. 쓰는 것은 모두 기존 것:
//   음성      app.js 의 누르고 말하기 (브라우저 SpeechRecognition) → CFDash.voice.down/up/cancel, 상태는 "cf-voice" 이벤트
//   해석      서버 {type:"voice"} → voice.py interpret (정지 규칙 즉시 → Gemini → 규칙) → {type:"interpretation"}
//   로봇 제어 서버 {type:"command"} → server.execute (site/order, EMERGENCY_STOP …) — 승인은 이 시트의 실행 카드에서
//   조회      (위치·카메라·상태·진척·초음파·오류) 서버는 아무 MQTT 도 안 보냄: 이 파일이 대시보드 화면만 바꾼다
//   결과      서버 기록(log), 공정 상태(process), 로봇 텔레메트리(robot) — 확인된 것만 '완료'로 표시
// 정지 버튼은 시트 밖(위 막대)에 그대로 있고, 시트는 그 버튼을 가리지 않는 높이까지만 올라간다.
(() => {
  const D = window.CFDash;
  if (!D) return;
  const $ = (id) => document.getElementById(id);
  const esc = (t) => String(t ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  const now = () => Date.now();

  // ================================================================ AssistantContext — 대시보드 상태 (실시간 메시지에서)
  const Ctx = {
    mqtt: null, llm: null, ws: false, logs: [], poses: {},
    name(rid) { return ((D.cfg().robots || []).find((r) => r.robot_id === rid) || {}).name || rid; },
    ids() { return (D.cfg().robots || []).map((r) => r.robot_id); },
    online(rid) {
      const d = D.robots[rid], c = D.cfg();
      return !!d && (d.status || {}).connection !== "offline" && d.age_s !== null && d.age_s !== undefined && d.age_s < (c.stale_s || 10);
    },
    tel(rid) { return ((D.robots[rid] || {}).telemetry) || {}; },
    stage() { const p = D.process(); return p && p.state_id ? p.state_id.slice(0, 2) : null; },
    summary() {
      const ids = this.ids(), on = ids.filter((r) => this.online(r)).length, st = this.stage();
      return `관제 · ${st ? (D.STAGE_NAME[st] || st) : "공정 없음"} · 로봇 ${on}/${ids.length} · MQTT ${this.mqtt ? "연결" : "끊김"}`;
    },
  };
  function onDash(m) {
    if (m.type === "hello") {
      Ctx.mqtt = !!m.mqtt; Ctx.llm = !!m.llm; Ctx.ws = true;
      Ctx.logs = (m.log || []).slice(-200); Object.assign(Ctx.poses, m.poses || {});
    } else if (m.type === "mqtt") Ctx.mqtt = !!m.ok;
    else if (m.type === "log") { Ctx.logs.push(m); if (Ctx.logs.length > 300) Ctx.logs.shift(); Cards.onLog(m); }
    else if (m.type === "pose") Ctx.poses[m.robot_id] = m.data;
    else if (m.type === "process") Cards.onProcess(m.data);
    else if (m.type === "robot") Cards.onRobot(m.robot_id);
    if (typeof Sheet !== "undefined") Sheet.header();
  }

  // ================================================================ DOM
  const ICON = {
    mic: '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M12 15a3 3 0 0 0 3-3V6a3 3 0 0 0-6 0v6a3 3 0 0 0 3 3Zm5-3a5 5 0 0 1-10 0H5a7 7 0 0 0 6 6.92V21h2v-2.08A7 7 0 0 0 19 12h-2Z"/></svg>',
    kbd: '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M3 6h18a1 1 0 0 1 1 1v10a1 1 0 0 1-1 1H3a1 1 0 0 1-1-1V7a1 1 0 0 1 1-1Zm1 2v8h16V8H4Zm2 1h2v2H6V9Zm3 0h2v2H9V9Zm3 0h2v2h-2V9Zm3 0h2v2h-2V9ZM7 13h10v2H7v-2Z"/></svg>',
    hist: '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M13 3a9 9 0 1 1-8.95 10h2.02A7 7 0 1 0 8 6.29V9H3V4h2v1.6A8.97 8.97 0 0 1 13 3Zm-1 5h2v4.59l3.2 3.2-1.4 1.42L12 13.4V8Z"/></svg>',
    send: '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M3 20.5 21 12 3 3.5 3 10l12 2-12 2v6.5Z"/></svg>',
    up: '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="m12 8-6 6 1.4 1.4L12 10.8l4.6 4.6L18 14z"/></svg>',
    down: '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="m12 16 6-6-1.4-1.4-4.6 4.6-4.6-4.6L6 10z"/></svg>',
    close: '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="m6.4 5 5.6 5.6L17.6 5 19 6.4 13.4 12l5.6 5.6-1.4 1.4-5.6-5.6L6.4 19 5 17.6 10.6 12 5 6.4z"/></svg>',
  };
  document.body.insertAdjacentHTML("beforeend", `
<button id="cfFab" class="cf-fab" type="button" aria-label="AI Copilot 열기" aria-haspopup="dialog">${ICON.mic}<span id="cfFabDot" class="cf-fab-dot hidden"></span></button>
<section id="cfSheet" class="cf-sheet" data-state="closed" data-mode="voice" role="dialog" aria-modal="false" aria-label="ConstructFleet Copilot" hidden>
  <div id="cfGrab" class="cf-grab"><div class="cf-handle"></div>
    <header class="cf-head">
      <div class="cf-head-main"><b>ConstructFleet Copilot</b> <span id="cfLlm" class="cf-pill"></span>
        <div id="cfCtx" class="cf-ctx"></div></div>
      <button id="cfSize" class="cf-ibtn" type="button" aria-label="크게 보기">${ICON.up}</button>
      <button id="cfClose" class="cf-ibtn" type="button" aria-label="닫기">${ICON.close}</button>
    </header>
  </div>
  <div id="cfBody" class="cf-body">
    <div id="cfVoiceView" class="cf-voice">
      <div id="cfPrompt" class="cf-prompt">무엇을 도와드릴까요?</div>
      <div id="cfState" class="cf-state" aria-live="polite"></div>
      <canvas id="cfWave" class="cf-wave hidden" width="600" height="80" aria-hidden="true"></canvas>
      <div id="cfTranscript" class="cf-transcript"></div>
      <div id="cfLatest" class="cf-latest"></div>
    </div>
    <ol id="cfHistory" class="cf-history hidden" aria-label="대화 내역"></ol>
  </div>
  <footer id="cfVoiceBar" class="cf-bar">
    <button id="cfHistBtn" class="cf-ibtn big" type="button" aria-label="대화 내역" aria-pressed="false">${ICON.hist}</button>
    <button id="cfMic" class="cf-mic" type="button" aria-label="누르고 말하기 (누르고 있는 동안 듣기)">${ICON.mic}</button>
    <button id="cfKbdBtn" class="cf-ibtn big" type="button" aria-label="키보드로 입력">${ICON.kbd}</button>
  </footer>
  <footer id="cfTextBar" class="cf-bar text hidden">
    <button id="cfVoiceBtn" class="cf-ibtn big" type="button" aria-label="음성으로 돌아가기">${ICON.mic}</button>
    <textarea id="cfInput" rows="1" maxlength="200" placeholder="명령이나 질문 입력 (예: 3호기 상태 알려줘)" enterkeyhint="send" aria-label="명령 입력"></textarea>
    <button id="cfSend" class="cf-send" type="button" aria-label="보내기">${ICON.send}</button>
  </footer>
</section>`);

  // ================================================================ ConversationHistory — 같은 대화 (음성·텍스트 공용, 닫아도 유지)
  const Conv = {
    items: [],    // {kind:"user"|"ai"|"card", text, input, t, tone, card}
    add(item) { item.t = item.t || now(); this.items.push(item); if (this.items.length > 200) this.items.shift(); this.render(); return item; },
    render() {
      $("cfHistory").innerHTML = this.items.map((it) => {
        const t = new Date(it.t).toLocaleTimeString("ko-KR", { hour12: false });
        if (it.kind === "card") return `<li class="cf-h card">${Cards.html(it.card)}</li>`;
        const who = it.kind === "user" ? (it.input === "text" ? "입력" : "음성") : "Copilot";
        return `<li class="cf-h ${it.kind} ${it.tone || ""}"><span class="cf-h-meta">${who} · ${t}</span><div>${it.html || esc(it.text)}</div></li>`;
      }).join("") || `<li class="cf-h empty">대화 내역이 없습니다</li>`;
      Cards.bind($("cfHistory"));
      if (!$("cfHistory").classList.contains("hidden")) { const b = $("cfBody"); b.scrollTop = b.scrollHeight; }   // 최신(승인 카드)이 보이게
    },
  };

  // ================================================================ AudioWaveform — 실제 마이크 입력 크기 (녹음 중에만)
  // iPhone·iPad(WebKit): 파형용으로 마이크를 따로 열면 음성 인식과 충돌 → 파형을 쓰지 않음 (가짜 파형도 그리지 않음)
  const IOS = /iP(hone|ad|od)/.test(navigator.userAgent) || (navigator.platform === "MacIntel" && navigator.maxTouchPoints > 1);
  const Wave = {
    stream: null, ctx: null, raf: 0, broken: IOS,
    async start() {
      if (this.broken || !navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) return;
      try {
        this.stream = await navigator.mediaDevices.getUserMedia({ audio: { echoCancellation: true, noiseSuppression: true } });
      } catch (_) { this.stream = null; return; }        // 파형만 없음 (가짜 파형을 그리지 않음)
      if (Voice.state !== "listening") return this.stop();
      const AC = window.AudioContext || window.webkitAudioContext;
      this.ctx = new AC();
      const an = this.ctx.createAnalyser(); an.fftSize = 512;
      this.ctx.createMediaStreamSource(this.stream).connect(an);
      const buf = new Uint8Array(an.fftSize), cv = $("cfWave"), g = cv.getContext("2d");
      cv.classList.remove("hidden");
      const draw = () => {
        an.getByteTimeDomainData(buf);
        const W = cv.width, H = cv.height, n = 48, step = Math.floor(buf.length / n);
        g.clearRect(0, 0, W, H);
        g.fillStyle = getComputedStyle(cv).color;
        for (let i = 0; i < n; i++) {
          let peak = 0;
          for (let k = 0; k < step; k++) peak = Math.max(peak, Math.abs(buf[i * step + k] - 128));
          const h = Math.max(3, (peak / 128) * H * 1.6);
          g.fillRect(i * (W / n) + 2, (H - Math.min(H, h)) / 2, W / n - 4, Math.min(H, h));
        }
        this.raf = requestAnimationFrame(draw);
      };
      draw();
    },
    stop() {
      cancelAnimationFrame(this.raf);
      if (this.stream) this.stream.getTracks().forEach((t) => t.stop());
      if (this.ctx) this.ctx.close().catch(() => {});
      this.stream = this.ctx = null;
      $("cfWave").classList.add("hidden");
    },
  };

  // ================================================================ VoiceInput — 누르고 말하기 (기존 기능 그대로) + 화면 상태
  const ERR = {
    "not-allowed": ["마이크 권한이 거부되었습니다", "주소창의 마이크 권한을 허용한 뒤 다시 누르세요. 키보드로도 입력할 수 있습니다."],
    "service-not-allowed": ["이 페이지에서는 음성 인식을 쓸 수 없습니다", "HTTPS 또는 localhost 주소로 열어야 합니다. 키보드로 입력하세요."],
    "audio-capture": ["마이크를 찾을 수 없습니다", "마이크 연결을 확인하고 다시 누르세요."],
    "network": ["음성 인식 서버에 연결하지 못했습니다", "인터넷 연결을 확인하고 다시 누르세요."],
    "start-failed": ["음성 인식을 시작하지 못했습니다", "잠시 뒤 다시 누르세요."],
    "unsupported": ["이 브라우저는 음성 인식을 지원하지 않습니다", "Chrome 에서 열거나 키보드로 입력하세요."],
    "timeout": ["서버 응답이 없습니다", "서버 연결을 확인하고 다시 시도하세요. 정지 버튼은 그대로 쓸 수 있습니다."],
    "ws": ["서버와 연결이 끊겼습니다", "다시 연결되면 시도하세요. 정지 버튼은 그대로 쓸 수 있습니다."],
  };
  const STATE_TEXT = { idle: "", listening: "듣고 있습니다 — 손을 떼면 보냅니다 · 위로 밀면 취소",
    processing: "명령을 분석하고 있습니다…", approval: "승인을 기다립니다", executing: "실행 중 — 서버·로봇 응답을 기다립니다",
    completed: "", error: "" };
  const Voice = {
    state: "idle", timer: 0, err: null,
    set(state, extra) {
      this.state = state;
      const sh = $("cfSheet");
      sh.dataset.vstate = state;
      $("cfMic").classList.toggle("on", state === "listening");
      $("cfMic").disabled = state === "processing";
      $("cfSend").disabled = state === "processing";
      let txt = STATE_TEXT[state] || "";
      if (state === "error" && extra) txt = `<b>${esc(extra[0])}</b><br><span>${esc(extra[1])}</span>`;
      else txt = esc(txt);
      $("cfState").innerHTML = txt;
      $("cfState").className = "cf-state " + state;
      $("cfPrompt").classList.toggle("hidden", !(state === "idle" || state === "completed"));
      if (state === "listening") Wave.start(); else Wave.stop();
      clearTimeout(this.timer);
      if (state === "processing") this.timer = setTimeout(() => this.set("error", ERR.timeout), 12000);
      Launcher.update();
    },
    error(code) { this.set("error", ERR[code] || [`음성 인식 오류 (${code})`, "다시 누르세요."]); },
  };
  window.addEventListener("cf-voice", (e) => {
    const d = e.detail;
    if (d.state === "listening") { $("cfTranscript").textContent = ""; Voice.set("listening"); }
    else if (d.state === "interim") { if (Voice.state === "listening") $("cfTranscript").textContent = d.text; }
    else if (d.state === "processing") { $("cfTranscript").textContent = d.text; Voice.set("processing"); }
    else if (d.state === "cancelled") { $("cfTranscript").textContent = "녹음을 취소했습니다 (보내지 않음)"; Voice.set("idle"); }
    else if (d.state === "empty") { $("cfTranscript").textContent = "말소리를 듣지 못했습니다 — 다시 눌러 말하세요"; Voice.set("idle"); }
    else if (d.state === "error") {
      if (d.error === "audio-capture" && Wave.stream) Wave.broken = true;   // 파형용 마이크와 겹치는 기기: 다음부터 파형 끔
      Voice.error(d.error);
    }
  });
  // 가운데 마이크: 누르고 있는 동안 듣기 (기존과 같음). 누른 채 위로 90 px 이상 밀면 취소.
  let press = null;
  const mic = $("cfMic");
  mic.addEventListener("contextmenu", (e) => e.preventDefault());
  mic.addEventListener("pointerdown", (e) => {
    if (mic.disabled) return;
    if (!D.voice.supported) return Voice.error("unsupported");
    if (!window.isSecureContext) return Voice.error("service-not-allowed");
    e.preventDefault();
    try { mic.setPointerCapture(e.pointerId); } catch (_) {}
    press = { y: e.clientY, x: e.clientX, cancelled: false };
    D.voice.down();
  });
  mic.addEventListener("pointermove", (e) => {
    if (!press || press.cancelled) return;
    if (Math.hypot(e.clientX - press.x, e.clientY - press.y) > 90) { press.cancelled = true; D.voice.cancel(); }
  });
  const micRelease = () => { if (!press) return; const c = press.cancelled; press = null; if (!c) D.voice.up(); };
  mic.addEventListener("pointerup", micRelease);
  mic.addEventListener("pointercancel", () => { if (press) { press = null; D.voice.cancel(); } });

  // ================================================================ TextInput — 선택 입력 (같은 해석 경로, 같은 대화)
  const input = $("cfInput");
  function sendText() {
    const text = input.value.trim();
    if (!text || Voice.state === "processing") return;
    const ok = D.send({ type: "voice", text, uid: "t" + now().toString(36), input: "text" });
    if (!ok) return Voice.error("ws");
    input.value = ""; autosize();
    $("cfTranscript").textContent = text;
    Voice.set("processing");
  }
  function autosize() { input.style.height = "auto"; input.style.height = Math.min(120, input.scrollHeight) + "px"; }
  input.addEventListener("input", autosize);
  input.addEventListener("keydown", (e) => {
    // 한글 조합 중(isComposing / keyCode 229)의 Enter 는 글자 확정용: 보내지 않음
    if (e.key === "Enter" && !e.shiftKey && !e.isComposing && e.keyCode !== 229) { e.preventDefault(); sendText(); }
  });
  $("cfSend").onclick = sendText;

  // ================================================================ ActionCard — 로봇 제어 명령 (이해 ≠ 실행)
  const CHECK_ICON = { ok: "✓", warn: "!", bad: "✕" };
  const CARD_STATE = { approval: "승인 대기", executing: "실행 중", done: "완료 (확인됨)", sent: "전송됨 · 결과 확인 대기",
    warn: "전송됨 · 결과 확인 안 됨", failed: "실패", cancelled: "취소함" };
  const Cards = {
    list: [], seq: 0,
    create(m) {
      const c = { id: "c" + (++this.seq), command: m.command, label: m.label || D.LABEL[m.command] || m.command,
        robots: m.robots || [], text: m.text, via: m.via, uid: m.uid, immediate: !!m.immediate,
        state: m.immediate ? "executing" : "approval", notes: [], t0: now(), checks: this.checks(m) };
      c.p0 = D.process() ? { ...D.process() } : null;
      c.es0 = Ctx.ids().filter((r) => Ctx.tel(r).estop);     // 명령 전에 비상정지였던 로봇 (재개 확인용)
      this.list.push(c);
      if (c.immediate) this.watch(c);
      return c;
    },
    // 안전 검증 상태: 지금 대시보드가 아는 값으로 (막지는 않음 — 기존 절차 그대로, 실제 이동은 Bridge 게이트가 매번 검사)
    checks(m) {
      const out = [], ids = (m.robots && m.robots.length) ? m.robots : Ctx.ids();
      out.push(Ctx.mqtt ? ["ok", "MQTT 연결됨"] : ["bad", "MQTT 끊김 — 명령이 로봇·공정에 닿지 않습니다"]);
      const off = ids.filter((r) => !Ctx.online(r));
      out.push(off.length ? ["warn", `연결 안 됨: ${off.map((r) => Ctx.name(r)).join("·")}`] : ["ok", `대상 로봇 ${ids.length}대 연결됨`]);
      const es = ids.filter((r) => Ctx.tel(r).estop);
      if (es.length) out.push(["warn", `비상정지 걸림: ${es.map((r) => Ctx.name(r)).join("·")}`]);
      const p = D.process();
      if (m.command === "start") out.push(p && p.state_id === "P0-06" ? ["ok", "공정이 시작 지시를 기다리는 중"]
        : ["warn", `공정이 시작 지시를 기다리지 않음 (지금: ${p ? (p.state_name || p.state_id) : "공정 없음"})`]);
      if (m.command === "approve") out.push(p && p.state_id === "P1-05b" ? ["ok", "공정이 작업 승인을 기다리는 중"]
        : ["warn", `공정이 승인을 기다리지 않음 (지금: ${p ? (p.state_name || p.state_id) : "공정 없음"})`]);
      if (m.command === "stop") out.push(["ok", "정지는 확인 없이 즉시 실행 (안전 규칙)"]);
      if (["start", "approve", "resume"].includes(m.command)) out.push(["ok", "로봇 이동은 Bridge 안전 게이트가 매 명령 검사"]);
      return out;
    },
    approve(id) {
      const c = this.list.find((x) => x.id === id);
      if (!c || c.state !== "approval") return;
      const ok = D.send({ type: "command", command: c.command, source: "voice", text: c.text, robots: c.robots, uid: c.uid });
      if (!ok) { c.state = "failed"; c.notes.push("서버와 연결이 끊겨 보내지 못했습니다"); this.refresh(c); return; }
      D.latConfirmed(c.command);
      c.state = "executing"; c.t0 = now(); c.p0 = D.process() ? { ...D.process() } : null;
      this.watch(c); this.refresh(c);
    },
    cancel(id) {
      const c = this.list.find((x) => x.id === id);
      if (!c || c.state !== "approval") return;
      c.state = "cancelled"; this.refresh(c);
    },
    watch(c, ms) {
      clearTimeout(c.timer);
      c.timer = setTimeout(() => {
        if (c.state === "executing") { c.state = "failed"; c.notes.push("서버 기록이 오지 않았습니다 (연결 확인)"); }
        else if (c.state === "sent") { c.state = "warn"; c.notes.push(this.hint(c)); }
        this.refresh(c);
      }, ms || (c.command === "stop" ? 5000 : 20000));
      if (c.command === "status") setTimeout(() => this.refresh(c), 50);
    },
    hint(c) {
      if (c.command === "start") return "공정 엔진이 시작하지 않았습니다 — 지도가 적용됐는지, 시작 대기 단계인지 확인하세요";
      if (c.command === "approve") return "공정 엔진이 승인을 받지 않았습니다 — 작업 가능 승인 단계에서만 반영됩니다";
      if (c.command === "pause") return "일시정지는 지금 상태가 끝난 다음에 반영됩니다";
      return "결과를 확인하지 못했습니다";
    },
    // 서버 기록: "[음성] 작업 시작 → 전송" 같은 줄 (execute 의 note) — 우리 명령 직후의 것만
    onLog(m) {
      const t = now();                 // 받은 시각 (휴대폰과 서버 시계가 달라도 비교가 맞게)
      for (const c of this.list) {
        if (!["executing", "sent", "warn"].includes(c.state) || t < c.t0 - 1500) continue;
        const core = D.LABEL[c.command] || c.label;
        if (!m.text || !m.text.startsWith("[음성]") || !m.text.includes(core)) continue;
        c.notes.push(m.text.replace(/^\[음성\]\s*/, "서버: "));
        if (/실패/.test(m.text)) c.state = "failed";
        else if (c.command === "status") c.state = "done";
        else c.state = "sent";
        if (/분석 중/.test(m.text)) this.watch(c, 90000);   // 도면 분석(Gemini)은 20 초를 넘을 수 있음
        this.check(c); this.refresh(c);
      }
    },
    onProcess(p) { for (const c of this.list) if (["executing", "sent", "warn"].includes(c.state)) { this.check(c, p); this.refresh(c); } },
    onRobot() { for (const c of this.list) if (c.command === "stop" && ["executing", "sent"].includes(c.state)) { this.check(c); this.refresh(c); } },
    // 실제 반영 확인: 공정 상태 / 로봇 텔레메트리 (AI 가 이해했다는 것과 별개)
    check(c, p) {
      p = p || D.process() || {};
      const p0 = c.p0 || {};
      let ok = null;
      if (c.command === "start" && p0.state_id === "P0-06" && p.state_id && p.state_id !== "P0-06") ok = `공정 시작됨 → ${p.state_name || p.state_id}`;
      if (c.command === "approve" && p0.state_id === "P1-05b" && p.state_id && p.state_id !== "P1-05b") ok = `승인 반영 → ${p.state_name || p.state_id}`;
      if (c.command === "pause" && !c.robots.length && p.status === "paused") ok = "공정 일시정지 확인";
      if (c.command === "resume" && !c.robots.length && p0.status === "paused" && p.status && p.status !== "paused") ok = "공정 재개 확인";
      if (c.command === "resume" && !c.robots.length && !ok && c.es0 && c.es0.length) {   // 비상정지 해제는 텔레메트리로
        const on = c.es0.filter((r) => Ctx.online(r));
        if (on.length && on.every((r) => !Ctx.tel(r).estop))
          ok = `정지 해제 확인: ${on.map((r) => Ctx.name(r)).join("·")}` + (p.status === "paused" ? " (공정은 아직 일시정지)" : "");
      }
      if (c.command === "stop" || (c.robots.length && ["pause", "resume"].includes(c.command))) {
        const ids = c.robots.length ? c.robots : Ctx.ids();
        const want = c.command !== "resume";
        const hit = ids.filter((r) => Ctx.online(r) && !!Ctx.tel(r).estop === want);
        const on = ids.filter((r) => Ctx.online(r));
        if (on.length && hit.length === on.length)
          ok = `${want ? "비상정지" : "정지 해제"} 확인: ${hit.map((r) => Ctx.name(r)).join("·")}` + (on.length < ids.length ? ` (연결 안 됨 ${ids.length - on.length}대는 확인 못 함)` : "");
      }
      if (ok && c.state !== "done") { c.state = "done"; c.notes.push(ok); clearTimeout(c.timer); flash(document.querySelector(".stages")); }
    },
    html(c) {
      const robots = c.robots.length ? c.robots.map((r) => Ctx.name(r)).join("·") : "전체";
      const checks = c.checks.map(([k, t]) => `<li class="${k}"><i>${CHECK_ICON[k]}</i>${esc(t)}</li>`).join("");
      const notes = c.notes.map((t) => `<li>${esc(t)}</li>`).join("");
      return `<div class="cf-card ${c.state}" data-card="${c.id}">
        <div class="cf-card-top"><span class="cf-card-kind">로봇 제어</span><span class="cf-badge ${c.state}">${CARD_STATE[c.state]}</span></div>
        <div class="cf-card-cmd">${esc(c.label)}</div>
        <dl><dt>들은 말</dt><dd>“${esc(c.text)}”</dd><dt>이해</dt><dd>${c.via === "llm" ? "LLM" : "규칙"} · 대상 ${esc(robots)}</dd></dl>
        <ul class="cf-checks">${checks}</ul>
        ${notes ? `<ul class="cf-notes">${notes}</ul>` : ""}
        ${c.state === "approval" ? `<div class="cf-card-btns"><button class="cf-approve" data-act="approve">승인 · 실행</button><button class="secondary" data-act="cancel">취소</button></div>` : ""}
      </div>`;
    },
    bind(root) {
      root.querySelectorAll("[data-card] [data-act]").forEach((b) => {
        b.onclick = () => { const id = b.closest("[data-card]").dataset.card; b.dataset.act === "approve" ? this.approve(id) : this.cancel(id); };
      });
    },
    refresh(c) {
      document.querySelectorAll(`[data-card="${c.id}"]`).forEach((el) => { el.outerHTML = this.html(c); });
      Cards.bind(document);
      if (c === Latest.card) {
        Voice.set(c.state === "approval" ? "approval" : ["executing", "sent"].includes(c.state) ? "executing" : c.state === "failed" ? "error" : "completed",
          c.state === "failed" ? ["명령 실행 실패", c.notes[c.notes.length - 1] || "서버 기록을 확인하세요"] : undefined);
      }
      Launcher.update();
    },
    pending() { return this.list.some((c) => c.state === "approval"); },
  };

  // ================================================================ 조회 (화면만 바꾸고 답함 — 로봇 명령 아님)
  function flash(el) { if (!el) return; el.classList.remove("cf-flash"); void el.offsetWidth; el.classList.add("cf-flash"); }
  function reveal(el) {
    if (!el) return;
    const bar = $("mbar"), top = bar ? bar.getBoundingClientRect().bottom : 0;
    const y = el.getBoundingClientRect().top + scrollY - Math.max(0, top) - 8;
    scrollTo({ top: Math.max(0, y), behavior: "smooth" });
    flash(el);
  }
  function showView(view) {
    const b = document.querySelector(`.view-card .seg button[data-view="${view}"]`);
    if (b && !b.classList.contains("on")) b.click();
  }
  const fmt = (v, d = 2) => (typeof v === "number" ? v.toFixed(d) : "—");
  function robotLine(rid) {
    const d = D.robots[rid] || {}, t = d.telemetry || {}, p = Ctx.poses[rid], role = ((D.process() || {}).roles || {})[rid];
    if (!Ctx.online(rid)) return `<b>${esc(Ctx.name(rid))}</b>: 연결 안 됨${typeof d.age_s === "number" ? ` (마지막 ${Math.round(d.age_s)} s 전)` : ""}`;
    const parts = [`${t.state || "?"}${t.action ? " · " + t.action : ""}`,
      typeof t.sonar_cm === "number" && t.sonar_valid !== 0 ? `초음파 ${t.sonar_cm} cm` : "초음파 —",
      p && typeof p.x_m === "number" ? `위치 (${fmt(p.x_m)}, ${fmt(p.y_m)}) m` : "위치 없음",
      typeof t.battery_mv === "number" ? `${(t.battery_mv / 1000).toFixed(2)} V` : "배터리 값 없음"];
    if (t.estop) parts.push(`<span class="bad">비상정지 ${esc(t.estop_reason || "")}</span>`);
    if (role) parts.push(`역할 ${D.ROLE_NAME[role] || role}`);
    return `<b>${esc(Ctx.name(rid))}</b>: ${parts.join(" · ")}`;
  }
  const Q = {
    robot_status(rids) {
      const ids = rids.length ? rids : Ctx.ids();
      ids.forEach((r) => flash($("r-" + r)));
      reveal(rids.length === 1 ? $("r-" + rids[0]) : document.querySelector(".robots"));
      return { html: ids.map(robotLine).join("<br>"), tone: "" };
    },
    robot_location(rids) {
      if (!rids.length) return { text: "어느 로봇 위치를 볼까요? 예) “1호기 위치 보여줘”", tone: "warn" };
      showView("twin");
      const out = rids.map((r) => {
        const p = window.CFTwin && window.CFTwin.highlight(r);
        return p ? `${Ctx.name(r)}를 지도에 표시했습니다 (x ${fmt(p.x)} m, y ${fmt(p.y)} m)` : `${Ctx.name(r)}의 위치 정보가 없습니다 (위치 추정 안 됨)`;
      });
      reveal(document.querySelector(".view-card"));
      return { text: out.join("\n"), tone: out.some((t) => t.includes("없습니다")) ? "warn" : "" };
    },
    robot_camera(rids) {
      if (!rids.length) return { text: "어느 로봇 카메라를 볼까요? 예) “2호기 카메라 보여줘”", tone: "warn" };
      showView("cam");
      const rid = rids[0], r = (D.cfg().robots || []).find((x) => x.robot_id === rid) || {};
      reveal(document.querySelector(".view-card"));
      if (!r.camera_url) return { text: `${Ctx.name(rid)} 카메라 주소가 설정되지 않아 영상을 열 수 없습니다 (robots.json camera_url)`, tone: "warn" };
      D.camOn(rid, true);
      const tile = $("cam-" + rid);
      flash(tile);
      setTimeout(() => {   // 영상을 실제로 받았는지는 기존 카메라 칸의 오류 표시로 확인
        if (tile && tile.classList.contains("err")) Conv.add({ kind: "ai", text: `${Ctx.name(rid)} 카메라 영상을 받지 못했습니다 — 네트워크를 확인하세요`, tone: "warn" });
      }, 5000);
      return { text: `${Ctx.name(rid)} 카메라를 켰습니다 (영상 수신 중)`, tone: "" };
    },
    progress() {
      const p = D.process();
      reveal(document.querySelector(".stages"));
      if (!p) return { text: "공정 상태가 없습니다 (코디네이터가 실행 중인지 확인하세요)", tone: "warn" };
      const st = p.state_id ? p.state_id.slice(0, 2) : "";
      const zt = p.zones_total || [], zd = p.zones_done || [];
      const roles = Object.entries(p.roles || {}).map(([r, v]) => `${Ctx.name(r)} ${D.ROLE_NAME[v] || v}`).join(", ");
      return { html: `<b>${esc(D.STAGE_NAME[st] || st)}</b> 단계 · ${esc(p.state_name || p.state_id)} (${esc(D.PROC_STATUS[p.status] || p.status || "")})`
        + (zt.length ? `<br>자재 구역 ${zd.length}/${zt.length} 완료` : "") + (roles ? `<br>역할: ${esc(roles)}` : "")
        + (p.reason ? `<br><span class="muted">${esc(p.reason)}</span>` : ""), tone: p.status === "waiting_operator" ? "bad" : "" };
    },
    lowest_sonar() {
      const vals = Ctx.ids().filter((r) => Ctx.online(r)).map((r) => [r, Ctx.tel(r)])
        .filter(([, t]) => typeof t.sonar_cm === "number" && t.sonar_valid !== 0);
      if (!vals.length) return { text: "초음파 값을 보내는 로봇이 없습니다", tone: "warn" };
      vals.sort((a, b) => a[1].sonar_cm - b[1].sonar_cm);
      const [rid, t] = vals[0];
      reveal($("r-" + rid));
      return { html: `<b>${esc(Ctx.name(rid))}</b>가 ${t.sonar_cm} cm 로 가장 낮습니다`
        + (vals.length > 1 ? `<br><span class="muted">${vals.slice(1).map(([r, x]) => `${esc(Ctx.name(r))} ${x.sonar_cm} cm`).join(" · ")}</span>` : ""),
        tone: t.sonar_cm < 15 ? "warn" : "" };
    },
    recent_errors() {
      const errs = Ctx.logs.filter((l) => l.level === "warn" || l.level === "alarm").slice(-5).reverse();
      reveal(document.querySelector(".logcard"));
      if (!errs.length) return { text: "최근 경고·오류 기록이 없습니다", tone: "" };
      return { html: errs.map((l) => `<span class="muted">${esc(new Date(l.t).toLocaleTimeString("ko-KR", { hour12: false }))}</span> `
        + `<span class="${l.level === "alarm" ? "bad" : "warn"}">${esc(l.text)}</span>`).join("<br>"), tone: "warn" };
    },
  };

  // ================================================================ 해석 결과 (app.js 가 Copilot 에서 보낸 것만 넘겨 줌)
  const Latest = { card: null };
  function onInterpretation(m) {
    clearTimeout(Voice.timer);
    const inputKind = (m.uid || "").startsWith("t") ? "text" : "voice";
    Conv.add({ kind: "user", text: m.text, input: inputKind });
    const parts = [];
    if (/규칙으로 해석/.test(m.note || "")) parts.push(Conv.add({ kind: "ai", text: `LLM 을 쓰지 못해 규칙으로 해석했습니다 (${m.note.replace(/ → 규칙으로 해석$/, "")})`, tone: "warn" }));
    let card = null;
    if (m.command) {
      card = Cards.create(m);
      Conv.add({ kind: "card", card });
    }
    if (m.query && Q[m.query]) {
      let r;
      try { r = Q[m.query](m.query_robots || []); } catch (e) { r = { text: `화면을 바꾸지 못했습니다 (${e.message})`, tone: "bad" }; }
      parts.push(Conv.add({ kind: "ai", text: r.text, html: r.html, tone: r.tone }));
    }
    if (!m.command && !m.query) parts.push(Conv.add({ kind: "ai", text: `명령이나 조회로 이해하지 못했습니다${m.note ? " — " + m.note : ""}. 예) “3호기 위치 보여줘”, “작업 시작”`, tone: "warn" }));
    Latest.card = card;
    $("cfLatest").innerHTML = (card ? Cards.html(card) : "") + parts.map((it) =>
      `<div class="cf-reply ${it.tone || ""}">${it.html || esc(it.text).replace(/\n/g, "<br>")}</div>`).join("");
    Cards.bind($("cfLatest"));
    if (card) Cards.refresh(card); else Voice.set("completed");
    if (Sheet.state === "closed") Launcher.unread = true;
    Launcher.update();
  }

  // ================================================================ AssistantLauncher — 오른쪽 아래 버튼
  const Launcher = {
    unread: false,
    update() {
      const dot = $("cfFabDot"), pend = Cards.pending();
      dot.classList.toggle("hidden", !(pend || this.unread) || Sheet.state !== "closed");
      dot.classList.toggle("warn", pend);
      $("cfFab").setAttribute("aria-label", pend ? "AI Copilot 열기 — 승인 대기 명령 있음" : "AI Copilot 열기");
    },
  };
  $("cfFab").onclick = () => Sheet.open();   // 열기만 함 — 녹음은 마이크를 눌러야 시작

  // ================================================================ AssistantBottomSheet — 접힘 / 반 / 크게
  const sheet = $("cfSheet");
  const Sheet = {
    state: "closed", h: 0,
    vv() { const v = window.visualViewport; return v ? { h: v.height, top: v.offsetTop } : { h: innerHeight, top: 0 }; },
    // 정지 막대(#mbar) 아래까지만: 어떤 상태에서도 정지 버튼을 가리지 않는다
    reserve() { const b = $("mbar"); const r = b ? b.getBoundingClientRect() : null; return r && r.height ? Math.max(0, r.bottom) + 8 : 8; },
    heights() {
      const { h } = this.vv();
      const full = Math.max(240, Math.min(h * 0.9, h - this.reserve()));
      return { half: Math.min(full, Math.max(260, h * 0.42)), full };
    },
    apply(px, animate = true) {
      this.h = px;
      sheet.classList.toggle("dragging", !animate);
      const { h, top } = this.vv();
      sheet.style.bottom = Math.max(0, innerHeight - (h + top)) + "px";   // 가상 키보드 위에
      sheet.style.height = px + "px";
      const st = $("stage");
      if (st) st.style.paddingBottom = (this.state === "closed" ? 28 : px + 16) + "px";   // 시트 위로 대시보드를 끝까지 스크롤
    },
    set(state) {
      this.state = state;
      sheet.dataset.state = state;
      if (state === "closed") {
        if (D.voice.listening()) D.voice.cancel();   // 녹음 중에 닫으면 취소 (보내지 않음)
        input.blur();
        sheet.style.height = "0px";
        setTimeout(() => { if (this.state === "closed") sheet.hidden = true; }, 240);
        this.apply(0);
        $("cfFab").hidden = false;
        $("cfFab").focus({ preventScroll: true });
      } else {
        sheet.hidden = false;
        $("cfFab").hidden = true;
        if (state === "full") {   // 정지 막대를 맨 위에 붙여 두고 그 아래를 모두 씀 (85~90 %)
          const b = $("mbar"), r = b && b.getBoundingClientRect();
          if (r && r.height && r.top > 1) { const st = $("stage"); st.style.paddingBottom = innerHeight + "px"; scrollBy({ top: r.top, behavior: "instant" }); }
        }
        const H = this.heights();
        requestAnimationFrame(() => this.apply(state === "full" ? H.full : H.half));
        $("cfSize").innerHTML = state === "full" ? ICON.down : ICON.up;
        $("cfSize").setAttribute("aria-label", state === "full" ? "작게 보기" : "크게 보기");
      }
      Launcher.unread = state === "closed" ? Launcher.unread : false;
      Launcher.update();
    },
    open() { if (this.state === "closed") { Mode.set("voice"); this.set("half"); } },
    header() {
      $("cfCtx").textContent = Ctx.summary();
      const l = $("cfLlm");
      l.textContent = Ctx.llm ? "LLM 연결" : "LLM 꺼짐 · 규칙";
      l.className = "cf-pill " + (Ctx.llm ? "ok" : "warn");
    },
  };
  $("cfClose").onclick = () => Sheet.set("closed");
  $("cfSize").onclick = () => Sheet.set(Sheet.state === "full" ? "half" : "full");
  // 끌어서 크기 바꾸기 (손잡이·머리). 놓으면 가까운 상태로: 닫힘 / 반 / 크게
  let drag = null;
  $("cfGrab").addEventListener("pointerdown", (e) => {
    if (e.target.closest("button")) return;
    drag = { y: e.clientY, h: Sheet.h, t: now() };
    try { $("cfGrab").setPointerCapture(e.pointerId); } catch (_) {}
  });
  $("cfGrab").addEventListener("pointermove", (e) => {
    if (!drag) return;
    const H = Sheet.heights();
    Sheet.apply(Math.max(80, Math.min(H.full, drag.h + (drag.y - e.clientY))), false);
  });
  const dragEnd = (e) => {
    if (!drag) return;
    const H = Sheet.heights(), dy = drag.y - e.clientY, v = dy / Math.max(1, now() - drag.t);   // px/ms, + = 위로
    const hNow = Sheet.h; drag = null;
    if (Math.abs(dy) < 6) return Sheet.apply(Sheet.state === "full" ? H.full : H.half);   // 탭: 그대로
    if (v < -0.8 || hNow < H.half * 0.6) return Sheet.set("closed");
    if (v > 0.8 || hNow > (H.half + H.full) / 2) return Sheet.set("full");
    Sheet.set("half");
  };
  $("cfGrab").addEventListener("pointerup", dragEnd);
  $("cfGrab").addEventListener("pointercancel", dragEnd);
  const relayout = () => { if (Sheet.state !== "closed") { const H = Sheet.heights(); Sheet.apply(Sheet.state === "full" ? H.full : H.half); } };
  if (window.visualViewport) { visualViewport.addEventListener("resize", relayout); visualViewport.addEventListener("scroll", relayout); }
  addEventListener("resize", relayout);
  let scrollRaf = 0;
  addEventListener("scroll", () => { if (Sheet.state === "full" && !scrollRaf) scrollRaf = requestAnimationFrame(() => { scrollRaf = 0; relayout(); }); }, { passive: true });

  // ================================================================ 음성 / 텍스트 모드 (같은 대화)
  const Mode = {
    mode: "voice", hist: false,
    set(mode) {
      this.mode = mode;
      sheet.dataset.mode = mode;
      $("cfVoiceBar").classList.toggle("hidden", mode !== "voice");
      $("cfTextBar").classList.toggle("hidden", mode !== "text");
      this.history(mode === "text" ? true : false);
      if (mode === "text") { input.focus(); if (Sheet.state === "half") relayout(); }   // 텍스트 모드에서만 키보드
      else input.blur();                                                                // 음성으로 돌아오면 키보드 닫기
    },
    history(on) {
      this.hist = on;
      $("cfHistory").classList.toggle("hidden", !on);
      $("cfVoiceView").classList.toggle("hidden", on && this.mode === "voice" ? true : this.mode === "text");
      $("cfHistBtn").setAttribute("aria-pressed", String(on));
      if (on) Conv.render(); else $("cfBody").scrollTop = 0;
    },
  };
  $("cfKbdBtn").onclick = () => Mode.set("text");
  $("cfVoiceBtn").onclick = () => Mode.set("voice");
  $("cfHistBtn").onclick = () => { Mode.history(!Mode.hist); if (Mode.hist && Sheet.state === "half") Sheet.set("full"); };

  window.CFAssistant = { onInterpretation, open: () => Sheet.open(), close: () => Sheet.set("closed") };
  if (window.__cfHello) onDash(window.__cfHello);      // 이미 받은 처음 상태
  window.addEventListener("dash", (e) => onDash(e.detail));
  Voice.set("idle");
  Sheet.header();
  Conv.render();
})();

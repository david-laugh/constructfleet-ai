"use strict";
const $ = (id) => document.getElementById(id);
const LABEL = { start: "작업 시작", approve: "승인", pause: "일시정지", resume: "재개", stop: "정지",
  status: "로봇 상태", warmup: "준비운동", cancel: "시험 동작 취소" };
const NEED_CONFIRM = new Set(["start", "approve", "resume", "warmup"]);
const STAGES = ["P0", "P1", "P2", "P3", "P4", "P5", "P6"];

let ws = null, cfg = { robots: [], battery_v: { ok: 7.4, low: 7.0 }, stale_s: 10 };
const robots = {};
let pending = null;   // 확인 대기 중인 명령 {command, source, text}

// ---------------------------------------------------------------- 서버 연결
function connect() {
  ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onopen = () => badge("wsBadge", "서버 연결", true);
  ws.onclose = () => { badge("wsBadge", "서버 끊김", false); setTimeout(connect, 1500); };
  ws.onmessage = (e) => onMsg(JSON.parse(e.data));
}
function send(obj) {
  if (ws && ws.readyState === 1) { ws.send(JSON.stringify(obj)); return true; }
  addLog({ level: "alarm", text: "서버와 연결이 끊겨 명령을 못 보냈습니다", t: new Date().toISOString() });
  return false;
}
function badge(id, text, ok) {
  const b = $(id); b.textContent = text; b.className = "badge " + (ok === true ? "ok" : ok === false ? "bad" : "");
}

function onMsg(m) {
  window.dispatchEvent(new CustomEvent("dash", { detail: m }));   // 트윈·편집기도 같은 메시지를 받음
  if (m.type === "hello") {
    cfg = m.config;
    badge("mqttBadge", m.mqtt ? "MQTT 연결" : "MQTT 끊김", m.mqtt);
    badge("llmBadge", m.llm ? "LLM 켜짐" : "LLM 꺼짐 (규칙만)", m.llm ? true : null);
    buildRobots(); buildCams();
    Object.entries(m.robots).forEach(([id, d]) => updateRobot(id, d));
    showProcess(m.process);
    $("log").innerHTML = ""; m.log.forEach(addLog);
    showScenario(m.scenario);
  } else if (m.type === "robot") updateRobot(m.robot_id, m.data);
  else if (m.type === "process") showProcess(m.data);
  else if (m.type === "mqtt") badge("mqttBadge", m.ok ? "MQTT 연결" : "MQTT 끊김", m.ok);
  else if (m.type === "log") addLog(m);
  else if (m.type === "interpretation") onInterpretation(m);
  else if (m.type === "ack") onAck(m);
  else if (m.type === "scenario") showScenario(m.data);
}

// ---------------------------------------------------------------- 시험 동작 (서버 --scenario 일 때만)
const SCN_STATE = { idle: "대기", running: "진행 중", paused: "멈춤 — '다시 시작' 하면 이어서", done: "끝",
  failed: "실패 — 기록 확인", cancelled: "취소됨" };
function showScenario(s) {
  const box = $("scn"); if (!box) return;
  if (!s) { box.classList.add("hidden"); return; }
  box.classList.remove("hidden");
  box.className = "scn " + s.state;
  $("scnState").textContent = `${s.robot_id} · ${s.title ? s.title + " · " : ""}${SCN_STATE[s.state] || s.state}`;
  const ol = $("scnSteps"); ol.innerHTML = "";
  s.steps.forEach((name, i) => {
    const li = document.createElement("li"); li.textContent = name;
    if (i < s.index || s.state === "done") li.className = "done";
    else if (i === s.index && s.state !== "idle" && s.state !== "cancelled") li.className = "cur";
    ol.appendChild(li);
  });
}

// ---------------------------------------------------------------- 로봇 카드
function buildRobots() {
  $("robots").innerHTML = "";
  cfg.robots.forEach((r) => {
    const el = document.createElement("div");
    el.className = "robot off"; el.id = "r-" + r.robot_id;
    el.innerHTML = `<div class="top"><span>${r.name || r.robot_id} <span class="muted small">${r.robot_id}</span></span>
      <span class="tags"></span></div><div class="volt">— V</div><div class="meta">연결 기다리는 중</div>`;
    $("robots").appendChild(el);
  });
}
function updateRobot(id, d) {
  robots[id] = d;
  const el = $("r-" + id); if (!el) return;
  const tel = d.telemetry || {}, st = d.status || {};
  const online = st.connection !== "offline" && d.age_s !== null && d.age_s < cfg.stale_s;
  const v = typeof tel.battery_mv === "number" ? tel.battery_mv / 1000 : null;
  let cls = "off", stateText;
  if (!online) stateText = d.age_s === null ? "연결 기다리는 중" : `연결 끊김 (${Math.round(d.age_s)} s 전 마지막 응답)`;
  else {
    cls = v === null ? "ok" : v >= cfg.battery_v.ok ? "ok" : v >= cfg.battery_v.low ? "low" : "bad";
    stateText = `${tel.state || "?"}${tel.action ? " · " + tel.action : ""} · ${d.age_s.toFixed(1)} s 전` +
      (typeof tel.sonar_cm === "number" ? ` · 초음파 ${tel.sonar_cm} cm` : "");
  }
  el.className = "robot " + cls;
  el.querySelector(".volt").textContent = v === null ? "— V" :
    `${v.toFixed(2)} V` + (cls === "bad" ? " 교체!" : cls === "low" ? " 주의" : "");
  el.querySelector(".meta").textContent = stateText;
  el.querySelector(".tags").innerHTML = (d.fallen ? `<span class="tag fall">⚠ 넘어짐</span>` : "") +
    (tel.estop ? `<span class="tag estop">정지 ${tel.estop_reason || ""}</span>` : "");
  el.classList.toggle("fallen", !!d.fallen);
  showFalls();
}

// ---------------------------------------------------------------- 넘어짐 경고
// 넘어진 로봇이 있으면 WARNING 표지판을 띄운다. '확인' 은 지금 넘어진 로봇들만 숨김 — 다른 로봇이 넘어지거나
// 같은 로봇이 일어섰다가 다시 넘어지면 또 뜬다.
const fallAcked = new Set();
function showFalls() {
  const fallen = cfg.robots.filter((r) => robots[r.robot_id] && robots[r.robot_id].fallen);
  for (const id of [...fallAcked]) if (!fallen.some((r) => r.robot_id === id)) fallAcked.delete(id);
  const fresh = fallen.filter((r) => !fallAcked.has(r.robot_id));
  $("fallAlert").classList.toggle("hidden", fresh.length === 0);
  if (!fresh.length) return;
  $("fallText").textContent = fresh.map((r) => {
    const t = robots[r.robot_id].tilt_deg;
    return `${r.name || r.robot_id} 넘어짐` + (typeof t === "number" ? ` (기울기 ${t}°)` : "");
  }).join(" · ") + " — 주변 확인 후 세워 주세요";
}
$("fallAck").onclick = () => {
  cfg.robots.forEach((r) => { if (robots[r.robot_id] && robots[r.robot_id].fallen) fallAcked.add(r.robot_id); });
  showFalls();
};

// ---------------------------------------------------------------- 공정 단계
// 공정 엔진 status (process_mqtt --wait-orders 는 waiting_order·paused 도 보냄, 11-29)
const PROC_STATUS = { running: "진행 중", waiting_order: "지시 기다림", paused: "일시정지", waiting_operator: "관리자 판단 대기",
  waiting_robots: "로봇 기다림", done: "끝", stuck: "멈춤(진행 안 됨)" };
function showProcess(p) {
  const cur = p && p.state_id ? p.state_id.slice(0, 2) : null;
  const idx = STAGES.indexOf(cur);
  $("stages").innerHTML = STAGES.map((s, i) =>
    `<div class="stage ${i < idx ? "done" : i === idx ? "now" : ""}">${s}</div>`).join("");
  const st = p ? (PROC_STATUS[p.status] || p.status || "") : "";
  $("stageText").textContent = p ? `${p.state_id} · ${st} ${p.reason ? "· " + p.reason : ""}` : "공정 상태 없음";
}

// ---------------------------------------------------------------- 카메라
// ---------------------------------------------------------------- 카메라 4분할 (로봇마다 MJPEG 를 브라우저가 직접 받음)
let camFocus = null;
function buildCams() {
  $("camGrid").innerHTML = "";
  cfg.robots.forEach((r) => {
    const t = document.createElement("div");
    t.className = "cam-tile"; t.id = "cam-" + r.robot_id;
    t.innerHTML = `<img alt=""><div class="cam-msg"></div><div class="cam-label"><span class="cam-dot"></span><b></b></div>
      <button class="cam-toggle secondary small-btn">켜기</button>`;
    t.querySelector("b").textContent = r.name || r.robot_id;
    t.querySelector(".cam-toggle").onclick = (e) => { e.stopPropagation(); camOn(r.robot_id, !t.classList.contains("live")); };
    t.onclick = () => { camFocus = camFocus === r.robot_id ? null : r.robot_id; layoutCams(); };
    $("camGrid").appendChild(t);
    camOn(r.robot_id, false);
  });
  layoutCams();
}
function layoutCams() {
  $("camGrid").classList.toggle("focus", !!camFocus);
  document.querySelectorAll(".cam-tile").forEach((t) => t.classList.toggle("big", t.id === "cam-" + camFocus));
}
function camOn(id, on) {
  const r = cfg.robots.find((x) => x.robot_id === id), t = $("cam-" + id);
  if (!r || !t) return;
  const img = t.querySelector("img"), msg = t.querySelector(".cam-msg"), btn = t.querySelector(".cam-toggle");
  const show = (text) => { msg.textContent = text; msg.classList.remove("hidden"); };
  t.classList.remove("live", "err");
  if (!on) { img.removeAttribute("src"); btn.textContent = "켜기"; return show(r.camera_url ? "꺼짐" : "카메라 주소 미설정"); }
  if (!r.camera_url) return show("카메라 주소 미설정 (robots.json)");
  msg.classList.add("hidden"); btn.textContent = "끄기"; t.classList.add("live");
  img.onerror = () => { t.classList.remove("live"); t.classList.add("err"); btn.textContent = "다시"; show("영상 없음 — 네트워크 확인"); };
  img.src = r.camera_url + (r.camera_url.includes("?") ? "&" : "?") + "t=" + Date.now();  // 다시 켤 때 새 연결
}
$("camAllOn").onclick = () => cfg.robots.forEach((r) => camOn(r.robot_id, true));
$("camAllOff").onclick = () => cfg.robots.forEach((r) => camOn(r.robot_id, false));

// ---------------------------------------------------------------- 명령
function request(command, source, text, robots, label) {
  if (NEED_CONFIRM.has(command)) {
    pending = { command, source, text, robots };
    $("confirmText").textContent = `"${label || LABEL[command]}" 을(를) 실행할까요?` + (text ? `  (들은 말: ${text})` : "");
    $("confirm").classList.remove("hidden");
  } else send({ type: "command", command, source, text, robots });
}
function confirmYes() {
  if (!pending) return;
  const uid = pending.source === "voice" && lat && !lat.done ? lat.uid : undefined;
  send({ type: "command", ...pending, uid });
  if (uid) latConfirmed(pending.command);
  pending = null; $("confirm").classList.add("hidden");
}
function confirmNo() { pending = null; $("confirm").classList.add("hidden"); }
$("yes").onclick = confirmYes; $("no").onclick = confirmNo;
document.querySelectorAll("[data-cmd]").forEach((b) => b.onclick = () => request(b.dataset.cmd, "button"));
$("btnStop").onclick = () => { confirmNo(); send({ type: "command", command: "stop", source: "button" }); };

// ---------------------------------------------------------------- 음성 (브라우저 STT)
const SR = window.SpeechRecognition || window.webkitSpeechRecognition;
let rec = null, listening = false, finalText = "";
if (!SR) { $("mic").disabled = true; $("heard").textContent = "이 브라우저는 음성 인식을 지원하지 않습니다 (Chrome 사용)"; }
else {
  rec = new SR(); rec.lang = "ko-KR"; rec.interimResults = true; rec.continuous = true;
  rec.onaudiostart = () => latMark("audio");
  rec.onspeechstart = () => latMark("speech");
  rec.onspeechend = () => latMark("speechEnd");
  rec.onresult = (e) => {
    latMark("first");
    let interim = ""; finalText = "";
    for (let i = 0; i < e.results.length; i++) {
      const r = e.results[i];
      if (r.isFinal) finalText += r[0].transcript; else interim += r[0].transcript;
    }
    $("heard").textContent = (finalText + interim) || "…";
    if (finalText && lat && !lat.sent) lat.final = performance.now();   // 마지막 확정 결과가 나온 시각
    // 정지는 손을 떼기 전이라도 바로 보낸다
    if (/정지|멈춰|멈추|스톱|스탑|그만/.test(finalText + interim) && !/일시/.test(finalText + interim)) {
      if (!rec._stopSent) { rec._stopSent = true; latSent(true); send({ type: "voice", text: finalText + interim, uid: lat && lat.uid }); }
    }
  };
  rec.onerror = (e) => { $("heard").textContent = "음성 인식 오류: " + e.error + (e.error === "not-allowed" ? " (마이크 권한 허용)" : ""); };
  rec.onend = () => {
    if (listening) { try { rec.start(); } catch (_) {} return; }  // 누르고 있는 동안 끊기면 다시 듣기
    $("mic").classList.remove("on");
    const t = finalText.trim() || $("heard").textContent.trim();
    if (!rec._stopSent && t && t !== "…" && t !== "—" && t !== "듣는 중…") { latSent(false); send({ type: "voice", text: t, uid: lat && lat.uid }); }
  };
}
function micDown() {
  if (!rec || listening) return;
  listening = true; finalText = ""; rec._stopSent = false; confirmNo();
  lat = { uid: "v" + Date.now().toString(36), press: performance.now() };
  $("heard").textContent = "듣는 중…"; $("mic").classList.add("on");
  try { rec.start(); } catch (_) {}
}
function micUp() { if (!rec || !listening) return; listening = false; latMark("release"); rec.stop(); }
$("mic").addEventListener("pointerdown", micDown);
$("mic").addEventListener("pointerup", micUp);
$("mic").addEventListener("pointerleave", micUp);

function onInterpretation(m) {
  latInterpreted(m);
  if (!m.command) { $("heard").textContent = `"${m.text}" → 명령 아님${m.note ? " (" + m.note + ")" : ""}`; return; }
  $("heard").textContent = `"${m.text}" → ${m.label} (${m.via === "llm" ? "LLM" : "규칙"})`;
  if (!m.immediate) request(m.command, "voice", m.text, m.robots, m.label);   // 즉시 명령은 서버가 이미 실행
}

// ---------------------------------------------------------------- 음성 지연 측정
// 마이크 누름 → 마이크 열림 → 말 시작 → 첫 글자 → (말 끝/손 뗌) → 확정 → 서버 해석 → 로봇 응답(command_result).
// 총 시간 = 말을 끝낸 순간(브라우저 speechend, 없으면 손 뗀 순간)부터 결과가 나올 때까지. 사람이 '실행'을 누르는 시간은 뺀다.
// "정지"처럼 말하는 도중 바로 보낸 경우는 말 시작부터 잰다.
let lat = null;
const ROBOT_ACK = new Set(["stop", "resume", "start", "crouch", "standup", "forward", "back", "left", "right", "dump", "sit", "greet"]);   // 로봇이 command_result 로 답하는 명령
function latMark(k) { if (lat && !lat.done && lat[k] === undefined) lat[k] = performance.now(); }
function latSent(early) {
  if (!lat || lat.sent) return;
  lat.sent = performance.now(); lat.early = early;
  if (lat.final === undefined) lat.final = lat.sent;
}
function latInterpreted(m) {
  if (!lat || lat.done || m.uid !== lat.uid) return;
  lat.interp = performance.now(); lat.m = m;
  lat.ackExpected = ROBOT_ACK.has(m.command) || (m.command === "pause" && (m.robots || []).length > 0);   // 로봇별 일시정지도 로봇이 답함
  if (m.command && m.immediate && lat.ackExpected) lat.timer = setTimeout(latFinish, 2000);
  else if (!(m.command && !m.immediate)) latFinish();          // 확인이 필요한 명령은 '실행'을 기다림
}
function latConfirmed(command) {
  lat.confirm = performance.now();
  if (ROBOT_ACK.has(command)) lat.timer = setTimeout(latFinish, 2000); else latFinish();
}
function onAck(m) {
  if (!lat || lat.done || m.uid !== lat.uid || lat.ack) return;
  lat.ack = performance.now(); lat.ackRobot = m.robot_id;
  clearTimeout(lat.timer); latFinish();
}
function latFinish() {
  const L = lat; if (!L || L.done) return; L.done = true;
  const d = (a, b) => (L[a] !== undefined && L[b] !== undefined ? Math.max(0, Math.round(L[a] - L[b])) : null);
  const ref = L.early ? "speech" : (L.speechEnd !== undefined && L.speechEnd <= (L.sent ?? Infinity) ? "speechEnd" : "release");
  const human = L.confirm !== undefined ? L.confirm - L.interp : 0;
  const end = L.ack ?? L.confirm ?? L.interp;
  const seg = {
    mic_open: d("audio", "press"), first_text: d("first", "speech"), finalize: d("final", ref),
    interpret: d("interp", "sent"), server_ms: L.m ? L.m.ms : null, human_confirm: L.confirm !== undefined ? Math.round(human) : null,
    robot_ack: L.ack !== undefined ? Math.round(L.ack - (L.confirm ?? L.interp)) : null,
  };
  const total = L[ref] !== undefined && end !== undefined ? Math.round(end - L[ref] - human) : null;
  const m = L.m || {};
  const ackTxt = L.ackExpected ? (L.ack ? ` · 로봇 응답 ${seg.robot_ack} (${L.ackRobot})` : " · 로봇 응답 없음 (2 s)") : "";
  $("latency").innerHTML = `<b>${total ?? "—"} ms</b> ${L.early ? "말 시작→" : "말 끝→"}${m.command ? "실행" : "해석"}` +
    ` <span class="muted">· 확정 ${seg.finalize ?? "—"} · 해석 ${seg.interpret ?? "—"} (${m.via === "llm" ? "LLM" : m.via === "rule" ? "규칙" : "없음"})${ackTxt}` +
    ` · 마이크 열림 ${seg.mic_open ?? "—"} · 첫 글자 ${seg.first_text ?? "—"}</span>`;
  send({ type: "latency", uid: L.uid, text: m.text, command: m.command || null, via: m.via, label: m.label, segments: seg, total_ms: total, ref });
}

// ---------------------------------------------------------------- 키보드
document.addEventListener("keydown", (e) => {
  if (["SELECT", "INPUT", "TEXTAREA"].includes(e.target.tagName)) return;   // 글자 입력 중에는 단축키 끔
  if (document.body.dataset.mode === "editor" && e.code !== "Space") return;  // 도면 편집 중에는 정지(Space)만
  if (e.code === "Space") { e.preventDefault(); $("btnStop").click(); }
  else if (e.code === "KeyV" && !e.repeat) micDown();
  else if (e.code === "Enter" && pending) confirmYes();
  else if (e.code === "Escape") confirmNo();
});
document.addEventListener("keyup", (e) => { if (e.code === "KeyV") micUp(); });

// ---------------------------------------------------------------- 기록
function addLog(m) {
  const li = document.createElement("li");
  const d = new Date(m.t), t = [d.getHours(), d.getMinutes(), d.getSeconds()].map((n) => String(n).padStart(2, "0")).join(":");
  li.innerHTML = `<span class="t">${t}</span><span class="${m.level}"></span>`;
  li.lastChild.textContent = m.text;
  $("log").prepend(li);
  while ($("log").children.length > 200) $("log").lastChild.remove();
}

// PC: 1280×880 기준 화면을 창에 꽉 맞춤 (스크롤 없음, 가운데 정렬)
// 모바일(좁은 화면·세로 태블릿): 한 줄 세로 배치(style.css body.mobile), 정지·음성 버튼은 위 막대(#mbar)로 옮김
const isMobile = () => innerWidth < 760 || (innerWidth < 1000 && innerHeight > innerWidth * 1.2);
const mbarHome = { btnStop: null, mic: null };
function mobileBar(on) {
  ["btnStop", "mic"].forEach((id) => {
    const b = $(id);
    if (on && b.parentElement.id !== "mbar") { mbarHome[id] = [b.parentElement, b.nextSibling]; $("mbar").appendChild(b); }
    if (!on && b.parentElement.id === "mbar" && mbarHome[id]) mbarHome[id][0].insertBefore(b, mbarHome[id][1]);
  });
}
function fit() {
  const mob = isMobile(), st = $("stage");
  if (mob && document.body.dataset.mode === "editor") document.querySelector('.mode[data-mode="monitor"]').click();
  document.body.classList.toggle("mobile", mob);
  mobileBar(mob);
  // 위쪽 공통 탭 바(nav.js #cf-tabs) 아래 남은 공간에 맞춘다 — 안 그러면 탭 바가 화면 윗부분을 가린다.
  const nav = document.getElementById("cf-tabs"), top = nav ? nav.offsetHeight : 0;
  st.style.top = top + "px";
  if (mob) { st.style.transform = ""; return; }
  const W = 1280, H = 880, avail = innerHeight - top, s = Math.min(innerWidth / W, avail / H);
  st.style.transform = `translate(${(innerWidth - W * s) / 2}px, ${(avail - H * s) / 2}px) scale(${s})`;
}
addEventListener("resize", fit); fit();
addEventListener("load", fit);  // nav.js 가 app.js 뒤에 탭 바를 붙이므로 다 불러온 뒤 한 번 더 맞춘다

showProcess(null);
connect();

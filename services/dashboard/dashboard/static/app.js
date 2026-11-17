"use strict";
const $ = (id) => document.getElementById(id);
const SVGNS = "http://www.w3.org/2000/svg";
const LABEL = { start: "작업 시작", approve: "승인", pause: "일시정지", resume: "재개", stop: "정지",
  status: "로봇 상태", warmup: "준비운동" };
const NEED_CONFIRM = new Set(["start", "approve", "resume", "warmup"]);
const STAGES = [["P0", "현장 초기화"], ["P1", "판대기 회수"], ["P2", "협동 정리"], ["P3", "판대기 반납"],
  ["P4", "역할 배정"], ["P5", "자재 이송"], ["P6", "종료"]];
const SLOT = ["--r1", "--r2", "--r3", "--r4"];
const V_MIN = 6.0, V_MAX = 8.4;   // 배터리 막대 범위 (2S)

let ws = null, cfg = { robots: [], battery_v: { ok: 7.4, low: 7.0 }, stale_s: 10 };
const robots = {}, poses = {};
let pending = null;
const css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
const slotOf = (id) => SLOT[Math.max(0, cfg.robots.findIndex((r) => r.robot_id === id)) % SLOT.length];
const svg = (tag, attrs, parent) => {
  const e = document.createElementNS(SVGNS, tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  parent.appendChild(e); return e;
};
const hms = (d) => [d.getHours(), d.getMinutes(), d.getSeconds()].map((n) => String(n).padStart(2, "0")).join(":");

// ---------------------------------------------------------------- 서버 연결
function connect() {
  ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onopen = () => badge("wsBadge", "서버", true);
  ws.onclose = () => { badge("wsBadge", "서버 끊김", false); badge("mqttBadge", "로봇 통신", null); setTimeout(connect, 1500); };
  ws.onmessage = (e) => onMsg(JSON.parse(e.data));
}
function send(obj) {
  if (ws && ws.readyState === 1) { ws.send(JSON.stringify(obj)); return true; }
  addLog({ level: "alarm", text: "서버와 연결이 끊겨 명령을 못 보냈습니다", t: new Date().toISOString() });
  return false;
}
function badge(id, text, ok) { const b = $(id); b.textContent = text; b.className = "dot-label " + (ok === true ? "ok" : ok === false ? "bad" : ""); }

function onMsg(m) {
  if (m.type === "hello") {
    cfg = m.config;
    badge("mqttBadge", m.mqtt ? "로봇 통신" : "로봇 통신 끊김", m.mqtt);
    badge("llmBadge", m.llm ? "LLM" : "LLM 꺼짐", m.llm ? true : null);
    buildRobots(); buildCamSelect();
    Object.entries(m.robots).forEach(([id, d]) => updateRobot(id, d));
    Object.assign(poses, m.poses || {});
    showProcess(m.process); drawMap();
    $("log").innerHTML = ""; m.log.forEach(addLog);
  } else if (m.type === "robot") updateRobot(m.robot_id, m.data);
  else if (m.type === "pose") { poses[m.robot_id] = m.data; drawMap(); }
  else if (m.type === "process") showProcess(m.data);
  else if (m.type === "mqtt") badge("mqttBadge", m.ok ? "로봇 통신" : "로봇 통신 끊김", m.ok);
  else if (m.type === "log") addLog(m);
  else if (m.type === "interpretation") onInterpretation(m);
}

// ---------------------------------------------------------------- 로봇 카드
function buildRobots() {
  $("robots").innerHTML = "";
  cfg.robots.forEach((r) => {
    const d = document.createElement("div");
    d.className = "robot off"; d.id = "r-" + r.robot_id;
    d.style.setProperty("--rc", `var(${slotOf(r.robot_id)})`);
    d.innerHTML = `<div class="r-top"><div><span class="name"></span><span class="id"></span></div><span class="chip off">대기</span></div>
      <div class="batt"><span class="volt">—</span><div class="bar"><i></i></div></div>
      <div class="warnline"></div><div class="note"><span class="n1"></span><span class="n2"></span></div>`;
    d.querySelector(".name").textContent = r.name || r.robot_id;
    d.querySelector(".id").textContent = r.robot_id;
    $("robots").appendChild(d);
  });
}
const isOnline = (d) => d && (d.status || {}).connection !== "offline" && d.age_s !== null && d.age_s < cfg.stale_s;
const voltOf = (d) => { const mv = ((d || {}).telemetry || {}).battery_mv; return typeof mv === "number" ? mv / 1000 : null; };
function updateRobot(id, d) {
  robots[id] = d;
  const card = $("r-" + id); if (!card) return;
  const tel = d.telemetry || {}, online = isOnline(d), v = voltOf(d);
  const level = !online || v === null ? "" : v >= cfg.battery_v.ok ? "" : v >= cfg.battery_v.low ? "low" : "bad";
  card.className = `robot ${online ? "" : "off"} ${level}`;
  const chip = card.querySelector(".chip");
  if (!online) { chip.className = "chip off"; chip.textContent = d.age_s === null ? "연결 기다림" : "연결 끊김"; }
  else if (tel.estop) { chip.className = "chip halt"; chip.textContent = "정지됨"; }
  else { chip.className = "chip ok"; chip.textContent = tel.action ? `동작 중 · ${tel.action}` : "정상"; }
  card.querySelector(".volt").innerHTML = v === null ? "—" : `${v.toFixed(2)}<small>V</small>`;
  card.querySelector(".bar i").style.width = v === null ? "0" : `${Math.max(0, Math.min(1, (v - V_MIN) / (V_MAX - V_MIN))) * 100}%`;
  card.querySelector(".warnline").textContent = level === "bad" ? "배터리 교체 필요" : level === "low" ? "배터리 부족 — 곧 교체" : "";
  card.querySelector(".n1").textContent = online && typeof tel.sonar_cm === "number" ? `앞 장애물 ${tel.sonar_cm.toFixed(0)} cm` : "";
  card.querySelector(".n2").textContent = d.age_s === null ? "" : online ? "실시간" : `${Math.round(d.age_s)}초 전 응답`;
  const ids = cfg.robots.map((r) => r.robot_id);
  $("kOnline").textContent = `${ids.filter((x) => isOnline(robots[x])).length} / ${ids.length} 연결`;
}

// ---------------------------------------------------------------- 공정 단계
function showProcess(p) {
  const cur = p && p.state_id ? p.state_id.slice(0, 2) : null;
  const idx = STAGES.findIndex(([k]) => k === cur);
  $("stages").innerHTML = STAGES.map(([k, name], i) =>
    `<li class="step ${i < idx ? "done" : i === idx ? "now" : ""}"><b>${k}${i === idx ? " · 진행 중" : ""}</b><span>${name}${i === idx && p.state_id.length > 2 ? ` <em>${p.state_id}</em>` : ""}</span></li>`).join("");
}

// ---------------------------------------------------------------- 현장 지도 (3 m × 3 m)
function drawMap() {
  const s = $("map"); s.innerHTML = "";
  svg("rect", { x: 0, y: 0, width: 3000, height: 3000, rx: 30, fill: css("--card"), stroke: css("--line-2"), "stroke-width": 10 }, s);
  for (let i = 500; i < 3000; i += 500) {
    svg("line", { x1: i, x2: i, y1: 0, y2: 3000, stroke: css("--line"), "stroke-width": 6 }, s);
    svg("line", { y1: i, y2: i, x1: 0, x2: 3000, stroke: css("--line"), "stroke-width": 6 }, s);
  }
  for (let i = 0; i <= 3000; i += 1000) {
    svg("text", { x: i, y: 3130, "text-anchor": "middle", fill: css("--muted"), "font-size": 80 }, s).textContent = `${i / 1000} m`;
  }
  let shown = 0;
  cfg.robots.forEach((r) => {
    const p = poses[r.robot_id];
    if (!p || typeof p.x_m !== "number" || typeof p.y_m !== "number") return;
    shown++;
    const c = css(slotOf(r.robot_id));
    const a = typeof p.heading_rad === "number" ? -p.heading_rad * 180 / Math.PI : 0;
    const g = svg("g", { transform: `translate(${p.x_m * 1000} ${3000 - p.y_m * 1000})` }, s);
    svg("circle", { r: 120, fill: c, "fill-opacity": .2, stroke: c, "stroke-width": 10 }, g);
    svg("path", { d: "M 95 0 L -55 -60 L -25 0 L -55 60 Z", fill: c, transform: `rotate(${a})` }, g);
    svg("text", { y: -160, "text-anchor": "middle", fill: css("--text"), "font-size": 110, "font-weight": 700 }, g).textContent = r.name || r.robot_id;
  });
  $("mapMsg").classList.toggle("hidden", shown > 0);
}

// ---------------------------------------------------------------- 지도/카메라 전환
document.querySelectorAll(".seg button").forEach((b) => b.onclick = () => {
  document.querySelectorAll(".seg button").forEach((x) => x.classList.toggle("on", x === b));
  const cam = b.dataset.view === "cam";
  $("mapView").classList.toggle("hidden", cam); $("camView").classList.toggle("hidden", !cam); $("camBar").classList.toggle("hidden", !cam);
});
function buildCamSelect() {
  $("camSel").innerHTML = "";
  cfg.robots.forEach((r) => { const o = document.createElement("option"); o.value = r.robot_id; o.textContent = r.name || r.robot_id; $("camSel").appendChild(o); });
}
function camOn() {
  const r = cfg.robots.find((x) => x.robot_id === $("camSel").value);
  if (!r || !r.camera_url) { $("camMsg").innerHTML = "카메라 주소가 없습니다<br><small>robots.json 의 camera_url</small>"; return; }
  $("camMsg").classList.add("hidden");
  $("cam").onerror = () => { $("camMsg").innerHTML = "영상을 받을 수 없습니다<br><small>노트북이 로봇 카메라 와이파이에 연결돼 있는지 확인하세요</small>"; $("camMsg").classList.remove("hidden"); };
  $("cam").src = r.camera_url;
}
function camOff() { $("cam").removeAttribute("src"); $("camMsg").innerHTML = "카메라 꺼짐"; $("camMsg").classList.remove("hidden"); }
$("camOn").onclick = camOn; $("camOff").onclick = camOff; $("camSel").onchange = () => { if ($("cam").getAttribute("src")) camOn(); };

// ---------------------------------------------------------------- 명령
function request(command, source, text) {
  if (NEED_CONFIRM.has(command)) {
    pending = { command, source, text };
    $("confirmText").textContent = `"${LABEL[command]}" 을(를) 실행할까요?` + (text ? ` (들은 말: ${text})` : "");
    $("confirm").classList.remove("hidden");
  } else send({ type: "command", command, source, text });
}
function confirmYes() { if (!pending) return; send({ type: "command", ...pending }); pending = null; $("confirm").classList.add("hidden"); }
function confirmNo() { pending = null; $("confirm").classList.add("hidden"); }
$("yes").onclick = confirmYes; $("no").onclick = confirmNo;
document.querySelectorAll("[data-cmd]").forEach((b) => b.onclick = () => request(b.dataset.cmd, "button"));
$("btnStop").onclick = () => { confirmNo(); send({ type: "command", command: "stop", source: "button" }); };

// ---------------------------------------------------------------- 음성 (브라우저 STT)
const SR = window.SpeechRecognition || window.webkitSpeechRecognition;
let rec = null, listening = false, finalText = "";
const STOP_RE = /정지|멈춰|멈추|스톱|스탑|그만/;
function heard(text, got) { $("heard").textContent = text; $("heard").classList.toggle("got", !!got); }
if (!SR) { $("mic").disabled = true; heard("이 브라우저는 음성 인식을 지원하지 않습니다 (Chrome 사용)"); }
else {
  rec = new SR(); rec.lang = "ko-KR"; rec.interimResults = true; rec.continuous = true;
  rec.onresult = (e) => {
    let interim = ""; finalText = "";
    for (let i = 0; i < e.results.length; i++) {
      const r = e.results[i];
      if (r.isFinal) finalText += r[0].transcript; else interim += r[0].transcript;
    }
    const all = finalText + interim;
    heard(all || "…", true);
    if (STOP_RE.test(all) && !/일시/.test(all) && !rec._stopSent) { rec._stopSent = true; send({ type: "voice", text: all }); }
  };
  rec.onerror = (e) => heard("음성 인식 오류: " + e.error + (e.error === "not-allowed" ? " (마이크 권한을 허용하세요)" : ""));
  rec.onend = () => {
    if (listening) { try { rec.start(); } catch (_) {} return; }
    $("mic").classList.remove("on"); $("micText").textContent = "누르고 말하기";
    const t = finalText.trim() || $("heard").textContent.trim();
    if (!rec._stopSent && t && !["…", "듣는 중…"].includes(t)) send({ type: "voice", text: t });
  };
}
function micDown() {
  if (!rec || listening) return;
  listening = true; finalText = ""; rec._stopSent = false; confirmNo();
  heard("듣는 중…", true); $("mic").classList.add("on"); $("micText").textContent = "듣는 중 — 떼면 전송";
  try { rec.start(); } catch (_) {}
}
function micUp() { if (!rec || !listening) return; listening = false; rec.stop(); }
$("mic").addEventListener("pointerdown", micDown);
$("mic").addEventListener("pointerup", micUp);
$("mic").addEventListener("pointerleave", micUp);
function onInterpretation(m) {
  if (!m.command) { heard(`"${m.text}" → 알아듣지 못한 명령${m.note ? " (" + m.note + ")" : ""}`, true); return; }
  heard(`"${m.text}" → ${m.label}${m.via === "llm" ? " (LLM)" : ""}`, true);
  if (!m.immediate) request(m.command, "voice", m.text);
}

// ---------------------------------------------------------------- 키보드
document.addEventListener("keydown", (e) => {
  if (e.target.tagName === "SELECT") return;
  if (e.code === "Space") { e.preventDefault(); $("btnStop").click(); }
  else if (e.code === "KeyV" && !e.repeat) micDown();
  else if (e.code === "Enter" && pending) { e.preventDefault(); confirmYes(); }
  else if (e.code === "Escape") confirmNo();
});
document.addEventListener("keyup", (e) => { if (e.code === "KeyV") micUp(); });

// ---------------------------------------------------------------- 기록
function addLog(m) {
  const li = document.createElement("li");
  li.innerHTML = `<span class="t">${hms(new Date(m.t))}</span><span class="${m.level}"></span>`;
  li.lastChild.textContent = m.text;
  $("log").prepend(li);
  while ($("log").children.length > 200) $("log").lastChild.remove();
}

showProcess(null); drawMap(); connect();

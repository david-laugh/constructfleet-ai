"use strict";
const $ = (id) => document.getElementById(id);
const SVGNS = "http://www.w3.org/2000/svg";
const LABEL = { start: "작업 시작", approve: "승인", pause: "일시정지", resume: "재개", stop: "정지",
  status: "로봇 상태", warmup: "준비운동" };
const NEED_CONFIRM = new Set(["start", "approve", "resume", "warmup"]);
const STAGES = ["P0", "P1", "P2", "P3", "P4", "P5", "P6"];
const STAGE_NAME = { P0: "현장 초기화", P1: "판대기 회수", P2: "협동 정리", P3: "판대기 반납", P4: "역할 배정", P5: "자재 이송", P6: "종료" };
const SLOT = ["--r1", "--r2", "--r3", "--r4"];          // 로봇 식별색: 설정 순서대로 고정
const V_MIN = 6.0, V_MAX = 8.4;                        // 2S 배터리 표시 범위 (게이지·막대)
const HIST_S = 600, HIST_STEP_S = 2;                   // 배터리 추이: 10분, 2초 간격

let ws = null, cfg = { robots: [], battery_v: { ok: 7.4, low: 7.0 }, stale_s: 10 };
const robots = {}, poses = {}, hist = {};              // hist[id] = [[t_ms, volt], ...]
let pending = null;
const css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
const colorOf = (id) => css(SLOT[cfg.robots.findIndex((r) => r.robot_id === id) % SLOT.length] || "--r1");
const nameOf = (id) => (cfg.robots.find((r) => r.robot_id === id) || {}).name || id;
const el = (tag, attrs = {}, parent) => {
  const e = document.createElementNS(SVGNS, tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  if (parent) parent.appendChild(e);
  return e;
};

// ================================================================ 서버 연결
function connect() {
  ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onopen = () => pill("wsBadge", "서버", true);
  ws.onclose = () => { pill("wsBadge", "서버 끊김", false); setTimeout(connect, 1500); };
  ws.onmessage = (e) => onMsg(JSON.parse(e.data));
}
function send(obj) {
  if (ws && ws.readyState === 1) { ws.send(JSON.stringify(obj)); return true; }
  addLog({ level: "alarm", text: "서버와 연결이 끊겨 명령을 못 보냈습니다", t: new Date().toISOString() });
  return false;
}
function pill(id, text, ok) { const b = $(id); b.textContent = text; b.className = "pill " + (ok === true ? "ok" : ok === false ? "bad" : ""); }

function onMsg(m) {
  if (m.type === "hello") {
    cfg = m.config;
    pill("mqttBadge", m.mqtt ? "MQTT" : "MQTT 끊김", m.mqtt);
    pill("llmBadge", m.llm ? "LLM" : "LLM 꺼짐", m.llm ? true : null);
    buildRobots(); buildCamSelect(); buildLegend();
    Object.entries(m.robots).forEach(([id, d]) => updateRobot(id, d));
    Object.entries(m.poses || {}).forEach(([id, p]) => { poses[id] = p; });
    showProcess(m.process); drawMap();
    $("log").innerHTML = ""; m.log.forEach(addLog);
  } else if (m.type === "robot") updateRobot(m.robot_id, m.data);
  else if (m.type === "pose") { poses[m.robot_id] = m.data; drawMap(); }
  else if (m.type === "process") showProcess(m.data);
  else if (m.type === "mqtt") pill("mqttBadge", m.ok ? "MQTT" : "MQTT 끊김", m.ok);
  else if (m.type === "log") addLog(m);
  else if (m.type === "interpretation") onInterpretation(m);
}

// ================================================================ 로봇 카드
function buildRobots() {
  $("robots").innerHTML = "";
  cfg.robots.forEach((r) => {
    const d = document.createElement("div");
    d.className = "robot off"; d.id = "r-" + r.robot_id;
    d.innerHTML = `<div class="stripe" style="background:${colorOf(r.robot_id)}"></div>
      <div><span class="name"></span><span class="id"></span><span class="tags"></span></div>
      <div class="state">대기</div>
      <div class="bar"><i></i></div>
      <div class="meta"><span class="volt">— V</span><span class="info"></span></div>`;
    d.querySelector(".name").textContent = r.name || r.robot_id;
    d.querySelector(".id").textContent = r.robot_id;
    $("robots").appendChild(d);
  });
}
function isOnline(d) {
  return d && (d.status || {}).connection !== "offline" && d.age_s !== null && d.age_s < cfg.stale_s;
}
function voltOf(d) { const mv = ((d || {}).telemetry || {}).battery_mv; return typeof mv === "number" ? mv / 1000 : null; }
function updateRobot(id, d) {
  robots[id] = d;
  const card = $("r-" + id); if (!card) return;
  const tel = d.telemetry || {}, online = isOnline(d), v = voltOf(d);
  let cls = "off";
  if (online) cls = v === null ? "online" : v >= cfg.battery_v.ok ? "online" : v >= cfg.battery_v.low ? "online low" : "online bad";
  card.className = "robot " + cls;
  card.querySelector(".state").textContent = online ? (tel.action || (tel.state === "idle" ? "대기" : tel.state || "연결")) :
    d.age_s === null ? "연결 기다림" : "연결 끊김";
  card.querySelector(".volt").textContent = v === null ? "— V" : `${v.toFixed(2)} V`;
  card.querySelector(".bar i").style.width = v === null ? "0" : `${Math.max(0, Math.min(1, (v - V_MIN) / (V_MAX - V_MIN))) * 100}%`;
  card.querySelector(".info").textContent = online ?
    [typeof tel.sonar_cm === "number" ? `초음파 ${tel.sonar_cm.toFixed(0)} cm` : null, `${d.age_s.toFixed(1)} s 전`].filter(Boolean).join(" · ") :
    d.age_s === null ? "" : `${Math.round(d.age_s)} s 전 마지막 응답`;
  const tags = [];
  if (tel.estop && online) tags.push(`<span class="tag estop">정지</span>`);
  if (online && v !== null && v < cfg.battery_v.low) tags.push(`<span class="tag low">교체</span>`);
  else if (online && v !== null && v < cfg.battery_v.ok) tags.push(`<span class="tag low">주의</span>`);
  card.querySelector(".tags").innerHTML = tags.join("");
  // 배터리 이력 (2초 간격으로만 쌓음)
  if (online && v !== null) {
    const h = hist[id] || (hist[id] = []), now = Date.now();
    if (!h.length || now - h[h.length - 1][0] >= HIST_STEP_S * 1000) {
      h.push([now, v]);
      while (h.length && now - h[0][0] > HIST_S * 1000) h.shift();
    }
  }
  scheduleSummary();
}

// ================================================================ 요약 (지표·게이지·차트)
let summaryTimer = null;
function scheduleSummary() { if (!summaryTimer) summaryTimer = setTimeout(() => { summaryTimer = null; summary(); }, 250); }
function summary() {
  const ids = cfg.robots.map((r) => r.robot_id), on = ids.filter((id) => isOnline(robots[id]));
  const volts = on.map((id) => voltOf(robots[id])).filter((v) => v !== null);
  const avg = volts.length ? volts.reduce((a, b) => a + b, 0) / volts.length : null;
  $("kOnline").textContent = `${on.length} / ${ids.length}`;
  $("kBatt").textContent = avg === null ? "— V" : `${avg.toFixed(2)} V`;
  $("kEstop").textContent = on.filter((id) => ((robots[id] || {}).telemetry || {}).estop).length;
  gauge($("gOnline"), ids.length ? on.length / ids.length : 0, ids.length ? `${Math.round(on.length / ids.length * 100)}%` : "—",
    `${on.length}/${ids.length}대`, on.length === ids.length && ids.length ? css("--good") : css("--warn"));
  const bf = avg === null ? 0 : (avg - V_MIN) / (V_MAX - V_MIN);
  gauge($("gBatt"), bf, avg === null ? "—" : avg.toFixed(2), "V", avg === null ? css("--off") :
    avg >= cfg.battery_v.ok ? css("--good") : avg >= cfg.battery_v.low ? css("--warn") : css("--crit"));
  drawChart();
}
function gauge(svg, frac, big, small, color) {
  frac = Math.max(0, Math.min(1, frac));
  const r = 48, c = 2 * Math.PI * r, arc = 0.78;           // 위가 열린 280° 링
  svg.innerHTML = "";
  const g = el("g", { transform: "rotate(130 60 60)" }, svg);
  el("circle", { cx: 60, cy: 60, r, fill: "none", stroke: "rgba(120,160,230,.18)", "stroke-width": 8,
    "stroke-dasharray": `${c * arc} ${c}`, "stroke-linecap": "round" }, g);
  el("circle", { cx: 60, cy: 60, r, fill: "none", stroke: color, "stroke-width": 8, "stroke-linecap": "round",
    "stroke-dasharray": `${c * arc * frac} ${c}`, style: "transition: stroke-dasharray .6s" }, g);
  const t1 = el("text", { x: 60, y: 62, "text-anchor": "middle", "font-size": 22, "font-weight": 700 }, svg); t1.textContent = big;
  const t2 = el("text", { x: 60, y: 82, "text-anchor": "middle", "font-size": 12, fill: css("--text-2") }, svg); t2.textContent = small;
}

// ---------------------------------------------------------------- 배터리 추이 차트
function buildLegend() {
  $("legend").innerHTML = cfg.robots.map((r) =>
    `<span><i style="background:${colorOf(r.robot_id)}"></i>${r.name || r.robot_id}</span>`).join("") +
    `<span class="muted">점선: 주의 ${cfg.battery_v.ok} V · 교체 ${cfg.battery_v.low} V</span>`;
}
const CH = { l: 38, r: 10, t: 8, b: 22, y0: 6.0, y1: 8.6 };
function chartGeom() {
  const svg = $("chart"), w = svg.clientWidth || 600, h = svg.clientHeight || 190, now = Date.now();
  return { svg, w, h, now, t0: now - HIST_S * 1000,
    x: (t) => CH.l + (t - (now - HIST_S * 1000)) / (HIST_S * 1000) * (w - CH.l - CH.r),
    y: (v) => CH.t + (CH.y1 - Math.max(CH.y0, Math.min(CH.y1, v))) / (CH.y1 - CH.y0) * (h - CH.t - CH.b) };
}
function drawChart() {
  const G = chartGeom(), svg = G.svg;
  svg.setAttribute("viewBox", `0 0 ${G.w} ${G.h}`); svg.innerHTML = "";
  for (let v = 6.0; v <= 8.61; v += 0.5) {
    el("line", { x1: CH.l, x2: G.w - CH.r, y1: G.y(v), y2: G.y(v), stroke: css("--grid") }, svg);
    el("text", { x: CH.l - 6, y: G.y(v) + 4, "text-anchor": "end" }, svg).textContent = v.toFixed(1);
  }
  [[cfg.battery_v.ok, css("--warn")], [cfg.battery_v.low, css("--crit")]].forEach(([v, c]) =>
    el("line", { x1: CH.l, x2: G.w - CH.r, y1: G.y(v), y2: G.y(v), stroke: c, "stroke-dasharray": "4 4", "stroke-opacity": .7 }, svg));
  for (let m = 0; m <= 10; m += 2) {
    const t = G.now - m * 60000;
    el("text", { x: G.x(t), y: G.h - 6, "text-anchor": m === 0 ? "end" : "middle" }, svg).textContent = m === 0 ? "지금" : `-${m}분`;
  }
  let any = false;
  cfg.robots.forEach((r) => {
    const h = (hist[r.robot_id] || []).filter((p) => p[0] >= G.t0);
    if (!h.length) return;
    any = true;
    const pts = h.map(([t, v]) => `${G.x(t).toFixed(1)},${G.y(v).toFixed(1)}`).join(" ");
    el("polyline", { points: pts, fill: "none", stroke: colorOf(r.robot_id), "stroke-width": 2,
      "stroke-linejoin": "round", "stroke-linecap": "round" }, svg);
    const [lt, lv] = h[h.length - 1];
    el("circle", { cx: G.x(lt), cy: G.y(lv), r: 4, fill: colorOf(r.robot_id), stroke: css("--bg-1"), "stroke-width": 2 }, svg);
  });
  if (!any) el("text", { x: G.w / 2, y: G.h / 2, "text-anchor": "middle" }, svg).textContent = "배터리 값이 들어오면 그려집니다";
  el("line", { id: "cross", x1: 0, x2: 0, y1: CH.t, y2: G.h - CH.b, stroke: css("--text-2"), "stroke-opacity": .5, visibility: "hidden" }, svg);
}
$("chart").addEventListener("pointermove", (e) => {
  const G = chartGeom(), rect = G.svg.getBoundingClientRect(), px = e.clientX - rect.left;
  if (px < CH.l || px > G.w - CH.r) return hideTip();
  const t = G.t0 + (px - CH.l) / (G.w - CH.l - CH.r) * HIST_S * 1000;
  const rows = [];
  cfg.robots.forEach((r) => {
    const h = hist[r.robot_id] || [];
    let best = null;
    for (const p of h) if (!best || Math.abs(p[0] - t) < Math.abs(best[0] - t)) best = p;
    if (best && Math.abs(best[0] - t) < 15000) rows.push([r, best]);
  });
  if (!rows.length) return hideTip();
  const cross = $("cross"); cross.setAttribute("x1", px); cross.setAttribute("x2", px); cross.setAttribute("visibility", "visible");
  const tip = $("tip");
  tip.innerHTML = `<b>${hms(new Date(rows[0][1][0]))}</b>` +
    rows.map(([r, p]) => `<div><i style="background:${colorOf(r.robot_id)}"></i>${r.name || r.robot_id} ${p[1].toFixed(2)} V</div>`).join("");
  tip.classList.remove("hidden");
  tip.style.left = `${Math.min(px + 12, G.w - tip.offsetWidth - 4)}px`; tip.style.top = "8px";
});
$("chart").addEventListener("pointerleave", hideTip);
function hideTip() { $("tip").classList.add("hidden"); const c = $("cross"); if (c) c.setAttribute("visibility", "hidden"); }

// ================================================================ 현장 지도 (3 m × 3 m, mm)
function drawMap() {
  const svg = $("map"); svg.innerHTML = "";
  el("rect", { x: 0, y: 0, width: 3000, height: 3000, fill: "rgba(20,60,140,.18)", stroke: css("--glow"), "stroke-width": 8 }, svg);
  for (let i = 500; i < 3000; i += 500) {
    el("line", { x1: i, x2: i, y1: 0, y2: 3000, stroke: css("--grid"), "stroke-width": 5 }, svg);
    el("line", { y1: i, y2: i, x1: 0, x2: 3000, stroke: css("--grid"), "stroke-width": 5 }, svg);
  }
  for (let i = 0; i <= 3000; i += 1000) {
    el("text", { x: i, y: 3110, "text-anchor": "middle", fill: css("--muted"), "font-size": 70 }, svg).textContent = `${i / 1000} m`;
    if (i) el("text", { x: -40, y: 3000 - i + 25, "text-anchor": "end", fill: css("--muted"), "font-size": 70 }, svg).textContent = `${i / 1000}`;
  }
  let shown = 0;
  cfg.robots.forEach((r) => {
    const p = poses[r.robot_id];
    if (!p || typeof p.x_m !== "number" || typeof p.y_m !== "number") return;
    shown++;
    const x = p.x_m * 1000, y = 3000 - p.y_m * 1000, a = typeof p.heading_rad === "number" ? -p.heading_rad * 180 / Math.PI : 0;
    const g = el("g", { transform: `translate(${x} ${y})` }, svg);
    el("circle", { r: 150, fill: colorOf(r.robot_id), "fill-opacity": .18 }, g);
    el("path", { d: "M 120 0 L -80 -80 L -40 0 L -80 80 Z", fill: colorOf(r.robot_id), stroke: css("--bg-0"),
      "stroke-width": 14, transform: `rotate(${a})` }, g);
    el("text", { y: -180, "text-anchor": "middle", fill: css("--text"), "font-size": 90, "font-weight": 700 }, g).textContent = r.name || r.robot_id;
  });
  $("mapMsg").classList.toggle("hidden", shown > 0);
}

// ================================================================ 공정 단계
function showProcess(p) {
  const cur = p && p.state_id ? p.state_id.slice(0, 2) : null, idx = STAGES.indexOf(cur);
  $("stages").innerHTML = STAGES.map((s, i) =>
    `<div class="stage ${i < idx ? "done" : i === idx ? "now" : ""}" title="${STAGE_NAME[s]}"><span>${s} ${STAGE_NAME[s]}</span></div>`).join("");
  $("kStage").textContent = p && p.state_id ? p.state_id : "—";
}

// ================================================================ 탭·카메라
document.querySelectorAll(".tab").forEach((t) => t.onclick = () => {
  document.querySelectorAll(".tab").forEach((x) => x.classList.toggle("on", x === t));
  $("mapView").classList.toggle("hidden", t.dataset.view !== "map");
  $("camView").classList.toggle("hidden", t.dataset.view !== "cam");
});
function buildCamSelect() {
  $("camSel").innerHTML = "";
  cfg.robots.forEach((r) => { const o = document.createElement("option"); o.value = r.robot_id; o.textContent = r.name || r.robot_id; $("camSel").appendChild(o); });
}
function camOn() {
  const r = cfg.robots.find((x) => x.robot_id === $("camSel").value);
  if (!r || !r.camera_url) { $("camMsg").textContent = "카메라 주소 없음 (robots.json)"; return; }
  $("camMsg").classList.add("hidden");      // MJPEG 는 load 이벤트가 안 올 수 있어 오류일 때만 안내
  $("cam").onerror = () => { $("camMsg").textContent = "영상 없음 — 카메라 와이파이 연결 확인"; $("camMsg").classList.remove("hidden"); };
  $("cam").src = r.camera_url;
}
function camOff() { $("cam").removeAttribute("src"); $("camMsg").textContent = "카메라 꺼짐"; $("camMsg").classList.remove("hidden"); }
$("camOn").onclick = camOn; $("camOff").onclick = camOff; $("camSel").onchange = () => { if ($("cam").getAttribute("src")) camOn(); };

// ================================================================ 명령
function request(command, source, text) {
  if (NEED_CONFIRM.has(command)) {
    pending = { command, source, text };
    $("confirmText").textContent = `"${LABEL[command]}" 을(를) 실행할까요?` + (text ? `  (들은 말: ${text})` : "");
    $("confirm").classList.remove("hidden");
  } else send({ type: "command", command, source, text });
}
function confirmYes() { if (!pending) return; send({ type: "command", ...pending }); pending = null; $("confirm").classList.add("hidden"); }
function confirmNo() { pending = null; $("confirm").classList.add("hidden"); }
$("yes").onclick = confirmYes; $("no").onclick = confirmNo;
document.querySelectorAll("[data-cmd]").forEach((b) => b.onclick = () => request(b.dataset.cmd, "button"));
$("btnStop").onclick = () => { confirmNo(); send({ type: "command", command: "stop", source: "button" }); };

// ================================================================ 음성 (브라우저 STT)
const SR = window.SpeechRecognition || window.webkitSpeechRecognition;
let rec = null, listening = false, finalText = "";
const STOP_RE = /정지|멈춰|멈추|스톱|스탑|그만/;
if (!SR) { $("mic").disabled = true; $("heard").textContent = "이 브라우저는 음성 인식을 지원하지 않습니다 (Chrome 사용)"; }
else {
  rec = new SR(); rec.lang = "ko-KR"; rec.interimResults = true; rec.continuous = true;
  rec.onresult = (e) => {
    let interim = ""; finalText = "";
    for (let i = 0; i < e.results.length; i++) {
      const r = e.results[i];
      if (r.isFinal) finalText += r[0].transcript; else interim += r[0].transcript;
    }
    const all = finalText + interim;
    $("heard").textContent = all || "…";
    if (STOP_RE.test(all) && !/일시/.test(all) && !rec._stopSent) {   // 정지는 손을 떼기 전에 바로
      rec._stopSent = true; send({ type: "voice", text: all });
    }
  };
  rec.onerror = (e) => { $("heard").textContent = "음성 인식 오류: " + e.error + (e.error === "not-allowed" ? " (마이크 권한 허용)" : ""); };
  rec.onend = () => {
    if (listening) { try { rec.start(); } catch (_) {} return; }
    $("mic").classList.remove("on");
    const t = finalText.trim() || $("heard").textContent.trim();
    if (!rec._stopSent && t && !["…", "—", "듣는 중…"].includes(t)) send({ type: "voice", text: t });
  };
}
function micDown() {
  if (!rec || listening) return;
  listening = true; finalText = ""; rec._stopSent = false; confirmNo();
  $("heard").textContent = "듣는 중…"; $("mic").classList.add("on");
  try { rec.start(); } catch (_) {}
}
function micUp() { if (!rec || !listening) return; listening = false; rec.stop(); }
$("mic").addEventListener("pointerdown", micDown);
$("mic").addEventListener("pointerup", micUp);
$("mic").addEventListener("pointerleave", micUp);
function onInterpretation(m) {
  if (!m.command) { $("heard").textContent = `"${m.text}" → 명령 아님${m.note ? " (" + m.note + ")" : ""}`; return; }
  $("heard").textContent = `"${m.text}" → ${m.label} (${m.via === "llm" ? "LLM" : "규칙"})`;
  if (!m.immediate) request(m.command, "voice", m.text);
}

// ================================================================ 키보드
document.addEventListener("keydown", (e) => {
  if (e.target.tagName === "SELECT") return;
  if (e.code === "Space") { e.preventDefault(); $("btnStop").click(); }
  else if (e.code === "KeyV" && !e.repeat) micDown();
  else if (e.code === "Enter" && pending) { e.preventDefault(); confirmYes(); }
  else if (e.code === "Escape") confirmNo();
});
document.addEventListener("keyup", (e) => { if (e.code === "KeyV") micUp(); });

// ================================================================ 기록·시계
function addLog(m) {
  const li = document.createElement("li");
  const t = hms(new Date(m.t));
  li.innerHTML = `<span class="t">${t}</span><span class="${m.level}"></span>`;
  li.lastChild.textContent = m.text;
  $("log").prepend(li);
  while ($("log").children.length > 200) $("log").lastChild.remove();
}
function hms(d) { return [d.getHours(), d.getMinutes(), d.getSeconds()].map((n) => String(n).padStart(2, "0")).join(":"); }
function tickClock() {
  const s = hms(new Date());
  $("clock").innerHTML = [...s].map((c) => /\d/.test(c) ? `<span class="d">${c}</span>` : `<span class="sep">:</span>`).join("");
}
setInterval(tickClock, 1000); tickClock();
setInterval(() => drawChart(), 5000);                  // 시간축이 흐르도록
window.addEventListener("resize", () => { drawChart(); });

showProcess(null); drawMap(); connect();

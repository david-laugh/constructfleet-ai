"use strict";
const $ = (id) => document.getElementById(id);
const LABEL = { start: "작업 시작", approve: "승인", pause: "일시정지", resume: "재개", stop: "정지",
  status: "로봇 상태", warmup: "준비운동", cancel: "시험 동작 취소" };
const NEED_CONFIRM = new Set(["start", "approve", "resume", "warmup"]);
// 공정 단계 (process_flow 실행 순서: 토공 P1~P3 → 자재 P4~P5 → 호퍼 P7 → 종료 P6)
const STAGES = ["P0", "P1", "P2", "P3", "P4", "P5", "P7", "P6"];
const STAGE_NAME = { P0: "현장 초기화", P1: "토공 준비", P2: "토공", P3: "토공 마무리", P4: "자재 준비", P5: "자재 운송",
  P7: "호퍼", P6: "종료" };
const ROLE_NAME = { spotter: "스포터", laborer: "레이버러", worker: "작업", blade: "블레이드" };
let lastProcess = null, procLog = [];

let ws = null, cfg = { robots: [], battery_v: { ok: 7.4, low: 7.0 }, stale_s: 10 };
const robots = {};
let pending = null;   // 확인 대기 중인 명령 {command, source, text}

// ---------------------------------------------------------------- 서버 연결
function connect() {
  ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws`);   // 443 HTTPS: wss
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
    window.__cfHello = m;          // Copilot(assistant.js) 이 늦게 로드돼도 처음 상태를 받게
    cfg = m.config;
    badge("mqttBadge", m.mqtt ? "MQTT 연결" : "MQTT 끊김", m.mqtt);
    badge("llmBadge", m.llm ? "LLM 켜짐" : "LLM 꺼짐 (규칙만)", m.llm ? true : null);
    buildRobots(); buildCams();
    Object.entries(m.robots).forEach(([id, d]) => updateRobot(id, d));
    procLog = m.process_log || [];
    showProcess(m.process);
    $("log").innerHTML = ""; m.log.forEach(addLog);
    showScenario(m.scenario);
  } else if (m.type === "robot") updateRobot(m.robot_id, m.data);
  else if (m.type === "process") {
    const p = m.data, prev = lastProcess || {};
    if (p && (p.state_id !== prev.state_id || p.status !== prev.status))
      procLog = procLog.concat([{ timestamp: p.timestamp, state_id: p.state_id, state_name: p.state_name, status: p.status,
        reason: p.reason, zone_id: p.zone_id }]).slice(-60);
    showProcess(p);
  }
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
// 12-02 로봇 상태: 1×4 버튼 (번호 + 배터리 아이콘 + 이상 표시) → 누르면 상세 팝업 (조회 전용, 실시간 갱신).
// 배터리: 전압→잔량(%) 검증된 변환이 이 시스템에 없음 → 잔량은 계산하지 않는다. 전압이 오면 기존 기준
// (robots.json battery_v: 정상 ≥ ok, 주의 ≥ low, 그 아래 위험) 으로 색만 정하고 아이콘은 '잔량 미확인' 무늬.
// 전송 주기: 텔레메트리의 로봇 시계 t_ms 와 seq 로 잰 값 (최근 수신 경과 시간과 별개).
const telRate = {};            // rid -> [[seq, t_ms], ...] 최근 텔레메트리 (전송 주기 측정)
let rdOpen = null, rdSel = null;
const ICON_OFF = '<svg viewBox="0 0 16 16" aria-hidden="true"><circle cx="8" cy="8" r="6.2" fill="none" stroke="currentColor" stroke-width="1.6"/><path d="M3.8 12.2 12.2 3.8" stroke="currentColor" stroke-width="1.6"/></svg>';
const ICON_ALERT = '<svg viewBox="0 0 16 16" aria-hidden="true"><path d="M8 1.6 15 14H1z" fill="currentColor"/><path d="M8 6v3.6M8 11.3v.9" stroke="#fff" stroke-width="1.6" stroke-linecap="round"/></svg>';
const ICON_ROBOT = '<svg viewBox="0 0 24 24" aria-hidden="true"><rect x="5" y="8" width="14" height="9" rx="2.5" fill="none" stroke="currentColor" stroke-width="1.7"/><path d="M12 8V5M9 20v-3M15 20v-3M5 12H3M21 12h-2" stroke="currentColor" stroke-width="1.7" stroke-linecap="round"/><circle cx="9.5" cy="12.3" r="1.2" fill="currentColor"/><circle cx="14.5" cy="12.3" r="1.2" fill="currentColor"/></svg>';

function robotState(id) {
  const d = robots[id] || {}, tel = d.telemetry || {}, st = d.status || {};
  const online = st.connection !== "offline" && d.age_s !== null && d.age_s !== undefined && d.age_s < cfg.stale_s;
  const v = typeof tel.battery_mv === "number" ? tel.battery_mv / 1000 : null;
  // 연결이 끊겼거나 오래된 값은 정상으로 보이지 않게: 배터리 단계는 연결된 동안만
  const batt = !online || v === null ? "none" : v >= cfg.battery_v.ok ? "ok" : v >= cfg.battery_v.low ? "low" : "bad";
  return { d, tel, st, online, v, batt, estop: online && !!tel.estop, fallen: !!d.fallen };
}
const BATT_TXT = { ok: "정상", low: "낮음", bad: "위험 — 교체", none: "데이터 없음" };
function batteryIcon(state) {
  // pct 가 없으므로 채움 비율 대신 '잔량 미확인' 사선 무늬 (전압 단계 색). 데이터 없음 = 빈 회색 아이콘 + 사선 한 줄
  const fill = state === "none" ? '<path d="M5 9.5 13 2.5" class="bi-x"/>'
    : '<rect x="2.2" y="2.2" width="13.6" height="7.6" rx="1" class="bi-fill"/><path d="M4 9.8 10 2.2M8.5 9.8 14.5 2.2" class="bi-hatch"/>';
  return `<svg class="bi ${state}" viewBox="0 0 20 12" aria-hidden="true"><rect x="0.8" y="0.8" width="16.4" height="10.4" rx="2" class="bi-body"/>`
    + `<rect x="17.6" y="3.6" width="1.8" height="4.8" rx="0.6" class="bi-cap"/>${fill}</svg>`;
}
function buildRobots() {
  $("robots").innerHTML = "";
  cfg.robots.forEach((r) => {
    const b = document.createElement("button");
    b.type = "button"; b.className = "rbtn off"; b.id = "r-" + r.robot_id;
    b.innerHTML = `<span class="rb-name">${r.name || r.robot_id}</span><span class="rb-batt">${batteryIcon("none")}</span><span class="rb-flag"></span>`;
    b.onclick = () => openRobot(r.robot_id);
    $("robots").appendChild(b);
  });
}
function updateRobot(id, d) {
  robots[id] = d;
  const tel = d.telemetry || {};
  if (typeof tel.seq === "number" && typeof tel.t_ms === "number") {
    const q = (telRate[id] = telRate[id] || []), last = q[q.length - 1];
    if (!last || tel.seq !== last[0]) { q.push([tel.seq, tel.t_ms]); if (q.length > 12) q.shift(); }
  }
  const el = $("r-" + id);
  if (el) {
    const S = robotState(id), name = (cfg.robots.find((r) => r.robot_id === id) || {}).name || id;
    const flag = !S.online ? "off" : S.estop ? "estop" : S.fallen ? "fall" : S.batt === "bad" ? "batt" : "";
    el.className = "rbtn" + (S.online ? "" : " off") + (flag && flag !== "off" ? " alert" : "") + (rdSel === id ? " sel" : "");
    el.querySelector(".rb-batt").innerHTML = batteryIcon(S.batt);
    el.querySelector(".rb-flag").innerHTML = flag === "off" ? ICON_OFF : flag ? ICON_ALERT : "";
    el.querySelector(".rb-flag").className = "rb-flag " + flag;
    const why = { off: "연결 끊김", estop: "비상정지", fall: "넘어짐", batt: "배터리 위험" }[flag];
    el.setAttribute("aria-label", `${name} — ${why || "정상 연결"}, 배터리 ${BATT_TXT[S.batt]}. 누르면 상세 정보`);
  }
  if (rdOpen === id) renderRobotDetail();
  showFalls();
}

// ---- 상세 팝업 (조회 전용). 열려 있는 동안 새 데이터가 오면 다시 그림 (복사해 고정하지 않음)
function measuredPeriod(id) {
  const q = telRate[id] || [];
  if (q.length < 3) return null;
  const [s0, t0] = q[0], [s1, t1] = q[q.length - 1];
  return s1 > s0 && t1 > t0 ? (t1 - t0) / (s1 - s0) : null;     // 로봇 시계 기준 ms / 메시지
}
function openRobot(id) {
  rdOpen = id; rdSel = id;
  cfg.robots.forEach((r) => updateRobot(r.robot_id, robots[r.robot_id] || {}));
  if (window.CFTwin) window.CFTwin.highlight(id, 6000);           // 기존 지도 강조 (위치가 있을 때만)
  renderRobotDetail();
  rdPlace();
  $("rdBack").classList.remove("hidden");
  $("rdClose").focus({ preventScroll: true });
}
function closeRobot() { rdOpen = null; $("rdBack").classList.add("hidden"); }
// 팝업은 정지 막대 바로 아래부터: 정지 버튼(위)을 가리지도, 정지 막대가 팝업 머리를 가리지도 않게
function rdPlace() {
  const b = $("mbar"), r = b && b.getBoundingClientRect();
  const top = r && r.height ? Math.max(0, r.bottom) : 0;
  $("rdBack").style.setProperty("--rd-top", Math.round(top) + "px");
}
addEventListener("scroll", () => { if (rdOpen) rdPlace(); }, { passive: true });
addEventListener("resize", () => { if (rdOpen) rdPlace(); });
function renderRobotDetail() {
  const id = rdOpen; if (!id) return;
  const S = robotState(id), r = cfg.robots.find((x) => x.robot_id === id) || {};
  const tel = S.tel, st = S.st, d = S.d;
  const esc = (t) => String(t ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  const row = (k, v, cls) => `<div class="rd-row"><dt>${k}</dt><dd class="${cls || ""}">${v}</dd></div>`;
  const per = measuredPeriod(id);
  const pose = window.CFTwin && window.CFTwin.pose(id);
  const role = lastProcess && (lastProcess.roles || {})[id];
  $("rdTitle").textContent = r.name || id;
  $("rdId").textContent = id;
  $("rdIcon").innerHTML = ICON_ROBOT;
  const conn = d.age_s === null || d.age_s === undefined ? ["연결 기다리는 중", "muted"]
    : S.online ? ["연결됨", "ok"] : [`연결 끊김 (마지막 수신 ${Math.round(d.age_s)} s 전)`, "bad"];
  $("rdBody").innerHTML =
    `<section class="rd-sec"><h3>배터리</h3>
      <div class="rd-batt">${batteryIcon(S.batt)}<span class="rd-batt-st ${S.batt}">${BATT_TXT[S.batt]}</span></div>
      <dl>${row("잔량", "미확인 <span class=\"muted\">— 전압→잔량 변환 기준이 없어 계산하지 않음</span>")}
      ${row("전압", S.v === null ? "수신 값 없음 <span class=\"muted\">(펌웨어가 battery_mv 를 보내지 않음)</span>" : `${S.v.toFixed(2)} V`, S.batt)}
      ${row("판정 기준", `정상 ≥ ${cfg.battery_v.ok} V · 낮음 ≥ ${cfg.battery_v.low} V · 그 아래 위험`, "muted")}</dl></section>
     <section class="rd-sec"><h3>로봇 정보</h3><dl>
      ${row("연결 상태", conn[0], conn[1])}
      ${row("로봇 상태", tel.state ? esc(tel.state) + (tel.action ? " · " + esc(tel.action) : "") : "—")}
      ${row("비상정지", tel.estop ? `걸림 <span class="muted">${esc(tel.estop_reason || "")}</span>` : tel.estop === 0 || tel.estop === false ? "아님" : "—", tel.estop ? "bad" : "")}
      ${row("최근 수신", d.age_s === null || d.age_s === undefined ? "—" : `${d.age_s.toFixed(1)} s 전`)}
      ${row("전송 주기 (측정)", per ? `${Math.round(per)} ms <span class="muted">(${(1000 / per).toFixed(1)} Hz, 로봇 시계·순번 기준)</span>` : "측정 중")}
      ${row("초음파", typeof tel.sonar_cm === "number" && tel.sonar_valid !== 0 ? `${tel.sonar_cm} cm` : "값 없음")}
      ${row("위치", pose && typeof pose.x_m === "number" ? `(${pose.x_m.toFixed(2)}, ${pose.y_m.toFixed(2)}) m` : "추정 위치 없음")}
      ${row("역할", role ? (ROLE_NAME[role] || role) : "없음")}
      ${row("현재 작업", lastProcess ? esc(lastProcess.state_name || lastProcess.state_id) : "공정 없음")}
      ${row("자세", d.fallen ? `넘어짐${typeof d.tilt_deg === "number" ? ` (기울기 ${d.tilt_deg}°)` : ""}` : typeof tel.pitch_deg === "number" ? `서 있음 (roll ${tel.roll_deg}°, pitch ${tel.pitch_deg}°)` : "—", d.fallen ? "warn" : "")}
      ${row("보행", tel.gait_state ? esc(tel.gait_state) : "—")}
      ${row("Wi-Fi 신호", typeof tel.rssi === "number" ? `${tel.rssi} dBm` : "—")}
      ${row("펌웨어", esc(tel.fw || st.node || "—"))}
     </dl></section>`;
}
$("rdClose").onclick = closeRobot;
$("rdDone").onclick = closeRobot;
$("rdBack").addEventListener("click", (e) => { if (e.target === $("rdBack")) closeRobot(); });   // 팝업 밖 터치
document.addEventListener("keydown", (e) => { if (e.key === "Escape" && rdOpen) closeRobot(); });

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
const esc = (t) => String(t ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
function showProcess(p) {
  lastProcess = p || null;
  const cur = p && p.state_id ? p.state_id.slice(0, 2) : null;
  const idx = STAGES.indexOf(cur);
  const noHopper = p && p.hoppers_total === 0;
  const hopperOnly = p && p.mission === "hopper";
  $("stages").innerHTML = STAGES.map((s, i) => {
    const skip = (s === "P7" && noHopper) || (hopperOnly && ["P1", "P2", "P3", "P5"].includes(s));
    const tone = i === idx && p ? ({ waiting_operator: "err", stuck: "err", waiting_order: "wait", paused: "wait", waiting_robots: "wait" }[p.status] || "") : "";
    return `<div class="stage ${i < idx ? "done" : i === idx ? "now" : ""} ${tone} ${skip && i !== idx ? "skip" : ""}"`
      + ` title="${s}${skip ? " (이 지도에서는 없음)" : ""}">${STAGE_NAME[s]}</div>`;
  }).join("");
  const st = p ? (PROC_STATUS[p.status] || p.status || "") : "";
  $("stageText").innerHTML = p ? `<b title="${esc(p.state_id)}">${esc(p.state_name || p.state_id)}</b> · <span class="pst ${esc(p.status)}">${esc(st)}</span>`
    + (p.reason ? ` · ${esc(p.reason)}` : "") : "공정 상태 없음";
  $("procDetail").classList.toggle("hidden", !p);
  if (!p) return;
  // 지금 단계의 세부 상태 (순서대로: 지나온 것 ✓, 지금 것 강조)
  const ss = p.stage_states || [];
  const k = ss.findIndex(([sid]) => sid === p.state_id);
  $("subSteps").innerHTML = ss.map(([sid, name], i) =>
    `<span class="sub ${i < k ? "done" : i === k ? "now" : ""}" title="${esc(sid)}">${esc(name)}</span>`).join("<i>›</i>");
  // 로봇 역할: 토공 단계는 4대 모두 블레이드, 자재·호퍼 단계는 공정 엔진이 정한 역할
  const roles = p.roles || {};
  const earth = ["P1", "P2", "P3"].includes(cur);
  $("procRoles").innerHTML = `<span class="muted">역할</span> ` + cfg.robots.map((r) => {
    const role = roles[r.robot_id] || (earth ? "blade" : null);
    return `<span class="role ${role || "idle"}">${esc(r.name || r.robot_id)} · ${role ? (ROLE_NAME[role] || role) : "대기"}</span>`;
  }).join("");
  const zt = p.zones_total || [], zd = new Set(p.zones_done || []);
  $("procZones").innerHTML = zt.length ? `<span class="muted">자재 구역</span> ` + zt.map((z) =>
    `<span class="zone ${zd.has(z) ? "done" : z === p.zone_id ? "now" : ""}">${esc(z)}${zd.has(z) ? " ✓" : ""}</span>`).join("")
    + ` <span class="muted">${zd.size}/${zt.length}</span>` : "";
  $("procLogN").textContent = procLog.length ? `(${procLog.length})` : "";
  $("procLog").innerHTML = procLog.slice().reverse().slice(0, 30).map((e) => {
    const t = e.timestamp ? new Date(e.timestamp).toLocaleTimeString("ko-KR", { hour12: false }) : "";
    return `<li><span class="muted">${esc(t)}</span> <b title="${esc(e.state_id)}">${esc(e.state_name || e.state_id)}</b>`
      + (e.status && e.status !== "running" ? ` <span class="pst ${esc(e.status)}">${esc(PROC_STATUS[e.status] || e.status)}</span>` : "")
      + `<div class="muted small">${esc(e.reason || "")}</div></li>`;
  }).join("");
  Object.keys(robots).forEach((id) => updateRobot(id, robots[id]));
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
let rec = null, listening = false, finalText = "", micOrigin = "v";
// 12-02 AI Copilot (assistant.js) 연동: 누르고 말하기의 실제 상태를 이벤트로 알림. 녹음 방식·명령 경로는 그대로.
function voiceEmit(state, extra) { window.dispatchEvent(new CustomEvent("cf-voice", { detail: { state, ...(extra || {}) } })); }
if (!SR) { $("mic").disabled = true; $("heard").textContent = "이 브라우저는 음성 인식을 지원하지 않습니다 (Chrome 사용)"; }
// 12-02: 누를 때마다 인식 객체를 새로 만든다. iPhone(WebKit: Safari·iOS Chrome)은 한 번 멈춘 객체를 다시 start() 하면
// 조용히 실패해서 두 번째 말부터 인식이 안 됐다. 녹음 방식(누르고 말하기)·전송 경로는 그대로.
function makeRec() {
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
    voiceEmit("interim", { text: finalText + interim, final: !interim });
    if (finalText && lat && !lat.sent) lat.final = performance.now();   // 마지막 확정 결과가 나온 시각
    // 정지는 손을 떼기 전이라도 바로 보낸다
    if (/정지|멈춰|멈추|스톱|스탑|그만/.test(finalText + interim) && !/일시/.test(finalText + interim)) {
      if (!rec._stopSent) { rec._stopSent = true; latSent(true); send({ type: "voice", text: finalText + interim, uid: lat && lat.uid });
        voiceEmit("processing", { text: finalText + interim, early: true }); }
    }
  };
  rec.onerror = (e) => {
    $("heard").textContent = "음성 인식 오류: " + e.error + (e.error === "not-allowed" ? " (마이크 권한 허용)" : "");
    if (e.error !== "aborted" && e.error !== "no-speech") voiceEmit("error", { error: e.error });
    if (e.error === "not-allowed" || e.error === "service-not-allowed" || e.error === "audio-capture") listening = false;
  };
  rec.onend = () => {
    if (listening) { try { rec.start(); } catch (_) {} return; }  // 누르고 있는 동안 끊기면 다시 듣기
    $("mic").classList.remove("on");
    if (rec._cancel) { rec._cancel = false; voiceEmit("cancelled"); return; }   // 취소: 들은 말을 보내지 않음
    const t = finalText.trim() || $("heard").textContent.trim();
    const real = t && t !== "…" && t !== "—" && t !== "듣는 중…" && !t.startsWith("음성 인식 오류");
    if (!rec._stopSent && real) { latSent(false); send({ type: "voice", text: t, uid: lat && lat.uid }); voiceEmit("processing", { text: t }); }
    else if (!rec._stopSent) voiceEmit("empty");
  };
  return rec;
}
function micDown(origin) {
  if (!SR || listening) return;
  micOrigin = origin === "assistant" || window.CFAssistant ? "a" : "v";   // a = Copilot 이 결과를 보여 줌
  listening = true; finalText = ""; confirmNo();
  lat = { uid: micOrigin + Date.now().toString(36), press: performance.now() };
  $("heard").textContent = "듣는 중…"; $("mic").classList.add("on");
  const old = rec;
  if (old) { old.onend = old.onerror = old.onresult = null; try { old.abort(); } catch (_) {} }   // 이전 객체는 버림
  makeRec(); rec._stopSent = false; rec._cancel = false;
  try { rec.start(); voiceEmit("listening"); } catch (e) { listening = false; voiceEmit("error", { error: "start-failed" }); }
}
function micUp() { if (!rec || !listening) return; listening = false; latMark("release"); rec.stop(); }
// 녹음 취소 (패널 닫기·페이지 이탈): 들은 말을 보내지 않는다
function micCancel() { if (!rec || !listening) return; listening = false; rec._cancel = true; try { rec.abort(); } catch (_) {} }
addEventListener("pagehide", micCancel);
document.addEventListener("visibilitychange", () => { if (document.hidden) micCancel(); });
$("mic").addEventListener("pointerdown", micDown);
$("mic").addEventListener("pointerup", micUp);
$("mic").addEventListener("pointerleave", micUp);

function onInterpretation(m) {
  latInterpreted(m);
  // Copilot 에서 말하거나 입력한 것 (uid a… / t…): 결과·승인은 Copilot 의 실행 카드가 맡는다 (같은 command 경로)
  if (window.CFAssistant && m.uid && /^[at]/.test(m.uid)) { window.CFAssistant.onInterpretation(m); return; }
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
  if (e.code === "Space") { e.preventDefault(); $("btnStop").click(); }
  else if (e.code === "KeyV" && !e.repeat) { if (window.CFAssistant) window.CFAssistant.open(); micDown("assistant"); }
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
// 12-02 결정: 관제 화면은 화면 크기와 상관없이 항상 모바일 배치 (PC 에서는 가운데 휴대폰 폭 한 줄).
// 지도 편집만 PC 배치 (휴대폰 폭에서는 편집이 안 됨).
const isMobile = () => true;   // 12-02: 지도 편집 제거 → 항상 모바일 배치
const mbarHome = { btnStop: null, mic: null };
function mobileBar(on) {
  ["btnStop"].forEach((id) => {
    const b = $(id);
    if (on && b.parentElement.id !== "mbar") { mbarHome[id] = [b.parentElement, b.nextSibling]; $("mbar").appendChild(b); }
    if (!on && b.parentElement.id === "mbar" && mbarHome[id]) mbarHome[id][0].insertBefore(b, mbarHome[id][1]);
  });
}
function fit() {
  const mob = isMobile(), st = $("stage");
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

// ---------------------------------------------------------------- AI Copilot (assistant.js) 에 주는 것
// 같은 함수·같은 상태를 그대로 넘긴다 (새 명령 경로 없음). 로봇 제어는 send({type:"command"}) 하나뿐.
window.CFDash = {
  send, camOn, latConfirmed: (c) => { if (lat && !lat.done && lat.interp !== undefined) latConfirmed(c); },
  robots, cfg: () => cfg, process: () => lastProcess, procLog: () => procLog,
  LABEL, STAGE_NAME, ROLE_NAME, PROC_STATUS,
  voice: { supported: !!SR, down: () => micDown("assistant"), up: micUp, cancel: micCancel, listening: () => listening },
};

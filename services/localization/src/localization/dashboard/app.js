"use strict";
// Dogistics localization dashboard. Values that are not measured are shown as N/A (never filled in).

const $ = (id) => document.getElementById(id);
const NA = '<span class="na">N/A</span>';
const fmt = (v, d = 1, unit = "") => (v === null || v === undefined || Number.isNaN(v)) ? NA : `${Number(v).toFixed(d)}${unit}`;
const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
const D2R = Math.PI / 180;

let state = null;
let hist = [];
let lastSeq = 0;
let lastPanoKey = "";

async function api(path, body) {
  const opt = body === undefined ? { method: "POST" } : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) };
  const r = await fetch(path, opt);
  const j = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(j.detail || r.statusText);
  return j;
}
function msg(text, err = false) { const m = $("msg"); m.textContent = text; m.className = err ? "msg err" : "msg"; }
async function act(fn, okText) { try { await fn(); if (okText) msg(okText); await poll(); } catch (e) { msg(e.message, true); } }
function kv(tableId, rows) { $(tableId).innerHTML = rows.map(([k, v]) => `<tr><td>${esc(k)}</td><td>${v}</td></tr>`).join(""); }

// ------------------------------------------------------------------ controls
function mode() { return document.querySelector('input[name=mode]:checked').value; }
$("btnStart").onclick = () => act(async () => {
  if (mode() === "live") {
    await api("/api/source/live", { url: $("liveUrl").value || null });
    hist = []; lastSeq = 0;
  } else {
    const name = $("replaySel").value;
    if (!name) throw new Error("REPLAY 할 녹화가 없다");
    await api("/api/source/replay", { name, speed: parseFloat($("replaySpeed").value), loop: $("replayLoop").checked, auto_scan: $("replayAutoScan").checked });
    hist = []; lastSeq = 0;
  }
}, "입력 시작");
$("btnStop").onclick = () => act(() => api("/api/source/stop"), "입력 정지");
$("btnPause").onclick = () => act(() => api("/api/source/pause"), "재생 일시정지 (REPLAY)");
$("btnResume").onclick = () => act(() => api("/api/source/resume"), "재생 재개");
$("btnTrueRot").onclick = () => act(async () => {
  const r = await api("/api/range/true_rotation", { total_deg: parseFloat($("trueRot").value) }); msg(`실제 총 회전: ${r.status}`);
});
$("btnRangeFetch").onclick = () => act(async () => { const r = await api("/api/robot/fetch_log"); msg(`거리 로그: ${r.status}`); });
$("btnRecStart").onclick = () => act(() => api("/api/record/start", {}), "녹화 시작");
$("btnRecStop").onclick = () => act(async () => { const r = await api("/api/record/stop"); msg(`녹화 저장: ${r.name || ""} (${r.frames || 0} frames)`); await loadRecordings(); });
function robotParams(steps) {
  return { angle_deg: +$("rpAngle").value, step_mm: +$("rpStep").value, move_ms: +$("rpMove").value,
           settle_ms: +$("rpSettle").value, steps, countdown_s: 15,
           // robot-side time cap: planned time + margin (rotscan limit 300 s)
           max_total_s: Math.min(300, Math.ceil(steps * (+$("rpMove").value + +$("rpSettle").value + 400) / 1000) + 20) };
}
$("btnScanStart").onclick = () => act(async () => {
  if ($("useRobot").checked) {
    await api("/api/scan/start", { robot: true, params: robotParams(+$("rpSteps").value) });
    msg("로봇 스캔 명령 전송 — 15초 안에 USB 선을 빼고 로봇에서 물러나세요");
  } else {
    await api("/api/scan/start", { robot: false });
    msg("스캔 시작 — 로봇을 제자리에서 천천히 회전시킨다 (외부 회전)");
  }
});
$("btnRobotTest").onclick = () => act(async () => {
  await api("/api/scan/start", { robot: true, params: robotParams(1) });
  msg("1스텝 시험 명령 전송 — 15초 후 1스텝 회전. 측정 결과는 Robot Control 에 표시된다");
});
$("btnRobotStop").onclick = () => act(() => api("/api/robot/stop"), "로봇 정지 명령 전달됨");
$("btnRobotProbe").onclick = () => act(() => api("/api/robot/probe"), "로봇 연결 확인");
let robotDefaultSet = false, stepsEdited = false;
$("rpSteps").oninput = () => { stepsEdited = true; };
$("btnScanPause").onclick = () => act(() => api("/api/scan/pause"), "스캔 일시정지");
$("btnScanResume").onclick = () => act(() => api("/api/scan/resume"), "스캔 재개");
$("btnScanAbort").onclick = () => act(() => api("/api/scan/abort"), "스캔 중단 (SAFE_STOP)");
$("btnScanSave").onclick = () => act(async () => { const r = await api("/api/scan/save"); msg(`저장됨: ${r.path}`); await loadScans(); });
$("btnScansRefresh").onclick = () => loadScans();
$("btnUnload").onclick = () => act(() => api("/api/scans/unload"), "불러온 결과 닫음");

async function loadRecordings() {
  const list = await (await fetch("/api/recordings")).json();
  const sel = $("replaySel"); const cur = sel.value;
  sel.innerHTML = list.map((r) => `<option value="${esc(r.name)}">${r.source_kind === "synthetic" ? "[SYNTHETIC] " : ""}${esc(r.name)} (${r.frames ?? "?"}f)</option>`).join("");
  if (cur) sel.value = cur;
}
async function loadScans() {
  const list = await (await fetch("/api/scans")).json();
  $("scanList").innerHTML = "<tr><th>scan</th><th>상태</th><th>회전</th><th>coverage</th><th></th></tr>" + list.map((s) =>
    `<tr><td>${s.synthetic ? '<span class="badge danger">SYN</span> ' : ""}${esc(s.scan_id)}<br><span class="muted">${esc(s.start_timestamp)}</span></td>
     <td>${esc(s.final_state)}</td><td>${fmt(s.swept_deg, 0, "°")}</td><td>${fmt(s.coverage_percent, 0, "%")}</td>
     <td><button class="secondary" data-scan="${esc(s.scan_id)}">불러오기</button></td></tr>`).join("");
  document.querySelectorAll("[data-scan]").forEach((b) => b.onclick = () => act(() => api(`/api/scans/${b.dataset.scan}/load`), "스캔 결과 불러옴"));
}

// ------------------------------------------------------------------- render
function renderHeader(s) {
  $("robotId").textContent = s.service.robot_id;
  const src = s.source || {};
  $("modeBadge").textContent = src.mode ? src.mode.toUpperCase() + (src.source_kind ? ` · ${src.source_kind}` : "") : "NO INPUT";
  $("synthBadge").classList.toggle("hidden", !src.synthetic);
  const c = s.camera.connection;
  $("connBadge").textContent = c;
  $("connBadge").className = "badge " + ({ connected: "ok", playing: "ok", connecting: "warn", paused: "warn", ended: "warn", disconnected: "danger", error: "danger" }[c] || "");
  const ls = s.loaded_scan;
  $("loadedBadge").classList.toggle("hidden", !ls);
  if (ls) $("loadedBadge").textContent = `불러온 스캔: ${ls.scan_id}${ls.synthetic ? " (SYNTHETIC)" : ""}`;
  const rec = s.recording;
  $("recInfo").textContent = rec ? `녹화 중: ${rec.name} · ${rec.frames} frames` : (s.last_recording ? `마지막 녹화: ${s.last_recording.name}` : "");
  $("btnRecStart").disabled = !(src.mode === "live") || !!rec;
  $("btnRecStop").disabled = !rec;
  if (s.service.last_error) msg(`서비스 오류: ${s.service.last_error}`, true);
}

function renderCamera(s) {
  const c = s.camera, src = s.source || {};
  kv("camTable", [
    ["연결 상태", esc(c.connection) + (src.last_error ? ` <span class="muted">(${esc(src.last_error)})</span>` : "")],
    ["입력", esc(src.url || src.path || "-")],
    ["해상도", c.width ? `${c.width} × ${c.height}` : NA],
    ["수신 FPS", fmt(c.receive_fps, 2)],
    ["처리 FPS", fmt(c.processing_fps, 2)],
    ["프레임 번호 / ID", c.frame_id ? `${esc(c.frame_id)}` : NA],
    ["수신 시각 (PC, UTC)", c.receive_timestamp ? esc(c.receive_timestamp) : NA],
    ["촬영 시각", '<span class="na">unavailable — 카메라가 촬영 시각을 제공하지 않음</span>'],
    ["보드 X-Timestamp (1 s 분해능)", fmt(c.board_timestamp_s, 0, " s")],
    ["수신→처리 지연", fmt(c.latency_ms, 1, " ms")],
    ["버린 프레임 (LIVE 최신 우선)", String(c.dropped_frames ?? 0)],
    ["재생 위치", src.mode === "replay" ? `${src.position ?? 0} / ${src.total ?? "?"} (${src.speed}x${src.loop ? ", 반복" : ""})` : "-"],
  ]);
}

function drawScan(s) {
  const cv = $("scanCanvas"), g = cv.getContext("2d");
  const W = cv.width, H = cv.height, cx = W / 2, cy = H / 2, R = W / 2 - 22;
  g.clearRect(0, 0, W, H);
  // base ring
  g.lineWidth = 14; g.strokeStyle = "#2a3039"; g.beginPath(); g.arc(cx, cy, R, 0, 2 * Math.PI); g.stroke();
  // coverage segments: bearing b (CCW+, 0 = up). canvas angle = -PI/2 - b
  const segs = s.scan.coverage_segments_deg || [];
  g.strokeStyle = "#2f8f55";
  for (const [a, b] of segs) { g.beginPath(); g.arc(cx, cy, R, -Math.PI / 2 - b * D2R, -Math.PI / 2 - a * D2R); g.stroke(); }
  // progress (swept) inner ring
  const p = s.scan.progress || 0;
  g.lineWidth = 6; g.strokeStyle = "#4ea1ff"; g.beginPath(); g.arc(cx, cy, R - 16, -Math.PI / 2, -Math.PI / 2 + p * 2 * Math.PI); g.stroke();
  // ticks
  g.fillStyle = "#8b95a3"; g.font = "11px sans-serif"; g.textAlign = "center"; g.textBaseline = "middle";
  for (let d = 0; d < 360; d += 45) {
    const b = d > 180 ? d - 360 : d; const a = -Math.PI / 2 - b * D2R;
    g.fillText(`${b > 0 ? "+" : ""}${b}°`, cx + Math.cos(a) * (R + 14), cy + Math.sin(a) * (R + 14));
  }
  const ray = (bDeg, color, len, width, dash = []) => {
    const a = -Math.PI / 2 - bDeg * D2R; g.setLineDash(dash); g.strokeStyle = color; g.lineWidth = width;
    g.beginPath(); g.moveTo(cx, cy); g.lineTo(cx + Math.cos(a) * len, cy + Math.sin(a) * len); g.stroke(); g.setLineDash([]);
  };
  ray(0, "#ffb020", R - 24, 2, [4, 3]); // start direction
  const o = s.orientation;
  if (o && o.yaw_deg !== null) ray(o.yaw_deg, o.tracking_status === "tracking" ? "#ff5a5a" : "#f5b13d", R - 24, 3);
  g.fillStyle = "#e6e9ee"; g.beginPath(); g.arc(cx, cy, 4, 0, 2 * Math.PI); g.fill();
  g.font = "bold 18px sans-serif";
  g.fillText(o && o.cumulative_yaw_deg !== null ? `${o.cumulative_yaw_deg.toFixed(1)}°` : "—", cx, cy + 34);
  g.font = "11px sans-serif"; g.fillStyle = "#8b95a3"; g.fillText("누적 yaw (영상 추정)", cx, cy + 52);
}

function renderScan(s) {
  const sc = s.scan, o = s.orientation;
  kv("scanTable", [
    ["상태", `<b>${esc(sc.state)}</b>${sc.phase && sc.phase !== sc.state ? ` <span class="muted">(${esc(sc.phase)})</span>` : ""}`],
    ["scan id", esc(sc.scan_id || "-")],
    ["현재 추정 yaw", o ? fmt(o.yaw_deg, 1, "°") : NA],
    ["누적 회전각", o ? fmt(o.cumulative_yaw_deg, 1, "°") : NA],
    ["스캔 회전 범위", fmt(sc.swept_deg, 1, "°")],
    ["진행률 (360° 기준)", fmt((sc.progress || 0) * 100, 0, "%")],
    ["관측 coverage", fmt(sc.coverage_percent, 0, "%")],
    ["명령 회전각", sc.commands && sc.commands.length ? esc(JSON.stringify(sc.commands.slice(-1)[0])) : '<span class="na">명령 없음 (외부 회전)</span>'],
    ["추정 vs 명령", '<span class="na">N/A — 회전 명령 미사용</span>'],
    ["루프 폐합 (시작 화면 재인식)", sc.loop_closure ? `검출 · 오차 ${fmt(sc.loop_closure.closure_error_deg, 2, "°")} · 보정 ${sc.loop_closure.correction_applied ? "적용" : "미적용"}` : NA],
    ["종료 사유", esc(sc.stop_reason || "-")],
  ]);
  $("events").innerHTML = (sc.events || []).slice().reverse().map((e) => `<li>${esc(e.t)} ${esc(e.from)} → <b>${esc(e.to)}</b> ${esc(e.reason || "")}</li>`).join("");
  const st = sc.state;
  const scanning = ["SCAN_READY", "ROTATING", "FRAME_CAPTURE", "ORIENTATION_UPDATE", "PAUSED"].includes(st);
  $("btnScanStart").disabled = scanning || !s.orientation;
  $("btnScanPause").disabled = !["ROTATING", "FRAME_CAPTURE", "ORIENTATION_UPDATE"].includes(st);
  $("btnScanResume").disabled = st !== "PAUSED";
  $("btnScanAbort").disabled = !scanning;
  $("btnScanSave").disabled = scanning || !sc.scan_id;
  drawScan(s);
}

function renderPanorama(s) {
  const key = s.loaded_scan ? `L${s.loaded_scan.scan_id}` : `P${s.scan.panorama_frames}-${s.scan.state}-${s.scan.scan_id}`;
  if (key !== lastPanoKey && (s.loaded_scan || s.scan.panorama_frames > 0)) {
    lastPanoKey = key; $("pano").src = `/api/panorama.jpg?k=${encodeURIComponent(key)}&t=${Date.now()}`;
  }
  const noPano = !s.loaded_scan && !s.scan.panorama_frames;
  if (noPano) { $("pano").removeAttribute("src"); lastPanoKey = ""; }
  $("pano").classList.toggle("hidden", noPano);
  const segs = (s.loaded_scan ? s.loaded_scan.coverage_segments_deg : s.scan.coverage_segments_deg) || [];
  const cov = s.loaded_scan ? s.loaded_scan.coverage_percent : s.scan.coverage_percent;
  $("covText").innerHTML = `관측 ${fmt(cov, 0, "%")} · 관측 구간 ${segs.map(([a, b]) => `[${a}°, ${b}°]`).join(" ") || "-"} · 파노라마 프레임 ${s.loaded_scan ? s.loaded_scan.panorama_frames : s.scan.panorama_frames}`;
}

function drawPolar(s) {
  const cv = $("polarCanvas"), g = cv.getContext("2d");
  const W = cv.width, cx = W / 2, cy = W / 2, R = W / 2 - 20;
  g.clearRect(0, 0, W, W);
  const lms = s.loaded_scan ? s.loaded_scan.landmarks : s.landmarks;
  const rm = s.loaded_scan ? s.loaded_scan.range_map : s.range_map;
  const B = (p) => (p.bearing_step_deg ?? p.bearing_deg);  // step-based bearing once the true total is known
  const rpts = rm ? rm.points.filter((p) => p.valid && B(p) !== null && B(p) !== undefined) : [];
  const rNoBearing = rm ? rm.points.filter((p) => p.valid).length - rpts.length : 0;
  const dists = lms.filter((l) => l.distance_m !== null).map((l) => l.distance_m).concat(rpts.map((p) => p.distance_m));
  const maxD = dists.length ? Math.max(0.5, Math.ceil(Math.max(...dists) * 1.15 * 2) / 2) : null;
  $("polarKind").textContent = rpts.length
    ? `(초음파 거리 지도 · ${rpts.length}점 · 최대 ${maxD} m · 방위 ${rm.bearing_mode === "uniform_steps"
        ? `스텝 기준 (총 ${rm.true_total_deg}° ÷ ${rm.planned_steps} = ${rm.deg_per_step_true.toFixed(1)}°/step)`
        : (rm.bearing_scale_corrected ? "카메라 Yaw · 루프 폐합 보정" : "카메라 Yaw · 미보정")})`
    : (maxD ? `(거리 측정 포함 · 최대 ${maxD} m)` : "(방향 기반 관측 지도 — 거리 미측정)");
  const q = rm && rm.quality;
  $("rangeStatus").textContent = ((!s.loaded_scan && s.range_status) ? `거리 데이터: ${s.range_status}` : "")
    + (rNoBearing > 0 ? ` · 방위 없는 거리 ${rNoBearing}개 (카메라 추적 실패) → '실제 총 회전' 입력 시 스텝 기준으로 표시` : "")
    + (q ? ` · 장애물 ${q.obstacles}개 (중복 통합 ${q.fused_duplicates}, 충돌 ${q.conflicts}) · ${q.note}` : "");
  g.strokeStyle = "#2a3039"; g.lineWidth = 1;
  for (let i = 1; i <= 4; i++) { g.beginPath(); g.arc(cx, cy, (R * i) / 4, 0, 2 * Math.PI); g.stroke(); }
  g.fillStyle = "#8b95a3"; g.font = "10px sans-serif"; g.textAlign = "left";
  if (maxD) for (let i = 1; i <= 4; i++) g.fillText(`${((maxD * i) / 4).toFixed(1)} m`, cx + 3, cy - (R * i) / 4 + 10);
  // coverage ring
  const segs = (s.loaded_scan ? s.loaded_scan.coverage_segments_deg : s.scan.coverage_segments_deg) || [];
  g.lineWidth = 5; g.strokeStyle = "#2f8f55";
  for (const [a, b] of segs) { g.beginPath(); g.arc(cx, cy, R + 8, -Math.PI / 2 - b * D2R, -Math.PI / 2 - a * D2R); g.stroke(); }
  const pt = (bDeg, r) => { const a = -Math.PI / 2 - bDeg * D2R; return [cx + Math.cos(a) * r, cy + Math.sin(a) * r]; };
  // fused obstacles (observation model): band at distance +-sigma over bearing +-sigma, one per obstacle;
  // repeated observations of the same obstacle are merged server-side instead of being drawn again
  const obs = rm && rm.obstacles && rm.obstacles.length ? rm.obstacles : null;
  const trusted = !rm || !rm.quality || rm.quality.bearing_trusted;
  if (obs && maxD) {
    for (const ob of obs) {
      const half = Math.max(2, Math.min(40, (ob.bearing_sigma_deg || 0) + (ob.bearing_span_deg || 0) / 2));
      const r0 = Math.max(4, ((ob.distance_m - ob.distance_sigma_m) / maxD) * R);
      const r1 = ((ob.distance_m + ob.distance_sigma_m) / maxD) * R;
      const a0 = -Math.PI / 2 - (ob.bearing_deg + half) * D2R, a1 = -Math.PI / 2 - (ob.bearing_deg - half) * D2R;
      const [bl, gr, rd] = ob.color_bgr || [120, 120, 120];
      g.fillStyle = `rgba(${rd},${gr},${bl},0.35)`;
      g.beginPath(); g.moveTo(cx, cy); g.arc(cx, cy, r0, a0, a1); g.closePath(); g.fill();
      g.fillStyle = `rgba(${rd},${gr},${bl},0.9)`;
      g.beginPath(); g.arc(cx, cy, r1, a0, a1); g.arc(cx, cy, r0, a1, a0, true); g.closePath(); g.fill();
      g.strokeStyle = ob.conflict ? "#ff5a5a" : "#4ea1ff"; g.lineWidth = ob.conflict ? 2 : 1.2; g.stroke();
      if (ob.observations > 1) {
        const [tx, ty] = pt(ob.bearing_deg, r1 + 9); g.fillStyle = "#e6e9ee"; g.font = "10px sans-serif"; g.textAlign = "center";
        g.fillText(`×${ob.observations}`, tx, ty);
      }
    }
    for (const p of rpts) { const [x, y] = pt(B(p), (p.distance_m / maxD) * R); g.fillStyle = "#4ea1ff"; g.beginPath(); g.arc(x, y, 2, 0, 2 * Math.PI); g.fill(); }
  } else if (rpts.length && maxD && !trusted) {
    // bearing magnitude unverified: raw samples only, dashed, no fusion and no closed outline
    g.setLineDash([3, 3]); g.strokeStyle = "#8b95a3"; g.lineWidth = 1;
    for (const p of rpts) { const [x, y] = pt(B(p), (p.distance_m / maxD) * R); g.beginPath(); g.moveTo(cx, cy); g.lineTo(x, y); g.stroke(); }
    g.setLineDash([]);
    for (const p of rpts) { const [x, y] = pt(B(p), (p.distance_m / maxD) * R); g.fillStyle = "#8b95a3"; g.beginPath(); g.arc(x, y, 3, 0, 2 * Math.PI); g.fill(); }
  } else if (rpts.length && maxD) {
    // (range maps without an observation model) each sample = wedge out to the measured distance
    const bins = new Map();
    for (const p of rpts) bins.set(Math.round((((B(p) % 360) + 360) % 360) / 2) * 2, p);
    const sorted = [...bins.entries()].sort((a, b) => a[0] - b[0]).map(([, p]) => p);
    const half = sorted.length > 1 ? Math.min(12, 180 / sorted.length) : 8;
    for (const p of sorted) {
      const r = (p.distance_m / maxD) * R, b = B(p);
      const [bl, gr, rd] = p.color_bgr || [120, 120, 120];
      g.fillStyle = `rgba(${rd},${gr},${bl},0.75)`;
      g.beginPath(); g.moveTo(cx, cy);
      g.arc(cx, cy, r, -Math.PI / 2 - (b + half) * D2R, -Math.PI / 2 - (b - half) * D2R); g.closePath(); g.fill();
    }
    g.strokeStyle = "#4ea1ff"; g.lineWidth = 2; g.beginPath();
    sorted.forEach((p, i) => { const [x, y] = pt(B(p), (p.distance_m / maxD) * R); i ? g.lineTo(x, y) : g.moveTo(x, y); });
    if (sorted.length > 2 && (rm.true_total_deg ?? 0) >= 350) g.closePath();  // close only if a full turn
    g.stroke();
    for (const p of rpts) { const [x, y] = pt(B(p), (p.distance_m / maxD) * R); g.fillStyle = "#4ea1ff"; g.beginPath(); g.arc(x, y, 3, 0, 2 * Math.PI); g.fill(); }
  }
  // start + heading
  g.setLineDash([4, 3]); g.strokeStyle = "#ffb020"; g.lineWidth = 1.5; g.beginPath(); g.moveTo(cx, cy); g.lineTo(...pt(0, R)); g.stroke(); g.setLineDash([]);
  const o = s.orientation;
  if (!s.loaded_scan && o && o.yaw_deg !== null) {
    const [x, y] = pt(o.yaw_deg, 36); g.strokeStyle = "#ff5a5a"; g.lineWidth = 3; g.beginPath(); g.moveTo(cx, cy); g.lineTo(x, y); g.stroke();
  }
  g.fillStyle = "#e6e9ee"; g.beginPath(); g.arc(cx, cy, 6, 0, 2 * Math.PI); g.fill();
  for (const l of lms) {
    if (l.bearing_deg === null) continue;
    g.font = "11px sans-serif"; g.textAlign = "center";
    if (l.distance_m !== null && maxD) {
      const [x, y] = pt(l.bearing_deg, (l.distance_m / maxD) * R);
      g.fillStyle = "#ff6bff"; g.beginPath(); g.arc(x, y, 6, 0, 2 * Math.PI); g.fill();
      g.fillStyle = "#e6e9ee"; g.fillText(`${l.landmark_id} ${l.distance_m.toFixed(2)}m`, x, y - 10);
    } else {
      g.setLineDash([3, 4]); g.strokeStyle = "#c58bff"; g.lineWidth = 1.5;
      const [x, y] = pt(l.bearing_deg, R); g.beginPath(); g.moveTo(...pt(l.bearing_deg, 14)); g.lineTo(x, y); g.stroke(); g.setLineDash([]);
      g.fillStyle = "#c58bff"; const [tx, ty] = pt(l.bearing_deg, R - 30);
      g.textAlign = tx > cx + 20 ? "right" : tx < cx - 20 ? "left" : "center";
      g.fillText(`${l.landmark_id} (거리 ?)`, tx, ty); g.textAlign = "center";
    }
  }
  $("lmTable").innerHTML = "<tr><th>landmark</th><th>방위</th><th>거리</th><th>방식</th><th>신뢰도</th><th>실측(GT)</th><th>오차</th></tr>" + (lms.length ? lms.map((l) =>
    `<tr><td>${esc(l.landmark_id)} <span class="muted">×${l.observations}</span></td><td>${fmt(l.bearing_deg, 1, "°")}</td>
     <td>${l.distance_m !== null ? fmt(l.distance_m, 3, " m") + (l.distance_std_m !== null ? ` ±${l.distance_std_m.toFixed(3)}` : "") : '<span class="na">null</span>'}</td>
     <td>${esc(l.distance_source)}</td><td>${fmt(l.confidence, 2)}</td>
     <td>${s.loaded_scan ? fmt(l.ground_truth_distance_m, 3, " m") : `<input type="text" size="5" data-gt="${l.marker_id}" placeholder="m" value="${l.ground_truth_distance_m ?? ""}">`}</td>
     <td>${fmt(l.distance_error_m, 3, " m")}</td></tr>`).join("") : '<tr><td colspan="7" class="na">스캔 중 검출된 마커 없음</td></tr>');
  document.querySelectorAll("[data-gt]").forEach((inp) => inp.onchange = () => act(() => api(`/api/landmarks/${inp.dataset.gt}/ground_truth`, { distance_m: inp.value === "" ? null : parseFloat(inp.value) }), "실측 거리 입력됨"));
}

function lineChart(canvasId, series, opts = {}) {
  const cv = $(canvasId), g = cv.getContext("2d");
  const W = cv.width = cv.clientWidth || cv.width, H = cv.height;
  g.clearRect(0, 0, W, H);
  const pad = 30;
  const all = series.flatMap((s) => s.data.filter((v) => v !== null && v !== undefined));
  g.fillStyle = "#8b95a3"; g.font = "10px sans-serif";
  g.fillText(opts.title || "", pad, 11);
  if (!all.length) { g.fillText("N/A — 데이터 없음", W / 2 - 40, H / 2); return; }
  let lo = opts.min ?? Math.min(...all), hi = opts.max ?? Math.max(...all);
  if (hi - lo < 1e-6) { hi += 1; lo -= 1; }
  const n = Math.max(...series.map((s) => s.data.length));
  const X = (i) => pad + (i / Math.max(1, n - 1)) * (W - pad - 6);
  const Y = (v) => H - 14 - ((v - lo) / (hi - lo)) * (H - 30);
  g.strokeStyle = "#2a3039"; g.beginPath(); g.moveTo(pad, Y(lo)); g.lineTo(W - 6, Y(lo)); g.stroke();
  g.fillText(hi.toFixed(opts.dp ?? 0), 2, Y(hi) + 3); g.fillText(lo.toFixed(opts.dp ?? 0), 2, Y(lo));
  let lx = pad + 120;
  for (const s of series) {
    g.strokeStyle = s.color; g.lineWidth = 1.4; g.beginPath(); let pen = false;
    s.data.forEach((v, i) => { if (v === null || v === undefined) { pen = false; return; } pen ? g.lineTo(X(i), Y(v)) : g.moveTo(X(i), Y(v)); pen = true; });
    g.stroke(); g.fillStyle = s.color; g.fillText(s.label, lx, 11); lx += g.measureText(s.label).width + 14;
  }
}

function renderMetrics(s) {
  const h = hist.slice(-400);
  const rawDiffers = h.some((x) => x.yaw_raw_deg !== null && x.yaw_raw_deg !== undefined && x.yaw_deg !== null && Math.abs(x.yaw_raw_deg - x.yaw_deg) > 0.05);
  lineChart("chartYaw", [{ label: rawDiffers ? "보정 yaw [°]" : "누적 yaw [°]", color: "#ff5a5a", data: h.map((x) => x.yaw_deg) },
    ...(rawDiffers ? [{ label: "raw yaw [°]", color: "#8b95a3", data: h.map((x) => x.yaw_raw_deg) }] : []),
    ...(h.some((x) => x.yaw_error_deg_synthetic !== null && x.yaw_error_deg_synthetic !== undefined) ? [{ label: "yaw 오차 [°] (SYNTHETIC GT)", color: "#f5b13d", data: h.map((x) => x.yaw_error_deg_synthetic) }] : [])],
    { title: "Yaw", dp: 0 });
  lineChart("chartFeat", [{ label: "keypoints", color: "#3ccf6e", data: h.map((x) => x.keypoints) },
    { label: "matches", color: "#4ea1ff", data: h.map((x) => x.matches) }, { label: "inliers", color: "#ffb020", data: h.map((x) => x.inliers) }],
    { title: "Features", min: 0 });
  lineChart("chartTime", [{ label: "처리 [ms]", color: "#c58bff", data: h.map((x) => x.proc_ms) }, { label: "지연 [ms]", color: "#8b95a3", data: h.map((x) => x.latency_ms) }],
    { title: "Timing", min: 0 });
  const o = s.orientation;
  const statusCount = {}; h.forEach((x) => statusCount[x.status] = (statusCount[x.status] || 0) + 1);
  kv("metricTable", [
    ["Tracking 상태", o ? `<b class="st-${o.tracking_status === "tracking" ? "implemented" : o.tracking_status === "degraded" ? "conditional" : "not_implemented"}">${esc(o.tracking_status)}</b>${o.relocalized ? " (재위치추정)" : ""}` : NA],
    ["프레임 간 회전량", o ? fmt(o.rel_yaw_deg, 2, "°") : NA],
    ["특징점 / 매칭 / 인라이어", o ? `${o.keypoints} / ${o.matches} / ${o.inliers}` : NA],
    ["매칭 성공률 (inlier ratio)", o ? fmt(o.inlier_ratio !== null ? o.inlier_ratio * 100 : null, 1, "%") : NA],
    ["신뢰도", o ? fmt(o.confidence, 2) : NA],
    ["회전 모델 잔차", o ? fmt(o.residual_px, 2, " px") : NA],
    ["yaw 외 회전 (흔들림/기울기)", o ? fmt(o.off_axis_deg, 2, "°") : NA],
    ["키프레임 수", o ? String(o.keyframes) : NA],
    ["처리 시간 (특징/추정)", o ? `${fmt(o.timings_ms.features_ms, 1)} / ${fmt(o.timings_ms.match_estimate_ms, 1)} ms` : NA],
    ["최근 상태 분포", Object.entries(statusCount).map(([k, v]) => `${k}:${v}`).join(" ") || NA],
    ["yaw 오차 (SYNTHETIC GT 전용)", o && o.yaw_error_deg_synthetic !== undefined ? fmt(o.yaw_error_deg_synthetic, 2, "°") : NA],
    ["거리 추정 오차", (s.landmarks || []).some((l) => l.distance_error_m !== null) ? s.landmarks.filter((l) => l.distance_error_m !== null).map((l) => `${esc(l.landmark_id)}: ${fmt(l.distance_error_m, 3, " m")}`).join(", ") : NA],
  ]);
}

const MOTION_KO = { stationary: "정지", rotating_in_place: "제자리 회전", translation_suspected: "이동(시차) 의심", moving_unestimated: "이동 중 · 추정 안 함" };
function renderDiag(s) {
  const d = s.loaded_scan ? s.loaded_scan.diagnostics : s.diagnostics;
  $("diagSrc").textContent = s.loaded_scan ? `(불러온 스캔 ${s.loaded_scan.scan_id} 저장 시점)` : "(현재 입력)";
  if (!d) { kv("diagTable", [["진단", '<span class="na">N/A — 이 스캔은 진단 정보 저장 이전 버전</span>']]); return; }
  const st = d.stationary || {}, cur = st.current, lp = d.loop || {}, pa = d.panorama || {}, us = d.ultrasonic, mo = d.motion || {}, it = d.intrinsics || {};
  const same = pa.same_turn || {}, cross = pa.cross_turn || {};
  const counts = mo.counts || {};
  kv("diagTable", [
    ["Raw Yaw (보정 없음)", fmt(d.yaw_raw_deg, 2, "°")],
    ["보정된 Yaw", d.yaw_corrected_deg !== null && d.yaw_corrected_deg !== undefined
      ? `${fmt(d.yaw_corrected_deg, 2, "°")} <span class="muted">(보정량 ${fmt(d.yaw_correction_deg, 2, "°")})</span>`
      : '<span class="na">N/A — 루프 폐합 보정 전</span>'],
    ["정지 Yaw drift (현재 정지 구간)", cur ? `${fmt(cur.drift_deg, 3, "°")} / ${fmt(cur.duration_s, 1, " s")} · σ ${fmt(cur.std_deg, 3, "°")}` : '<span class="na">N/A — 정지 구간 아님</span>'],
    ["정지 Yaw drift (누적)", st.runs ? `|drift| ${fmt(st.abs_drift_deg_per_min, 3, "°/min")} · 최대 변동 ${fmt(st.max_range_deg, 3, "°")} · ${st.runs}구간 ${fmt(st.still_time_s, 0, " s")}` : '<span class="na">N/A — 2 s 이상 정지 구간 없음</span>'],
    ["Keyframe 수 (현재 / 생성)", d.keyframes !== null && d.keyframes !== undefined ? `${d.keyframes} / ${d.keyframes_created}` : NA],
    ["재관측 Keyframe", d.reobserved_keyframes !== null && d.reobserved_keyframes !== undefined ? `${d.reobserved_keyframes}개 · ${d.reobservations}회 <span class="muted">(yaw 불일치로 병합 거부 ${d.reobserve_rejected ?? 0})</span>` : NA],
    ["재관측 Landmark (ArUco, 2회 이상 방문)", d.landmarks ? `${d.reobserved_landmarks} / ${d.landmarks}` : '<span class="na">N/A — 검출된 마커 없음</span>'],
    ["Loop Closure Detection", lp.detection ? esc(lp.detection) : NA],
    ["Loop Closure Correction", lp.correction ? `${esc(lp.correction)}${lp.closure_error_deg !== null && lp.closure_error_deg !== undefined ? ` · 폐합 오차 ${fmt(lp.closure_error_deg, 2, "°")}` : ""}${lp.scale_measured_over_true ? ` · 측정/실제 ${fmt(lp.scale_measured_over_true, 3)}` : ""}` : '<span class="na">N/A — 루프 미검출</span>'],
    ["Panorama Alignment Error (같은 바퀴)", same.measured ? `중앙값 ${fmt(same.median_abs_error_deg, 2, "°")} · p90 ${fmt(same.p90_abs_error_deg, 2, "°")} (${same.measured}회)` : '<span class="na">N/A — 겹침 없음/측정 불가</span>'],
    ["Panorama 재관측 (다음 바퀴 겹침)", cross.insertions ? `일치 ${cross.consistent} · 충돌 ${cross.conflicting} · 검증불가 ${cross.unverified} → 합성 제외 ${cross.not_blended}${cross.median_abs_error_deg !== null ? ` · 오차 중앙값 ${fmt(cross.median_abs_error_deg, 2, "°")}` : ""}` : '<span class="na">N/A — 한 바퀴 이상 겹친 관측 없음</span>'],
    ["초음파 유효성", us ? `유효 ${us.usable} / ${us.samples}${Object.keys(us.invalid_reasons || {}).length ? ` <span class="muted">(${Object.entries(us.invalid_reasons).map(([k, v]) => `${esc(k)} ${v}`).join(", ")})</span>` : ""}` : '<span class="na">N/A — 초음파 데이터 없음</span>'],
    ["초음파 불확실성", us ? `방위 σ ${fmt(us.median_bearing_sigma_deg, 1, "°")} (빔 ±${us.beam_half_deg}°, 가정) · 거리 σ ${fmt(us.median_distance_sigma_m, 3, " m")} · 위치 σ ${us.robot_position_sigma_m === null ? '<span class="na">N/A</span>' : fmt(us.robot_position_sigma_m, 2, " m")} · 방위 출처 ${esc(us.bearing_source)}${us.bearing_trusted ? "" : ' <b class="st-conditional">(크기 미검증)</b>'}` : NA],
    ["초음파 통합", us ? `장애물 ${us.obstacles} · 중복 통합 ${us.fused_duplicates} · 충돌 ${us.conflicts}` : NA],
    ["움직임 구분 (현재)", mo.current ? esc(MOTION_KO[mo.current] || mo.current) : NA],
    ["움직임 구분 (프레임 수)", Object.keys(counts).length ? Object.entries(counts).map(([k, v]) => `${esc(MOTION_KO[k] || k)} ${v}`).join(" · ") + (d.panorama_skipped_translation ? ` · 시차 의심으로 파노라마 제외 ${d.panorama_skipped_translation}` : "") : NA],
    ["초음파 측정 시 움직임", us ? (us.motion_state === "walking_turn" ? '걸으며 회전 (위치 이동 있음, 미추정)' : "제자리 회전 (가정)") : NA],
    ["내부 파라미터 / Yaw 크기", it.source ? `${esc(it.source)} · HFOV ${fmt(it.hfov_deg, 1, "°")} · ${esc(it.yaw_scale)}${lp.implied_hfov_deg ? ` · 루프 폐합 추정 HFOV ${fmt(lp.implied_hfov_deg, 1, "°")} (보정값 아님)` : ""}${it.panorama_projection === "loop_scale_implied" ? " · 파노라마는 루프 배율 초점거리로 그림" : ""}` : NA],
  ]);
}

function renderIntr(s) {
  const i = s.intrinsics, r = s.ranging;
  kv("intrTable", [
    ["내부 파라미터 출처", i ? `<b class="${i.source === "assumed" ? "st-conditional" : "st-implemented"}">${esc(i.source)}</b>${i.note ? ` <span class="muted">${esc(i.note)}</span>` : ""}` : NA],
    ["fx, fy / cx, cy", i ? `${i.fx}, ${i.fy} / ${i.cx}, ${i.cy}` : NA],
    ["수평 화각", i ? fmt(i.hfov_deg, 1, "°") : NA],
    ["보정 재투영 오차", i ? fmt(i.rms_reprojection_px, 3, " px") : NA],
    ["ArUco 사전 / 마커 크기", `${esc(r.aruco_dict)} / ${r.marker_size_m ? r.marker_size_m + " m" : '<span class="na">미설정</span>'}`],
    ["거리 추정", r.metric_enabled ? '<b class="st-implemented">활성 (aruco_pnp)</b>' : `<b class="st-conditional">bearing_only</b> <span class="muted">(${esc(r.reason || "")})</span>`],
  ]);
  const rc = s.robot_control;
  renderRobot(s, rc);
  $("capTable").innerHTML = "<tr><th>기능</th><th>상태</th><th>비고</th></tr>" + s.capabilities.map((c) =>
    `<tr><td>${esc(c.feature)}</td><td class="st-${esc(c.status)}">${esc(c.status)}</td><td class="muted">${esc(c.note)}</td></tr>`).join("");
  const ls = s.loaded_scan;
  $("loadedJson").classList.toggle("hidden", !ls);
  if (ls) { const { events, landmarks, ...rest } = ls; $("loadedJson").textContent = JSON.stringify(rest, null, 2); }
}

function renderRobot(s, rc) {
  const scanning = ["SCAN_READY", "ROTATING", "FRAME_CAPTURE", "ORIENTATION_UPDATE", "PAUSED"].includes(s.scan.state);
  const live = s.source && s.source.mode === "live";
  $("robotPort").textContent = rc.port ? `(${rc.port})` : "";
  $("robotReason").textContent = rc.available ? "" : (rc.reason || "");
  $("btnRobotTest").disabled = !rc.available || scanning || !live || !s.orientation;
  $("btnRobotStop").disabled = rc.controller !== "mechdog_serial_rotscan";
  $("btnRobotProbe").disabled = rc.controller !== "mechdog_serial_rotscan";
  $("useRobotWrap").classList.toggle("hidden", !rc.available);
  if (rc.available && !robotDefaultSet) { $("useRobot").checked = true; robotDefaultSet = true; }
  if (!rc.available) $("useRobot").checked = false;
  $("scanModeNote").innerHTML = $("useRobot").checked
    ? "스캔 모드: <b>commanded_stepwise</b> — 시작 후 15초 카운트다운, 로봇이 rotscan.py 로 스텝 회전한다. 명령값과 카메라 측정 Yaw 를 별도로 기록한다."
    : "스캔 모드: <b>external_rotation</b> — 로봇을 사람이 직접 돌리거나 녹화 영상을 REPLAY 한다 (회전 명령 없음).";
  const cal = rc.step_calibration;
  // Suggest a step count only once the angle magnitude is corrected by loop closure; until then keep the
  // overshoot default (40 steps, ~1.5 turns) so the start view is seen again and the scale can be measured.
  const corrected = cal && cal.steps_detail && cal.steps_detail.loop_scale_measured_over_true;
  if (corrected && !stepsEdited && Math.abs(cal.measured_deg_per_step) > 0.5) {
    $("rpSteps").value = Math.min(60, Math.ceil(400 / Math.abs(cal.measured_deg_per_step)));
  }
  const rs = rc.robot_status, fw = rc.firmware;
  kv("robotTable", [
    ["제어 경로", esc(rc.controller) + (rc.available ? ' <b class="st-implemented">사용 가능</b>' : ' <b class="st-not_implemented">사용 불가</b>')],
    ["로봇 펌웨어", fw ? `${esc(fw.machine)} · files ${esc((fw.files || []).join(", "))}` : NA],
    ["rotscan 상태 (USB 연결 시)", rs ? `${esc(rs.phase)} step ${rs.step}/${rs.steps}${rs.reason ? " · " + esc(rs.reason) : ""}` : NA],
    ["현재 계획", rc.plan ? `${esc(rc.plan.command_id)} · ${rc.plan.params.steps} 스텝 × param ${rc.plan.params.angle_deg}° · 남은 ${rc.plan.remaining_s.toFixed(0)} s` : NA],
    ["스텝당 회전 (카메라 측정)", cal ? `${fmt(cal.measured_deg_per_step, 1, "°")}/step (param ${cal.angle_param_deg}°, 보폭 ${cal.step_mm} mm, ${cal.steps} 스텝 계획 · 누적 ${fmt(cal.measured_total_yaw_deg, 1, "°")}` + (cal.steps_detail ? ` · 측정된 스텝 ${cal.steps_detail.accepted_steps}개` : "") + ")" : NA],
    ["루프 폐합 (각도 배율)", (() => { const lc = s.scan.loop_closure; if (!lc || lc.scale_measured_over_true === undefined) return NA;
      return `측정/실제 ${fmt(lc.scale_measured_over_true, 3)} (쌍 ${lc.pairs}, 범위 ${fmt(lc.scale_min, 3)}–${fmt(lc.scale_max, 3)}) · 실제 화각 ${fmt(lc.implied_hfov_deg, 1, "°")} · 실제 총 회전 ${fmt(lc.corrected_total_yaw_deg, 0, "°")} (초과 ${fmt(lc.overshoot_deg, 0, "°")})`; })()],
    ["스캔 프레임 (이동 중 / 실패)", s.scan.scan_id ? `${s.scan.frames} (${s.scan.moving_frames ?? 0} / ${s.scan.lost_frames})` : NA],
  ]);
  const cd = rc.countdown_remaining_s;
  $("countdown").classList.toggle("hidden", cd === null || cd === undefined);
  if (cd !== null && cd !== undefined) $("countdown").textContent = `회전 시작까지 ${Math.ceil(cd)} 초 — USB 선을 빼고 물러나세요`;
}

async function poll() {
  try {
    state = await (await fetch("/api/state")).json();
    renderHeader(state); renderCamera(state); renderScan(state); renderPanorama(state); drawPolar(state); renderDiag(state); renderIntr(state);
  } catch (e) { msg(`대시보드 서버 연결 실패: ${e.message}`, true); }
}
async function pollHistory() {
  try {
    const items = await (await fetch(`/api/history?since=${lastSeq}`)).json();
    if (items.length && items[0].seq < lastSeq) hist = [];
    for (const it of items) { hist.push(it); lastSeq = it.seq; }
    if (state && state.camera.frame_id === null) { hist = []; lastSeq = 0; }
    hist = hist.slice(-1200);
    if (state) renderMetrics(state);
  } catch (e) { /* shown by poll() */ }
}
// reset the history cursor when a new input session starts (seq restarts at 1)
setInterval(async () => { if (state && state.camera.frame_id && hist.length && lastSeq > 0) {
  const m = /frame-(\d+)$/.exec(state.camera.frame_id); if (m && parseInt(m[1], 10) < lastSeq) { hist = []; lastSeq = 0; } } }, 1000);

// Visual SLAM block (adapter /api/slam/summary). Kept separate from the rotation-only localization above:
// different coordinate frame, non-metric scale, no RobotPose.
async function pollSlam() {
  try {
    const d = await (await fetch("/api/slam/summary")).json();
    $("slamNote").textContent = `${d.source_label} · ${d.scale_note} · ${d.frame_note}`;
    const r = d.run, NA = "N/A";
    const f = (v, n = 1) => (v === null || v === undefined) ? NA : Number(v).toFixed(n);
    $("slamKv").innerHTML = [
      ["엔진", d.engine.reachable ? `연결 가능 (${d.engine.address})` : `연결 불가 (${d.engine.address})`],
      ["실행", r ? `${r.status} · ${r.source} (${r.source_kind})` : "없음"],
      ["Tracking State", r ? r.tracking_state : NA],
      ["판정", r && r.outcome ? `${r.outcome.label} — ${r.outcome.reason}` : NA],
      ["SLAM 위치 (임의 단위)", r && r.position_slam_units ? r.position_slam_units.map((v) => f(v, 3)).join(", ") : NA],
      ["Keyframes / Map Points", r ? `${r.num_keyframes ?? NA} / ${r.num_landmarks ?? NA}` : NA],
      ["Relocalization / Loop Closure / 지도 리셋", r ? `${r.relocalizations ?? NA} / ${r.loop_closures ?? NA} / ${r.map_resets ?? NA}` : NA],
      ["입력 / 처리 FPS", r ? `${f(r.input_fps)} / ${f(r.processing_fps)}` : NA],
      ["내부 파라미터", r ? (r.intrinsics_source ?? NA) : NA],
    ].map(([k, v]) => `<tr><td>${k}</td><td>${v}</td></tr>`).join("");
  } catch (e) { /* server restarting */ }
}
pollSlam();
setInterval(pollSlam, 1000);

$("liveUrl").value = "";
loadRecordings(); loadScans(); poll(); pollHistory();
setInterval(poll, 400);
setInterval(pollHistory, 1000);
// Camera view: fetch the latest annotated frame whenever a new frame was processed.
// (Polling is more robust than a multipart <img>; /stream/annotated.mjpg is still available for other clients.)
let camFrame = null, camBusy = false;
setInterval(() => {
  if (camBusy || !state || !state.camera.frame_id || state.camera.frame_id === camFrame) return;
  camBusy = true; const id = state.camera.frame_id; const img = new Image();
  img.onload = () => { $("cam").src = img.src; camFrame = id; camBusy = false; };
  img.onerror = () => { camBusy = false; };
  img.src = `/api/frame.jpg?f=${encodeURIComponent(id)}&t=${Date.now()}`;
}, 60);

// Dogistics SLAM Map Viewer — dependency-free Canvas 2D renderer (works on the MechDog AP without internet).
// Draws only what the engine reported: map points (landmarks), keyframes, online trajectory, current pose, loop edges.
"use strict";

const $ = (id) => document.getElementById(id);
const fmt = (v, d = 1) => (v === null || v === undefined || Number.isNaN(v)) ? "N/A" : (typeof v === "number" ? v.toFixed(d) : String(v));
const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));

let status = null;
let mapData = null;      // live map (from /api/slam/map) or saved run map
let savedRun = null;     // run_id when a saved run is displayed
let lastMapVersion = -1;
let lastImgSeq = -1;
let lastTrackedPose = null;

// ------------------------------------------------------------------ api
async function api(path, opt) {
  const r = await fetch(path, opt);
  if (!r.ok) throw new Error(`${r.status} ${(await r.text()).slice(0, 200)}`);
  return r.json();
}
function showErr(msg) { const e = $("err"); e.textContent = msg || ""; e.classList.toggle("hidden", !msg); }

async function loadSources() {
  const list = await api("/api/slam/sources");
  $("srcSel").innerHTML = list.map((s) => `<option value="${esc(s.spec)}">[${esc(s.kind)}] ${esc(s.label)}</option>`).join("");
}
async function loadRuns() {
  const runs = await api("/api/slam/runs");
  $("runs").innerHTML = runs.slice(0, 30).map((r) => `<tr>
    <td>${esc(r.run_id.replace(/^slam-/, "").slice(0, 16))}</td><td>${esc(r.source)}</td><td>${esc(r.status)}</td>
    <td class="outcome-${esc(r.outcome?.label)}">${esc(r.outcome?.label ?? "N/A")}</td>
    <td>${r.final_map ? `${r.final_map.keyframes} / ${r.final_map.landmarks}` : "N/A"}</td>
    <td><button class="secondary" data-run="${esc(r.run_id)}">보기</button></td></tr>`).join("");
  $("runs").querySelectorAll("button[data-run]").forEach((b) => b.onclick = () => showSavedRun(b.dataset.run));
}
async function showSavedRun(runId) {
  const d = await api(`/api/slam/runs/${encodeURIComponent(runId)}`);
  savedRun = runId;
  // side panels show the saved run's own summary (run.json) and events, not the live run
  status = { ...d.run, events_tail: d.events || [], current_pose_wc: null, annotated_seq: null,
             tracking_state: `저장된 실행 (${d.run.status})` };
  renderStatus();
  $("engimg").removeAttribute("src");
  $("imgNote").textContent = "저장된 실행에는 엔진 프레임을 보관하지 않는다";
  const snap = d.map;
  const traj = (snap?.keyframes || []).slice().sort((a, b) => a.ts - b.ts).map((k) => [k.id, k.ts, k.pose_wc[3], k.pose_wc[7], k.pose_wc[11]]);
  mapData = { snapshot: snap, trajectory: traj, trajectory_kind: "final keyframes", current_pose_wc: null };
  $("mapInfo").innerHTML = `저장된 실행 ${esc(runId)} — ${snap?.final ? "최종 지도" : "마지막 스냅샷"} ` +
    `(${d.run.outcome?.label ?? "N/A"}) <button class="secondary" id="backLive">실시간 보기</button>`;
  $("backLive").onclick = () => showLive();
  fitView(); draw();
  if (window.onRunSelected) window.onRunSelected(runId);
}
function showLive() {
  savedRun = null; lastMapVersion = -1; mapData = null; history.replaceState(null, "", "/slam/");
  $("mapInfo").textContent = "";
  pollMap(); pollStatus();
  if (window.onRunSelected) window.onRunSelected("live");
}
// a robot scan has range data but no SLAM map: the 3D view shows a notice, the 2D view the occupancy grid
function showScan(scanId) {
  savedRun = `scan:${scanId}`; mapData = null;
  status = { tracking_state: "로봇 스캔 (SLAM 아님)", status: "saved scan", run_id: scanId, events_tail: [] };
  renderStatus();
  $("mapInfo").textContent = `로봇 스캔 ${scanId}: SLAM 지도 없음`;
  draw();
}

$("btnStart").onclick = async () => {
  showErr("");
  const body = { source: $("srcSel").value, speed: parseFloat($("speed").value || "1") };
  const h = parseFloat($("hfov").value); if (!Number.isNaN(h)) body.hfov_deg = h;
  const m = $("mapSel").value;
  if (m) { body.map_in = m; body.localize_only = $("locOnly").checked; }
  const mo = $("mapOut").value.trim(); if (mo) body.map_out = mo.endsWith(".msg") ? mo : `${mo}.msg`;
  try {
    await api("/api/slam/start", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
    savedRun = null; mapData = null; lastMapVersion = -1; lastTrackedPose = null; needFit = true;
  } catch (e) { showErr(`시작 실패: ${e.message}`); }
};
$("btnStop").onclick = () => api("/api/slam/stop", { method: "POST" }).catch((e) => showErr(e.message));

// 11-30: prior maps for relocalisation / localisation-only runs
api("/api/slam/maps").then((maps) => {
  for (const m of maps) {
    const o = document.createElement("option");
    o.value = m.name;
    o.textContent = `${m.name}${m.keyframes != null ? ` (KF ${m.keyframes}, LM ${m.landmarks})` : ""}${m.valid === false ? " [invalid]" : ""}`;
    $("mapSel").appendChild(o);
  }
}).catch((e) => showErr(`지도 목록: ${e.message}`));

// ------------------------------------------------------------------ status panels
function kv(rows) { return rows.map(([k, v]) => `<tr><td>${esc(k)}</td><td>${v}</td></tr>`).join(""); }

function renderStatus() {
  const s = status || {};
  const st = s.tracking_state || "NotStarted";
  const big = $("stateBig"); big.textContent = st; big.className = `statebig st-${savedRun ? "NotStarted" : st}`;
  // (saved run / scan: the big state shows the saved label, never a live colour)
  const oc = s.outcome;
  $("kvRun").innerHTML = kv([
    ["실행 상태", esc(s.status ?? "idle") + (s.run_id ? ` <span class="note">${esc(s.run_id)}</span>` : "")],
    ["판정", oc ? `<b class="outcome-${esc(oc.label)}">${esc(oc.label)}</b> <span class="note">${esc(oc.reason)}</span>` : "N/A"],
    ["Map Validity (자체 판정)", s.map_validity ? `<b class="outcome-${s.map_validity.state === "valid" ? "OK" : s.map_validity.state === "unvalidated" ? "SUSPECT" : "FAILED"}">${esc({ valid: "유효", unvalidated: "미검증 (엔진만 Tracking)", not_tracking: "추적 안 됨" }[s.map_validity.state] || s.map_validity.state)}</b> <span class="note">${esc(s.map_validity.reason)} · 엔진 상태 ${esc(s.map_validity.engine_state)}</span>` : "N/A"],
    ["프레임 (보냄 / 마지막 seq)", `${fmt(s.frames_sent, 0)} / ${fmt(s.last_seq, 0)}`],
    ["상태별 프레임", esc(JSON.stringify(s.state_counts || {}))],
    ["첫 초기화 프레임", fmt(s.first_init_seq, 0)],
    ["입력 FPS / 처리 FPS", `${fmt(s.input_fps)} / ${fmt(s.processing_fps)}`],
    ["엔진 처리 시간 (중앙값)", s.engine_ms_median != null ? `${fmt(s.engine_ms_median)} ms` : "N/A"],
    ["특징점 / 추적 Map Points", `${fmt(s.num_keypoints, 0)} / ${fmt(s.num_tracked_landmarks, 0)}`],
    ["Keyframes / Map Points", `${fmt(s.num_keyframes, 0)} / ${fmt(s.num_landmarks, 0)}`],
    ["Relocalization", fmt(s.relocalizations, 0)],
    ["Loop Closure", s.loop_detector_enabled === false ? "loop detector 꺼짐" : fmt(s.loop_closures, 0) + (s.loop_ba_running ? " (loop BA 실행 중)" : "")],
    ["지도 리셋", fmt(s.map_resets, 0)],
    ["Keyframe 기선 비율", s.map_geometry?.baseline_ratio != null ? `${(100 * s.map_geometry.baseline_ratio).toFixed(1)} % (기준 ≥ ${100 * s.map_geometry.baseline_ratio_min} %)` : "N/A"],
    ["현재 위치 (SLAM 단위)", s.current_pose_wc ? `${fmt(s.current_pose_wc[3], 3)}, ${fmt(s.current_pose_wc[7], 3)}, ${fmt(s.current_pose_wc[11], 3)}` : "N/A (추적 중 아님)"],
  ]);
  const src = s.source || {}, intr = s.intrinsics;
  $("kvSrc").innerHTML = kv([
    ["입력", esc(src.spec ?? "N/A")],
    ["종류", esc(src.kind ?? "N/A")],
    ["타임스탬프", esc(src.timestamp_source ?? "N/A")],
    ["원본 FPS", fmt(src.nominal_fps)],
    ["카메라 수신 FPS (LIVE)", fmt(s.camera_receive_fps)],
    ["LIVE 드롭 프레임", fmt(s.live_dropped_frames, 0)],
    ["해상도", src.image_size ? src.image_size.join("×") : "N/A"],
    ["내부 파라미터", intr ? `${esc(intr.source)} fx=${fmt(intr.fx)} fy=${fmt(intr.fy)} cx=${fmt(intr.cx)} cy=${fmt(intr.cy)}` : "N/A"],
    ["엔진", `${esc(s.engine ?? "stella_vslam")} @ ${esc(s.engine_address ?? "")}`],
  ]);
  const iw = $("intrWarn");
  if (intr && intr.source === "assumed") {
    iw.textContent = `내부 파라미터 가정값 (${intr.note || "보정 안 됨"}). 초점거리 오차만큼 지도 형태가 왜곡될 수 있다. 체커보드 보정 권장.`;
    iw.classList.remove("hidden");
  } else iw.classList.add("hidden");
  $("bSynthetic").classList.toggle("hidden", !src.synthetic);
  if (s.error) showErr(`실행 오류: ${s.error}`);

  const ev = (s.events_tail || []).slice().reverse();
  $("events").innerHTML = ev.length ? ev.map((e) => `<div class="ev-${esc(e.kind)}">#${esc(e.seq)} ${esc(e.kind)}` +
    `${e.from ? ` ${esc(e.from)}→${esc(e.to)}` : ""}${e.keyframe_ids ? ` KF ${esc(e.keyframe_ids.join("↔"))}` : ""}</div>`).join("")
    : `<div class="note">이벤트 없음</div>`;

  const lost = !savedRun && (st === "Lost");
  if (window.onStatus) window.onStatus(s);
  $("lostBanner").classList.toggle("hidden", !lost);
  lastTrackedPose = s.current_pose_wc || s.last_tracked_pose_wc || null;

  if (s.annotated_seq && s.annotated_seq !== lastImgSeq) {
    lastImgSeq = s.annotated_seq;
    $("engimg").src = `/api/slam/frame.jpg?seq=${s.annotated_seq}`;
    $("imgNote").textContent = `seq ${s.annotated_seq} · 엔진이 그린 특징점 (노랑: 지도 점과 매칭)`;
  }
}

async function pollStatus() {
  try {
    if (savedRun) return;
    status = await api("/api/slam/status");
    renderStatus();
    draw();
  } catch (e) { /* server restarting */ }
}
async function pollEngine() {
  try {
    const e = await api("/api/slam/engine");
    const b = $("bEngine");
    b.textContent = e.reachable ? `engine ${e.address} 연결 가능` : `engine ${e.address} 연결 불가`;
    b.className = `badge ${e.reachable ? "ok" : "danger"}`;
  } catch (e) { /* ignore */ }
}
async function pollMap() {
  if (savedRun) return;
  try {
    const d = await api(`/api/slam/map?since=${lastMapVersion}`);
    if (d.unchanged) return;
    lastMapVersion = d.map_version;
    mapData = { ...d, trajectory_kind: "online frames" };
    const snap = d.snapshot;
    $("mapInfo").textContent = snap ? `snapshot seq ${snap.seq}${snap.final ? " (최종)" : ""} · KF ${snap.keyframes.length} · MP ${snap.landmarks.count}` +
      ` · map epoch ${d.map_epoch}` : "지도 없음 (초기화 전)";
    if (needFit && snap && snap.keyframes.length >= 2) { fitView(); needFit = false; }
    draw();
  } catch (e) { /* ignore */ }
}

// ------------------------------------------------------------------ 3D view
const cv = $("map3d");
const ctx = cv.getContext("2d");
const view = { yaw: 0.6, pitch: 0.5, dist: 3, target: [0, 0, 1] };
let needFit = true;
const UP = [0, -1, 0]; // SLAM camera frame: y points down at initialisation

const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const norm = (a) => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };

function camBasis() {
  const cp = Math.cos(view.pitch), sp = Math.sin(view.pitch);
  const e = [cp * Math.sin(view.yaw), -sp, cp * Math.cos(view.yaw)]; // eye direction (up = -y)
  const eye = add(view.target, mul(e, view.dist));
  const f = norm(mul(e, -1));
  let r = cross(f, UP); if (Math.hypot(...r) < 1e-6) r = [1, 0, 0];
  r = norm(r);
  const u = cross(r, f);
  return { eye, f, r, u };
}

function projector() {
  const W = cv.width, H = cv.height, F = 0.9 * Math.min(W, H);
  const { eye, f, r, u } = camBasis();
  return (p) => {
    const v = sub(p, eye);
    const z = dot(v, f);
    if (z < 1e-3) return null;
    return [W / 2 + F * dot(v, r) / z, H / 2 - F * dot(v, u) / z, z];
  };
}

function poseParts(p) { return { R: [[p[0], p[1], p[2]], [p[4], p[5], p[6]], [p[8], p[9], p[10]]], t: [p[3], p[7], p[11]] }; }
const rot = (R, v) => [dot(R[0], v), dot(R[1], v), dot(R[2], v)];

function sceneScale() {
  const kfs = mapData?.snapshot?.keyframes || [];
  if (kfs.length < 2) return 0.3;
  const xs = kfs.map((k) => [k.pose_wc[3], k.pose_wc[7], k.pose_wc[11]]);
  const c = xs.reduce((a, b) => add(a, b), [0, 0, 0]).map((v) => v / xs.length);
  const d = xs.map((x) => Math.hypot(...sub(x, c))).sort((a, b) => a - b);
  return Math.max(d[Math.floor(d.length / 2)], 0.05);
}

function drawFrustum(P, pose, size, color, dashed = false, width = 1.2) {
  const { R, t } = poseParts(pose);
  const w = size * 0.6, h = size * 0.45, d = size;
  const corners = [[-w, -h, d], [w, -h, d], [w, h, d], [-w, h, d]].map((c) => P(add(rot(R, c), t)));
  const o = P(t);
  if (!o || corners.some((c) => !c)) return;
  ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dashed ? [4, 3] : []);
  ctx.beginPath();
  for (const c of corners) { ctx.moveTo(o[0], o[1]); ctx.lineTo(c[0], c[1]); }
  ctx.moveTo(corners[0][0], corners[0][1]);
  for (const c of [...corners.slice(1), corners[0]]) ctx.lineTo(c[0], c[1]);
  ctx.stroke(); ctx.setLineDash([]);
}

function fitView() {
  const snap = mapData?.snapshot;
  if (!snap) return;
  const pts = [];
  for (const k of snap.keyframes) pts.push([k.pose_wc[3], k.pose_wc[7], k.pose_wc[11]]);
  const xyz = snap.landmarks.xyz;
  const step = Math.max(1, Math.floor(xyz.length / 3 / 2000));
  for (let i = 0; i < xyz.length; i += 3 * step) pts.push([xyz[i], xyz[i + 1], xyz[i + 2]]);
  if (!pts.length) return;
  const axis = (j) => pts.map((p) => p[j]).sort((a, b) => a - b);
  const q = (arr, f) => arr[Math.min(arr.length - 1, Math.floor(f * arr.length))];
  const lo = [0, 1, 2].map((j) => q(axis(j), 0.05)), hi = [0, 1, 2].map((j) => q(axis(j), 0.95));
  view.target = lo.map((v, j) => (v + hi[j]) / 2);
  view.dist = Math.max(Math.hypot(...sub(hi, lo)) * 1.2, 0.2);
}

function resize() {
  const r = cv.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  cv.width = Math.round(r.width * dpr); cv.height = Math.round(r.height * dpr);
}

function draw() {
  resize();
  ctx.fillStyle = "#0b0e12"; ctx.fillRect(0, 0, cv.width, cv.height);
  const snap = mapData?.snapshot;
  if ($("follow").checked && !savedRun && status?.current_pose_wc) {
    const p = status.current_pose_wc; view.target = [p[3], p[7], p[11]];
  }
  const P = projector();
  const scale = sceneScale();
  const dpr = window.devicePixelRatio || 1;

  // origin axes (SLAM units)
  const o = P([0, 0, 0]);
  if (o) {
    for (const [v, c] of [[[scale, 0, 0], "#ff5a5a"], [[0, -scale, 0], "#3ccf6e"], [[0, 0, scale], "#4ea1ff"]]) {
      const e = P(v); if (!e) continue;
      ctx.strokeStyle = c; ctx.globalAlpha = 0.5; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(e[0], e[1]); ctx.stroke();
    }
    ctx.globalAlpha = 1;
  }
  if (!snap) {
    ctx.fillStyle = "#8b95a3"; ctx.font = `${14 * dpr}px system-ui`;
    ctx.fillText(String(savedRun || "").startsWith("scan:") ? "선택한 로봇 스캔에는 SLAM 지도가 없다 (초음파 Occupancy Grid 는 오른쪽 2D 지도)"
      : status?.status && status.status !== "idle" ? `지도 없음 — ${status.tracking_state || ""} (초기화 전에는 Map Point 가 없다)` : "실행 중인 SLAM 없음", 16 * dpr, 72 * dpr);
    return;
  }

  // map points
  const xyz = snap.landmarks.xyz;
  const local = new Set(snap.landmarks.local_idx || []);
  const ps = parseFloat($("ptSize").value) * dpr;
  ctx.fillStyle = "#9aa4b1";
  for (let i = 0, n = 0; i < xyz.length; i += 3, n++) {
    if (local.has(n)) continue;
    const q = P([xyz[i], xyz[i + 1], xyz[i + 2]]); if (q) ctx.fillRect(q[0], q[1], ps, ps);
  }
  ctx.fillStyle = "#ff7a45";
  for (const n of local) {
    const q = P([xyz[3 * n], xyz[3 * n + 1], xyz[3 * n + 2]]); if (q) ctx.fillRect(q[0], q[1], ps + dpr, ps + dpr);
  }

  // keyframe graph: spanning tree + loop edges
  const kById = new Map(snap.keyframes.map((k) => [k.id, k]));
  const center = (k) => [k.pose_wc[3], k.pose_wc[7], k.pose_wc[11]];
  if ($("showGraph").checked) {
    ctx.strokeStyle = "rgba(78,161,255,.35)"; ctx.lineWidth = 1; ctx.beginPath();
    for (const k of snap.keyframes) {
      const par = k.parent != null ? kById.get(k.parent) : null; if (!par) continue;
      const a = P(center(k)), b = P(center(par)); if (a && b) { ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); }
    }
    ctx.stroke();
  }
  ctx.strokeStyle = "#d07bff"; ctx.lineWidth = 2 * dpr; ctx.beginPath();
  for (const k of snap.keyframes) for (const id of k.loops || []) {
    const other = kById.get(id); if (!other || other.id < k.id) continue;
    const a = P(center(k)), b = P(center(other)); if (a && b) { ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); }
  }
  ctx.stroke();

  // trajectory (online frame poses of the current map epoch, or final keyframes for a saved run)
  const traj = mapData.trajectory || [];
  ctx.strokeStyle = "#3ccf6e"; ctx.lineWidth = 1.5 * dpr; ctx.beginPath();
  let started = false;
  for (const t of traj) {
    const q = P([t[2], t[3], t[4]]); if (!q) { started = false; continue; }
    if (!started) { ctx.moveTo(q[0], q[1]); started = true; } else ctx.lineTo(q[0], q[1]);
  }
  if (!savedRun && status?.current_pose_wc && started) {
    const p = status.current_pose_wc; const q = P([p[3], p[7], p[11]]); if (q) ctx.lineTo(q[0], q[1]);
  }
  ctx.stroke();

  // keyframes
  // frustum size: half the median spacing of consecutive keyframes (readable for both dense and sparse maps)
  const kfSorted = snap.keyframes.slice().sort((a, b) => a.id - b.id);
  const gaps = kfSorted.slice(1).map((k, i) => Math.hypot(...sub(center(k), center(kfSorted[i])))).filter((g) => g > 0).sort((a, b) => a - b);
  const ks = gaps.length ? Math.max(0.5 * gaps[Math.floor(gaps.length / 2)], scale * 0.02) : scale * 0.05;
  for (const k of snap.keyframes) drawFrustum(P, k.pose_wc, ks, "#4ea1ff", false, 1 * dpr);
  // keyframe selected in the shared slider (same id in the 2D view)
  if (window.selectedKfId != null && kById.has(window.selectedKfId)) drawFrustum(P, kById.get(window.selectedKfId).pose_wc, ks * 2.4, "#ffd23f", false, 2.6 * dpr);

  // current pose / last tracked pose
  if (!savedRun) {
    if (status?.current_pose_wc) drawFrustum(P, status.current_pose_wc, ks * 1.8, "#ff5a5a", false, 2.2 * dpr);
    else if (lastTrackedPose && status?.tracking_state === "Lost") drawFrustum(P, lastTrackedPose, ks * 1.8, "#8b95a3", true, 1.5 * dpr);
  }

  ctx.fillStyle = "#8b95a3"; ctx.font = `${11 * dpr}px system-ui`;
  ctx.fillText(`축 길이 = ${scale.toFixed(3)} SLAM 단위 (미터 아님) · 궤적: ${mapData.trajectory_kind}`, 12 * dpr, cv.height - 10 * dpr);
}

// interaction
let drag = null;
cv.addEventListener("contextmenu", (e) => e.preventDefault());
cv.addEventListener("pointerdown", (e) => { drag = { x: e.clientX, y: e.clientY, pan: e.button === 2 || e.shiftKey }; cv.setPointerCapture(e.pointerId); });
cv.addEventListener("pointerup", () => { drag = null; });
cv.addEventListener("pointermove", (e) => {
  if (!drag) return;
  const dx = e.clientX - drag.x, dy = e.clientY - drag.y; drag.x = e.clientX; drag.y = e.clientY;
  if (drag.pan) {
    const { r, u } = camBasis(); const k = view.dist / 600;
    view.target = add(view.target, add(mul(r, -dx * k), mul(u, dy * k)));
    $("follow").checked = false;
  } else {
    view.yaw -= dx * 0.008; view.pitch = Math.max(-1.55, Math.min(1.55, view.pitch + dy * 0.008));
  }
  draw();
});
cv.addEventListener("wheel", (e) => { e.preventDefault(); view.dist *= Math.exp(e.deltaY * 0.0012); draw(); }, { passive: false });
$("vTop").onclick = () => { view.pitch = 1.5; view.yaw = 0; draw(); };
$("vSide").onclick = () => { view.pitch = 0.15; draw(); };
$("vFit").onclick = () => { fitView(); draw(); };
for (const id of ["ptSize", "showGraph", "follow"]) $(id).addEventListener("change", draw);
window.addEventListener("resize", draw);

loadSources().catch((e) => showErr(e.message));
loadRuns().catch(() => {});
pollEngine();
setInterval(pollStatus, 300);
setInterval(pollMap, 1000);
setInterval(pollEngine, 5000);
setInterval(() => loadRuns().catch(() => {}), 10000);
draw();
// deep link: /slam/?run=<run_id> opens a saved run
{ const q = new URLSearchParams(location.search).get("run"); if (q) showSavedRun(q).catch((e) => showErr(e.message)); }

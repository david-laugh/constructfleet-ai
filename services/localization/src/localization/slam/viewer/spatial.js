// Dogistics 2D Spatial Map + run analysis (dependency-free Canvas 2D). Loaded after viewer.js and shares its globals
// ($, api, esc, fmt, mapData, savedRun, draw, showSavedRun, showLive, showScan).
// Two separate layers: "Projected SLAM Points" (engine map projected on the assumed ground plane, SLAM units unless a
// metric scale exists) and "Occupancy Grid" (only from real range observations with a metric pose).
"use strict";

let sp = null;            // last /api/spatial answer (slam layer or scan layer)
let spKind = "live";      // live | run | scan
let spId = "live";
let analysis = null;
const v2 = { mode: "top", cx: 0, cy: 0, ppm: 120, fitted: false };
const cv2d = $("map2d"), c2 = cv2d.getContext("2d");
const tl = $("timeline"), ct = tl.getContext("2d");

// ------------------------------------------------------------------ data selection (shared with the 3D view)
async function loadDataSources() {
  const d = await api("/api/spatial/sources");
  const cur = $("dataSel").value;
  const runs = d.slam_runs.filter((r) => r.final_map || r.outcome);
  $("dataSel").innerHTML = `<option value="live">LIVE / 실행 중 (REPLAY 포함)${d.live_active ? " ●" : ""}</option>` +
    `<optgroup label="저장된 SLAM 실행 (3D + Projected SLAM Points)">` +
    runs.slice(0, 250).map((r) => `<option value="run:${esc(r.run_id)}">${esc(r.run_id.replace(/^slam-/, "").slice(0, 16))} ${esc(String(r.source || "").replace(/^recording:mechdog-01_/, ""))} ${esc(r.outcome?.label || "")}</option>`).join("") +
    `</optgroup><optgroup label="로봇 스캔 (초음파 → Occupancy Grid, SLAM 지도 없음)">` +
    d.scans.map((s) => `<option value="scan:${esc(s.scan_id)}">${esc(s.scan_id.slice(5, 21))} 초음파 ${s.samples}개 (${esc(s.bearing_mode || "?")})</option>`).join("") + `</optgroup>`;
  $("cmpSel").innerHTML = `<option value="">없음</option>` +
    runs.slice(0, 250).map((r) => `<option value="${esc(r.run_id)}">${esc(r.run_id.replace(/^slam-/, "").slice(0, 16))} ${esc(String(r.source || "").replace(/^recording:mechdog-01_/, ""))} ${esc(r.outcome?.label || "")}</option>`).join("");
  const want = spKind === "run" ? `run:${spId}` : spKind === "scan" ? `scan:${spId}` : cur;
  if ([...$("dataSel").options].some((o) => o.value === want)) $("dataSel").value = want;
  if (deep.cmp && [...$("cmpSel").options].some((o) => o.value === deep.cmp)) { $("cmpSel").value = deep.cmp; deep.cmp = null; if (spKind === "run") fetchSpatial(); }
}
// deep link: /slam/?run=<id>&cmp=<run_id>&kf=<keyframe id>&view=side  or  /slam/?scan=<scan_id>
const deep = (() => { const q = new URLSearchParams(location.search); return { cmp: q.get("cmp"), kf: q.get("kf"), view: q.get("view"), scan: q.get("scan") }; })();
if (deep.view === "side") v2.mode = "side";

$("dataSel").onchange = () => {
  const v = $("dataSel").value;
  if (v === "live") showLive();
  else if (v.startsWith("run:")) showSavedRun(v.slice(4)).catch((e) => showErr(e.message));
  else if (v.startsWith("scan:")) { showScan(v.slice(5)); selectData("scan", v.slice(5)); }
};
$("cmpSel").onchange = () => { if (spKind === "run") fetchSpatial(); };

// called by viewer.js when the 3D view switches (saved run button, deep link, back to live)
window.onRunSelected = (id) => {
  if (id === "live") selectData("live", "live"); else selectData("run", id);
  const want = id === "live" ? "live" : `run:${id}`;
  if ([...$("dataSel").options].some((o) => o.value === want)) $("dataSel").value = want;
};

function selectData(kind, id) {
  spKind = kind; spId = id; sp = null; analysis = null; v2.fitted = false; window.selectedKfId = null;
  $("kvAnalysis").innerHTML = ""; tlA = null; tlB = null; renderTimelineInfo(); drawTimeline(); fetchSpatial();
  if (kind === "run") fetchAnalysis();
}

async function fetchSpatial() {
  try {
    if (spKind === "scan") sp = await api(`/api/spatial/scan/${encodeURIComponent(spId)}`);
    else {
      const cmp = spKind === "run" && $("cmpSel").value ? `&compare=${encodeURIComponent($("cmpSel").value)}` : "";
      sp = await api(`/api/spatial/slam?run=${encodeURIComponent(spId)}${cmp}`);
    }
    if (deep.kf != null && kfs().some((k) => String(k.id) === deep.kf)) { window.selectedKfId = Number(deep.kf); deep.kf = null; draw(); }
    updateKfSlider(); renderLayerState();
    if (!v2.fitted) fit2d();
    draw2d();
  } catch (e) { showErr(`2D 지도: ${e.message}`); }
}
setInterval(() => { if (spKind === "live") fetchSpatial(); }, 1000);

// ------------------------------------------------------------------ keyframe sync
function kfs() { return sp?.projected?.keyframes || []; }
function updateKfSlider() {
  const n = kfs().length, s = $("kfSlider");
  const keep = window.selectedKfId;
  s.max = Math.max(0, n - 1);
  const idx = kfs().findIndex((k) => k.id === keep);
  if (idx >= 0) s.value = idx;
  s.disabled = n === 0;
  labelKf();
}
function labelKf() {
  const k = kfs()[parseInt($("kfSlider").value || "0", 10)];
  $("kfLabel").textContent = k && window.selectedKfId != null ? `KF #${k.id} · t=${k.ts.toFixed(2)} s` : (kfs().length ? "슬라이더를 움직이면 3D·2D 에 동시 강조" : "Keyframe 없음");
}
$("kfSlider").oninput = () => {
  const k = kfs()[parseInt($("kfSlider").value, 10)];
  window.selectedKfId = k ? k.id : null;
  labelKf(); draw(); draw2d(); drawTimeline();
};
for (const id of ["lPoints", "lOcc", "lObs", "lCam", "lRobot", "lKf"]) $(id).addEventListener("change", draw2d);

// ------------------------------------------------------------------ status of the layers (what exists, what does not)
function renderLayerState() {
  const box = $("scaleBox"), st = $("layerState");
  if (!sp) { box.textContent = ""; st.innerHTML = ""; return; }
  const occ = sp.occupancy || { status: "not_generated" };
  const proj = sp.projected;
  const unit = sp.scale?.unit || "SLAM unit";
  st.innerHTML = (proj ? `<span class="pill proj">Projected SLAM Points</span>` : "") +
    (occ.status === "generated" ? `<span class="pill gen">Occupancy Grid 생성됨</span>` : `<span class="pill not">Occupancy Grid 미생성</span>`);
  const lines = [];
  if (spKind === "scan") {
    lines.push(`Occupancy Grid: 실제 초음파 ${occ.used_observations ?? 0}개로 생성 (단위 m). 자세 출처: ${sp.pose_source || "?"}.`);
    lines.push("SLAM 자세가 아니다: 로봇 위치는 스캔 시작점에 고정 가정, 회전 중 이동은 추정하지 않음. 초음파는 원뿔(빔 반각 " +
      `${(sp.occupancy?.observations?.[0]?.beam_half_deg ?? 12.5)}°) 안의 가장 가까운 반사로 처리.`);
    if (occ.rejected && Object.keys(occ.rejected).length) lines.push(`제외된 관측: ${esc(JSON.stringify(occ.rejected))}`);
  } else {
    lines.push(`지도 단위: ${unit === "m" ? "m" : "SLAM 임의 단위 (미터 아님 · 스케일 미정)"} · scale_status=${sp.scale?.status}`);
    lines.push(`Occupancy Grid 미생성: ${occ.reason || ""}`);
    lines.push("Projected SLAM Points 는 질감 있는 3D 특징점의 투영일 뿐, 장애물/빈 공간을 뜻하지 않는다.");
  }
  lines.push(`좌표계 M = 초기화 시 몸체 (X 전방, Y 좌측, Z 위). 외부 파라미터: ${sp.frames?.extrinsics?.status || "assumed"} (카메라 pitch 0, 카메라·초음파 몸체 원점).`);
  box.innerHTML = lines.map((l) => `<div>${l}</div>`).join("");
  const m = sp.meta || {};
  $("map2dInfo").textContent = spKind === "scan" ? `로봇 스캔 ${m.scan_id || ""}` :
    `${m.mode || ""} ${m.run_id || ""}` + (proj ? ` · KF ${proj.keyframes.length} · MP ${proj.points_total ?? 0}` : "") +
    (m.map_version != null ? ` · map v${m.map_version} · frames ${m.frames_sent}` : "");
  $("syncNote").textContent = spKind === "live" ? "LIVE/실행 중: 3D 와 2D 모두 엔진의 같은 지도 스냅샷·궤적을 1 초마다 갱신" :
    spKind === "run" ? "저장된 실행: 3D 와 2D 가 같은 map_final.json / frames.jsonl 을 참조 (Keyframe id 공통)" : "로봇 스캔: SLAM 지도 없음";
}

// ------------------------------------------------------------------ 2D drawing
function proj2(p) { // map coords -> screen. top: x forward = up, y left = left. side: x forward = right, z up = up
  const W = cv2d.width, H = cv2d.height;
  if (v2.mode === "top") return [W / 2 + (-(p[1]) - v2.cx) * v2.ppm, H / 2 - (p[0] - v2.cy) * v2.ppm];
  return [W / 2 + (p[0] - v2.cx) * v2.ppm, H / 2 - (p[2] - v2.cy) * v2.ppm];
}
function planeOf(p) { return v2.mode === "top" ? [-(p[1]), p[0]] : [p[0], p[2]]; }

function fit2d() {
  const pts = [];
  const pr = sp?.projected;
  if (pr) {
    for (const t of pr.robot_trajectory) pts.push([t[2], t[3], t[4]]);
    for (const k of pr.keyframes) pts.push([k.x, k.y, k.z]);
    const b = pr.bounds_xyz; if (b) { pts.push(b[0]); pts.push(b[1]); }
  }
  const g = sp?.occupancy?.grid;
  if (g) for (const o of sp.occupancy.observations || []) pts.push([o.x + Math.cos(o.heading_rad) * o.range_m, o.y + Math.sin(o.heading_rad) * o.range_m, 0], [o.x, o.y, 0]);
  if (!pts.length) return;
  const q = pts.map(planeOf);
  const xs = q.map((a) => a[0]), ys = q.map((a) => a[1]);
  const lo = [Math.min(...xs), Math.min(...ys)], hi = [Math.max(...xs), Math.max(...ys)];
  v2.cx = (lo[0] + hi[0]) / 2; v2.cy = (lo[1] + hi[1]) / 2;
  resize2d();
  v2.ppm = 0.85 * Math.min(cv2d.width / Math.max(hi[0] - lo[0], 1e-3), cv2d.height / Math.max(hi[1] - lo[1], 1e-3));
  v2.fitted = true;
}
function resize2d() {
  const r = cv2d.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
  cv2d.width = Math.round(r.width * dpr); cv2d.height = Math.round(r.height * dpr);
}

function arrow(p, hd, len, color, w) {
  const a = proj2(p);
  const e = v2.mode === "top" ? proj2([p[0] + Math.cos(hd) * len, p[1] + Math.sin(hd) * len, p[2]]) : proj2([p[0] + Math.cos(hd) * len, p[1], p[2]]);
  c2.strokeStyle = color; c2.fillStyle = color; c2.lineWidth = w;
  c2.beginPath(); c2.moveTo(a[0], a[1]); c2.lineTo(e[0], e[1]); c2.stroke();
  c2.beginPath(); c2.arc(a[0], a[1], w * 1.6, 0, 2 * Math.PI); c2.fill();
}

function draw2d() {
  resize2d();
  const dpr = window.devicePixelRatio || 1;
  c2.fillStyle = "#0b0e12"; c2.fillRect(0, 0, cv2d.width, cv2d.height);
  if (!sp || (!sp.projected && !sp.occupancy?.grid)) {
    c2.fillStyle = "#8b95a3"; c2.font = `${14 * dpr}px system-ui`;
    c2.fillText(spKind === "live" ? "실행 중인 SLAM 없음 (또는 초기화 전)" : "데이터 없음", 16 * dpr, 40 * dpr);
    $("axis2d").textContent = ""; return;
  }
  const unit = spKind === "scan" ? "m" : (sp.scale?.unit === "m" ? "m" : "SLAM 단위");
  // occupancy grid (top view only; a 2D grid has no height)
  const g = sp.occupancy?.grid;
  if (g && $("lOcc").checked && v2.mode === "top") {
    const res = g.resolution_m;
    for (let iy = 0; iy < g.height; iy++) for (let ix = 0; ix < g.width; ix++) {
      const c = g.class[iy * g.width + ix];
      const x = g.origin_m[0] + (ix + 0.5) * res, y = g.origin_m[1] + (iy + 0.5) * res;
      const a = proj2([x + res / 2, y + res / 2, 0]), b = proj2([x - res / 2, y - res / 2, 0]);
      c2.fillStyle = c === 2 ? "#ff5a5a" : c === 1 ? "#e8edf3" : "#2a313b";
      if (c === 1) c2.globalAlpha = 0.25 + 0.5 * (1 - g.prob_pct[iy * g.width + ix] / 100);
      c2.fillRect(Math.min(a[0], b[0]), Math.min(a[1], b[1]), Math.abs(a[0] - b[0]) + 0.5, Math.abs(a[1] - b[1]) + 0.5);
      c2.globalAlpha = 1;
    }
  }
  // sensor observations (cones)
  if (sp.occupancy?.observations && $("lObs").checked && v2.mode === "top") {
    c2.strokeStyle = "rgba(255,210,63,.35)"; c2.lineWidth = 1;
    for (const o of sp.occupancy.observations) {
      const h = o.beam_half_deg * Math.PI / 180, o0 = proj2([o.x, o.y, 0]);
      c2.beginPath(); c2.moveTo(o0[0], o0[1]);
      for (let k = -4; k <= 4; k++) { const a = o.heading_rad + h * k / 4; const q = proj2([o.x + Math.cos(a) * o.range_m, o.y + Math.sin(a) * o.range_m, 0]); c2.lineTo(q[0], q[1]); }
      c2.closePath(); c2.stroke();
    }
  }
  const pr = sp.projected;
  if (pr) {
    if ($("lPoints").checked) {
      const xyz = pr.points_xyz, ps = 1.6 * dpr;
      c2.fillStyle = "rgba(154,164,177,.75)";
      for (let i = 0; i < xyz.length; i += 3) { const q = proj2([xyz[i], xyz[i + 1], xyz[i + 2]]); c2.fillRect(q[0], q[1], ps, ps); }
    }
    const line = (arr, color, w, dash) => {
      if (arr.length < 2) return;
      c2.strokeStyle = color; c2.lineWidth = w; c2.setLineDash(dash || []); c2.beginPath();
      arr.forEach((p, i) => { const q = proj2(p); if (i) c2.lineTo(q[0], q[1]); else c2.moveTo(q[0], q[1]); });
      c2.stroke(); c2.setLineDash([]);
    };
    if ($("lCam").checked) line(pr.camera_trajectory.map((t) => [t[2], t[3], t[4]]), "#3ccf6e", 2 * dpr);
    if ($("lRobot").checked) line(pr.robot_trajectory.map((t) => [t[2], t[3], t[4]]), "#38d0d0", 1.5 * dpr, [6, 4]);
    for (const c of sp.compare || []) line(c.trajectory, "#d07bff", 1.8 * dpr, [3, 3]);
    if ($("lKf").checked) for (const k of pr.keyframes) arrow([k.x, k.y, k.z], k.heading_rad, 12 / v2.ppm, "#4ea1ff", 1.2 * dpr);
    const sel = pr.keyframes.find((k) => k.id === window.selectedKfId);
    if (sel) arrow([sel.x, sel.y, sel.z], sel.heading_rad, 30 / v2.ppm, "#ffd23f", 3 * dpr);
    if (pr.current) arrow([pr.current.x, pr.current.y, pr.current.z], pr.current.heading_rad, 28 / v2.ppm, "#ff5a5a", 3 * dpr);
    const t0 = pr.robot_trajectory[0];
    if (t0) { const q = proj2([t0[2], t0[3], t0[4]]); c2.strokeStyle = "#fff"; c2.lineWidth = 1.5 * dpr; c2.strokeRect(q[0] - 5 * dpr, q[1] - 5 * dpr, 10 * dpr, 10 * dpr); }
  }
  if (spKind === "scan") { // robot at the scan start: heading samples
    for (const r of sp.robot_trajectory || []) arrow([0, 0, 0], r[2], 0.12, "rgba(56,208,208,.5)", 1 * dpr);
  }
  // scale bar
  const target = 120 * dpr / v2.ppm, pow = Math.pow(10, Math.floor(Math.log10(target)));
  const len = [1, 2, 5, 10].map((m) => m * pow).find((v) => v >= target * 0.6) || pow;
  const x0 = 16 * dpr, y0 = cv2d.height - 16 * dpr;
  c2.strokeStyle = "#e8edf3"; c2.lineWidth = 2 * dpr; c2.beginPath(); c2.moveTo(x0, y0); c2.lineTo(x0 + len * v2.ppm, y0); c2.stroke();
  c2.fillStyle = "#e8edf3"; c2.font = `${11 * dpr}px system-ui`;
  c2.fillText(`${+len.toPrecision(2)} ${unit}${unit === "m" ? "" : " (미터 아님)"}`, x0, y0 - 6 * dpr);
  $("axis2d").textContent = v2.mode === "top"
    ? "Top (X-Y): 위 = +X 전방, 왼쪽 = +Y 좌측 (초기화 시 몸체 기준) · 흰 사각형 = 시작점 · 드래그 이동 · 휠 확대"
    : "Side (X-Z): 오른쪽 = +X 전방, 위 = +Z (가정 상방) · Occupancy Grid 는 Top 에서만 표시";
}

let drag2 = null;
cv2d.addEventListener("pointerdown", (e) => { drag2 = { x: e.clientX, y: e.clientY }; cv2d.setPointerCapture(e.pointerId); });
cv2d.addEventListener("pointerup", () => { drag2 = null; });
cv2d.addEventListener("pointermove", (e) => {
  if (!drag2) return;
  const dpr = window.devicePixelRatio || 1;
  v2.cx -= (e.clientX - drag2.x) * dpr / v2.ppm; v2.cy += (e.clientY - drag2.y) * dpr / v2.ppm;
  drag2 = { x: e.clientX, y: e.clientY }; draw2d();
});
cv2d.addEventListener("wheel", (e) => { e.preventDefault(); v2.ppm *= Math.exp(-e.deltaY * 0.0012); draw2d(); }, { passive: false });
$("v2Top").onclick = () => { v2.mode = "top"; fit2d(); draw2d(); };
$("v2Side").onclick = () => { v2.mode = "side"; fit2d(); draw2d(); };
$("v2Fit").onclick = () => { fit2d(); draw2d(); };
window.addEventListener("resize", draw2d);

// ------------------------------------------------------------------ run analysis (timeline + return analysis)
async function fetchAnalysis() {
  const id = spId;
  $("kvAnalysis").innerHTML = `<tr><td>분석</td><td>계산 중 (첫 요청은 녹화 프레임을 읽어 수 초 걸림)</td></tr>`;
  try {
    const a = await api(`/api/spatial/analysis/${encodeURIComponent(id)}`);
    if (spId !== id) return;
    analysis = a; renderAnalysis(); fetchTimelines();
  } catch (e) { $("kvAnalysis").innerHTML = `<tr><td>분석</td><td>${esc(e.message)}</td></tr>`; }
}

function renderAnalysis() {
  const a = analysis; if (!a) return;
  const s = a.summary, r = a.return, f = r?.first_leg;
  const pct = (v) => v == null ? "N/A" : `${(100 * v).toFixed(1)} %`;
  const rows = [
    ["판정 / 초기화 프레임", `${esc(s.verdict)} / ${fmt(s.init_frame, 0)} (초기화 ${fmt(s.initialisations, 0)}회)`],
    ["Tracking (전체 / 초기화 후)", `${pct(s.tracked_fraction)} / ${pct(s.tracking_after_init)}`],
    ["Lost / Map reset / Reloc / Loop", `${fmt(s.lost_events, 0)} / ${fmt(s.map_resets, 0)} / ${fmt(s.relocalizations, 0)} / ${fmt(s.loop_closures, 0)}`],
    ["Keyframes / Map Points", `${fmt(s.keyframes, 0)} / ${fmt(s.map_points, 0)}`],
  ];
  if (r) {
    rows.push(["경로 길이 / 최대 이동 (SLAM 단위)", `${fmt(r.path_length, 3)} / ${fmt(r.max_excursion, 3)} (seq ${r.max_excursion_seq})`]);
    rows.push(["끝점 ↔ 시작점", `${fmt(r.end_to_start, 3)} (최대 이동의 ${pct(r.end_to_start_over_excursion)}) · 방향 변화 ${fmt(r.heading_change_start_to_end_deg)}°`]);
    if (f?.found) rows.push(["첫 왕복 구간 복귀 오차", `${fmt(f.return_distance, 4)} = 구간 최대 거리(${fmt(f.peak_distance, 3)}, seq ${f.peak_seq})의 <b>${pct(f.return_over_peak)}</b> · seq ${f.return_seq} · 방향 차 ${fmt(f.heading_diff_at_return_deg)}°`]);
    else rows.push(["첫 왕복 구간", esc(f?.reason || "없음")]);
    rows.push(["움직임 주축 비율 / 높이 변화", `${pct(r.principal_fraction)} / 최대 이동의 ${pct(r.vertical_over_excursion)}`]);
    rows.push(["미터 환산", r.metric ? `${fmt(r.metric.m_per_unit, 4)} m/단위 (${esc(r.metric.source)})` : "실제 이동 거리를 모름 → 미터 값 없음 (API ?known_excursion_m= 로 입력 시 환산)"]);
  }
  const sp2 = a.state_split;
  if (sp2) {
    const t = sp2.tracked, n = sp2.not_tracked;
    rows.push(["Tracking vs 비Tracking 프레임 (초기화 이후)",
      `선명도 ${fmt(t.sharpness_med, 0)} vs ${fmt(n.sharpness_med, 0)} · 이전 프레임 매칭 ${fmt(t.matches_prev_med, 0)} vs ${fmt(n.matches_prev_med, 0)} · 롤 p90 ${fmt(t.roll_abs_p90)}° vs ${fmt(n.roll_abs_p90)}°`]);
  }
  for (const w of a.failure_windows || []) rows.push([`${w.kind} @ ${w.seq} (직전 ${w.frames} 프레임)`,
    `선명도 ${fmt(w.sharpness_med, 0)} · 매칭 ${fmt(w.matches_prev_med, 0)} · 흐름 ${fmt(w.flow_px_med)} px · 회전 p90 ${fmt(w.rot_deg_p90)}° (롤 ${fmt(w.roll_abs_p90)} 피치 ${fmt(w.pitch_abs_p90)}) · 추적 MP ${fmt(w.tracked_landmarks_med, 0)}`]);
  $("kvAnalysis").innerHTML = kv(rows.map(([k, v]) => [k, v]));
}

// ---- timelines of the selected run (A) and the comparison run (B), same frame axis (same recording)
let tlA = null, tlB = null;
async function fetchTimelines() {
  const a = spKind === "run" ? spId : null, b = $("cmpSel").value || null;
  try { tlA = a ? await api(`/api/spatial/timeline/${encodeURIComponent(a)}`) : null; } catch (e) { tlA = null; }
  try { tlB = b ? await api(`/api/spatial/timeline/${encodeURIComponent(b)}`) : null; } catch (e) { tlB = null; }
  renderTimelineInfo(); drawTimeline();
}
$("cmpSel").addEventListener("change", fetchTimelines);

function stageText(t) {
  const s = t.stages || {};
  return `A 초기화 대기(이동 중) ${s.A_frames_initializing_while_moving ?? "?"}프레임 · B 초기화 직후 실패 ${s.B_early_failures ?? "?"} · ` +
    `C 유지 실패 ${s.C_maintenance_failures ?? "?"} · D Lost ${s.D_losses ?? 0} → 재위치 ${s.D_relocalised ?? 0} / 리셋 ${s.D_reset_after_loss ?? 0} / 계속 Lost ${s.D_stayed_lost ?? 0}`;
}
function renderTimelineInfo() {
  const rows = [];
  for (const [name, t] of [["A (선택)", tlA], ["B (비교)", tlB]]) {
    if (!t) continue;
    const tm = t.timing || {};
    const ov = t.overrides ? Object.entries(t.overrides).map(([k, v]) => `${k}=${v}`).join(", ") : "기본 설정";
    rows.push([`${name} ${t.run_id.slice(5, 21)}`, `${esc(t.verdict)} · ${esc(String(t.source || "").replace(/^recording:mechdog-01_/, ""))} · ${esc(ov)}`]);
    rows.push([`${name} 처리 시간 / 입력 간격`, `엔진 ${fmt(tm.engine_ms_median)} ms (p95 ${fmt(tm.engine_ms_p95)}, 최대 ${fmt(tm.engine_ms_max)}) / 입력 ${fmt(tm.input_interval_ms_median, 0)} ms · ` +
      `입력보다 느린 프레임 ${fmt(tm.frames_slower_than_input, 0)}개 · 처리 가능 FPS ≈ ${tm.engine_ms_median ? fmt(1000 / tm.engine_ms_median, 0) : "N/A"}`]);
    rows.push([`${name} 실패 단계`, stageText(t)]);
    const vm = t.validity_metrics || {};
    if (vm.validity_available) rows.push([`${name} 초기화 / 유지`, `유효 초기화 ${vm.valid_init ? `성공 (frame ${vm.first_valid_seq})` : "실패"} · ` +
      `유효 초기화 이후 유지율 ${vm.retention_after_valid_init == null ? "N/A" : (100 * vm.retention_after_valid_init).toFixed(1) + " %"} · ` +
      `유효 ${(100 * (vm.valid_fraction || 0)).toFixed(1)} % vs 엔진 Tracking ${(100 * (vm.engine_tracked_fraction || 0)).toFixed(1)} % · 미검증 Tracking ${vm.unvalidated_tracking_frames} 프레임`]);
  }
  $("tlInfo").innerHTML = rows.length ? kv(rows) : "";
}

function drawTimeline() {
  const dpr = window.devicePixelRatio || 1, r = tl.getBoundingClientRect();
  tl.width = Math.round(r.width * dpr); tl.height = Math.round(r.height * dpr);
  ct.fillStyle = "#0b0e12"; ct.fillRect(0, 0, tl.width, tl.height);
  const img = analysis?.per_frame?.rows || [];
  const n = Math.max(tlA?.seq?.length ? tlA.seq[tlA.seq.length - 1] : 0, tlB?.seq?.length ? tlB.seq[tlB.seq.length - 1] : 0, img.length);
  if (!n) {
    ct.fillStyle = "#8b95a3"; ct.font = `${12 * dpr}px system-ui`;
    ct.fillText(spKind === "run" ? "프레임별 데이터 없음" : "저장된 실행을 선택하면 프레임별 비교가 표시된다 (비교 실행 선택 시 두 실행을 같은 축에)", 12 * dpr, 24 * dpr);
    $("tlLegend").textContent = ""; return;
  }
  const W = tl.width, H = tl.height, L = 92 * dpr, R = W - 8 * dpr;
  const X = (seq) => L + (R - L) * (seq - 1) / Math.max(1, n - 1);
  const lanes = [["엔진 A", 12], ["유효성 A", 8], ["엔진 B", 12], ["유효성 B", 8], ["Keyframes", 46], ["Map Points", 46], ["처리 ms", 46], ["영상 변화", 46]];
  const gap = 8 * dpr, total = lanes.reduce((a, l) => a + l[1], 0);
  const scale = (H - 18 * dpr - gap * lanes.length) / (total * dpr);
  let y = 8 * dpr; const box = {};
  for (const [name, h] of lanes) {
    const hh = h * dpr * scale; box[name] = [y, y + hh];
    ct.fillStyle = "#8b95a3"; ct.font = `${10 * dpr}px system-ui`; ct.fillText(name, 4 * dpr, y + Math.min(hh, 12 * dpr));
    ct.strokeStyle = "#1c222b"; ct.strokeRect(L, y, R - L, hh); y += hh + gap;
  }
  const col = { T: "#3ccf6e", I: "#d6a23a", L: "#ff5a5a" };
  const evCol = { initialized: "#3ccf6e", tracking_lost: "#ff9a5a", relocalized: "#38d0d0", map_reset: "#ff5a5a", loop_closure: "#d07bff" };
  const band = (t, name) => {
    const [a, b] = box[name];
    if (!t) { ct.fillStyle = "#555"; ct.fillText("비교 실행 없음", L + 6 * dpr, (a + b) / 2 + 3 * dpr); return; }
    const w = Math.max(1, (R - L) / n + 0.5);
    t.seq.forEach((s, i) => { ct.fillStyle = col[t.state[i]] || "#2a313b"; ct.fillRect(X(s), a, w, b - a); });
    for (const e of t.events) {
      ct.fillStyle = evCol[e.kind] || "#fff"; const x = X(e.seq);
      ct.beginPath(); ct.moveTo(x, a - 1); ct.lineTo(x - 4 * dpr, a - 7 * dpr); ct.lineTo(x + 4 * dpr, a - 7 * dpr); ct.fill();
    }
  };
  band(tlA, "엔진 A"); band(tlB, "엔진 B");
  const vcol = { V: "#3ccf6e", u: "#b06ad6", ".": "#2a313b" };
  const vband = (t, name) => {
    const [a, b] = box[name];
    if (!t || !t.validity) { ct.fillStyle = "#555"; ct.fillText(t ? "유효성 기록 없음 (이전 실행)" : "", L + 6 * dpr, b); return; }
    const w = Math.max(1, (R - L) / n + 0.5);
    t.seq.forEach((s, i) => { ct.fillStyle = vcol[t.validity[i]] || "#2a313b"; ct.fillRect(X(s), a, w, b - a); });
  };
  vband(tlA, "유효성 A"); vband(tlB, "유효성 B");
  const series = (name, list, maxv) => {
    const [a, b] = box[name];
    for (const [seqs, vals, c, dash] of list) {
      if (!vals || !seqs) continue;
      ct.strokeStyle = c; ct.lineWidth = 1.4 * dpr; ct.setLineDash(dash ? [4, 3] : []); ct.beginPath();
      let st = false;
      vals.forEach((v, i) => {
        if (v == null) { st = false; return; }
        const yy = b - (b - a) * Math.min(1, v / (maxv || 1));
        if (!st) { ct.moveTo(X(seqs[i]), yy); st = true; } else ct.lineTo(X(seqs[i]), yy);
      });
      ct.stroke(); ct.setLineDash([]);
    }
    ct.fillStyle = "#8b95a3"; ct.fillText(`max ${+Number(maxv).toPrecision(3)}`, 4 * dpr, b - 2 * dpr);
  };
  const mx = (...arrs) => Math.max(1, ...arrs.flat().filter((v) => v != null));
  const pct = (arr, q) => { const v = arr.filter((x) => x != null).sort((p1, p2) => p1 - p2); return v.length ? v[Math.floor(q * (v.length - 1))] : 1; };
  series("Keyframes", [[tlA?.seq, tlA?.kf, "#4ea1ff", false], [tlB?.seq, tlB?.kf, "#d07bff", true]], mx(tlA?.kf || [], tlB?.kf || []));
  series("Map Points", [[tlA?.seq, tlA?.lm, "#ff7a45", false], [tlB?.seq, tlB?.lm, "#d07bff", true]], mx(tlA?.lm || [], tlB?.lm || []));
  const emax = Math.max(pct([...(tlA?.engine_ms || []), ...(tlB?.engine_ms || [])], 0.99), pct([...(tlA?.input_interval_ms || [])], 0.5) * 1.2);
  series("처리 ms", [[tlA?.seq, tlA?.input_interval_ms, "rgba(232,237,243,.45)", true], [tlA?.seq, tlA?.engine_ms, "#3ccf6e", false],
    [tlB?.seq, tlB?.engine_ms, "#d07bff", true]], emax);
  if (img.length) {
    const seqs = img.map((x) => x.seq);
    const rp = img.map((x) => x.roll_deg == null ? null : Math.abs(x.roll_deg) + Math.abs(x.pitch_deg));
    const flow = img.map((x) => x.flow_px);
    const m1 = pct(flow, 0.98) || 1, m2 = pct(rp, 0.98) || 1;
    series("영상 변화", [[seqs, flow.map((v) => v == null ? null : v / m1 * 10), "#ffd23f", false],
      [seqs, rp.map((v) => v == null ? null : v / m2 * 10), "#d07bff", false]], 10);
  }
  const sel = kfs().find((k) => k.id === window.selectedKfId);
  if (sel && img.length) {
    let i = img.findIndex((x) => x.t_s >= sel.ts - 1e-3); if (i < 0) i = img.length - 1;
    ct.strokeStyle = "#ffd23f"; ct.lineWidth = 2 * dpr; ct.beginPath(); ct.moveTo(X(img[i].seq), 0); ct.lineTo(X(img[i].seq), H); ct.stroke();
  }
  ct.fillStyle = "#8b95a3"; ct.font = `${10 * dpr}px system-ui`;
  ct.fillText("frame 1", L, H - 3 * dpr); ct.fillText(`frame ${n}`, R - 50 * dpr, H - 3 * dpr);
  $("tlLegend").innerHTML = "엔진 띠: Tracking 초록 · Initializing 노랑 · Lost 빨강 · 유효성 띠 (자체 Map Validity): 유효 초록 · 미검증(엔진만 Tracking) 보라 · 추적 안 됨 회색 · 삼각형: 초기화(초록) / Lost(주황) / 재위치(청록) / 리셋(빨강) / Loop(보라) · " +
    "실선 = A, 보라 점선 = B · 처리 ms: 흰 점선 = 입력 간격 (이보다 높으면 입력보다 느림) · 영상 변화 (A 녹화): 노랑 = 프레임 간 특징점 이동, " +
    "보라 = |롤|+|피치| (각자 p98 정규화) · 노란 세로선 = 선택 KF";
}
window.addEventListener("resize", drawTimeline);

loadDataSources().catch(() => {});
setInterval(() => loadDataSources().catch(() => {}), 15000);
if (deep.scan) { showScan(deep.scan); selectData("scan", deep.scan); }
else if (!new URLSearchParams(location.search).get("run")) selectData("live", "live");

"use strict";
// 디지털 트윈: "현재 지도" 위에 로봇 실시간 위치·방향·배터리·정지 상태를 겹쳐 그린다.
// 로봇 위치는 RobotPose(Part B). 12-02 도면 입력 흐름: 처음엔 빈 화면 + '지도 입력'. 로봇은 스스로 위치를 추정한
// 뒤(localized/degraded)에만 그린다 (출발 위치 표시 없음). Gemini 가 정한 목적지에는 성공 판정 원(반경 30 cm)을 그린다.
(() => {
  const $ = (id) => document.getElementById(id);
  const MC = window.MapCore;
  let cfg = { robots: [], stale_s: 10, battery_v: { ok: 7.4, low: 7.0 } };
  let map = null;
  const robots = {}, poses = {};
  let queued = false;
  // 시뮬레이션 (12-02): 가상 현장(자재·잔재·토공 구역)과 가상 로봇의 실제 위치. 실물 운영에서는 오지 않는다.
  const sim = { world: null, truth: null }, trails = {};
  let site = { loaded: false, planned: false, busy: false, width_m: 2.44, height_m: 2.74, success_radius_m: 0.3 };
  let upMsg = "";

  window.addEventListener("dash", (e) => {
    const m = e.detail;
    if (m.type === "hello") {
      cfg = m.config; map = m.map;
      Object.assign(robots, m.robots || {}); Object.assign(poses, m.poses || {});
      if (m.sim) { sim.world = m.sim.world; sim.truth = m.sim.truth; }
      if (m.site) site = m.site;
    } else if (m.type === "robot") robots[m.robot_id] = m.data;
    else if (m.type === "pose") {
      poses[m.robot_id] = { ...m.data, _rx: Date.now() };
      if (typeof m.data.x_m === "number") {
        const t = (trails[m.robot_id] = trails[m.robot_id] || []), q = t[t.length - 1];
        if (!q || Math.hypot(q[0] - m.data.x_m, q[1] - m.data.y_m) > 0.01) t.push([m.data.x_m, m.data.y_m]);
        if (t.length > 600) t.splice(0, t.length - 600);
      }
    }
    else if (m.type === "sim_world") sim.world = m.data;
    else if (m.type === "sim_truth") sim.truth = m.data;
    else if (m.type === "map") { if (!m.map || !map || m.map.map_id !== map.map_id) for (const k in trails) delete trails[k]; map = m.map; }
    else if (m.type === "site") site = m.data;
    else return;
    schedule();
  });
  function schedule() { if (!queued) { queued = true; requestAnimationFrame(() => { queued = false; render(); }); } }

  // ---------------------------------------------------------------- 트윈 / 카메라 전환
  document.querySelectorAll(".view-card .seg button").forEach((b) => b.onclick = () => {
    document.querySelectorAll(".view-card .seg button").forEach((x) => x.classList.toggle("on", x === b));
    const cam = b.dataset.view === "cam";
    $("twinView").classList.toggle("hidden", cam); $("camView").classList.toggle("hidden", !cam);
    $("camActions").classList.toggle("hidden", !cam); $("twinInfo").classList.toggle("hidden", cam);
    if (!cam) render();
  });

  const online = (d) => d && (d.status || {}).connection !== "offline" && d.age_s !== null && d.age_s < cfg.stale_s;
  const volt = (d) => { const mv = ((d || {}).telemetry || {}).battery_mv; return typeof mv === "number" ? mv / 1000 : null; };

  function render() {
    const svg = $("twinSvg");
    $("siteRe").classList.toggle("hidden", !map || site.busy);
    if (!map) {
      svg.innerHTML = "";
      if (!$("siteUp")) {
        $("twinMsg").innerHTML = `<div class="site-empty"><button id="siteUp" class="primary site-up">지도 입력</button>
          <small>현장 도면 파일 (PNG · JPG · SVG)<br>도면 테두리 = 현장 ${site.width_m} × ${site.height_m} m</small>
          <small id="siteUpMsg" class="site-up-msg"></small></div>`;
        $("siteUp").onclick = () => $("siteFile").click();
      }
      $("siteUpMsg").textContent = upMsg;
      $("twinMsg").classList.remove("hidden"); $("twinInfo").textContent = ""; renderPlan(null); return;
    }
    $("twinMsg").classList.add("hidden"); $("twinMsg").innerHTML = "";
    const doc = map.doc;
    const bgURL = doc.background ? `/api/maps/${map.map_id}/bg/${doc.background}` : null;
    // 도면 지도: 도면을 그대로(불투명) 깔고, 토공 구역·목적지·자재와 목적지 성공 원을 겹친다
    const drawing = doc.background_kind === "drawing" && bgURL;
    const shown = doc.items.filter((i) => drawing ? ["work", "target", "material", "hopper", "obstacle", "spotter", "robot_start"].includes(i.kind) : i.kind !== "robot_start");
    const f = MC.draw(svg, { ...doc, items: shown }, { bgURL, bgOpacity: drawing ? 1 : 0.3, noGrid: !!drawing });
    svg.classList.toggle("drawing", !!drawing);
    drawLayout(f, doc.site_layout);
    const R = doc.success_radius_m;
    if (R) doc.items.filter((i) => i.kind === "target").forEach((i) => {
      const cx = i.x + i.w / 2, cy = i.y + i.h / 2;
      MC.el("circle", { cx: f.X(cx), cy: f.Y(cy), r: MC.mm(R), class: "tw-goal" }, f.layer);
      MC.el("circle", { cx: f.X(cx), cy: f.Y(cy), r: 18, class: "tw-goal-dot" }, f.layer);
    });
    let live = 0;
    cfg.robots.forEach((r, n) => {
      const p = poses[r.robot_id], d = robots[r.robot_id];
      // 위치 추정이 끝난 로봇만 (localization_status 가 없는 예전 메시지는 위치가 있으면 그림)
      const hasPose = p && typeof p.x_m === "number" && typeof p.y_m === "number"
        && (!p.localization_status || ["localized", "degraded"].includes(p.localization_status));
      if (!hasPose) return;
      live++;
      const x = p.x_m, y = p.y_m;
      const hd = typeof p.heading_rad === "number" ? p.heading_rad * 180 / Math.PI : 0;
      const v = volt(d), on = online(d), est = on && ((d || {}).telemetry || {}).estop;
      const lvl = !on || v === null ? "off" : v >= cfg.battery_v.ok ? "ok" : v >= cfg.battery_v.low ? "low" : "bad";
      const g = MC.el("g", { class: `tw-robot ${hasPose ? "live" : "ghost"} ${est ? "estop" : ""}`,
        transform: `translate(${f.X(x)} ${f.Y(y)})`, style: `--c:${MC.ROBOT_COLOR[n % 4]}` }, f.layer);
      MC.el("circle", { r: 130, class: "tw-halo" }, g);
      const t = MC.el("g", { transform: `rotate(${-hd})` }, g);
      MC.el("rect", { x: -95, y: -55, width: 190, height: 110, rx: 30, class: "tw-body" }, t);
      MC.el("path", { d: "M 150 0 L 95 -38 L 95 38 Z", class: "tw-head" }, t);
      if (est) MC.el("circle", { r: 165, class: "tw-estop" }, g);
      if (hl.rid === r.robot_id && Date.now() < hl.until) MC.el("circle", { r: 230, class: "tw-hl" }, g);   // Copilot 강조
      const label = MC.el("text", { y: -230, "font-size": f.fs * 1.5, class: "tw-name", "text-anchor": "middle" }, g);
      label.textContent = r.name || r.robot_id;
      const sub = MC.el("text", { y: -230 + f.fs * 1.5, "font-size": f.fs * 1.15, class: `tw-sub ${lvl}`, "text-anchor": "middle" }, g);
      sub.textContent = `${p.localization_status === "degraded" ? "위치 불확실 · " : ""}${v === null ? "— V" : v.toFixed(2) + " V"}${est ? " · 정지됨" : ""}${on ? "" : " · 연결 끊김"}`;
    });
    drawSim(f);
    const goals = doc.items.filter((i) => i.kind === "target").length;
    $("twinInfo").textContent = `${sim.truth ? "[시뮬레이션] " : ""}${doc.name} · ${doc.width_m}×${doc.height_m} m · 위치 추정 ${live}/${cfg.robots.length}대`
      + (site.busy ? " · 도면 분석 중 (Gemini)…" : drawing && !goals ? " · 목적지: '작업 시작' 때 정함"
        : goals ? ` · 목적지 ${goals}곳 (반경 ${Math.round((R || 0) * 100)} cm)` : "")
      + (upMsg ? ` · ${upMsg}` : "");
    renderPlan(doc);
  }
  // 12-02 v2 시연맵 고정 배치 (site_layout, 실측 전 임시값): 배출 구역·거치대·대기 자리·시작 구역·호퍼 통로·마커 0,
  // 거부된 목적지 후보(✕ + 이유), 운반 대형(대기 = 빈 원, 접촉 = 찬 원, 박스+로봇 결합 외곽)
  function drawLayout(f, L) {
    if (!L) return;
    const MM = MC.mm, g = MC.el("g", { class: "lay" }, f.layer);
    const rect = (r, cls, label) => {
      MC.el("rect", { x: f.X(r.x), y: f.Y(r.y + r.h), width: MM(r.w), height: MM(r.h), class: cls }, g);
      if (label) MC.el("text", { x: f.X(r.x + r.w / 2), y: f.Y(r.y + r.h / 2), "font-size": f.fs * 0.9, class: "lay-label",
        "text-anchor": "middle", "dominant-baseline": "middle" }, g).textContent = label;
    };
    if (L.debris_disposal) rect(L.debris_disposal, "lay-disposal", "공 배출");
    if (L.stockpile) rect(L.stockpile, "lay-stock", "");
    if (L.hopper && L.hopper.corridor) rect(L.hopper.corridor, "lay-corridor", "");
    if (L.parking) (L.parking.spots || []).forEach((p) => MC.el("circle", { cx: f.X(p[0]), cy: f.Y(p[1]), r: 70, class: "lay-park" }, g));
    if (L.blade_station) (L.blade_station.slots || []).forEach((s) => {
      const w = L.blade_station.blade_w_m || 0.38;
      MC.el("line", { x1: f.X(s.x - w / 2), y1: f.Y(s.y), x2: f.X(s.x + w / 2), y2: f.Y(s.y), class: "lay-blade" }, g);
    });
    const h = L.hopper;
    if (h) {
      [h.wall_marker || h.marker0, h.marker_left].forEach((m, i) => { if (m) MC.el("rect", { x: f.X(m.x) - 30, y: f.Y(m.y) - 30, width: 60, height: 60,
        class: i ? "lay-marker small" : "lay-marker" }, g); });
      const wm = h.wall_marker || h.marker0;
      if (wm) MC.el("text", { x: f.X(wm.x), y: f.Y(wm.y) - 45, "font-size": f.fs * 0.8, class: "lay-label",
        "text-anchor": "middle" }, g).textContent = String(wm.id);
      if (h.feeder) MC.el("circle", { cx: f.X(h.feeder.x), cy: f.Y(h.feeder.y), r: 25, class: "lay-feeder" }, g);
    }
    ((L.plan || {}).checks || []).filter((c) => !c.accepted).forEach((c) => {
      const x = f.X(c.goal[0]), y = f.Y(c.goal[1]), k = 45;
      const x1 = MC.el("path", { d: `M${x - k} ${y - k}L${x + k} ${y + k}M${x - k} ${y + k}L${x + k} ${y - k}`, class: "lay-reject" }, g);
      MC.el("title", {}, x1).textContent = `${c.candidate} 거부: ${(c.reasons || []).join("; ")}`;
    });
    const fm = sim.world && sim.world.formation;
    if (fm) {
      if (fm.combined && fm.combined.length > 2) MC.el("polygon", { points: fm.combined.map((p) => `${f.X(p[0])},${f.Y(p[1])}`).join(" "),
        class: "lay-combined" }, g);
      Object.entries(fm.staging || {}).forEach(([rid, p]) => MC.el("circle", { cx: f.X(p[0]), cy: f.Y(p[1]), r: 45, class: "lay-staging" }, g));
      Object.entries(fm.contact || {}).forEach(([rid, p]) => MC.el("circle", { cx: f.X(p[0]), cy: f.Y(p[1]), r: 30, class: "lay-contact" }, g));
    }
  }
  // 시뮬레이션 겹쳐 그리기: 토공 구역(점선)·잔재(작은 원)·자재(현재 위치)·이동 궤적(추정 위치)·실제 위치(빈 원, 추정과 선으로 연결)
  function drawSim(f) {
    const MM = MC.mm, w = sim.world, tr = sim.truth;
    if (!w && !tr) return;
    const g = MC.el("g", { class: "sim-layer" }, f.layer);
    cfg.robots.forEach((r, n) => {
      const t = trails[r.robot_id];
      if (t && t.length > 1) MC.el("polyline", { points: t.map(([x, y]) => `${f.X(x)},${f.Y(y)}`).join(" "),
        class: "sim-trail", style: `--c:${MC.ROBOT_COLOR[n % 4]}` }, g);
    });
    if (w) {
      const e = w.earthwork;
      if (e) MC.el("rect", { x: f.X(e.cx - e.half), y: f.Y(e.cy + e.half), width: MM(2 * e.half), height: MM(2 * e.half),
        class: "sim-earth" }, g);
      (w.debris || []).forEach((d) => MC.el("circle", { cx: f.X(d.x), cy: f.Y(d.y), r: 30,
        class: "sim-debris" + (d.in_zone ? "" : " out") }, g));
      // 도면 지도: 목적지가 정해지기 전(공정 엔진의 기본 가상 자재)은 그리지 않는다
      const planned = !map || map.doc.background_kind !== "drawing" || map.doc.items.some((i) => i.kind === "target");
      (planned ? w.materials || [] : []).forEach((m) => {
        const s = m.size === "small" ? 0.10 : 0.16;
        MC.el("rect", { x: f.X(m.x - s / 2), y: f.Y(m.y + s / 2), width: MM(s), height: MM(s), rx: 10,
          class: "sim-mat" + (m.arrived ? " done" : "") }, g);
        MC.el("text", { x: f.X(m.x), y: f.Y(m.y - s / 2) + f.fs * 1.1, "font-size": f.fs * 0.9, class: "sim-label",
          "text-anchor": "middle" }, g).textContent = `${m.id}${m.arrived ? " ✓" : ""}`;
      });
    }
    if (tr && tr.robots) cfg.robots.forEach((r, n) => {
      const q = tr.robots[r.robot_id]; if (!q) return;
      const p = poses[r.robot_id];
      if (p && typeof p.x_m === "number") MC.el("line", { x1: f.X(q.x), y1: f.Y(q.y), x2: f.X(p.x_m), y2: f.Y(p.y_m),
        class: "sim-err" }, g);
      MC.el("circle", { cx: f.X(q.x), cy: f.Y(q.y), r: 110, class: "sim-truth" + (q.contacts ? " hit" : ""),
        style: `--c:${MC.ROBOT_COLOR[n % 4]}` }, g);
    });
  }
  // 작업 계획 — 모바일 "작업 진척" 칸. 도면 입력 흐름: Gemini 가 정한 목적지와 이유.
  function renderPlan(doc) {
    const ol = $("planView"); if (!ol) return;
    const sp = doc && doc.site_plan;
    const plan = sp ? (sp.notes || []).map((n) => {
      const g = doc.items.find((i) => i.id === n.id) || {};
      const at = g.x !== undefined ? `(${(g.x + g.w / 2).toFixed(2)}, ${(g.y + g.h / 2).toFixed(2)}) m` : "";
      return { task: n.name, material: "적치장 자재", to: at, note: n.reason };
    }) : (doc && doc.haul_plan) || [];
    ol.innerHTML = "";
    plan.forEach((h) => {
      const li = document.createElement("li");
      li.innerHTML = "<b></b><span></span> <span class=\"muted\"></span>";
      li.children[0].textContent = h.task;
      li.children[1].textContent = `${h.material} → ${h.to}`;
      li.children[2].textContent = h.note || "";
      ol.appendChild(li);
    });
    ol.classList.toggle("hidden", !plan.length);
  }
  addEventListener("resize", schedule);

  // ---------------------------------------------------------------- 지도 입력 (도면 파일 → PNG → /api/site/drawing)
  function toPNG(file) {
    return new Promise((ok, bad) => {
      const url = URL.createObjectURL(file), img = new Image();
      img.onload = () => {
        // 도면 테두리 = 현장 테두리: 현장 비율(가로 × 세로)로 맞춰 그린다
        const w = Math.min(Math.max(img.naturalWidth || 1600, 800), 2400), h = Math.round(w * site.height_m / site.width_m);
        const c = document.createElement("canvas"); c.width = w; c.height = h;
        const g = c.getContext("2d"); g.fillStyle = "#fff"; g.fillRect(0, 0, w, h); g.drawImage(img, 0, 0, w, h);
        URL.revokeObjectURL(url); ok(c.toDataURL("image/png"));
      };
      img.onerror = () => { URL.revokeObjectURL(url); bad(new Error("이미지를 읽을 수 없음 (PNG · JPG · SVG 만)")); };
      img.src = url;
    });
  }
  async function upload(file) {
    upMsg = `올리는 중: ${file.name}`; schedule();
    try {
      const image = await toPNG(file);
      const r = await fetch("/api/site/drawing", { method: "POST", headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ image, name: file.name.replace(/\.[^.]+$/, "").slice(0, 40) }) });
      const j = await r.json().catch(() => ({}));
      upMsg = r.ok && j.ok ? "" : `지도 입력 실패: ${j.error || r.status}`;
    } catch (e) { upMsg = `지도 입력 실패: ${e.message}`; }
    schedule();
  }
  window.CFSiteUpload = upload;   // 점검 도구용
  $("siteFile").onchange = (e) => { const f = e.target.files[0]; e.target.value = ""; if (f) upload(f); };
  $("siteRe").onclick = () => $("siteFile").click();
  // AI Copilot: "3호기 위치 보여줘" → 지도에서 그 로봇 강조 (실제 위치가 있을 때만). 반환: 위치 {x, y} 또는 null
  const hl = { rid: null, until: 0 };
  window.CFTwin = {
    highlight(rid, ms = 6000) {
      const p = poses[rid];
      if (!p || typeof p.x_m !== "number") return null;
      hl.rid = rid; hl.until = Date.now() + ms; schedule();
      setTimeout(schedule, ms + 50);
      return { x: p.x_m, y: p.y_m, age_s: p._rx ? (Date.now() - p._rx) / 1000 : null };
    },
    pose: (rid) => poses[rid] || null,
  };
})();

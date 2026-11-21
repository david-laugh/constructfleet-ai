"use strict";
// Part B navigation test dashboard (SIMULATION). Draws with the copied MapCore (map-core.js), talks only to the
// Part B simulation server (/api/*). No MQTT, no robot, no team dashboard.
(() => {
  const $ = (id) => document.getElementById(id);
  const MC = window.MapCore;
  const RIDS = ["mechdog-01", "mechdog-02"];
  const NAMES = { "mechdog-01": "1호기", "mechdog-02": "2호기" };
  const deg = (r) => r * 180 / Math.PI, rad = (d) => d * Math.PI / 180;
  let info = null, st = null, frame = null, tool = null, nRobots = 1, polling = null, dirty = false;
  const layers = { shared: true, truth: true, plan: true, plan0: false, traj: true, est: true };
  let setup = { robots: [], hidden: {}, blueprint: null, map_ref: null };

  // ------------------------------------------------------------------ server
  async function api(path, body) {
    const opt = body === undefined ? {} : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) };
    const r = await fetch(path, opt);
    const j = await r.json().catch(() => ({}));
    if (!r.ok) throw new Error(j.detail || r.statusText);
    $("srvBadge").textContent = "서버 연결됨"; return j;
  }
  async function act(path, body) {
    try { $("err").textContent = ""; st = await api(path, body === undefined ? {} : body); render(); schedule(); }
    catch (e) { $("err").textContent = "⚠ " + e.message; }
  }
  function schedule() {
    clearTimeout(polling);
    const fast = st && st.runner && st.runner.running;
    polling = setTimeout(async () => {
      try { st = await api("/api/state"); render(); } catch (e) { $("srvBadge").textContent = "서버 끊김"; }
      schedule();
    }, fast ? 200 : 1200);
  }

  // ------------------------------------------------------------------ setup form
  function fromState() {
    const s = st.setup || {};
    setup.robots = (s.robots || []).map((r) => ({ robot_id: r.robot_id, sx: r.start[0], sy: r.start[1], syaw: deg(r.start[2] || 0),
      gx: r.goal[0], gy: r.goal[1], tol: r.tol_m }));
    setup.hidden = s.hidden || {};
    setup.blueprint = st.blueprint; setup.map_ref = null;
    nRobots = setup.robots.length || 1;
    $("seed").value = s.seed ?? 0; $("motionNoise").checked = !!s.motion_noise;
    $("locStd").value = s.loc_noise_std_m ?? 0; $("locYaw").value = s.loc_noise_yaw_deg ?? 0;
    $("poseDelay").value = s.pose_delay_ticks ?? 0; $("commDelay").value = s.comm_delay_ticks ?? 0;
    $("cornerRec").checked = s.corner_recovery !== false; $("maxTime").value = s.max_time_s ?? 300;
    $("safetyProfile").value = s.safety_profile || "baseline"; $("truthModel").value = s.truth_model || "grid";
    const sel = $("mapSel");
    sel.querySelector("option[value='__session']").textContent = `현재 세션 지도: ${st.map.map_id} v${st.map.map_version}`;
    sel.value = "__session";
    drawSetups(); dirty = false;
  }
  function defaultRobot(i, bp) {
    const W = bp ? bp.width_m : 3, H = bp ? bp.height_m : 3;
    const rs = (bp && bp.robot_starts || [])[i];
    return rs ? { robot_id: RIDS[i], sx: rs.x_m, sy: rs.y_m, syaw: deg(rs.heading_rad || 0), gx: i ? W - 0.5 : 0.5, gy: H - 0.45, tol: 0.12 }
      : { robot_id: RIDS[i], sx: 0.5, sy: i ? H - 0.5 : 0.5, syaw: 0, gx: W - 0.5, gy: i ? H - 0.5 : 0.5, tol: 0.12 };
  }
  function drawSetups() {
    while (setup.robots.length < nRobots) setup.robots.push(defaultRobot(setup.robots.length, setup.blueprint));
    setup.robots.length = nRobots;
    document.querySelectorAll("#robotSeg button").forEach((b) => b.classList.toggle("on", +b.dataset.n === nRobots));
    $("robotSetups").innerHTML = setup.robots.map((r, i) => `
      <div class="rsetup" style="--c:${MC.ROBOT_COLOR[i]}">
        <div class="t">${NAMES[r.robot_id]} <span class="muted small">${r.robot_id}</span></div>
        <div class="form">
          <label>시작 x·y·yaw°</label><div class="trio"><input data-i="${i}" data-k="sx" type="number" step="0.05" value="${(+r.sx).toFixed(3)}"><input data-i="${i}" data-k="sy" type="number" step="0.05" value="${(+r.sy).toFixed(3)}"><input data-i="${i}" data-k="syaw" type="number" step="15" value="${(+r.syaw).toFixed(0)}"></div>
          <label>목표 x·y</label><div class="duo"><input data-i="${i}" data-k="gx" type="number" step="0.05" value="${(+r.gx).toFixed(3)}"><input data-i="${i}" data-k="gy" type="number" step="0.05" value="${(+r.gy).toFixed(3)}"></div>
          <label>허용 오차 m</label><input data-i="${i}" data-k="tol" type="number" step="0.01" value="${r.tol}">
        </div>
      </div>`).join("");
    $("robotSetups").querySelectorAll("input").forEach((inp) => inp.onchange = () => { setup.robots[+inp.dataset.i][inp.dataset.k] = +inp.value; dirty = true; markDirty(); });
    drawTools(); fillEvRobot(); markDirty();
  }
  function markDirty() { $("applySetup").textContent = dirty ? "설정 적용 (새 세션) ●" : "설정 적용 (새 세션)"; }
  function body() {
    const b = {
      robots: setup.robots.map((r) => ({ robot_id: r.robot_id, start: [+r.sx, +r.sy, rad(+r.syaw)], goal: [+r.gx, +r.gy], tol_m: +r.tol })),
      seed: +$("seed").value, motion_noise: $("motionNoise").checked, loc_noise_std_m: +$("locStd").value,
      loc_noise_yaw_deg: +$("locYaw").value, pose_delay_ticks: +$("poseDelay").value, comm_delay_ticks: +$("commDelay").value,
      corner_recovery: $("cornerRec").checked, max_time_s: +$("maxTime").value, hidden: setup.hidden, name: "dashboard",
      safety_profile: $("safetyProfile").value, truth_model: $("truthModel").value,
    };
    if (setup.map_ref) b.map_ref = setup.map_ref; else b.blueprint = setup.blueprint;
    return b;
  }
  async function apply() { dirty = false; await act("/api/session", body()); fromState(); }

  // ------------------------------------------------------------------ click tools
  function drawTools() {
    const t = [];
    setup.robots.forEach((r) => { t.push([`start:${r.robot_id}`, `${NAMES[r.robot_id]} 시작`]); t.push([`goal:${r.robot_id}`, `${NAMES[r.robot_id]} 목표`]); });
    t.push(["bpobs", "청사진 장애물 +"], ["hidden", "숨은 장애물 +"], ["dyn", "동적 장애물 (실행 중)"], ["newgoal", "목표 변경 (실행 중)"]);
    $("clickTools").innerHTML = t.map(([k, l]) => `<button data-tool="${k}" class="${tool === k ? "on" : ""}">${l}</button>`).join("");
    $("clickTools").querySelectorAll("button").forEach((b) => b.onclick = () => { tool = tool === b.dataset.tool ? null : b.dataset.tool; drawTools(); hint(); });
  }
  function hint() {
    const H = { bpobs: "클릭 위치에 0.2 m 청사진 장애물을 넣은 새 지도 버전 (시작 전: 새 세션 / 실행 중: map_update)",
      hidden: "클릭 위치에 숨은 장애물 (청사진에 없음, 로봇이 관측해야 앎) — 새 세션", dyn: "실행 중 클릭 위치에 동적 장애물 등장 (truth only)",
      newgoal: "실행 중 대상 로봇의 목표를 클릭 위치로 변경" };
    $("toolHint").textContent = !tool ? "도구를 고르세요." : tool.startsWith("start") ? "클릭: 시작 위치 (yaw 는 입력칸)" : tool.startsWith("goal") ? "클릭: 목표 위치" : H[tool];
  }
  function fillEvRobot() { $("evRobot").innerHTML = setup.robots.map((r) => `<option value="${r.robot_id}">${NAMES[r.robot_id]}</option>`).join(""); }
  const r3 = (v) => Math.round(v * 1000) / 1000;
  async function onMapClick(ev) {
    if (!frame || !tool) return;
    const p = frame.toMap(ev), x = r3(p.x), y = r3(p.y);
    if (x < 0 || y < 0 || x > st.map.width_m || y > st.map.height_m) return;
    const started = st.tick > 0 || st.run_state !== "ready";
    if (tool.startsWith("start:") || tool.startsWith("goal:")) {
      const [k, rid] = tool.split(":"), r = setup.robots.find((q) => q.robot_id === rid);
      if (k === "start") { r.sx = x; r.sy = y; } else { r.gx = x; r.gy = y; }
      drawSetups(); await apply();
    } else if (tool === "bpobs") {
      const shape = { type: "circle", cx_m: x, cy_m: y, radius_m: 0.1 };
      if (!started) {
        const bp = JSON.parse(JSON.stringify(setup.blueprint)); bp.map_version += 1; bp.blueprint_id = `${bp.map_id}@v${bp.map_version}`;
        bp.obstacles = (bp.obstacles || []).concat([{ obstacle_id: `op-${Date.now() % 100000}`, kind: "static", shape }]);
        setup.blueprint = bp; setup.map_ref = null; await apply();
      } else await act("/api/event", { kind: "map_update", add_obstacle: shape });
    } else if (tool === "hidden") {
      setup.hidden = { ...setup.hidden, [`hidden-${Object.keys(setup.hidden).length + 1}`]: { type: "circle", cx_m: x, cy_m: y, radius_m: 0.08 } };
      await apply();
    } else if (tool === "dyn") {
      await act("/api/event", { kind: "add_obstacle", shape: { type: "circle", cx_m: x, cy_m: y, radius_m: 0.08 } });
    } else if (tool === "newgoal") {
      await act("/api/event", { kind: "set_goal", robot_id: $("evRobot").value, x_m: x, y_m: y });
    }
  }

  // ------------------------------------------------------------------ drawing
  function shapeEl(f, s, cls, parent) {
    if (s.type === "circle") return MC.el("circle", { cx: f.X(s.cx_m), cy: f.Y(s.cy_m), r: MC.mm(s.radius_m), class: cls }, parent);
    let pts;
    if (s.type === "rect") {
      const c = Math.cos(s.yaw_rad || 0), n = Math.sin(s.yaw_rad || 0), hw = s.width_m / 2, hh = s.height_m / 2;
      pts = [[-hw, -hh], [hw, -hh], [hw, hh], [-hw, hh]].map(([dx, dy]) => [s.cx_m + c * dx - n * dy, s.cy_m + n * dx + c * dy]);
    } else pts = s.points_m || s.points;
    return MC.el("polygon", { points: pts.map(([x, y]) => `${f.X(x)},${f.Y(y)}`).join(" "), class: cls }, parent);
  }
  const line = (f, pts, cls, parent) => pts && pts.length > 1 ? MC.el("polyline", { points: pts.map(([x, y]) => `${f.X(x)},${f.Y(y)}`).join(" "), class: cls }, parent) : null;
  function body2(f, pose, cls, color, parent) {
    const g = MC.el("g", { class: cls, transform: `translate(${f.X(pose.x_m)} ${f.Y(pose.y_m)})`, style: `--c:${color}` }, parent);
    const t = MC.el("g", { transform: `rotate(${-pose.yaw_deg})` }, g);
    MC.el("rect", { x: -118, y: -63, width: 237, height: 126, rx: 34, class: "tw-body" }, t);
    MC.el("path", { d: "M 160 0 L 112 -36 L 112 36 Z", class: "tw-head" }, t);
    return g;
  }
  function drawMap() {
    const svg = $("mapSvg");
    if (!st || !st.view_doc) return;
    const f = MC.draw(svg, st.view_doc, { labels: true });
    frame = f;
    if (layers.shared && st.shared_png) {
      const img = MC.el("image", { href: st.shared_png, x: 0, y: 0, width: f.W, height: f.H, preserveAspectRatio: "none", opacity: 0.85, style: "image-rendering:pixelated" });
      svg.insertBefore(img, f.layer);
    }
    MC.el("text", { x: f.W / 2, y: f.H / 2, "font-size": f.fs * 4.2, class: "watermark", "text-anchor": "middle", opacity: 0.18 }, f.layer).textContent = "SIMULATION";
    if (layers.truth) (st.truth_only || []).forEach((o) => {
      const dyn = o.kind === "dynamic";
      shapeEl(f, o.shape, `sim-truth${dyn ? " dyn" : ""}`, f.layer);
      const cx = o.shape.cx_m ?? o.shape.points_m[0][0], cy = (o.shape.cy_m ?? o.shape.points_m[0][1]) + (o.shape.radius_m || o.shape.height_m / 2 || 0.1) + 0.05;
      const seen = Object.keys(o.seen_by || {}).map((k) => NAMES[k] || k).join(",");
      MC.el("text", { x: f.X(cx), y: f.Y(cy), "font-size": f.fs * 0.85, class: "sim-truthlbl", "text-anchor": "middle" }, f.layer)
        .textContent = `${dyn ? "동적" : "숨은"} ${o.id}${seen ? " · 관측 " + seen : " · 미관측"}`;
    });
    st.robots.forEach((r) => {
      const c = MC.ROBOT_COLOR[r.slot % 4], g = MC.el("g", { style: `--c:${c}` }, f.layer);
      if (r.goal) {
        MC.el("circle", { cx: f.X(r.goal.x_m), cy: f.Y(r.goal.y_m), r: MC.mm(r.tol_m), class: "sim-goal" }, g);
        const s = 45; MC.el("path", { d: `M ${f.X(r.goal.x_m) - s} ${f.Y(r.goal.y_m) - s} L ${f.X(r.goal.x_m) + s} ${f.Y(r.goal.y_m) + s} M ${f.X(r.goal.x_m) - s} ${f.Y(r.goal.y_m) + s} L ${f.X(r.goal.x_m) + s} ${f.Y(r.goal.y_m) - s}`, class: "sim-goalx" }, g);
      }
      if (r.start) {
        const t = MC.el("g", { transform: `translate(${f.X(r.start.x_m)} ${f.Y(r.start.y_m)}) rotate(${-r.start.yaw_deg})` }, g);
        MC.el("circle", { r: 90, class: "sim-start" }, t); MC.el("path", { d: "M 80 0 L -45 -50 L -20 0 L -45 50 Z", class: "sim-starth" }, t);
      }
      if (layers.plan0) line(f, r.initial_path, "sim-plan0", g);
      if (layers.plan) line(f, r.path, "sim-plan", g);
      if (layers.traj) line(f, r.trajectory, "sim-traj", g);
      if (r.waypoint) MC.el("path", { d: `M ${f.X(r.waypoint[0])} ${f.Y(r.waypoint[1]) - 55} l 55 55 l -55 55 l -55 -55 Z`, class: "sim-wp" }, g);
      if (r.estimate && layers.est && r.pose && Math.hypot(r.estimate.x_m - r.pose.x_m, r.estimate.y_m - r.pose.y_m) > 0.015) body2(f, r.estimate, "sim-est", c, g);
      if (r.pose) {
        const b = body2(f, r.pose, `tw-robot${r.loc_status === "lost" ? " sim-lost" : ""}`, c, g);
        MC.el("circle", { r: 150, class: "tw-halo" }, b).parentNode.insertBefore(b.lastChild, b.firstChild);
        MC.el("text", { y: r.slot % 2 ? 260 : -200, "font-size": f.fs * 1.25, class: "tw-name", "text-anchor": "middle" }, b).textContent = `${NAMES[r.robot_id]} · ${r.status}`;
      }
    });
    $("mapInfo").textContent = `${st.map.map_id} v${st.map.map_version} · ${st.map.width_m}×${st.map.height_m} m · grid ${st.map.resolution_m} m · shared map v${st.shared_map_version ?? "-"}`;
  }

  // ------------------------------------------------------------------ panels
  const fmt = (v, n = 2, u = "") => v === null || v === undefined ? "—" : `${(+v).toFixed(n)}${u}`;
  const pose = (p) => p ? `(${fmt(p.x_m)}, ${fmt(p.y_m)}) ${fmt(p.yaw_deg, 0)}°` : "—";
  function drawRobots() {
    $("robots").innerHTML = st.robots.map((r) => {
      const sf = r.safety, saf = !sf ? "—" : sf.ok ? '<span class="ok">OK</span>' : `<span class="warn">VETO: ${sf.reason}</span>`;
      const loc = r.loc_status === "lost" ? `<span class="bad">LOST</span>` : r.loc_status || "—";
      const fin = r.final ? `${r.final.status}${r.final.reason ? ": " + r.final.reason : ""}` : "아직";
      return `<div class="robot" style="--c:${MC.ROBOT_COLOR[r.slot % 4]}">
        <div class="top"><span>${NAMES[r.robot_id]} <span class="muted small">${r.robot_id}</span></span><span class="chip ${r.status}">${r.status}</span></div>
        <dl class="kv">
          <dt>현재 Pose</dt><dd>${pose(r.pose)} <span class="muted">(시뮬레이터)</span></dd>
          <dt>추정 Pose</dt><dd>${pose(r.estimate)} <span class="muted">age ${fmt(r.pose_age_s, 1)} s</span></dd>
          <dt>목표</dt><dd>(${fmt(r.goal && r.goal.x_m)}, ${fmt(r.goal && r.goal.y_m)}) ± ${fmt(r.tol_m, 2)} m</dd>
          <dt>Macro-Action</dt><dd>${r.running || r.action || "—"}${r.reason ? ` <span class="muted">· ${r.reason}</span>` : ""}</dd>
          <dt>Waypoint</dt><dd>${r.waypoint ? `(${fmt(r.waypoint[0])}, ${fmt(r.waypoint[1])})` : "—"}</dd>
          <dt>남은 거리</dt><dd>직선 ${fmt(r.dist_to_goal_m, 2, " m")} · 경로 ${fmt(r.remaining_path_m, 2, " m")}</dd>
          <dt>Localization</dt><dd>${loc} · source ${r.localization_source || "—"}</dd>
          <dt>Nav Status</dt><dd>${r.nav_status || "—"} <span class="muted">(navigation-status.v1)</span></dd>
          <dt>Safety Checker</dt><dd>${saf} · 개입 ${r.interventions ?? 0}</dd>
          <dt>충돌(시뮬 판정)</dt><dd class="${r.collisions ? "bad" : ""}">${r.collisions ?? 0}</dd>
          <dt>재계획</dt><dd>${r.replans ?? 0}</dd>
          <dt>Mission</dt><dd class="${r.final ? (r.final.status === "arrived" ? "ok" : "bad") : ""}">${fin}</dd>
        </dl></div>`;
    }).join("");
  }
  function drawResult() {
    const res = st.result;
    const saved = st.runner && st.runner.saved_to ? `<div class="hint" style="word-break:break-all">저장: ${st.runner.saved_to}</div>` : "";
    if (!res) { $("result").innerHTML = '<span class="muted">실행이 끝나면 표시됩니다.</span>'; return; }
    const rows = [["Goal Reached", (r) => `<span class="big ${r.goal_reached ? "ok" : "bad"}">${r.goal_reached ? "YES" : "NO"}</span>`],
      ["Final Status", (r) => r.final_status], ["Position Error", (r) => fmt(r.goal_position_error_m, 3, " m")],
      ["Heading Error", (r) => r.goal_heading_error_deg === null || r.goal_heading_error_deg === undefined ? "— (목표 방향 없음)" : fmt(r.goal_heading_error_deg, 1, "°")],
      ["Planned / Actual", (r) => `${fmt(r.planned_path_length_m, 2)} / ${fmt(r.actual_travel_m, 2)} m`],
      ["Simulation Time", (r) => fmt(r.sim_time_s, 1, " s")], ["Macro-Actions", (r) => `${r.macro_action_count ?? "—"} (+STOP ${r.stop_count ?? "—"})`],
      ["Replanning", (r) => r.replanning_count ?? "—"], ["Safety Interventions", (r) => r.safety_intervention_count ?? "—"],
      ["Collisions", (r) => r.collision_count ?? "—"], ["Failure Reason", (r) => r.failure_reason || "—"]];
    $("result").innerHTML = `<table><tr><th></th>${res.robots.map((r) => `<th>${NAMES[r.robot_id] || r.robot_id}</th>`).join("")}</tr>${rows.map(([k, fn]) => `<tr><th>${k}</th>${res.robots.map((r) => `<td>${fn(r)}</td>`).join("")}</tr>`).join("")}</table>
      <div class="hint">map ${res.map_id} v${res.map_version} · seed ${res.seed} · ${res.session} · ${res.label}</div>${saved}`;
  }
  function drawLog() {
    $("log").innerHTML = (st.events || []).slice().reverse().map((e) => `<div class="${e.kind}"><span class="k">${e.t_s.toFixed(1)}s ${e.kind}</span> ${e.robot_id ? (NAMES[e.robot_id] || e.robot_id) + " · " : ""}${e.msg}</div>`).join("");
  }
  function drawControls() {
    const rs = st.run_state, fin = rs === "finished" || rs === "stopped", run = st.runner && st.runner.running;
    $("btnPlan").disabled = fin || st.tick > 0; $("btnStart").disabled = fin || run; $("btnPause").disabled = !run;
    $("btnStep").disabled = fin; $("btnStep10").disabled = fin; $("btnStop").disabled = fin;
    $("clock").textContent = `t = ${st.t_s.toFixed(1)} s (tick ${st.tick}) · ${rs}${run ? " ▶" : ""} · ${st.session}`;
    if (st.runner && st.runner.error) $("err").textContent = "⚠ " + st.runner.error;
  }
  function render() { if (!st || !st.robots) return; drawMap(); drawRobots(); drawResult(); drawLog(); drawControls(); }

  // ------------------------------------------------------------------ wiring
  async function init() {
    info = await api("/api/info");
    $("scenarioSel").innerHTML = info.scenarios.map((s) => `<option value="${s.id}">${s.title}</option>`).join("");
    const desc = () => { const s = info.scenarios.find((q) => q.id === $("scenarioSel").value); $("scenarioDesc").textContent = s ? `${s.robots}대 · ${s.description}` : ""; };
    $("scenarioSel").onchange = desc;
    $("mapSel").innerHTML = `<option value="__session">현재 세션 지도</option>` + info.maps.map((m) => `<option value="${m.ref}" ${m.error ? "disabled" : ""}>${m.label}</option>`).join("");
    $("mapSel").onchange = async () => {
      const ref = $("mapSel").value;
      if (ref === "__session") { setup.map_ref = null; setup.blueprint = st.blueprint; return; }
      const m = await api(`/api/maps/${encodeURIComponent(ref)}`);
      setup.map_ref = ref; setup.blueprint = m.blueprint; setup.hidden = {};
      setup.robots = []; drawSetups(); dirty = true; markDirty();
    };
    st = await api("/api/state");
    if (st.runner && st.runner.scenario_id) $("scenarioSel").value = st.runner.scenario_id;
    desc(); fromState(); nRobots = setup.robots.length || info.robots_default; render(); schedule();
  }
  $("loadScenario").onclick = async () => { await act(`/api/scenario/${$("scenarioSel").value}`); fromState(); };
  $("applySetup").onclick = apply;
  document.querySelectorAll("#robotSeg button").forEach((b) => b.onclick = () => { nRobots = +b.dataset.n; drawSetups(); dirty = true; markDirty(); });
  $("btnPlan").onclick = () => act("/api/plan");
  $("btnStart").onclick = () => act("/api/start");
  $("btnPause").onclick = () => act("/api/pause");
  $("btnStep").onclick = () => act("/api/step", { n: 1 });
  $("btnStep10").onclick = () => act("/api/step", { n: 10 });
  $("btnReset").onclick = async () => { await act("/api/reset"); };
  $("btnStop").onclick = () => act("/api/stop");
  $("speed").onchange = () => act("/api/speed", { speed: +$("speed").value });
  $("evLost5").onclick = () => act("/api/event", { kind: "loc_lost", robot_id: $("evRobot").value, duration_s: 5 });
  $("evLostInf").onclick = () => act("/api/event", { kind: "loc_lost", robot_id: $("evRobot").value, duration_s: null });
  $("evDynAhead").onclick = () => act("/api/event", { kind: "add_obstacle", on_path_of: $("evRobot").value, ahead_m: 0.6, radius_m: 0.08 });
  $("evMapAhead").onclick = () => act("/api/event", { kind: "map_update", on_path_of: $("evRobot").value, ahead_m: 0.6, size_m: 0.3 });
  $("mapSvg").addEventListener("click", onMapClick);
  document.querySelectorAll("[data-layer]").forEach((c) => c.onchange = () => { layers[c.dataset.layer] = c.checked; render(); });
  init().catch((e) => { $("err").textContent = "⚠ " + e.message; $("srvBadge").textContent = "서버 끊김"; });
})();

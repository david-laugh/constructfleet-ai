// Autonomous exploration panel (SIMULATION only). Polls /api/explore/map and draws the exploration occupancy grid,
// frontiers, selected goal, planned path, estimated trajectory, the simulated ground-truth walls and robot pose.
(() => {
  const $ = (id) => document.getElementById(id);
  const cv = $("explmap");
  if (!cv) return;
  const ctx = cv.getContext("2d");
  let snap = null;
  let busy = false;

  async function api(path, body) {
    const r = await fetch(path, body === undefined ? {} : {
      method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
    const j = await r.json().catch(() => ({}));
    if (!r.ok) throw new Error(j.detail || r.statusText);
    return j;
  }

  async function loadWorlds() {
    const ws = await api("/api/explore/worlds");
    $("xWorld").innerHTML = Object.entries(ws).map(([k, v]) => `<option value="${k}">${k} — ${v.note || ""}</option>`).join("");
    $("xWorld").value = "boxes_2x2";
  }

  function btn(id, fn) {
    $(id).addEventListener("click", async () => {
      try { await fn(); } catch (e) { showReason(String(e.message || e)); }
      poll();
    });
  }
  btn("xNew", () => api("/api/explore/session", { mode: "sim", world: $("xWorld").value,
    seed: parseInt($("xSeed").value || "0", 10), tick_s: parseFloat($("xTick").value || "0.15") }));
  btn("xArm", () => api("/api/explore/arm", {}));
  btn("xStart", () => api("/api/explore/start", {}));
  btn("xPause", () => api("/api/explore/pause", {}));
  btn("xStop", () => api("/api/explore/stop", {}));
  btn("xEstop", () => api("/api/explore/estop", {}));

  function showReason(t) {
    const b = $("xReasons");
    if (!t) { b.classList.add("hidden"); return; }
    b.textContent = t; b.classList.remove("hidden");
  }

  const fmt = (v, d = 2) => (v === null || v === undefined || Number.isNaN(v)) ? "—" : (typeof v === "number" ? v.toFixed(d) : String(v));

  function render() {
    const s = snap;
    $("xReal").textContent = s ? s.real_refusal : "";
    if (!s || !s.session) { $("xState").textContent = "no session"; draw(); return; }
    const st = s.state;
    const x = $("xState");
    x.textContent = st + (s.result ? ` — ${s.result.reason}` : "");
    x.className = "xstate xs-" + st;
    const lr = s.last_range;
    const pose = s.trajectory.length ? s.trajectory[s.trajectory.length - 1] : null;
    const rows = [
      ["Exploration State", st],
      ["ARM / START", `${s.arming.armed ? "ARMED" : "disarmed"} / ${s.arming.started ? (s.arming.paused ? "paused" : "started") : "stopped"}${s.arming.estop ? " / E-STOP" : ""}`],
      ["Current Command", s.current_command ? JSON.stringify(s.current_command) : "—"],
      ["Mapping Progress", `known ${fmt(s.progress.known_area_m2, 2)} m² (free ${s.progress.free_cells} · occ ${s.progress.occupied_cells} cells), frontiers ${s.progress.frontiers} (후보 ${s.progress.candidates})`],
      ["Map Validity / Tracking", `${s.pose_source.state} (simulated SLAM)`],
      ["Localization Confidence", pose ? `σpos ${fmt(pose.pos_sigma, 3)} m · σyaw ${fmt(pose.h_sigma * 180 / Math.PI, 1)}°` : "—"],
      ["Sensor Distance", lr ? (lr.valid ? `${fmt(lr.range_m, 3)} m` : `INVALID (${lr.reason})`) : "—"],
      ["Scale", s.pose_source.scale_status + " (simulation)"],
      ["관측 / 지도 재구성", `${s.observations} readings · rebuild ${s.map_rebuilds}`],
      ["정답 대비 (시뮬레이션)", `충돌 ${s.truth.collisions} · 펌웨어 안전정지 ${s.truth.safety_stops} · 이동 ${fmt(s.truth.travel_m, 2)} m`],
      ["시뮬레이션 시간", `${s.session.simulated_time_s} s · iteration ${s.iteration}`],
    ];
    $("xKv").innerHTML = rows.map(([k, v]) => `<tr><td>${k}</td><td>${v}</td></tr>`).join("");
    showReason(s.reasons && s.reasons.length ? "이동 보류: " + s.reasons.join(" · ") : "");
    $("xEvents").innerHTML = s.events.slice().reverse().map((e) =>
      `<div>${fmt(e.t, 1)}s ${e.event}${e.reason ? " — " + e.reason : ""}${e.goal ? " " + e.goal.map((v) => v.toFixed(2)).join(",") : ""}</div>`).join("");
    $("xInfo").textContent = `${s.session.world} · seed ${s.session.seed} · grid ${s.grid ? s.grid.resolution_m : "?"} m/cell · 단위 m (시뮬레이션)`;
    draw();
  }

  function draw() {
    const W = cv.clientWidth, H = cv.clientHeight;
    if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
    ctx.fillStyle = "#0b0e12"; ctx.fillRect(0, 0, W, H);
    const s = snap;
    if (!s || !s.grid) {
      ctx.fillStyle = "#8b95a3"; ctx.font = "14px sans-serif";
      ctx.fillText("세션 없음 — 공간을 고르고 '새 세션' → ARM → START", 16, 28); return;
    }
    const g = s.grid, n = g.width, res = g.resolution_m, ox = g.origin_m[0], oy = g.origin_m[1];
    // fit the observed area (+ truth walls) into the canvas
    let xs = [], ys = [];
    for (let i = 0; i < g.class.length; i++) if (g.class[i] !== 0) { xs.push(ox + (i % n + 0.5) * res); ys.push(oy + (Math.floor(i / n) + 0.5) * res); }
    if ($("xlTruth").checked && s.truth.walls) for (const [a, b] of s.truth.walls) { xs.push(a[0], b[0]); ys.push(a[1], b[1]); }
    if (!xs.length) { xs = [-1, 1]; ys = [-1, 1]; }
    const x0 = Math.min(...xs) - 0.2, x1 = Math.max(...xs) + 0.2, y0 = Math.min(...ys) - 0.2, y1 = Math.max(...ys) + 0.2;
    const sc = Math.min(W / (x1 - x0), H / (y1 - y0));
    const cx = (W - sc * (x1 - x0)) / 2, cy = (H - sc * (y1 - y0)) / 2;
    const P = (x, y) => [cx + (x - x0) * sc, H - cy - (y - y0) * sc];
    const cell = res * sc;
    for (let i = 0; i < g.class.length; i++) {
      const c = g.class[i];
      const tok = s.turn_ok && s.turn_ok[i];
      ctx.fillStyle = c === 1 ? (tok ? "#1f5e3a" : "#e8edf3") : c === 2 ? "#ff5a5a" : "#2a313b";
      if (c === 0 && g.prob_pct[i] === 50) continue;  // never observed: leave background
      const [px, py] = P(ox + (i % n) * res, oy + (Math.floor(i / n) + 1) * res);
      ctx.fillRect(px, py, cell + 0.5, cell + 0.5);
    }
    // frontiers
    for (const f of s.frontiers) {
      ctx.fillStyle = (f.status === "candidate" || f.status === "selected") ? "#ff4fd8" : "#8a5a20";
      for (const [fx, fy] of f.cells) { const [px, py] = P(fx - res / 2, fy + res / 2); ctx.fillRect(px, py, cell, cell); }
    }
    // truth walls
    if ($("xlTruth").checked && s.truth.walls) {
      ctx.strokeStyle = "#9aa4b1"; ctx.lineWidth = 1.5; ctx.setLineDash([4, 3]);
      for (const [a, b] of s.truth.walls) { ctx.beginPath(); ctx.moveTo(...P(a[0], a[1])); ctx.lineTo(...P(b[0], b[1])); ctx.stroke(); }
      ctx.setLineDash([]);
    }
    // planned path + goal
    if (s.plan && s.plan.path) {
      ctx.strokeStyle = "#4ea1ff"; ctx.lineWidth = 2; ctx.beginPath();
      s.plan.path.forEach(([x, y], k) => (k ? ctx.lineTo(...P(x, y)) : ctx.moveTo(...P(x, y)))); ctx.stroke();
    }
    if (s.goal && s.goal.goal) {
      const [gx, gy] = P(...s.goal.goal);
      ctx.strokeStyle = "#ffd23f"; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(gx, gy, 8, 0, 7); ctx.stroke();
    }
    if (s.reanchor) { const [rx, ry] = P(...s.reanchor); ctx.strokeStyle = "#d07bff"; ctx.beginPath(); ctx.arc(rx, ry, 10, 0, 7); ctx.stroke(); }
    // estimated trajectory
    if (s.trajectory.length) {
      ctx.strokeStyle = "#3ccf6e"; ctx.lineWidth = 2; ctx.beginPath();
      s.trajectory.forEach((p, k) => (k ? ctx.lineTo(...P(p.x, p.y)) : ctx.moveTo(...P(p.x, p.y)))); ctx.stroke();
      const p = s.trajectory[s.trajectory.length - 1];
      drawRobot(P, p.x, p.y, p.h, "#3ccf6e", sc);
      if ($("xlCone").checked && s.last_range) {
        const r = s.last_range.valid ? s.last_range.range_m : 0.5, half = 12.5 * Math.PI / 180;
        const sx = p.x + Math.cos(p.h) * 0.12, sy = p.y + Math.sin(p.h) * 0.12;
        ctx.fillStyle = s.last_range.valid ? "rgba(255,210,63,0.18)" : "rgba(255,90,90,0.18)";
        ctx.beginPath(); ctx.moveTo(...P(sx, sy));
        for (let k = -6; k <= 6; k++) { const a = p.h + half * k / 6; ctx.lineTo(...P(sx + Math.cos(a) * r, sy + Math.sin(a) * r)); }
        ctx.closePath(); ctx.fill();
      }
    }
    if ($("xlTrue").checked && s.truth.pose) drawRobot(P, s.truth.pose[0], s.truth.pose[1], s.truth.pose[2], "#9aa4b1", sc, true);
    // scale bar
    const [bx, by] = [16, H - 18];
    ctx.strokeStyle = "#cfd6df"; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(bx, by); ctx.lineTo(bx + 0.5 * sc, by); ctx.stroke();
    ctx.fillStyle = "#cfd6df"; ctx.font = "12px sans-serif"; ctx.fillText("0.5 m (sim)", bx, by - 6);
  }

  function drawRobot(P, x, y, h, col, sc, dashed) {
    // body 0.237 x 0.126 m (measured), centre at (x, y)
    const L = 0.237, Wd = 0.126, c = Math.cos(h), s = Math.sin(h);
    const pts = [[L / 2, Wd / 2], [L / 2, -Wd / 2], [-L / 2, -Wd / 2], [-L / 2, Wd / 2]].map(([a, b]) => P(x + c * a - s * b, y + s * a + c * b));
    ctx.strokeStyle = col; ctx.lineWidth = 2; if (dashed) ctx.setLineDash([3, 3]);
    ctx.beginPath(); pts.forEach((p, k) => (k ? ctx.lineTo(...p) : ctx.moveTo(...p))); ctx.closePath(); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(...P(x, y)); ctx.lineTo(...P(x + c * 0.16, y + s * 0.16)); ctx.stroke();
    ctx.setLineDash([]);
  }

  async function poll() {
    if (busy) return;
    busy = true;
    try { snap = await api("/api/explore/map"); render(); } catch (e) { /* server restarting */ }
    busy = false;
  }
  ["xlTruth", "xlTrue", "xlCone"].forEach((id) => $(id).addEventListener("change", draw));
  window.addEventListener("resize", draw);
  loadWorlds().catch(() => {});
  poll();
  setInterval(poll, 600);

  // ---- MechDog MQTT telemetry (read-only; GET only)
  const esc = (v) => String(v).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  async function pollRobot() {
    let d;
    try { d = await api("/api/robot/mqtt"); } catch (e) { $("rInfo").textContent = String(e.message || e); return; }
    if (!d.available) { $("rInfo").textContent = d.reason || d.error || "unavailable"; $("rKv").innerHTML = ""; return; }
    const t = d.telemetry || {}, s = d.status || {};
    $("rInfo").textContent = `${d.robot_id} · broker ${d.broker || "?"} · ${d.connected ? "PC connected" : "PC not connected"}`;
    const rows = [
      ["connection", (s.connection || "?") + (d.stale ? " · TELEMETRY STALE" : "")],
      ["telemetry", d.telemetry_age_s == null ? "none" : `${d.telemetry_hz ?? "?"} Hz · age ${d.telemetry_age_s} s · seq ${t.seq}`],
      ["state / action", `${t.state ?? "?"} / ${t.action ?? "-"}`],
      ["safety", `estop ${t.estop ? "ON (" + (t.estop_reason || "") + ")" : "off"} · near lock ${t.near_lock ? "on" : "off"} · link ${t.link_ok ? "ok" : "idle"}`],
      ["ultrasonic", t.sonar_valid ? `${t.sonar_cm} cm (raw ${t.sonar_raw})` : `invalid (raw ${t.sonar_raw})`],
      ["gyro / IMU", `yaw ${t.yaw_deg}° · gz ${t.gyro_z_dps}°/s · roll ${t.roll_deg} · pitch ${t.pitch_deg}`],
      ["battery", t.battery_mv == null ? "-" : `${(t.battery_mv / 1000).toFixed(2)} V`],
      ["robot", `heap ${t.heap_free} B · loop max ${t.loop_max_ms} ms · RSSI ${t.rssi} dBm · drops wifi ${t.wifi_drops} / mqtt ${t.mqtt_drops}`],
      ["firmware", `${s.node ? "dgmqtt " + s.node + " / dgbridge " + s.bridge : "?"} · boot ${s.boot_id || "?"} · ip ${s.ip || "?"}`],
    ];
    const last = (d.last_results || []).slice(-1)[0];
    if (last) rows.push(["last result", `${last.action || ""} ${last.status} ${last.reason || ""}`]);
    $("rKv").innerHTML = rows.map(([k, v]) => `<tr><td>${esc(k)}</td><td>${esc(v)}</td></tr>`).join("");
  }
  pollRobot();
  setInterval(pollRobot, 500);
})();

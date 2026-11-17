"use strict";
// 도면 편집: PNG 도면 위에 작업구역·자재·장애물·목표 시공 구역을 사각형으로 그려 기준 지도를 만든다.
// 좌표는 m, 원점은 도면 왼쪽 아래 (x 오른쪽, y 위쪽) — 로봇 위치(RobotPose)와 같은 방향.
(() => {
  const $ = (id) => document.getElementById(id);
  const NS = "http://www.w3.org/2000/svg";
  const KIND = { work: "작업구역", material: "자재", obstacle: "장애물", target: "목표 시공 구역" };
  const SNAP = 0.05;                       // 5 cm 단위
  const snap = (v) => Math.round(v / SNAP) * SNAP;
  const r3 = (v) => Math.round(v * 1000) / 1000;

  let bp = { blueprint_id: null, width_m: 3, height_m: 2, items: [] };
  let imgURL = null, imgData = null, imgRatio = null;   // imgData: 새로 올린 PNG (저장 전)
  let tool = "select", sel = null, drag = null, dirty = false, nextNo = 1;

  // ---------------------------------------------------------------- 모드 전환 (관제 / 도면 편집)
  document.querySelectorAll(".mode").forEach((b) => b.onclick = () => {
    document.querySelectorAll(".mode").forEach((x) => x.classList.toggle("on", x === b));
    const ed = b.dataset.mode === "editor";
    document.body.dataset.mode = b.dataset.mode;
    $("editor").classList.toggle("hidden", !ed);
    document.querySelector(".stages").classList.toggle("hidden", ed);
    document.querySelector("main.grid").classList.toggle("hidden", ed);
    if (ed) { load(); }
  });

  // ---------------------------------------------------------------- 불러오기·저장
  async function load() {
    if (dirty) { draw(); return; }
    try {
      const r = await (await fetch("/api/blueprint")).json();
      if (r.blueprint) bp = r.blueprint;
      imgURL = r.has_image ? "/blueprint.png?t=" + Date.now() : null; imgData = null;
      nextNo = 1 + Math.max(0, ...bp.items.map((i) => +(String(i.id).match(/\d+$/) || [0])[0]));
      $("bpW").value = bp.width_m; $("bpH").value = bp.height_m;
      status(r.blueprint ? `불러옴 · 마지막 저장 ${r.blueprint.saved_at ? new Date(r.blueprint.saved_at).toLocaleString("ko-KR", { hour12: false }) : "?"}` : "저장된 도면 없음 — PNG 를 올리고 구역을 그리세요");
      if (imgURL) measure(imgURL);
    } catch (e) { status("불러오기 실패: " + e); }
    draw();
  }
  async function save(publish) {
    status(publish ? "저장하고 현장에 보내는 중…" : "저장 중…");
    try {
      const r = await (await fetch("/api/blueprint", { method: "POST", headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ blueprint: bp, image: imgData, publish }) })).json();
      if (!r.ok) return status("저장 실패: " + r.error, true);
      bp = r.blueprint; dirty = false;
      if (imgData) { imgURL = "/blueprint.png?t=" + Date.now(); imgData = null; }
      status(publish ? (r.published ? "저장 · 현장 적용 완료 (공정·경로 프로그램이 이 지도를 받음)" : "저장됨 · 현장 적용 실패 — MQTT 연결 확인") : "저장됨 (현장에는 아직 안 보냄)", publish && !r.published);
      draw();
    } catch (e) { status("저장 실패: " + e, true); }
  }
  function status(t, bad) { $("bpStatus").textContent = t; $("bpStatus").classList.toggle("bad", !!bad); }
  $("bpSave").onclick = () => save(false);
  $("bpApply").onclick = () => save(true);

  // ---------------------------------------------------------------- 도면 이미지·크기
  $("bpFile").onchange = (e) => {
    const f = e.target.files[0]; if (!f) return;
    if (f.type !== "image/png") { status("PNG 파일만 올릴 수 있습니다", true); return; }
    const rd = new FileReader();
    rd.onload = () => { imgData = rd.result; imgURL = rd.result; dirty = true; measure(imgURL); status(`${f.name} 올림 — 저장해야 남습니다`); };
    rd.readAsDataURL(f);
    e.target.value = "";
  };
  function measure(url) {
    const im = new Image();
    im.onload = () => { imgRatio = im.naturalWidth / im.naturalHeight; ratioNote(); draw(); };
    im.src = url;
  }
  function ratioNote() {
    const want = bp.width_m / bp.height_m;
    $("bpRatio").textContent = imgRatio ? `도면 이미지 비율 ${imgRatio.toFixed(2)} : 1 · 현장 ${want.toFixed(2)} : 1` +
      (Math.abs(imgRatio / want - 1) > 0.02 ? " — 비율이 달라 이미지가 늘어나 보입니다. 가로·세로 m 를 확인하세요" : " ✓") : "";
  }
  ["bpW", "bpH"].forEach((id) => $(id).onchange = () => {
    const w = parseFloat($("bpW").value), h = parseFloat($("bpH").value);
    if (!(w >= 0.2 && h >= 0.2)) return;
    bp.width_m = w; bp.height_m = h; dirty = true; ratioNote(); draw();
  });

  // ---------------------------------------------------------------- 도구
  document.querySelectorAll(".tool").forEach((b) => b.onclick = () => {
    tool = b.dataset.tool;
    document.querySelectorAll(".tool").forEach((x) => x.classList.toggle("on", x === b));
    $("bpSvg").classList.toggle("drawing", tool !== "select");
  });

  // ---------------------------------------------------------------- 그리기 (SVG 좌표 = mm, y 는 아래로)
  const svg = $("bpSvg");
  const el = (t, a, p) => { const e = document.createElementNS(NS, t); for (const k in a) e.setAttribute(k, a[k]); (p || svg).appendChild(e); return e; };
  function toM(ev) {   // 화면 좌표 → 도면 m (원점 왼쪽 아래)
    const pt = svg.createSVGPoint(); pt.x = ev.clientX; pt.y = ev.clientY;
    const p = pt.matrixTransform(svg.getScreenCTM().inverse());
    return { x: Math.min(bp.width_m, Math.max(0, p.x / 1000)), y: Math.min(bp.height_m, Math.max(0, bp.height_m - p.y / 1000)) };
  }
  function draw() {
    const W = bp.width_m * 1000, H = bp.height_m * 1000, pad = Math.max(W, H) * 0.05;
    svg.setAttribute("viewBox", `${-pad} ${-pad * 0.6} ${W + pad * 1.6} ${H + pad * 1.6}`);
    svg.innerHTML = "";
    el("rect", { x: 0, y: 0, width: W, height: H, class: "field" });
    if (imgURL) el("image", { href: imgURL, x: 0, y: 0, width: W, height: H, preserveAspectRatio: "none", opacity: .85 });
    for (let x = 100; x < W; x += 100) el("line", { x1: x, x2: x, y1: 0, y2: H, class: x % 500 ? "g1" : "g5" });
    for (let y = 100; y < H; y += 100) el("line", { y1: y, y2: y, x1: 0, x2: W, class: y % 500 ? "g1" : "g5" });
    const fs = Math.max(W, H) / 60;
    for (let x = 0; x <= W + 1; x += 500) el("text", { x, y: H + fs * 1.6, class: "axis", "font-size": fs, "text-anchor": "middle" }).textContent = `${x / 1000} m`;
    for (let y = 500; y <= H + 1; y += 500) el("text", { x: -fs * 0.6, y: H - y + fs * 0.35, class: "axis", "font-size": fs, "text-anchor": "end" }).textContent = `${y / 1000}`;
    bp.items.forEach((i) => {
      const g = el("g", { class: `it ${i.type}${sel === i.id ? " sel" : ""}`, "data-id": i.id });
      el("rect", { x: i.x * 1000, y: (bp.height_m - i.y - i.h) * 1000, width: i.w * 1000, height: i.h * 1000, rx: 8 }, g);
      el("text", { x: (i.x + i.w / 2) * 1000, y: (bp.height_m - i.y - i.h / 2) * 1000 + fs * 0.35, "font-size": fs, "text-anchor": "middle" }, g)
        .textContent = i.name || KIND[i.type];
    });
    if (drag && drag.mode === "new") {
      const r = norm(drag.a, drag.b);
      el("rect", { x: r.x * 1000, y: (bp.height_m - r.y - r.h) * 1000, width: r.w * 1000, height: r.h * 1000, class: `ghost ${tool}` });
    }
    list();
  }
  const norm = (a, b) => ({ x: snap(Math.min(a.x, b.x)), y: snap(Math.min(a.y, b.y)),
    w: snap(Math.abs(a.x - b.x)), h: snap(Math.abs(a.y - b.y)) });

  svg.addEventListener("pointerdown", (ev) => {
    const p = toM(ev), hit = ev.target.closest && ev.target.closest(".it");
    if (tool === "select") {
      sel = hit ? hit.dataset.id : null;
      const it = bp.items.find((i) => i.id === sel);
      if (it) { drag = { mode: "move", it, start: p, ox: it.x, oy: it.y }; svg.setPointerCapture(ev.pointerId); }
    } else { drag = { mode: "new", a: p, b: p }; svg.setPointerCapture(ev.pointerId); }
    draw();
  });
  svg.addEventListener("pointermove", (ev) => {
    const p = toM(ev);
    $("bpCursor").textContent = `좌표: x ${p.x.toFixed(2)} m · y ${p.y.toFixed(2)} m`;
    if (!drag) return;
    if (drag.mode === "new") drag.b = p;
    else {
      const it = drag.it;
      it.x = r3(Math.min(bp.width_m - it.w, Math.max(0, snap(drag.ox + p.x - drag.start.x))));
      it.y = r3(Math.min(bp.height_m - it.h, Math.max(0, snap(drag.oy + p.y - drag.start.y))));
      dirty = true;
    }
    draw();
  });
  svg.addEventListener("pointerup", () => {
    if (drag && drag.mode === "new") {
      const r = norm(drag.a, drag.b);
      if (r.w >= SNAP && r.h >= SNAP) {
        const id = `${tool}-${String(nextNo++).padStart(2, "0")}`;
        bp.items.push({ id, type: tool, name: `${KIND[tool]} ${bp.items.filter((i) => i.type === tool).length + 1}`, x: r3(r.x), y: r3(r.y), w: r3(r.w), h: r3(r.h) });
        sel = id; dirty = true;
      }
    }
    drag = null; draw();
  });
  document.addEventListener("keydown", (ev) => {
    if (document.body.dataset.mode !== "editor" || ["INPUT", "SELECT"].includes(ev.target.tagName)) return;
    if ((ev.key === "Delete" || ev.key === "Backspace") && sel) { remove(sel); ev.preventDefault(); }
    if (ev.key === "Escape") { sel = null; draw(); }
  });
  function remove(id) { bp.items = bp.items.filter((i) => i.id !== id); if (sel === id) sel = null; dirty = true; draw(); }

  // ---------------------------------------------------------------- 항목 목록 (이름 바꾸기·삭제)
  function list() {
    $("bpCount").textContent = `${bp.items.length}개`;
    const ul = $("bpList"); ul.innerHTML = "";
    if (!bp.items.length) { ul.innerHTML = `<li class="muted small">아직 없음 — 왼쪽 도구를 고르고 도면 위를 끌어 그리세요</li>`; return; }
    bp.items.forEach((i) => {
      const li = document.createElement("li");
      li.className = sel === i.id ? "sel" : "";
      li.innerHTML = `<i class="sw ${i.type}"></i><input aria-label="이름"><span class="pos"></span><button class="x" title="삭제">✕</button>`;
      const inp = li.querySelector("input");
      inp.value = i.name || "";
      inp.onchange = () => { i.name = inp.value.trim(); dirty = true; draw(); };
      li.querySelector(".pos").textContent = `${i.x.toFixed(2)},${i.y.toFixed(2)} · ${i.w.toFixed(2)}×${i.h.toFixed(2)} m`;
      li.querySelector(".x").onclick = () => remove(i.id);
      li.onclick = (e) => { if (e.target.tagName !== "INPUT" && e.target.tagName !== "BUTTON") { sel = i.id; draw(); } };
      ul.appendChild(li);
    });
  }
  window.addEventListener("beforeunload", (e) => { if (dirty) { e.preventDefault(); e.returnValue = ""; } });
})();

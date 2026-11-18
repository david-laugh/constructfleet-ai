"""Episode pictures for the navigation simulation (reuses sim_viz.Painter; OpenCV only).

Per frame: [ground truth + robots + goals + trails (+ A* paths) | shared world model] and the 4 robots' local maps.
Robot label = alias, current macro-action, status (GOAL / HIT / LOST). The page `write_compare_html` shows several
runs (e.g. A* vs MARL on the same mission) with a mode switch and a time slider. Labelled as simulation.
"""

from __future__ import annotations

import base64
import html
import json
import math
from pathlib import Path

import numpy as np

from .grid import NavGrid
from .multisim import ALIASES
from .sim_viz import BGR, PATH_BGR, Painter, _encode_png, _legend, _pad_w, _titled

GOAL_BGR = (40, 150, 40)
ROBOT_COLORS = [(200, 90, 0), (0, 120, 220), (150, 0, 150), (0, 140, 110)]


def _short(action: str | None) -> str:
    if not action:
        return "idle"
    return (action.replace("FORWARD_", "F").replace("BACKWARD_", "B").replace("TURN_LEFT_", "L")
            .replace("TURN_RIGHT_", "R").replace("DEG", "").replace("CM", "").lower())


def render_episode_frame(fr: dict, base: NavGrid, mode: str, sensor=None, big_px: int = 6, small_px: int = 3):
    import cv2

    big, small = Painter(base, big_px), Painter(base, small_px)
    t = big.truth(fr["truth"])
    sh = big.state(fr["shared"])
    for i, (rid, wps) in enumerate(sorted(fr.get("paths", {}).items())):
        col = ROBOT_COLORS[i % 4]
        big.path(t, wps, col)
    for i, (rid, r) in enumerate(sorted(fr["robots"].items())):
        col = ROBOT_COLORS[i % 4]
        trail = fr["trails"][rid]
        if len(trail) > 1:
            pts = np.array([big.p(*p) for p in trail], np.int32)
            for img in (t, sh):
                cv2.polylines(img, [pts], False, tuple(int(c * 0.6 + 100) for c in col), 1, cv2.LINE_AA)
        if r["goal"] is not None:
            for img in (t, sh):
                cv2.drawMarker(img, big.p(*r["goal"]), GOAL_BGR if r["arrived"] else col, cv2.MARKER_STAR, 14, 2)
        for img, fov in ((t, True), (sh, False)):
            x, y, yaw = r["pose"]
            c = big.p(x, y)
            if fov and sensor is not None:
                big.robot(img, "", r["pose"], sensor, fov=True)
            hit = r.get("collided")
            cv2.circle(img, c, max(3, int(0.063 * big.s)), (0, 0, 230) if hit else col, 2, cv2.LINE_AA)
            cv2.line(img, c, big.p(x + 0.12 * math.cos(yaw), y + 0.12 * math.sin(yaw)), col, 2, cv2.LINE_AA)
            if r["arrived"]:
                tag = "GOAL"
            elif hit:
                tag = "HIT"
            elif r.get("vetoed"):
                tag = f"VETO {_short(r.get('proposed'))}->stop"
            elif r.get("loc") == "lost":
                tag = "LOST"
            else:
                tag = _short(r["action"])
            if r.get("vetoed") and not hit:
                cv2.circle(img, c, max(6, int(0.11 * big.s)), (0, 165, 255), 1, cv2.LINE_AA)
            cv2.putText(img, f"{ALIASES.get(rid, rid)} {tag}", (c[0] + 7, c[1] - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.38,
                        col, 1, cv2.LINE_AA)
    gap = np.full((t.shape[0] + 22, 8, 3), 255, np.uint8)
    top = np.hstack([_titled(t, f"ground truth (simulator only) - mode {mode}"), gap,
                     _titled(sh, f"shared world model  t={fr['t']:.1f}s")])
    locs = []
    for i, (rid, r) in enumerate(sorted(fr["robots"].items())):
        img = small.state(r["local"], own_only=True)
        small.robot(img, ALIASES.get(rid, rid), r["pose"], sensor)
        locs += [_titled(img, f"{ALIASES.get(rid, rid)} local"), np.full((img.shape[0] + 22, 6, 3), 255, np.uint8)]
    rows = [top] + ([np.hstack(locs[:-1])] if locs else [])
    w = max(r.shape[1] for r in rows)
    rows = [_pad_w(r, w) for r in rows]
    return np.vstack([np.vstack([r, np.full((6, w, 3), 255, np.uint8)]) for r in rows] + [_legend(w)])


def frames_b64(run: dict, base: NavGrid, mode: str, sensor=None, max_frames: int = 60) -> list[dict]:
    out = []
    frs = run["frames"]
    if len(frs) > max_frames:  # keep first / last, evenly thin the rest (page size)
        keep = np.unique(np.linspace(0, len(frs) - 1, max_frames).round().astype(int))
        frs = [frs[i] for i in keep]
    for fr in frs:
        import cv2

        img = render_episode_frame(fr, base, mode, sensor)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])  # JPEG: ~4x smaller page than PNG
        out.append({"t": round(fr["t"], 1), "tick": fr["tick"], "mime": "image/jpeg",
                    "png": base64.b64encode(buf.tobytes()).decode("ascii")})
    return out


def write_compare_html(runs: list[dict], out: Path, title: str, note: str) -> Path:
    """runs: [{"label", "frames": frames_b64(...), "metrics": {...}}]. A run whose metrics carry
    controller.mode == "marl" is listed under MARL with its algorithm; A* runs under A*. The page lets the viewer
    pick Navigation Mode, then (for MARL) the algorithm / checkpoint, and scrub through time."""
    items = []
    for r in runs:
        ctl = (r.get("metrics") or {}).get("controller") or {}
        mode = ctl.get("mode") or ("marl" if "MARL" in r["label"] else "astar")
        items.append({"label": r["label"], "mode": mode, "algorithm": (ctl.get("algorithm") or "").upper(),
                      "checkpoint": ctl.get("checkpoint"), "trained": ctl.get("trained"),
                      "frames": r["frames"], "metrics": {k: v for k, v in r["metrics"].items() if k != "controller"}})
    data = json.dumps(items, default=str)
    page = f"""<!doctype html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>{html.escape(title)}</title>
<style>
:root{{--bg:#f3f5f7;--fg:#1b232c;--muted:#5a6774;--line:#d5dce3;--card:#fff;--accent:#1f6fb2}}
@media (prefers-color-scheme:dark){{:root{{--bg:#12171d;--fg:#e4e9ee;--muted:#9aa7b4;--line:#2e3946;--card:#1b222a;--accent:#6cb1ec}}}}
body{{margin:0;background:var(--bg);color:var(--fg);font:15px/1.55 system-ui,"Malgun Gothic",sans-serif}}
main{{max-width:980px;margin:0 auto;padding:20px 16px;display:grid;gap:12px}}
.note{{border:1px solid #c98a2b;background:var(--card);padding:8px 12px;border-radius:6px;margin:0}}
.row{{display:flex;gap:6px;flex-wrap:wrap;align-items:center}} .row b{{min-width:150px;color:var(--muted);font-weight:500}}
button{{font:inherit;padding:5px 12px;border:1px solid var(--line);background:var(--card);color:var(--fg);border-radius:6px;cursor:pointer}}
button.on{{box-shadow:inset 0 0 0 2px var(--accent)}} button:disabled{{opacity:.4;cursor:default}}
figure{{margin:0;background:#fff;border:1px solid var(--line);border-radius:6px;padding:6px}} img{{max-width:100%;display:block}}
input[type=range]{{width:100%}} pre{{background:var(--card);border:1px solid var(--line);padding:8px;overflow:auto;font-size:12px;margin:0}}
.ck{{color:var(--muted);font-size:13px}}
</style></head><body><main>
<h1 style="margin:0;font-size:1.4rem">{html.escape(title)}</h1>
<p class="note">{html.escape(note)} 빨간 원 = 실제 충돌(HIT), 주황 원 = Safety Checker 가 제안 행동을 막고 정지시킴(VETO).</p>
<div class="row"><b>Navigation Mode</b><button data-m="astar">A*</button><button data-m="marl">MARL</button></div>
<div class="row" id="alg"><b>MARL Algorithm</b></div>
<div class="ck" id="ck"></div>
<label>time <span id="tl"></span><input type="range" id="sl" min="0" value="0"></label>
<figure><img id="im" alt="episode frame"></figure>
<pre id="mt"></pre>
</main><script>
const R={data};let mode=null,cur=-1;const sl=document.getElementById('sl'),alg=document.getElementById('alg');
const mb=[...document.querySelectorAll('[data-m]')];
mb.forEach(b=>{{b.disabled=!R.some(r=>r.mode==b.dataset.m);b.onclick=()=>pickMode(b.dataset.m);}});
function draw(){{if(cur<0)return;const f=R[cur].frames;const i=Math.min(+sl.value,f.length-1);
document.getElementById('im').src='data:'+(f[i].mime||'image/png')+';base64,'+f[i].png;document.getElementById('tl').textContent=f[i].t+' s (tick '+f[i].tick+')';}}
function pick(i){{cur=i;sl.max=R[i].frames.length-1;sl.value=Math.min(+sl.value,sl.max);
[...alg.querySelectorAll('button')].forEach(b=>b.classList.toggle('on',+b.dataset.i==i));
const r=R[i];document.getElementById('ck').textContent=r.mode=='marl'?('checkpoint: '+r.checkpoint+'  trained: '+JSON.stringify(r.trained)):'A*: independent grid A* + waypoint rules (no checkpoint)';
document.getElementById('mt').textContent=JSON.stringify(r.metrics,null,1);draw();}}
function pickMode(m){{mode=m;mb.forEach(b=>b.classList.toggle('on',b.dataset.m==m));
alg.querySelectorAll('button').forEach(b=>b.remove());const idx=R.map((r,i)=>i).filter(i=>R[i].mode==m);
if(m=='marl'){{alg.style.display='flex';idx.forEach(i=>{{const b=document.createElement('button');b.dataset.i=i;
b.textContent=R[i].algorithm+(R[i].checkpoint?' ('+R[i].checkpoint.split(/[\\/]/).slice(-2,-1)[0]+')':'');b.onclick=()=>pick(i);alg.appendChild(b);}});}}
else alg.style.display='none';pick(idx[0]);}}
sl.oninput=draw;pickMode(R.some(r=>r.mode=='astar')?'astar':'marl');
</script></body></html>"""
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(page, encoding="utf-8")
    return out


def plot_training_curves(runs: dict, out: Path, w: int = 900, h: int = 360) -> Path:
    """runs: {label: metrics.json dict}. Left: validation success per evaluation (stages shaded); right: training
    team return (moving average of 50 episodes) per episode. One colour per run."""
    import cv2

    img = np.full((h, w, 3), 255, np.uint8)
    pad, gap = 46, 30
    pw = (w - 2 * pad - gap) // 2
    boxes = [(pad, 30, pad + pw, h - 40), (pad + pw + gap, 30, w - pad, h - 40)]
    cols = [(200, 90, 0), (0, 120, 220), (150, 0, 150), (0, 140, 110)]

    def frame(b, title, ylo, yhi, yt):
        x0, y0, x1, y1 = b
        cv2.rectangle(img, (x0, y0), (x1, y1), (180, 180, 180), 1)
        cv2.putText(img, title, (x0, y0 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (40, 40, 40), 1, cv2.LINE_AA)
        for v in yt:
            y = int(y1 - (v - ylo) / (yhi - ylo) * (y1 - y0))
            cv2.line(img, (x0, y), (x1, y), (235, 235, 235), 1)
            cv2.putText(img, f"{v:g}", (x0 - 40, y + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (90, 90, 90), 1, cv2.LINE_AA)

    maxep = max((r["history"][-1]["ep"] for r in runs.values() if r.get("history")), default=1)
    rets = [hh["ret"] for r in runs.values() for hh in r.get("history", [])]
    rlo, rhi = (min(rets), max(rets)) if rets else (-1, 1)
    frame(boxes[0], "validation success rate (greedy, validation missions)", 0, 1, [0, 0.25, 0.5, 0.75, 1])
    frame(boxes[1], "training team return (moving avg 50 episodes)", rlo, rhi,
          [round(v) for v in np.linspace(rlo, rhi, 5)])
    for k, (label, r) in enumerate(runs.items()):
        c = cols[k % 4]
        ev = r.get("evals", [])
        x0, y0, x1, y1 = boxes[0]
        pts = [(int(x0 + e["total_episodes"] / maxep * (x1 - x0)), int(y1 - e["success_rate"] * (y1 - y0))) for e in ev]
        if len(pts) > 1:
            cv2.polylines(img, [np.array(pts, np.int32)], False, c, 2, cv2.LINE_AA)
        hist = r.get("history", [])
        if hist:
            ret = np.convolve([hh["ret"] for hh in hist], np.ones(50) / 50, mode="valid") if len(hist) >= 50 else \
                np.array([hh["ret"] for hh in hist])
            x0, y0, x1, y1 = boxes[1]
            xs = np.linspace(x0, x0 + len(ret) / maxep * (x1 - x0), len(ret))
            ys = y1 - (ret - rlo) / max(1e-9, rhi - rlo) * (y1 - y0)
            cv2.polylines(img, [np.stack([xs, ys], 1).astype(np.int32)], False, c, 1, cv2.LINE_AA)
        cv2.putText(img, label, (pad + 110 * k, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, c, 1, cv2.LINE_AA)
    cv2.putText(img, f"x: training episodes (0-{maxep}), all stages", (w - 330, h - 12), cv2.FONT_HERSHEY_SIMPLEX,
                0.38, (90, 90, 90), 1, cv2.LINE_AA)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_bytes(_encode_png(img))
    return out


__all__ = ["render_episode_frame", "frames_b64", "write_compare_html", "plot_training_curves", "BGR", "PATH_BGR"]

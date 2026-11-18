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
            tag = "GOAL" if r["arrived"] else ("HIT" if hit else ("LOST" if r.get("loc") == "lost" else _short(r["action"])))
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


def frames_b64(run: dict, base: NavGrid, mode: str, sensor=None) -> list[dict]:
    out = []
    for fr in run["frames"]:
        img = render_episode_frame(fr, base, mode, sensor)
        out.append({"t": round(fr["t"], 1), "tick": fr["tick"],
                    "png": base64.b64encode(_encode_png(img)).decode("ascii")})
    return out


def write_compare_html(runs: list[dict], out: Path, title: str, note: str) -> Path:
    """runs: [{"label", "frames": frames_b64(...), "metrics": {...}, "decisions_tail": [...]}]"""
    data = json.dumps([{"label": r["label"], "frames": r["frames"], "metrics": r["metrics"]} for r in runs])
    tabs = "".join(f'<button type="button" data-i="{i}">{html.escape(r["label"])}</button>' for i, r in enumerate(runs))
    page = f"""<!doctype html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>{html.escape(title)}</title>
<style>
:root{{--bg:#f3f5f7;--fg:#1b232c;--muted:#5a6774;--line:#d5dce3;--card:#fff;--accent:#1f6fb2}}
@media (prefers-color-scheme:dark){{:root{{--bg:#12171d;--fg:#e4e9ee;--muted:#9aa7b4;--line:#2e3946;--card:#1b222a;--accent:#6cb1ec}}}}
body{{margin:0;background:var(--bg);color:var(--fg);font:15px/1.55 system-ui,"Malgun Gothic",sans-serif}}
main{{max-width:980px;margin:0 auto;padding:20px 16px;display:grid;gap:14px}}
.note{{border:1px solid #c98a2b;background:var(--card);padding:8px 12px;border-radius:6px}}
nav{{display:flex;gap:6px;flex-wrap:wrap}} button{{font:inherit;padding:5px 12px;border:1px solid var(--line);
background:var(--card);color:var(--fg);border-radius:6px;cursor:pointer}} button.on{{box-shadow:inset 0 0 0 2px var(--accent)}}
figure{{margin:0;background:#fff;border:1px solid var(--line);border-radius:6px;padding:6px}} img{{max-width:100%;display:block}}
input[type=range]{{width:100%}} pre{{background:var(--card);border:1px solid var(--line);padding:8px;overflow:auto;font-size:12px}}
</style></head><body><main>
<h1 style="margin:0;font-size:1.4rem">{html.escape(title)}</h1>
<p class="note">{html.escape(note)}</p>
<nav>{tabs}</nav>
<label>time <span id="tl"></span><input type="range" id="sl" min="0" value="0"></label>
<figure><img id="im" alt="episode frame"></figure>
<pre id="mt"></pre>
</main><script>
const R={data};let cur=0;const b=[...document.querySelectorAll('nav button')],sl=document.getElementById('sl');
function draw(){{const f=R[cur].frames;const i=Math.min(+sl.value,f.length-1);document.getElementById('im').src='data:image/png;base64,'+f[i].png;
document.getElementById('tl').textContent=f[i].t+' s (tick '+f[i].tick+')';}}
function pick(i){{cur=i;b.forEach((x,k)=>x.classList.toggle('on',k==i));sl.max=R[i].frames.length-1;sl.value=Math.min(+sl.value,sl.max);
document.getElementById('mt').textContent=JSON.stringify(R[i].metrics,null,1);draw();}}
b.forEach(x=>x.onclick=()=>pick(+x.dataset.i));sl.oninput=draw;pick(0);
</script></body></html>"""
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(page, encoding="utf-8")
    return out


__all__ = ["render_episode_frame", "frames_b64", "write_compare_html", "BGR", "PATH_BGR"]

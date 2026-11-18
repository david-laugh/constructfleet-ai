"""Pictures of the shared-world simulation (OpenCV, already a dependency; no web framework).

Per frame: [ground truth | shared map] on top, the 4 robots' local maps below.
    ground truth  blueprint classes + obstacles the blueprint does not know (orange), robots, sensor wedges
    shared map    fused state: unknown grey, free white, dynamic obstacle red, conflict magenta, blueprint dark
    local maps    what each robot has seen ITSELF (same colours), its own wedge
Paths are drawn on the truth and shared panels. `write_html` puts all frames in one page with step buttons
(placement -> observation -> sharing -> map update -> re-plan). Labels are ASCII (OpenCV Hershey fonts).
"""

from __future__ import annotations

import base64
import html
import json
import math
from pathlib import Path

import numpy as np

from .grid import INFLATED, KEEP_OUT, OCCUPIED as CLS_OCC, TURN_RESTRICTED, NavGrid
from .observation import CONFLICT, FREE, OCCUPIED, UNKNOWN

BGR = {"unknown": (175, 175, 175), "free": (250, 250, 250), "occupied": (40, 40, 220), "conflict": (200, 40, 200),
       "static": (45, 45, 45), "keep_out": (150, 90, 40), "inflated": (225, 205, 175), "turn": (240, 228, 210),
       "truth_extra": (0, 140, 255), "robot": (160, 70, 0), "fov": (0, 170, 0), "hl": (0, 200, 255)}
PATH_BGR = [(0, 110, 255), (0, 170, 0), (200, 0, 160), (120, 120, 0)]


def _encode_png(img) -> bytes:
    import cv2

    ok, buf = cv2.imencode(".png", img)
    if not ok:
        raise RuntimeError("PNG encoding failed")
    return buf.tobytes()


class Painter:
    def __init__(self, base: NavGrid, px: int):
        self.g, self.px = base, px
        self.s = px / base.cfg.resolution_m

    def p(self, x, y):
        return int(round(x * self.s)), int(round((self.g.bp.height_m - y) * self.s))

    def raster(self, rgb: np.ndarray):
        import cv2

        return cv2.resize(rgb[::-1].copy(), (self.g.nx * self.px, self.g.ny * self.px), interpolation=cv2.INTER_NEAREST)

    def truth(self, truth_occ: np.ndarray):
        c = self.g.classes
        img = np.zeros((self.g.ny, self.g.nx, 3), np.uint8)
        img[:] = BGR["free"]
        img[c == TURN_RESTRICTED] = BGR["turn"]
        img[c == INFLATED] = BGR["inflated"]
        img[c == CLS_OCC] = BGR["static"]
        img[c == KEEP_OUT] = BGR["keep_out"]
        img[truth_occ & ~self.g.static] = BGR["truth_extra"]
        return self.raster(img)

    def state(self, st: np.ndarray, own_only: bool = False):
        img = np.zeros((self.g.ny, self.g.nx, 3), np.uint8)
        img[st == UNKNOWN] = BGR["unknown"]
        img[st == FREE] = BGR["free"]
        img[st == OCCUPIED] = BGR["occupied"]
        img[st == CONFLICT] = BGR["conflict"]
        if not own_only:
            img[self.g.static] = BGR["static"]
            img[self.g.keepout & (st == UNKNOWN)] = BGR["keep_out"]
        out = self.raster(img)
        if own_only:  # blueprint outline only: the robot has it, but it is not an observation
            import cv2

            m = self.raster(np.dstack([self.g.static.astype(np.uint8) * 255] * 3))[:, :, 0]
            cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(out, cnts, -1, BGR["static"], 1)
        return out

    def robot(self, img, rid_alias, pose, sensor, fov=True, hl=False):
        import cv2

        if pose is None:
            return
        x, y, yaw = pose
        c = self.p(x, y)
        if fov and sensor is not None:
            h = math.radians(sensor.hfov_deg) / 2
            pts = [self.p(x, y)] + [self.p(x + sensor.range_m * math.cos(a), y + sensor.range_m * math.sin(a))
                                    for a in np.linspace(yaw - h, yaw + h, 12)]
            cv2.polylines(img, [np.array(pts, np.int32)], True, BGR["fov"], 1, cv2.LINE_AA)
        col = BGR["hl"] if hl else BGR["robot"]
        cv2.circle(img, c, max(3, int(self.g.cfg.robot.width_m / 2 * self.s)), col, 2, cv2.LINE_AA)
        cv2.line(img, c, self.p(x + 0.13 * math.cos(yaw), y + 0.13 * math.sin(yaw)), col, 2, cv2.LINE_AA)
        cv2.putText(img, rid_alias, (c[0] + 7, c[1] - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.4, col, 1, cv2.LINE_AA)

    def path(self, img, wps, col, label=None, row=0):
        import cv2

        if not wps or len(wps) < 2:
            return
        pts = np.array([self.p(*w) for w in wps], np.int32)
        cv2.polylines(img, [pts], False, col, 2, cv2.LINE_AA)
        cv2.circle(img, tuple(pts[-1]), 5, col, -1)
        if label:
            cv2.putText(img, label, (int(pts[-1][0]) - 60, int(pts[-1][1]) + 16 + 13 * row), cv2.FONT_HERSHEY_SIMPLEX,
                        0.38, col, 1, cv2.LINE_AA)


def _titled(img, title):
    import cv2

    bar = np.full((22, img.shape[1], 3), 255, np.uint8)
    cv2.putText(bar, title, (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (30, 30, 30), 1, cv2.LINE_AA)
    return np.vstack([bar, img])


def _pad_w(img, w):
    if img.shape[1] >= w:
        return img
    return np.hstack([img, np.full((img.shape[0], w - img.shape[1], 3), 255, np.uint8)])


def _legend(w):
    import cv2

    bar = np.full((24, w, 3), 255, np.uint8)
    items = [("unknown", "unknown"), ("free", "free"), ("dyn. obstacle", "occupied"), ("conflict", "conflict"),
             ("blueprint", "static"), ("truth-only obstacle", "truth_extra"), ("inflated", "inflated"),
             ("sensor wedge", "fov")]
    x = 5
    for name, k in items:
        cv2.rectangle(bar, (x, 6), (x + 12, 18), BGR[k], -1)
        cv2.rectangle(bar, (x, 6), (x + 12, 18), (90, 90, 90), 1)
        cv2.putText(bar, name, (x + 16, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (40, 40, 40), 1, cv2.LINE_AA)
        x += 22 + 7 * len(name)
    return bar


def render_frame(frame, base: NavGrid, sensor, big_px: int = 6, small_px: int = 3) -> np.ndarray:
    big, small = Painter(base, big_px), Painter(base, small_px)
    t = big.truth(frame.truth)
    sh = big.state(frame.shared)
    for i, (label, wps) in enumerate(frame.paths.items()):
        col = PATH_BGR[i % len(PATH_BGR)]
        big.path(t, wps, col, label, i)
        big.path(sh, wps, col, label, i)
    for rid, r in frame.robots.items():
        big.robot(t, r["alias"], r["pose"], sensor, hl=frame.highlight == rid)
        big.robot(sh, r["alias"], r["pose"], None, fov=False, hl=frame.highlight == rid)
        if r["goal"] is not None:
            import cv2

            cv2.drawMarker(sh, big.p(*r["goal"]), (0, 0, 0), cv2.MARKER_TILTED_CROSS, 10, 2)
    top = np.hstack([_titled(t, "ground truth (simulator only)"), np.full((t.shape[0] + 22, 8, 3), 255, np.uint8),
                     _titled(sh, "shared world model")])
    rows = [top]
    if "local" in frame.panels:
        locs = []
        for rid, r in frame.robots.items():
            img = small.state(r["local"] if r["local"] is not None else np.zeros_like(frame.shared), own_only=True)
            small.robot(img, r["alias"], r["pose"], sensor, hl=frame.highlight == rid)
            locs += [_titled(img, f"{r['alias']} local"), np.full((img.shape[0] + 22, 6, 3), 255, np.uint8)]
        rows.append(np.hstack(locs[:-1]))
    w = max(r.shape[1] for r in rows)
    rows = [_pad_w(r, w) for r in rows]
    head = _titled(np.full((2, w, 3), 255, np.uint8), frame.title)
    return np.vstack([head] + [np.vstack([r, np.full((6, w, 3), 255, np.uint8)]) for r in rows] + [_legend(w)])


def write_frames(frames, base: NavGrid, sensor, out_dir: Path, prefix: str) -> list[Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = []
    for i, f in enumerate(frames):
        p = out_dir / f"{prefix}_{i + 1:02d}.png"
        p.write_bytes(_encode_png(render_frame(f, base, sensor)))
        paths.append(p)
    return paths


def write_html(steps: list[dict], summary: dict, out: Path) -> Path:
    """steps: [{"title", "caption", "png": Path}] -> one self-contained page (images inlined)."""
    items = []
    for i, s in enumerate(steps):
        b64 = base64.b64encode(Path(s["png"]).read_bytes()).decode("ascii")
        items.append(f'<section class="step" data-i="{i}"><h2>{html.escape(s["title"])}</h2>'
                     f'<p>{html.escape(s["caption"])}</p><img alt="{html.escape(s["title"])}" '
                     f'src="data:image/png;base64,{b64}"></section>')
    page = f"""<!doctype html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Shared World Simulation</title>
<style>
:root{{--bg:#fafafa;--fg:#222;--muted:#666;--card:#fff;--line:#ddd}}
@media (prefers-color-scheme:dark){{:root{{--bg:#16181c;--fg:#e8e8e8;--muted:#aaa;--card:#202329;--line:#3a3d44}}}}
body{{margin:0;background:var(--bg);color:var(--fg);font:15px/1.5 system-ui,sans-serif}}
main{{max-width:1000px;margin:0 auto;padding:16px}}
.warn{{border-left:4px solid #d08a00;padding:8px 12px;background:var(--card)}}
nav{{display:flex;gap:6px;flex-wrap:wrap;margin:12px 0}}
button{{font:inherit;padding:6px 12px;border:1px solid var(--line);background:var(--card);color:var(--fg);border-radius:6px;cursor:pointer}}
button.on{{outline:2px solid #3a7bd5}}
.step{{display:none}} .step.on{{display:block}}
img{{max-width:100%;height:auto;border:1px solid var(--line);background:#fff}}
pre{{background:var(--card);border:1px solid var(--line);padding:10px;overflow:auto;font-size:12px}}
</style></head><body><main>
<h1>Multi-robot Shared World Model — simulation</h1>
<p class="warn">PC 시뮬레이션 결과다. 모든 Pose 는 <code>source: simulated</code>, 실제 MechDog·SLAM·카메라는 사용하지 않았다.
경로는 격자 A* 계획이며 실제 주행(경로 추종) 결과가 아니다.</p>
<nav>{''.join(f'<button data-i="{i}">{i + 1}. {html.escape(s["title"])}</button>' for i, s in enumerate(steps))}</nav>
{''.join(items)}
<h2>Summary</h2><pre>{html.escape(json.dumps(summary, indent=2, ensure_ascii=False))}</pre>
</main><script>
const b=[...document.querySelectorAll('nav button')],s=[...document.querySelectorAll('.step')];
function show(i){{b.forEach((x,k)=>x.classList.toggle('on',k==i));s.forEach((x,k)=>x.classList.toggle('on',k==i));}}
b.forEach(x=>x.onclick=()=>show(+x.dataset.i));show(0);
</script></body></html>"""
    out.write_text(page, encoding="utf-8")
    return out

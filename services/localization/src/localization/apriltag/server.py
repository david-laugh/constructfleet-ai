"""Standalone Part B debug view (no change to the Part A dashboard). Bound to 127.0.0.1.

    GET  /                 viewer/index.html
    GET  /api/state        layout (site + markers + validation) and every robot's pipeline snapshot
    POST /api/marker       upsert one marker (layout editor mode only; header X-Dogistics-Edit: 1)
    POST /api/marker/delete

The custom header blocks cross-site form posts (a page from another origin cannot send it without a CORS preflight,
which this server never answers).
"""
from __future__ import annotations

import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

VIEW = Path(__file__).resolve().parent / "viewer" / "index.html"


class ViewState:
    def __init__(self, layout, editable: bool = False, title: str = "AprilTag localization"):
        self.layout = layout
        self.editable = editable
        self.title = title
        self.pipelines: dict = {}       # robot_id -> LivePipeline
        self.extra: dict = {}           # e.g. reestimation result paths, mode notes
        self.trails: dict = {}
        self.lock = threading.Lock()

    def state(self) -> dict:
        lay = self.layout
        robots = {}
        for rid, p in self.pipelines.items():
            snap = p.snapshot()
            pose = snap["pose"]
            tr = self.trails.setdefault(rid, [])
            if pose.get("base") and (not tr or abs(tr[-1][0] - pose["base"][0]) + abs(tr[-1][1] - pose["base"][1]) > 0.005):
                tr.append(pose["base"][:2])
                del tr[:-400]
            snap["trail"] = tr
            robots[rid] = snap
        return {"title": self.title, "editable": self.editable, "layout": lay.to_dict(),
                "issues": lay.validate(), "usable": sorted(lay.usable_markers()), "robots": robots,
                "extra": self.extra}


def serve(vs: ViewState, port: int = 8098) -> ThreadingHTTPServer:
    class H(BaseHTTPRequestHandler):
        def _send(self, code: int, body: bytes, ctype: str = "application/json"):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                return self._send(200, VIEW.read_bytes(), "text/html; charset=utf-8")
            if self.path.startswith("/api/state"):
                with vs.lock:
                    return self._send(200, json.dumps(vs.state(), default=str).encode())
            self._send(404, b"{}")

        def do_POST(self):
            if not vs.editable or self.headers.get("X-Dogistics-Edit") != "1":
                return self._send(403, json.dumps({"error": "editing disabled"}).encode())
            try:
                d = json.loads(self.rfile.read(int(self.headers.get("Content-Length") or 0)) or b"{}")
                with vs.lock:
                    if self.path == "/api/marker":
                        m = vs.layout.upsert(d)
                        vs.layout.save()
                        out = {"ok": True, "marker": m.to_dict()}
                    elif self.path == "/api/marker/delete":
                        ok = vs.layout.remove(int(d["id"]))
                        vs.layout.save()
                        out = {"ok": ok}
                    else:
                        return self._send(404, b"{}")
                self._send(200, json.dumps(out).encode())
            except (ValueError, KeyError, TypeError) as e:
                self._send(400, json.dumps({"ok": False, "error": str(e)}).encode())

        def log_message(self, *a):
            pass

    srv = ThreadingHTTPServer(("127.0.0.1", port), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


__all__ = ["ViewState", "serve"]

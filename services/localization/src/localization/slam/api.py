"""HTTP API + browser viewer for the SLAM PoC, mounted into the existing localization server.

  GET  /slam/                     viewer (static, no external libraries: works on the MechDog AP without internet)
  GET  /api/slam/sources          public datasets, MechDog recordings, live
  GET  /api/slam/engine           engine reachability
  POST /api/slam/start            {"source": ..., "speed": 1.0, "max_frames": null, "hfov_deg": null}
  POST /api/slam/stop
  GET  /api/slam/status           run status (small, poll ~4 Hz)
  GET  /api/slam/map              keyframes, landmarks, trajectory (poll ~1 Hz, `since` = map_version)
  GET  /api/slam/frame.jpg        engine-annotated frame (stella_vslam frame_publisher)
  GET  /api/slam/runs             saved runs;  GET /api/slam/runs/{run_id} -> run.json + final map
  GET  /api/slam/summary          adapter view for the existing dashboard (see adapter.py)
"""

from __future__ import annotations

import os
import socket
import threading
from pathlib import Path

from fastapi import APIRouter, HTTPException
from fastapi.responses import FileResponse, JSONResponse, Response
from pydantic import BaseModel

from localization.common import read_json
from localization.slam import adapter, frames
from localization.slam.client import parse_address
from localization.slam.session import RunOptions, SlamRun

VIEWER_DIR = Path(__file__).resolve().parent / "viewer"
DEFAULT_ENGINE = "127.0.0.1:7100"


def engine_address() -> str:
    return os.environ.get("LOC_SLAM_ENGINE") or DEFAULT_ENGINE


def probe_engine(address: str, timeout: float = 1.0) -> dict:
    try:
        with socket.create_connection(parse_address(address), timeout=timeout):
            pass
        return {"address": address, "reachable": True}
    except OSError as exc:
        return {"address": address, "reachable": False, "error": str(exc)}


class SlamManager:
    """At most one active run (the engine serves one session at a time)."""

    def __init__(self, settings):
        self.settings = settings
        self.current: SlamRun | None = None
        self._lock = threading.Lock()

    def start(self, opts: RunOptions) -> SlamRun:
        with self._lock:
            if self.current and self.current.active:
                raise RuntimeError(f"run {self.current.run_id} is still {self.current.status}")
            run = SlamRun(self.settings, engine_address(), opts)
            self.current = run
            run.start()
            return run

    def stop(self) -> None:
        if self.current:
            self.current.stop()

    def runs_dir(self) -> Path:
        return Path(self.settings.outputs_dir) / "slam"

    def list_runs(self) -> list[dict]:
        out = []
        d = self.runs_dir()
        if d.is_dir():
            for r in sorted(d.iterdir(), reverse=True):
                f = r / "run.json"
                if f.is_file():
                    try:
                        j = read_json(f)
                    except Exception:
                        continue
                    out.append({"run_id": r.name, "status": j.get("status"), "source": (j.get("source") or {}).get("spec"),
                                "outcome": j.get("outcome"), "final_map": j.get("final_map"),
                                "frames_sent": j.get("frames_sent")})
        return out


class StartReq(BaseModel):
    source: str
    speed: float = 1.0
    max_frames: int | None = None
    hfov_deg: float | None = None
    loop_detector: bool = True
    map_in: str | None = None        # 11-30: prior map in data/slam_maps (relocalisation)
    localize_only: bool = False      # with map_in: do not extend the map (demo mode)
    map_out: str | None = None       # save the final map to data/slam_maps/<name> when the run ends (stop)


def make_router(settings) -> tuple[APIRouter, SlamManager]:
    mgr = SlamManager(settings)
    r = APIRouter()

    @r.get("/slam/")
    def viewer():
        return FileResponse(VIEWER_DIR / "index.html")

    @r.get("/slam/viewer.js")
    def viewer_js():
        return FileResponse(VIEWER_DIR / "viewer.js", media_type="application/javascript")

    @r.get("/slam/spatial.js")
    def spatial_js():
        return FileResponse(VIEWER_DIR / "spatial.js", media_type="application/javascript")

    @r.get("/slam/explore.js")
    def explore_js():
        return FileResponse(VIEWER_DIR / "explore.js", media_type="application/javascript")

    @r.get("/api/slam/sources")
    def sources():
        return frames.list_sources(Path(settings.data_dir))

    @r.get("/api/slam/maps")
    def maps():
        """Saved prior maps (data/slam_maps/*.msg) with their build metadata when present."""
        import json as _json
        d = Path(settings.data_dir) / "slam_maps"
        out = []
        for f in sorted(d.glob("*.msg")) if d.is_dir() else []:
            meta = d / (f.name + ".json")
            m = _json.loads(meta.read_text(encoding="utf-8")) if meta.is_file() else {}
            out.append({"name": f.name, "size": f.stat().st_size, "valid": m.get("valid"),
                        "keyframes": (m.get("final_map") or {}).get("keyframes"),
                        "landmarks": (m.get("final_map") or {}).get("landmarks"), "source": m.get("source")})
        return out

    @r.get("/api/slam/engine")
    def engine():
        return probe_engine(engine_address())

    @r.post("/api/slam/start")
    def start(req: StartReq):
        try:
            if req.localize_only and not req.map_in:
                raise RuntimeError("localize_only needs map_in (a prior map)")
            run = mgr.start(RunOptions(source=req.source, speed=req.speed, max_frames=req.max_frames,
                                       hfov_deg=req.hfov_deg, loop_detector=req.loop_detector,
                                       map_in=req.map_in or None, mapping=not req.localize_only,
                                       map_out=req.map_out or None))
        except RuntimeError as exc:
            raise HTTPException(409, str(exc))
        return {"run_id": run.run_id}

    @r.post("/api/slam/stop")
    def stop():
        mgr.stop()
        return {"ok": True}

    @r.get("/api/slam/status")
    def status():
        if not mgr.current:
            return {"status": "idle", "engine": "stella_vslam"}
        return JSONResponse(mgr.current.status_dict())

    @r.get("/api/slam/map")
    def map_(since: int = -1):
        if not mgr.current:
            return {"map_version": 0, "snapshot": None, "trajectory": []}
        if since >= 0 and since == mgr.current.map_version:
            return {"map_version": since, "unchanged": True}
        return JSONResponse(mgr.current.map_dict())

    @r.get("/api/slam/frame.jpg")
    def frame():
        data = mgr.current.annotated_jpeg if mgr.current else None
        if not data:
            raise HTTPException(404, "no engine frame yet")
        return Response(data, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @r.get("/api/slam/runs")
    def runs():
        return mgr.list_runs()

    @r.get("/api/slam/runs/{run_id}")
    def run_detail(run_id: str):
        d = (mgr.runs_dir() / run_id).resolve()
        if d.parent != mgr.runs_dir().resolve() or not (d / "run.json").is_file():
            raise HTTPException(404, "unknown run")
        m = d / "map_final.json"
        if not m.is_file():
            m = d / "map_last.json"
        events = []
        ev = d / "events.jsonl"
        if ev.is_file():
            import json

            with ev.open(encoding="utf-8") as fh:
                events = [e for e in (json.loads(x) for x in fh if x.strip()) if e.get("kind") != "state_change"]
        return {"run": read_json(d / "run.json"), "map": read_json(m) if m.is_file() else None, "events": events[-50:]}

    @r.get("/api/slam/summary")
    def summary():
        return adapter.dashboard_summary(mgr.current.status_dict() if mgr.current else None,
                                         probe_engine(engine_address(), timeout=0.3))

    return r, mgr

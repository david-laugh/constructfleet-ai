"""FastAPI app: dashboard (static) + REST API + annotated MJPEG stream."""

from __future__ import annotations

import time
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse, JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from localization.config import Settings
from localization.engine import Engine
from localization.scan.robot_control import RobotControlUnavailable
from localization.scan.state import ScanError
from localization.slam.api import make_router as make_slam_router
from localization.explore.api import make_explore_router
from localization.spatial.api import make_spatial_router

DASHBOARD_DIR = Path(__file__).parent / "dashboard"


class LiveReq(BaseModel):
    url: str | None = None
    backend: str | None = None


class ReplayReq(BaseModel):
    name: str
    speed: float = 1.0
    loop: bool = False
    auto_scan: bool = False


class RecordReq(BaseModel):
    prefix: str | None = None


class ScanStartReq(BaseModel):
    robot: bool = False
    params: dict | None = None


class RotateReq(BaseModel):
    yaw_change_deg: float


class GroundTruthReq(BaseModel):
    distance_m: float | None


def _guard(fn):
    try:
        return fn()
    except (ScanError, RuntimeError, ValueError) as exc:
        raise HTTPException(status_code=409, detail=str(exc))
    except (FileNotFoundError, KeyError) as exc:
        raise HTTPException(status_code=404, detail=str(exc))


def create_app(settings: Settings | None = None, engine: Engine | None = None) -> FastAPI:
    settings = settings or Settings.from_env()
    eng = engine or Engine(settings)

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        a = settings.autostart or "none"
        try:
            if a == "live":
                eng.start_live()
            elif a.startswith("replay:"):
                eng.start_replay(a.split(":", 1)[1], loop=True)
        except Exception as exc:  # do not crash the service; show it on the dashboard
            eng.last_error = f"autostart '{a}' failed: {exc}"
        yield
        slam_mgr.stop()
        eng.shutdown()

    app = FastAPI(title="Dogistics localization", version="0.1.0", lifespan=lifespan)
    app.state.engine = eng

    # Visual SLAM PoC (stella_vslam engine bridge + viewer at /slam/). Separate from the rotation-only pipeline.
    slam_router, slam_mgr = make_slam_router(settings)
    app.state.slam = slam_mgr
    app.include_router(slam_router)
    app.include_router(make_spatial_router(settings, slam_mgr))
    app.include_router(make_explore_router())

    @app.get("/healthz")
    def healthz():
        return {"status": "ok"}

    @app.get("/")
    def index():
        return FileResponse(DASHBOARD_DIR / "index.html")

    app.mount("/static", StaticFiles(directory=DASHBOARD_DIR), name="static")

    # ---------------------------------------------------------------- state
    @app.get("/api/state")
    def state():
        return JSONResponse(eng.snapshot())

    @app.get("/api/history")
    def history(since: int = 0, limit: int = 600):
        return eng.history_since(since, limit)

    @app.get("/api/frame.jpg")
    def frame_jpg():
        _, data = eng.annotated_jpeg()
        if data is None:
            raise HTTPException(404, "no frame yet")
        return Response(data, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.get("/stream/annotated.mjpg")
    def annotated_stream():
        boundary = "dogisticsframe"

        def gen():
            last = -1
            idle_until = time.monotonic() + 3600
            while time.monotonic() < idle_until:
                seq, data = eng.annotated_jpeg()
                if data is not None and seq != last:
                    last = seq
                    yield (f"--{boundary}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(data)}\r\n\r\n"
                           ).encode() + data + b"\r\n"
                else:
                    time.sleep(0.03)

        return StreamingResponse(gen(), media_type=f"multipart/x-mixed-replace; boundary={boundary}")

    @app.get("/api/panorama.jpg")
    def panorama():
        data = eng.panorama_jpeg()
        if data is None:
            raise HTTPException(404, "no panorama yet")
        return Response(data, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    # --------------------------------------------------------------- source
    @app.post("/api/source/live")
    def source_live(req: LiveReq):
        return _guard(lambda: eng.start_live(req.url, req.backend))

    @app.post("/api/source/replay")
    def source_replay(req: ReplayReq):
        return _guard(lambda: eng.start_replay(req.name, req.speed, req.loop, req.auto_scan))

    @app.post("/api/source/stop")
    def source_stop():
        eng.stop_source()
        return {"ok": True}

    @app.post("/api/source/pause")
    def source_pause():
        eng.pause_source()
        return {"ok": True}

    @app.post("/api/source/resume")
    def source_resume():
        eng.resume_source()
        return {"ok": True}

    @app.get("/api/recordings")
    def recordings():
        return eng.recordings()

    @app.post("/api/record/start")
    def record_start(req: RecordReq):
        return _guard(lambda: eng.start_recording(req.prefix))

    @app.post("/api/record/stop")
    def record_stop():
        return eng.stop_recording() or {}

    # ----------------------------------------------------------------- scan
    @app.post("/api/scan/start")
    def scan_start(req: ScanStartReq | None = None):
        robot_params = (req.params or {}) if (req and req.robot) else None
        return _guard(lambda: eng.scan_start(robot_params))

    @app.post("/api/scan/pause")
    def scan_pause():
        _guard(eng.scan_pause)
        return {"ok": True}

    @app.post("/api/scan/resume")
    def scan_resume():
        _guard(eng.scan_resume)
        return {"ok": True}

    @app.post("/api/scan/abort")
    def scan_abort():
        _guard(eng.scan_abort)
        return {"ok": True}

    @app.post("/api/scan/save")
    def scan_save():
        return _guard(eng.save_scan)

    @app.get("/api/scans")
    def scans():
        return eng.list_scans()

    @app.post("/api/scans/{scan_id}/load")
    def scan_load(scan_id: str):
        return _guard(lambda: eng.load_scan(scan_id))

    @app.post("/api/scans/unload")
    def scan_unload():
        eng.unload_scan()
        return {"ok": True}

    @app.post("/api/landmarks/{marker_id}/ground_truth")
    def landmark_gt(marker_id: int, req: GroundTruthReq):
        _guard(lambda: eng.set_ground_truth(marker_id, req.distance_m))
        return {"ok": True}

    # ---------------------------------------------------------------- robot
    from localization.robot.mqtt_monitor import TelemetryMonitor

    mqtt_monitor = TelemetryMonitor()

    @app.get("/api/robot/mqtt")
    def robot_mqtt():
        """Read-only MQTT telemetry / status of the robot (the dashboard never publishes)."""
        return mqtt_monitor.snapshot()

    @app.get("/api/robot/capabilities")
    def robot_caps():
        return eng.controller.capabilities()

    @app.post("/api/robot/probe")
    def robot_probe():
        return eng.robot_probe()

    @app.post("/api/robot/fetch_log")
    def robot_fetch_log():
        return eng.fetch_range_log()

    @app.post("/api/range/true_rotation")
    def range_true_rotation(req: dict):
        try:
            return eng.set_true_rotation(float(req.get("total_deg")))
        except (TypeError, ValueError) as exc:
            raise HTTPException(400, str(exc))
        except ScanError as exc:
            raise HTTPException(409, str(exc))

    @app.post("/api/robot/stop")
    def robot_stop():
        ok = eng.robot_stop()
        if ok is False:
            raise HTTPException(409, "정지 명령 전달 실패 (USB 분리됨?) — 로봇 전원 스위치로 정지")
        return {"ok": True}

    @app.post("/api/robot/rotate")
    def robot_rotate(req: RotateReq):
        try:
            eng.robot_rotate(req.yaw_change_deg * 3.141592653589793 / 180.0)
        except RobotControlUnavailable as exc:
            raise HTTPException(status_code=409, detail=str(exc))
        return {"ok": True}

    return app

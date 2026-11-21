"""Part B A* navigation test dashboard: FastAPI server (default http://127.0.0.1:8096/). SIMULATION ONLY.

No MQTT client, no robot network, no secrets: the only "bus" is the in-memory one inside MultiRobotNavEnv. The team
dashboard (services/dashboard, port 8095) is not touched; its map drawing code is a read-only copy in static/.

HTTP API (JSON):
    GET  /api/info                 maps, scenarios, defaults
    GET  /api/maps/{ref}           blueprint + drawing document
    POST /api/session              new session from a setup (map, robots, options); not started
    POST /api/scenario/{id}        new session from a preset scenario
    POST /api/plan|start|pause|step|reset|stop
    POST /api/event                operator event now (obstacle / localization lost / goal / map update)
    POST /api/speed                {"speed": simulated seconds per wall second}
    GET  /api/state                snapshot (poses, paths, layers, robot status, events, result when finished)
"""

from __future__ import annotations

import copy
import json
import threading
import time
from pathlib import Path

from ..mission import SVC
from .adapter import blueprint_to_view_doc, load_dashboard_maps
from .scenarios import maps as sim_maps
from .scenarios import scenarios
from .session import LABEL, SessionConfig, SimSession

STATIC = Path(__file__).resolve().parent / "static"
DASHBOARD_MAPS = SVC.parent / "dashboard" / "data" / "maps"  # read-only (Part A storage, git-ignored)
ALLOWED_ROBOTS = ("mechdog-01", "mechdog-02")


def available_maps() -> dict[str, dict]:
    out = {}
    for p in sorted((SVC / "config" / "blueprints").glob("*.json")):
        try:
            bp = json.loads(p.read_text(encoding="utf-8"))
            out[f"config:{p.stem}"] = {"label": f"{bp['map_id']} v{bp['map_version']} (config/blueprints/{p.name})",
                                       "blueprint": bp}
        except (OSError, ValueError, KeyError):
            continue
    known = {v["blueprint"]["map_id"] for v in out.values()}
    for k, bp in sim_maps().items():
        if bp["map_id"] not in known:
            out[f"sim:{k}"] = {"label": f"{k} v{bp['map_version']} (Part B test map)", "blueprint": bp}
    for m in load_dashboard_maps(DASHBOARD_MAPS):
        out[m["ref"]] = {"label": m["label"], "blueprint": m.get("blueprint"), "error": m.get("error")}
    return out


class Runner:
    """Owns the current session; a background thread advances it while `running` (speed x real time)."""

    def __init__(self, out_dir: Path, robots: int = 1):
        self.lock = threading.RLock()
        self.out_dir = Path(out_dir)
        self.default_robots = robots
        self.session: SimSession | None = None
        self.cfg: SessionConfig | None = None
        self.scenario_id: str | None = None
        self.speed = 8.0
        self.running = False
        self.saved: str | None = None
        self.error: str | None = None
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._loop, name="dashsim-runner", daemon=True)
        self._t.start()

    # ---------------------------------------------------------------- session lifecycle
    def new(self, cfg: SessionConfig, scenario_id: str | None = None) -> SimSession:
        with self.lock:
            self.running = False
            self.cfg = copy.deepcopy(cfg)
            self.scenario_id = scenario_id
            self.session = SimSession(copy.deepcopy(cfg))
            self.saved = None
            self.error = None
            return self.session

    def reset(self) -> SimSession:
        if self.cfg is None:
            raise ValueError("no session")
        return self.new(self.cfg, self.scenario_id)

    def _finish(self):
        self.running = False
        if self.session is not None and self.saved is None:
            try:
                self.saved = str(self.session.save(self.out_dir))
            except OSError as e:
                self.error = f"saving failed: {e}"

    def _loop(self):
        acc, last = 0.0, time.perf_counter()
        while not self._stop.is_set():
            time.sleep(0.04)
            now = time.perf_counter()
            dt, last = now - last, now
            with self.lock:
                s = self.session
                if s is None or not self.running:
                    acc = 0.0
                    continue
                if s.finished:
                    self._finish()
                    continue
                acc += dt * self.speed / s.env.cfg.dt_s
                n, acc = int(acc), acc - int(acc)
                for _ in range(min(n, 200)):
                    try:
                        s.step()
                    except Exception as e:  # keep the server alive; show the error on the page
                        self.error = f"{type(e).__name__}: {e}"
                        self.running = False
                        break
                    if s.finished:
                        self._finish()
                        break

    def close(self):
        self._stop.set()

    def state(self) -> dict:
        with self.lock:
            if self.session is None:
                return {"label": LABEL, "session": None}
            st = self.session.snapshot()
            bp = self.session.env.mission.blueprint if self.session.active else self.session.cfg.blueprint
            st.update(runner={"running": self.running, "speed": self.speed, "saved_to": self.saved,
                              "error": self.error, "scenario_id": self.scenario_id},
                      view_doc=blueprint_to_view_doc(bp), blueprint=bp,
                      setup=self.cfg.to_dict() if self.cfg else None)
            st["setup"].pop("blueprint", None)
            return st


def _session_config(body: dict, maps: dict) -> SessionConfig:
    if body.get("blueprint") is not None:
        bp = body["blueprint"]
    else:
        ref = body.get("map_ref") or "config:site-demo.v1"
        if ref not in maps or not maps[ref].get("blueprint"):
            raise ValueError(f"unknown map {ref!r}")
        bp = copy.deepcopy(maps[ref]["blueprint"])
    robots = body.get("robots") or []
    for r in robots:
        if r.get("robot_id") not in ALLOWED_ROBOTS:
            raise ValueError(f"robot_id must be one of {ALLOWED_ROBOTS}")
    keys = ("seed", "hidden", "events", "max_time_s", "comm_delay_ticks", "motion_noise", "loc_noise_std_m",
            "loc_noise_yaw_deg", "pose_delay_ticks", "max_pose_age_s", "corner_recovery", "stall_s", "request",
            "name", "description", "safety_profile", "truth_model")
    kw = {k: body[k] for k in keys if k in body and body[k] is not None}
    kw.setdefault("name", "dashboard")
    return SessionConfig(blueprint=bp, robots=robots, **kw)


def create_app(out_dir: str | Path, robots: int = 1, autostart_scenario: str | None = None):
    from fastapi import Body, FastAPI, HTTPException
    from fastapi.responses import FileResponse
    from fastapi.staticfiles import StaticFiles

    runner = Runner(Path(out_dir), robots)
    app = FastAPI(title="Dogistics Part B A* navigation test dashboard (SIMULATION)", version="0.1.0")
    app.state.runner = runner
    app.mount("/static", StaticFiles(directory=STATIC), name="static")
    sc = scenarios()
    first = autostart_scenario or ("S1_open" if robots == 1 else "A_independent")
    runner.new(sc[first]["build"](), first)

    def need():
        if runner.session is None:
            raise HTTPException(409, "no session")
        return runner.session

    def guard(fn):
        try:
            with runner.lock:
                return fn()
        except (ValueError, KeyError) as e:
            raise HTTPException(400, str(e)) from e

    @app.get("/")
    def index():
        return FileResponse(STATIC / "index.html", headers={"Cache-Control": "no-store"})

    @app.get("/api/info")
    def info():
        maps = available_maps()
        return {"label": LABEL, "navigation_mode": "astar (fixed)", "robots_default": runner.default_robots,
                "allowed_robots": list(ALLOWED_ROBOTS),
                "maps": [{"ref": k, "label": v["label"], "error": v.get("error")} for k, v in maps.items()],
                "scenarios": [{"id": k, "title": v["title"], "robots": v["robots"], "description": v["description"]}
                              for k, v in sc.items()],
                "out_dir": str(runner.out_dir), "dashboard_maps_dir": str(DASHBOARD_MAPS)}

    @app.get("/api/maps/{ref}")
    def map_get(ref: str):
        m = available_maps().get(ref)
        if m is None or not m.get("blueprint"):
            raise HTTPException(404, f"map {ref!r} not found or not convertible")
        return {"blueprint": m["blueprint"], "view_doc": blueprint_to_view_doc(m["blueprint"])}

    @app.post("/api/session")
    def session_new(body: dict = Body(...)):
        guard(lambda: runner.new(_session_config(body, available_maps()), None))
        return runner.state()

    @app.post("/api/scenario/{sid}")
    def scenario(sid: str):
        if sid not in sc:
            raise HTTPException(404, f"unknown scenario {sid!r}")
        guard(lambda: runner.new(sc[sid]["build"](), sid))
        return runner.state()

    @app.post("/api/plan")
    def plan():
        guard(lambda: need().plan())
        return runner.state()

    @app.post("/api/start")
    def start():
        def go():
            s = need()
            if s.finished:
                raise ValueError("session finished: Reset first")
            if not s.planned:
                s.plan()
            s.run_state = "running"
            runner.running = True
        guard(go)
        return runner.state()

    @app.post("/api/pause")
    def pause():
        def go():
            runner.running = False
            s = need()
            if not s.finished:
                s.run_state = "paused"
        guard(go)
        return runner.state()

    @app.post("/api/step")
    def step(body: dict = Body(default={})):
        def go():
            runner.running = False
            s = need()
            for _ in range(max(1, min(int(body.get("n", 1)), 200))):
                s.step()
                if s.run_state == "running":
                    s.run_state = "paused"
                if s.finished:
                    runner._finish()
                    break
        guard(go)
        return runner.state()

    @app.post("/api/reset")
    def reset():
        guard(runner.reset)
        return runner.state()

    @app.post("/api/stop")
    def stop():
        def go():
            need().stop()
            runner._finish()
        guard(go)
        return runner.state()

    @app.post("/api/event")
    def event(body: dict = Body(...)):
        def go():
            s = need()
            if s.finished:
                raise ValueError("session finished")
            if body.get("kind") == "map_update" and s.env.tick == 0 and s.run_state == "ready":
                raise ValueError("before the start, edit the setup instead (a new session)")
            return s.apply_event(body)
        guard(go)
        return runner.state()

    @app.post("/api/speed")
    def speed(body: dict = Body(...)):
        runner.speed = max(0.25, min(float(body.get("speed", 8.0)), 64.0))
        return runner.state()

    @app.get("/api/state")
    def state():
        return runner.state()

    return app


def serve(host: str = "127.0.0.1", port: int = 8096, robots: int = 1, out_dir: str | Path | None = None,
          scenario: str | None = None) -> None:
    import uvicorn

    out = Path(out_dir) if out_dir else SVC / "data" / "outputs" / "nav" / "astar_dashboard_sim"
    app = create_app(out, robots, scenario)
    print(f"Part B A* navigation test dashboard (SIMULATION) -> http://{host}:{port}/   results: {out}", flush=True)
    uvicorn.run(app, host=host, port=port, log_level="warning")

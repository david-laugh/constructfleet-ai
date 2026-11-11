"""HTTP API for the exploration dashboard (/slam/ page, "Autonomous Exploration" cards).

Only the SIMULATION mode exists. A real-robot mode is refused on purpose: no team interface provides move + turn +
ultrasonic + link-loss stop together yet, the SLAM pose has no metric scale, and the user has not armed real motion.
See services/localization/README.md §19 for the contract a real adapter must satisfy.

    GET  /api/explore/worlds
    GET  /api/explore/status            snapshot without the grid
    GET  /api/explore/map               snapshot with grid + truth walls (simulation only)
    POST /api/explore/session           {"mode": "sim", "world": "...", "seed": 0, "tick_s": 0.15}
    POST /api/explore/{arm|start|pause|stop|estop}
"""

from __future__ import annotations

import threading
import time

import numpy as np
from fastapi import APIRouter, HTTPException

from .config import ExploreConfig
from .controller import TERMINAL, ExplorationController
from .frontier import traversable
from .sim import SimParams, SimPoseParams, SimPoseSource, SimRobotAdapter, worlds

REAL_MODE_REFUSAL = ("real robot mode is not available: (1) the robot link now exists (MQTT dgmqtt/dgbridge: move + "
                     "turn + ultrasonic + robot-side link-loss stop; localization.robot.mqtt_link implements this "
                     "controller's robot interface), but (2) the SLAM pose is not metric (no ArUco / measured-distance "
                     "scale) and metre-based forward() stays refused (no forward calibration), and (3) whole-room "
                     "autonomous motion is not approved (collisions remain in simulation)")


class ExplorationManager:
    def __init__(self):
        self.lock = threading.Lock()
        self.ctrl: ExplorationController | None = None
        self.world_name = None
        self.world = None
        self.seed = 0
        self.tick_s = 0.15
        self.thread = None
        self.stop_flag = threading.Event()

    def new_session(self, world: str, seed: int, tick_s: float):
        ws = worlds()
        if world not in ws:
            raise HTTPException(400, f"unknown world {world}")
        self.shutdown()
        cfg = ExploreConfig(allow_lost_recovery_turn=True)
        w = ws[world]
        robot = SimRobotAdapter(w, cfg, SimParams(seed=seed))
        pose = SimPoseSource(robot, SimPoseParams(seed=seed))
        with self.lock:
            self.ctrl = ExplorationController(robot, pose, cfg)
            self.ctrl.arm.allow_init_steps = True
            self.world_name, self.world, self.seed, self.tick_s = world, w, seed, max(0.0, min(2.0, tick_s))
        self.stop_flag.clear()
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        while not self.stop_flag.is_set():
            with self.lock:
                c = self.ctrl
                if c is None or c.state in TERMINAL:
                    pass
                elif c.arm.started and not c.arm.paused:
                    c.tick()
            time.sleep(self.tick_s if self.tick_s > 0 else 0.001)

    def shutdown(self):
        self.stop_flag.set()
        if self.thread:
            self.thread.join(2)
        self.thread = None

    def snapshot(self, with_grid: bool) -> dict:
        with self.lock:
            c = self.ctrl
            if c is None:
                return {"session": None, "modes": {"sim": True, "real": False}, "real_refusal": REAL_MODE_REFUSAL}
            d = c.snapshot(with_grid=with_grid)
            est = c.pose_src
            robot = c.robot
            d["session"] = {"mode": "sim", "world": self.world_name, "seed": self.seed, "tick_s": self.tick_s,
                            "note": self.world.get("note"), "simulated_time_s": round(robot.t, 1)}
            d["modes"] = {"sim": True, "real": False}
            d["real_refusal"] = REAL_MODE_REFUSAL
            d["pose_source"] = {"state": est.state, "events": est.events[-10:], "scale_status": est.p.scale_status,
                                "kind": "SIMULATED visual SLAM (metric because the simulation is metric)"}
            d["truth"] = {"pose": robot.true, "collisions": robot.collisions, "safety_stops": robot.safety_stops,
                          "travel_m": round(robot.travel_m, 3)}
            g = c.map.classes()
            known = int((g > 0).sum())
            d["progress"] = {"known_cells": known, "free_cells": int((g == 1).sum()), "occupied_cells": int((g == 2).sum()),
                             "known_area_m2": round(known * c.cfg.resolution_m ** 2, 3),
                             "frontiers": len(d["frontiers"]),
                             "candidates": sum(1 for f in d["frontiers"] if f["status"] in ("candidate", "selected"))}
            if with_grid:
                d["truth"]["walls"] = self.world["walls"]
                d["turn_ok"] = traversable(g, c.cfg.inflation_m / c.cfg.resolution_m).astype(np.uint8).ravel().tolist()
            d["config"] = {"inflation_m": c.cfg.inflation_m, "pass_inflation_m": c.cfg.pass_inflation_m,
                           "max_step_m": c.cfg.safety.max_step_m, "safety_margin_m": c.cfg.safety.safety_margin_m}
            return d

    def control(self, action: str) -> dict:
        with self.lock:
            c = self.ctrl
            if c is None:
                raise HTTPException(400, "no session")
            if action == "arm":
                c.do_arm()
            elif action == "start":
                if not c.do_start():
                    raise HTTPException(409, "start refused: " + (c.events[-1].get("reason") or "?"))
            elif action == "pause":
                c.do_pause()
            elif action == "stop":
                c.do_stop()
            elif action == "estop":
                c.do_estop()
            else:
                raise HTTPException(404, action)
            return {"state": c.state, "arming": c.arm.to_dict()}


def make_explore_router() -> APIRouter:
    r = APIRouter(prefix="/api/explore")
    mgr = ExplorationManager()

    @r.get("/worlds")
    def _worlds():
        return {k: {"note": v.get("note"), "start": v["start"]} for k, v in worlds().items()}

    @r.get("/status")
    def _status():
        return mgr.snapshot(with_grid=False)

    @r.get("/map")
    def _map():
        return mgr.snapshot(with_grid=True)

    @r.post("/session")
    def _session(body: dict):
        mode = body.get("mode", "sim")
        if mode != "sim":
            raise HTTPException(403, REAL_MODE_REFUSAL)
        mgr.new_session(body.get("world", "boxes_2x2"), int(body.get("seed", 0)), float(body.get("tick_s", 0.15)))
        return mgr.snapshot(with_grid=False)

    @r.post("/{action}")
    def _control(action: str):
        return mgr.control(action)

    r.manager = mgr  # for tests
    return r

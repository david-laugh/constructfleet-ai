"""Live hopper mission (Coordinator P7) on the real fleet: shared world model -> roles -> hybrid navigation of the
worker (staging) and the spotter (observation stand) -> hand-over to the EXISTING hopper controller
(robot/hopper_run.py with its spotter, robot/hopper_local.py gates) -> result -> hand-back. Everything is recorded
(nav/run_recorder.py) and published for the dashboard.

Modes (what reaches the motors):
    observe            nothing moves: preflight, destinations, next hybrid decision per robot (LivePolicy preview)
    dry_run            nothing moves: the same mission in the simulator (nav/mission_exec MissionRunner, mock steps)
    single_nav  (T1)   ONE selected robot drives to an operator goal (short, bounded travel), then STOP. Every other
                       robot's control lease is held by "locked" for the run: no motion command can reach it.
    dual_nav    (T2)   two robots, one operator goal each, hybrid navigation with the shared world model, then STOP.
    real_nav           worker + spotter drive to their destinations (hybrid), then STOP. No hopper step.
    hopper_pre_entry   real_nav + hopper_run --no-enter (aligns at the staging point, does not crouch / enter)
    hopper_full        real_nav + hopper_run (enter, stand, crouch, back out)
Real modes need: the process started with --confirm-motion, the robots listed in --execute, an explicit start
from the dashboard (operator confirm), and NO preflight blocker for that mode. Powering a robot on never starts a
mission. Destinations come from the hopper's WORLD pose + hopper geometry (coordinator hopper_site), never from
fixed map coordinates.

Completion states are separate and only set from evidence: navigation_arrived, alignment_ready, entry_completed,
posture_completed, actuation_verified, retreat_completed, mission_completed. No sensor reports hopper actuation in
this repository: actuation_verified needs an external confirmation (operator / camera evidence event), otherwise the
mission ends as 'actuation_unverified', never as completed.
"""

from __future__ import annotations

import importlib.util
import json
import math
import threading
import time
from pathlib import Path

SVC = Path(__file__).resolve().parents[3]
REPO = Path(__import__("os").environ.get("DG_REPO_ROOT") or (SVC.parents[1] if len(SVC.parents) > 1 else SVC))
# (container: DG_REPO_ROOT=/repo with services/coordinator mounted read-only)
T_MISSION_CONTROL = "dogistics/mission/control"
T_MISSION_STATE = "dogistics/mission/state"
T_PREFLIGHT = "dogistics/mission/preflight"
MODES = ("observe", "dry_run", "scan", "single_nav", "dual_nav", "real_nav", "hopper_pre_entry", "hopper_full")
REAL_MODES = ("scan", "single_nav", "dual_nav", "real_nav", "hopper_pre_entry", "hopper_full")
POSE_MODES = tuple(m for m in REAL_MODES if m != "scan")   # scan = in-place turns to GET a pose / map: no pose needed
GOAL_MODES = ("single_nav", "dual_nav")                 # operator goals, no hopper
HOPPER_MODES = ("real_nav", "hopper_pre_entry", "hopper_full")
MAX_TRAVEL_DEFAULT_M = {"single_nav": 0.40, "dual_nav": 0.80}
GOAL_TOL_M = 0.12                                       # MultiRobotNavEnv goal tolerance
STAGES = (("MISSION_STARTED", "P7-01"), ("WORLD_MODEL_READY", "P7-01"), ("ROLE_ASSIGNED", "P7-02"),
          ("NAVIGATING", "P7-03"), ("WORKER_ARRIVED", "P7-03"), ("SPOTTER_ARRIVED", "P7-03"), ("ROBOT_ARRIVED", "P7-03"),
          ("HOPPER_ALIGNMENT", "P7-04"), ("HOPPER_ENTRY", "P7-04"), ("HOPPER_ACTUATION", "P7-04"),
          ("HOPPER_RETREAT", "P7-04"), ("MISSION_COMPLETED", "P7-05"))
P7 = dict(STAGES)


def hopper_site(h: dict, field=None) -> dict:
    """The coordinator's own hopper_site (services/coordinator/sim/process_flow.py), loaded from its file."""
    import sys
    mod = sys.modules.get("dg_process_flow")
    if mod is None:
        p = REPO / "services" / "coordinator" / "sim" / "process_flow.py"
        spec = importlib.util.spec_from_file_location("dg_process_flow", p)
        mod = importlib.util.module_from_spec(spec)
        sys.modules["dg_process_flow"] = mod          # dataclasses in that file need their module registered
        spec.loader.exec_module(mod)
    return mod.hopper_site(h, field)


def hopper_from_annotations(path: Path | None = None) -> dict | None:
    """Hopper world pose from the shared-map annotations (hopper estimated from wall marker 0 + legs 8/9)."""
    p = path or SVC / "data" / "outputs" / "fleet_observe" / "annotations.json"
    if not p.is_file():
        return None
    a = json.loads(p.read_text(encoding="utf-8"))
    hs = a.get("hoppers") or []
    if not hs:
        return None
    h = hs[0]
    e = h["entrance"]
    return {"id": h.get("id", "hopper-01"), "x": e[0], "y": e[1], "heading_deg": h["heading_deg"],
            "source": h.get("source"), "legs": h.get("legs")}


def calibration_status(robots_yaml: Path | None = None) -> dict:
    import yaml
    p = robots_yaml or SVC / "config" / "apriltag" / "robots.yaml"
    d = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
    out = {}
    for rid, r in (d.get("robots") or d).items():
        if not isinstance(r, dict):
            continue
        cf = str(r.get("calibration_file") or "")
        st = (r.get("camera_mount") or {}).get("status") or {}
        own = rid.split("-")[-1] in cf
        out[rid] = {"calibration_file": cf or None, "own_calibration": bool(cf) and own,
                    "mount_status": st, "mount_measured": bool(st) and all(v == "measured" for v in st.values())}
    return out


class HopperMissionLive:
    def __init__(self, fleet, extras: dict, hopper: dict, field: tuple, worker: str, spotter: str,
                 executing: set, leases: dict, recorder_holder: dict, host: str, publish=None, layout=None,
                 confirm_motion: bool = False, blueprint: dict | None = None):
        self.fleet, self.extras, self.hopper, self.field = fleet, extras, hopper, field
        self.worker, self.spotter = worker, spotter
        self.executing, self.leases, self.rh = set(executing), leases, recorder_holder
        self.host, self.pub, self.layout = host, publish, layout
        self.confirm_motion = confirm_motion
        self.blueprint = blueprint
        self.state = {"stage": None, "mode": None, "running": False, "completion": {}}
        self.stop_evt = threading.Event()
        self.thread = None

    # ------------------------------------------------------------------ helpers
    @property
    def rec(self):
        return self.rh.get("rec")

    def _pub(self, topic, obj, retain=False):
        if self.pub:
            try:
                self.pub(topic, json.dumps(obj, default=str, ensure_ascii=False), 1, retain)
            except Exception:  # noqa: BLE001
                pass

    def site(self) -> dict:
        return hopper_site({"id": self.hopper["id"], "x": self.hopper["x"], "y": self.hopper["y"],
                            "heading_deg": self.hopper["heading_deg"]}, self.field)

    def _pose(self, rid):
        r = self.fleet.robots[rid]
        s = r.poses.inner.latest(rid)
        return None if s is None else {"x": round(s.x_m, 3), "y": round(s.y_m, 3), "yaw": round(s.yaw_rad, 3),
                                       "valid": bool(getattr(s, "valid", True)), "std": s.position_std_m,
                                       "source": s.source, "age_s": round(time.time() - s.stamp, 2)}

    # ------------------------------------------------------------------ preflight
    def robots_for(self, mode: str, params: dict | None = None) -> list:
        p = params or {}
        if mode == "single_nav":
            return [p["robot"]] if p.get("robot") else []
        if mode == "dual_nav":
            return sorted((p.get("goals") or {}).keys())
        if mode == "scan":
            return sorted(p.get("robots") or [])
        return [self.worker, self.spotter]

    def _goal_checks(self, mode, params, chk):
        """Operator goals (T1 / T2): inside the field, free on the shared map, short travel from a valid pose."""
        p = params or {}
        goals = {p.get("robot"): p.get("goal")} if mode == "single_nav" else (p.get("goals") or {})
        lim = float(p.get("max_travel_m") or MAX_TRAVEL_DEFAULT_M[mode])
        n_ok = len(goals) == (1 if mode == "single_nav" else 2)
        chk("robots_selected", bool(goals) and all(goals) and n_ok, f"{mode}: robots {sorted(k for k in goals if k)}",
            blocks=(mode,))
        W, H = self.field
        for rid, g in goals.items():
            if rid is None or rid not in self.fleet.robots:
                chk(f"goal_{rid}", False, f"unknown robot {rid}", blocks=(mode,))
                continue
            if not g or len(g) != 2:
                chk(f"goal_{rid}", False, "no goal (x, y)", blocks=(mode,))
                continue
            gx, gy = float(g[0]), float(g[1])
            inside = 0.15 <= gx <= W - 0.15 and 0.15 <= gy <= H - 0.15
            occ = None
            w = self.fleet.world
            if getattr(w, "base", None) is not None:
                c = w.base.world_to_cell(gx, gy)
                occ = None if c is None else int(w.state[c])
            pose = self._pose(rid)
            d = None if pose is None else math.hypot(gx - pose["x"], gy - pose["y"])
            chk(f"goal_{rid}", inside and occ not in (2, 3) and d is not None and GOAL_TOL_M + 0.05 <= d <= lim,
                f"goal ({gx:.2f}, {gy:.2f}) inside field: {inside}, shared-map cell state {occ} (2/3 = occupied / "
                f"conflict), distance from the current pose {None if d is None else round(d, 3)} m "
                f"(allowed {GOAL_TOL_M + 0.05:.2f}..{lim:.2f} m)", blocks=(mode,))
        return lim

    def preflight(self, mode: str, params: dict | None = None) -> dict:
        import requests
        checks = []
        robots = self.robots_for(mode, params)

        def chk(name, ok, why, blocks=()):
            checks.append({"check": name, "ok": bool(ok), "why": why, "blocks": list(blocks)})
        site = self.site()
        if mode in GOAL_MODES:
            self._goal_checks(mode, params, chk)
            others = [r for r in self.fleet.robots if r not in robots]
            chk("others_locked", all(r in self.leases or r not in self.executing for r in others),
                f"robots outside this run {others}: lease set to 'locked' for the run (executable ones) or not "
                "executable at all", blocks=(mode,))
        chk("hopper_world_pose", self.hopper is not None and not site["problems"],
            f"hopper {self.hopper.get('id')} at ({self.hopper['x']:.3f}, {self.hopper['y']:.3f}) "
            f"{self.hopper['heading_deg']:.0f} deg from {self.hopper.get('source')}; problems {site['problems']}",
            blocks=HOPPER_MODES)
        try:
            cams = requests.get(__import__("os").environ.get("DG_CAMERA_STATUS_URL", "http://127.0.0.1:8180/status"), timeout=3).json()["cameras"]
        except Exception as e:  # noqa: BLE001
            cams = {}
            chk("camera_relay", False, f"relay :8180 not reachable ({str(e)[:60]})", blocks=REAL_MODES)
        for rid in robots:
            c = cams.get(rid) or {}
            chk(f"camera_{rid}", c.get("state") == "connected" and (c.get("fps") or 0) >= 1.0   # 2 fps firmware delivers ~1.4-1.6 fps (operator OK 12-01)
                and (c.get("newest_age_s") or 9) < 1.5,
                f"{c.get('state')} fps {c.get('fps')} newest {c.get('newest_age_s')} s", blocks=REAL_MODES)
            e = self.extras.get(rid) or {}
            tel = (e.get("link").tel if e.get("link") else None) or {}
            chk(f"telemetry_{rid}", bool(tel) and tel.get("estop") == 0,
                f"estop {tel.get('estop')} gait {tel.get('gait_state')} sonar {tel.get('sonar_cm')} cm",
                blocks=REAL_MODES)
            chk(f"battery_{rid}", tel.get("battery_mv") is not None,
                f"battery_mv {tel.get('battery_mv')} (not measured by the firmware: operator must confirm)", blocks=())
            p = self._pose(rid)
            pipe = e.get("pipe")
            al = (pipe.loc.pose().alignment if pipe is not None else None) or {}
            metric = (al.get("mode") not in (None, "rotation_only")
                      and al.get("scale_status") not in (None, "unknown", "unscaled"))
            chk(f"pose_{rid}", p is not None and p["valid"] and (p["std"] or 1) <= 0.15 and p["age_s"] < 2.0,
                f"{p}", blocks=POSE_MODES)
            chk(f"registration_{rid}", metric,
                f"SLAM<->map registration mode {al.get('mode')} scale {al.get('scale_status')}: "
                + ("metric" if metric else "rotation only -> after a motion the pose is lost until the next marker "
                   "fix (motion needs a marker in view after every step)"), blocks=())
            ws = self.fleet.world.robots.get(rid)
            chk(f"shared_world_{rid}", ws is not None and ws.observations_accepted > 0,
                f"world model: {None if ws is None else ws.localization_status}, observations accepted "
                f"{None if ws is None else ws.observations_accepted}", blocks=POSE_MODES)
        cal = calibration_status()
        for rid in robots:
            c = cal.get(rid) or {}
            # own intrinsics are required for the hopper steps (precise marker / leg measurements); the mount is
            # still 'assumed' for every robot (12-01) -> reported, not blocking
            chk(f"calibration_{rid}", c.get("own_calibration"),
                f"intrinsics {c.get('calibration_file')} (own: {c.get('own_calibration')}), mount status "
                f"{c.get('mount_status')} (measured: {c.get('mount_measured')})",
                blocks=("hopper_pre_entry", "hopper_full"))
        chk("servo_offsets_mechdog-02", False,
            "2호기 was reflashed 11-30; servo offsets were NOT re-verified after that (memory: offsets are lost on "
            "reflash) -> crouch / posture steps are unverified for 2호기", blocks=("hopper_full",) if self.worker == "mechdog-02" else ())
        geo = SVC / "data" / "outputs" / "hopper_run" / "geometry.json"
        chk("hopper_geometry", geo.is_file(), str(geo), blocks=("hopper_pre_entry", "hopper_full"))
        chk("hopper_wall_marker", False,
            "hopper_run searches wall marker 0 first; 12-01 the funnel stem occluded marker 0 from the staging line "
            "(search is capped here with --scan 15 -15 --max-s 90)", blocks=())
        chk("actuation_sensor", False, "no sensor reports hopper actuation: actuation needs an operator / camera "
                                       "confirmation event", blocks=())
        for rid in robots:
            chk(f"execute_{rid}", rid in self.executing and self.confirm_motion,
                f"listed in --execute: {rid in self.executing}, --confirm-motion: {self.confirm_motion}",
                blocks=REAL_MODES)
            ls = self.leases.get(rid)
            chk(f"single_owner_{rid}", ls is None or ls.owner == "nav", f"control lease owner {None if ls is None else ls.owner}",
                blocks=REAL_MODES)
        blockers = [c for c in checks if not c["ok"] and mode in c["blocks"]]
        out = {"t": time.time(), "mode": mode, "robots": robots, "params": params or {}, "worker": self.worker, "spotter": self.spotter, "site": site,
               "checks": checks, "blockers": [c["check"] for c in blockers], "ok": not blockers}
        self._pub(T_PREFLIGHT, out, retain=True)
        return out

    # ------------------------------------------------------------------ stages
    def _stage(self, name, status, **kw):
        self.state["stage"] = name
        if self.rec:
            self.rec.stage(name, status, p7=P7.get(name), **kw)
        self._pub(T_MISSION_STATE, {**self.state, "status": status, "p7": P7.get(name), **kw}, retain=True)

    def _nav(self, rid, goal, mode, limits=None) -> dict:
        r = self.fleet.robots[rid]
        if mode == "observe" or rid not in self.executing:
            nxt = r.nav_policy.step(r, goal, execute=False) if r.nav_policy else {"status": "no policy"}
            if self.rec:
                self.rec.event("nav_preview", rid, goal=goal, decision=nxt)
            return {"status": "preview", "decision": nxt}
        done = threading.Event()
        res = {}

        def job():
            out = r.nav_policy.run(r, goal, should_abort=self.stop_evt.is_set, limits=limits)
            res.update(out)
            done.set()
        threading.Thread(target=job, daemon=True).start()
        return {"wait": done, "res": res}

    def start(self, mode: str, operator_confirm: bool = False, params: dict | None = None) -> dict:
        if self.state["running"]:
            return {"ok": False, "why": "a mission is running"}
        if mode not in MODES:
            return {"ok": False, "why": f"unknown mode {mode}"}
        pf = self.preflight(mode, params)
        if mode in REAL_MODES and not operator_confirm:
            return {"ok": False, "why": "real mode needs the operator's explicit confirmation", "preflight": pf}
        if not pf["ok"]:
            return {"ok": False, "why": f"preflight blockers {pf['blockers']}", "preflight": pf}
        from localization.nav.run_recorder import RunRecorder
        mission = {"single_nav": "t1_single_nav", "dual_nav": "t2_dual_nav", "scan": "map_scan"}.get(mode, "hopper")
        self.rh["rec"] = RunRecorder("real" if mode in REAL_MODES else ("dry_run" if mode == "dry_run" else "observe"),
                                     mission, pf["robots"], publish=self.pub,
                                     meta={"submode": mode, "params": params or {}, "hopper": self.hopper, "preflight": pf,
                                           "map_id": self.fleet.world.base.bp.map_id if self.fleet.world.base else None})
        self.stop_evt.clear()
        self.state.update(running=True, mode=mode, completion={}, run_id=self.rec.run_id)
        target = self._run_scan if mode == "scan" else (self._run_goals if mode in GOAL_MODES else self._run)
        self.thread = threading.Thread(target=target, args=(mode, pf), daemon=True)
        self.thread.start()
        return {"ok": True, "run_id": self.rec.run_id if self.rec else None, "preflight": pf}

    def stop(self, why="operator stop", estop=False) -> None:
        self.stop_evt.set()
        for rid in self.fleet.robots:
            e = self.extras.get(rid) or {}
            link = e.get("link")
            try:
                if link is not None:
                    (link.estop() if estop and hasattr(link, "estop") else link.stop())
            except Exception:  # noqa: BLE001
                pass
        if self.rec:
            self.rec.event("estop" if estop else "safety_stop", None, why=why)

    def _run(self, mode, pf):
        comp = self.state["completion"]
        try:
            self._stage("MISSION_STARTED", "ok", mode=mode, robots=[self.worker, self.spotter])
            site = pf["site"]
            self._stage("WORLD_MODEL_READY", "ok", map_version=self.fleet.world.shared_map_version,
                        poses={r: self._pose(r) for r in (self.worker, self.spotter)})
            goals = {self.worker: tuple(site["staging"]), self.spotter: tuple(site["spotter"])}
            self._stage("ROLE_ASSIGNED", "ok", worker=self.worker, spotter=self.spotter,
                        goals={k: [round(v[0], 3), round(v[1], 3)] for k, v in goals.items()},
                        spotter_back_m=site["spotter_back_m"])
            if mode == "dry_run":
                return self._dry_run(goals)
            self._stage("NAVIGATING", "start", goals={k: list(v) for k, v in goals.items()})
            jobs = {rid: self._nav(rid, g, mode) for rid, g in goals.items()}
            if mode == "observe":
                self._stage("NAVIGATING", "preview", decisions={k: v.get("decision") for k, v in jobs.items()})
                return self._finish("observe_only", "no motion in observe mode")
            for rid, j in jobs.items():
                j["wait"].wait()
            res = {rid: j["res"] for rid, j in jobs.items()}
            for rid, name in ((self.worker, "WORKER_ARRIVED"), (self.spotter, "SPOTTER_ARRIVED")):
                ok = res[rid].get("status") == "arrived"
                self._stage(name, "ok" if ok else "failed", reason=res[rid].get("reason"), pose=self._pose(rid),
                            decisions=len(res[rid].get("steps") or []))
            comp["navigation_arrived"] = all(r.get("status") == "arrived" for r in res.values())
            if not comp["navigation_arrived"]:
                return self._finish("failed", "navigation did not reach both destinations")
            if mode == "real_nav":
                return self._finish("navigation_only", "real_nav mode ends after both robots arrived")
            return self._hopper(mode)
        except Exception as e:  # noqa: BLE001
            self.stop(f"mission error {type(e).__name__}: {e}")
            return self._finish("failed", f"error {type(e).__name__}: {e}")
        finally:
            self.state["running"] = False

    def _known_cells(self) -> int:
        st = getattr(self.fleet.world, "state", None)
        return 0 if st is None else int((st != 0).sum())

    def _run_scan(self, mode, pf):
        """In-place rotation scan of several robots at once (map building / localization from a standstill):
        `turns` x TURN_RIGHT `deg`, a still pause after each turn (marker fixes are taken from still frames), then the
        robot's pose + front-sonar observation goes to the shared world model. Only turns are sent; each one passes
        the site Bridge gate (scan rule). A refused / failed turn stops that robot's scan."""
        params, robots = pf["params"], pf["robots"]
        turns, deg = int(params.get("turns", 12)), float(params.get("deg", 30.0))
        settle = float(params.get("settle_s", 2.0))
        res: dict = {}
        try:
            self._stage("MISSION_STARTED", "ok", mode=mode, robots=robots, turns=turns, deg=deg)
            k0 = self._known_cells()
            self._stage("WORLD_MODEL_READY", "ok", map_version=self.fleet.world.shared_map_version, known_cells=k0)
            self._stage("SCANNING", "start", robots=robots)
            time.sleep(1.5)   # the stage must reach the site Bridge gate (MQTT relay) before the first proposal

            def one(rid):
                r = self.fleet.robots[rid]
                act = r.actuator.inner if hasattr(r.actuator, "inner") else r.actuator
                done, why = 0, "completed"
                if hasattr(act, "scan_mode"):
                    act.scan_mode = True
                try:
                    for k in range(turns):
                        if self.stop_evt.is_set():
                            why = "stopped by the operator"
                            break
                        out = r.actuator.turn_right(deg)
                        st = getattr(out, "status", "completed")
                        if self.rec:
                            self.rec.event("scan_turn", rid, k=k + 1, deg=deg, status=st, reason=getattr(out, "reason", None))
                        if st not in ("completed", "stopped"):
                            why = f"turn {k + 1} {st}: {getattr(out, 'reason', None)}"
                            break
                        done += 1
                        time.sleep(settle)
                        try:
                            r.publish_pose()
                            r.observe_now()
                        except Exception:  # noqa: BLE001
                            pass
                finally:
                    if hasattr(act, "scan_mode"):
                        act.scan_mode = False
                res[rid] = {"turns_done": done, "of": turns, "result": why, "pose": self._pose(rid)}
            ths = [threading.Thread(target=one, args=(rid,), daemon=True) for rid in robots]
            for t in ths:
                t.start()
            for t in ths:
                t.join()
            k1 = self._known_cells()
            ok = all(v["turns_done"] == turns for v in res.values())
            self._stage("SCAN_DONE", "ok" if ok else "failed", results=res, known_cells_before=k0, known_cells_after=k1,
                        map_version=self.fleet.world.shared_map_version)
            return self._finish("scan_done" if ok else "failed",
                                f"scan: known cells {k0} -> {k1}; " + ", ".join(f"{k} {v['turns_done']}/{turns}"
                                                                             for k, v in res.items()))
        except Exception as e:  # noqa: BLE001
            self.stop(f"mission error {type(e).__name__}: {e}")
            return self._finish("failed", f"error {type(e).__name__}: {e}")
        finally:
            self.state["running"] = False

    def _run_goals(self, mode, pf):
        """T1 / T2: operator goals, bounded real hybrid navigation, then STOP. Robots outside the run are locked."""
        from localization.nav.live_policy import real_limits
        params = pf["params"]
        robots = pf["robots"]
        goals = ({params["robot"]: tuple(params["goal"])} if mode == "single_nav"
                 else {k: tuple(v) for k, v in params["goals"].items()})
        lim = float(params.get("max_travel_m") or MAX_TRAVEL_DEFAULT_M[mode])
        locked = []
        comp = self.state["completion"]
        try:
            for rid, ls in self.leases.items():
                if rid not in robots and ls.transfer("nav", "locked", f"{mode}: {rid} is not part of this run",
                                                     checks={}):
                    locked.append(rid)
            self._stage("MISSION_STARTED", "ok", mode=mode, robots=robots, locked=locked)
            self._stage("WORLD_MODEL_READY", "ok", map_version=self.fleet.world.shared_map_version,
                        poses={r: self._pose(r) for r in robots})
            self._stage("ROLE_ASSIGNED", "ok", goals={k: [round(v[0], 3), round(v[1], 3)] for k, v in goals.items()},
                        max_travel_m=lim)
            self._stage("NAVIGATING", "start", goals={k: list(v) for k, v in goals.items()})
            time.sleep(1.5)   # stage -> site Bridge gate before the first proposal
            jobs = {rid: self._nav(rid, g, mode, real_limits(max_travel_m=lim)) for rid, g in goals.items()}
            for j in jobs.values():
                j["wait"].wait()
            res = {rid: j["res"] for rid, j in jobs.items()}
            for rid in robots:
                ok = res[rid].get("status") == "arrived"
                p = self._pose(rid)
                err = None if p is None else round(math.hypot(p["x"] - goals[rid][0], p["y"] - goals[rid][1]), 3)
                self._stage("ROBOT_ARRIVED", "ok" if ok else "failed", robot=rid, reason=res[rid].get("reason"),
                            pose=p, goal_error_m=err, decisions=len(res[rid].get("steps") or []))
            comp["navigation_arrived"] = all(r.get("status") == "arrived" for r in res.values())
            note = ", ".join(f"{k} {v.get('status')} ({v.get('reason')})" for k, v in res.items())
            return self._finish("nav_arrived" if comp["navigation_arrived"] else "failed", f"{mode}: {note}")
        except Exception as e:  # noqa: BLE001
            self.stop(f"mission error {type(e).__name__}: {e}")
            return self._finish("failed", f"error {type(e).__name__}: {e}")
        finally:
            for rid in locked:
                self.leases[rid].transfer("locked", "nav", f"{mode} finished", checks={})
            self.state["running"] = False

    def _hopper(self, mode):
        """Hand the worker over to the EXISTING hopper controller (robot/hopper_run.py)."""
        from localization.nav.live_exec import LeasedActuator
        from localization.robot import hopper_run
        comp = self.state["completion"]
        w = self.fleet.robots[self.worker]
        e = self.extras[self.worker]
        link = e["link"]
        lease = self.leases[self.worker]
        try:
            link.stop()
            stopped = True
        except Exception:  # noqa: BLE001
            stopped = False
        idle = not (w.job is not None and w.job.is_alive())
        ok = lease.transfer("nav", "hopper", "staging reached: hand over to hopper_run",
                            checks={"nav_job_finished": idle, "robot_stopped": stopped,
                                    "spotter_arrived": True})
        self._stage("HOPPER_ALIGNMENT", "start" if ok else "failed", lease=lease.owner)
        if not ok:
            return self._finish("failed", "control hand-over refused")
        act = LeasedActuator(link, lease, "hopper", e.get("pipe"), self.rec)
        argv = ["--host", self.host, "--robot-id", self.worker, "--spotter", self.spotter, "--spotter-policy",
                "required", "--scan", "15", "-15", "--max-s", "90"]
        if mode == "hopper_pre_entry":
            argv.append("--no-enter")
        before = set((SVC / "data" / "outputs" / "hopper_run").glob("*"))
        try:
            code = hopper_run.main(argv, link=act)
        finally:
            lease.transfer("hopper", "nav", "hopper controller finished: hand back", checks={})
        new = sorted(set((SVC / "data" / "outputs" / "hopper_run").glob("*")) - before)
        log = {}
        if new and (new[-1] / "run.json").is_file():
            log = json.loads((new[-1] / "run.json").read_text(encoding="utf-8"))
        kinds = [s.get("kind") for s in log.get("steps", [])]
        comp["alignment_ready"] = code == 0 and ("done" in kinds or "enter" in kinds)
        self._stage("HOPPER_ALIGNMENT", "ok" if comp["alignment_ready"] else "failed", exit_code=code,
                    log=str(new[-1]) if new else None)
        if mode == "hopper_pre_entry":
            return self._finish("pre_entry_done" if comp["alignment_ready"] else "failed",
                                "pre-entry mode stops before crouch / entry")
        comp["entry_completed"] = "arrived" in kinds
        comp["posture_completed"] = "lift" in kinds and "stand" in kinds
        comp["retreat_completed"] = code == 0 and "done" in kinds
        self._stage("HOPPER_ENTRY", "ok" if comp["entry_completed"] else "failed")
        self._stage("HOPPER_ACTUATION", "unverified", evidence="no actuation sensor; waiting for operator / camera "
                                                               "confirmation event")
        self._stage("HOPPER_RETREAT", "ok" if comp["retreat_completed"] else "failed")
        comp["actuation_verified"] = False
        comp["mission_completed"] = False
        return self._finish("actuation_unverified" if comp["retreat_completed"] else "failed",
                            "hopper actuation not confirmed by a sensor")

    def confirm_actuation(self, by: str, evidence: str) -> None:
        """External evidence (operator watching / camera clip path). Recorded as such, never as a sensor reading."""
        comp = self.state["completion"]
        comp["actuation_verified"] = True
        comp["actuation_evidence"] = {"by": by, "evidence": evidence}
        comp["mission_completed"] = all(comp.get(k) for k in ("navigation_arrived", "alignment_ready",
                                                               "entry_completed", "retreat_completed"))
        self._stage("HOPPER_ACTUATION", "ok", evidence=comp["actuation_evidence"])
        if comp["mission_completed"]:
            self._stage("MISSION_COMPLETED", "ok", completion=comp)

    def _dry_run(self, goals):
        from localization.nav.hybrid_eval import CKPTS
        from localization.nav.mission_exec import HopperTaskController, MissionRunner, SemanticRegistry, WorldObject
        bp = self.blueprint
        if bp is None:
            return self._finish("failed", "dry run needs the blueprint dict")
        reg = SemanticRegistry(bp)
        for rid in (self.worker, self.spotter):
            p = self._pose(rid) or {}
            reg.robot(rid, ("walk", "crouch", "camera"), (p.get("x", 0.3), p.get("y", 0.3), p.get("yaw", 0.0)))
        reg.add(WorldObject("hopper", "hopper", (self.hopper["x"], self.hopper["y"], math.radians(self.hopper["heading_deg"]))))
        rep = MissionRunner(bp, nav_mode="hybrid", checkpoint=str(SVC / CKPTS[2])).run(
            reg, [HopperTaskController("hopper", "hopper", spotter="always")])
        self._stage("NAVIGATING", "simulated", report=rep["tasks"][0]["phases"])
        return self._finish(f"dry_run:{rep['tasks'][0]['status']}", "simulation + mock steps")

    def _finish(self, result, note):
        comp = self.state["completion"]
        if result not in ("observe_only", "nav_arrived", "scan_done") and not comp.get("mission_completed"):
            self._stage("MISSION_COMPLETED", "not_completed", result=result, note=note, completion=comp)
        if self.rec:
            self.rec.finish(result, note=note, completion=comp)
        self.rh["rec"] = None                 # later events (pose gate, commands) belong to no run
        self.state["running"] = False
        self._pub(T_MISSION_STATE, {**self.state, "result": result, "note": note}, retain=True)
        return result


__all__ = ["HopperMissionLive", "hopper_site", "hopper_from_annotations", "calibration_status", "MODES", "GOAL_MODES",
           "REAL_MODES", "STAGES", "T_MISSION_CONTROL", "T_MISSION_STATE", "T_PREFLIGHT"]

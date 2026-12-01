"""Live navigation with a decision policy (A* | MAPPO | MAPPO + A* supervisor) on the REAL pipeline.

    LiveRobot (nav/live_fleet.py): measured world pose (SLAM / AprilTag registration), shared world model snapshot,
    other robots from the world bus, front sonar
        -> AgentView (same contract as the simulator, so the SAME controllers and checkpoints are used)
        -> controller.decide -> ONE macro-action -> the robot's single actuator (MQTT MechDogMqttLink)
        -> wait for the motion result -> new pose / observation -> next decision

Rules kept from the PathFollower path: no pose (not localized / degraded) -> no motion; the robot's own firmware
sonar stop and E-STOP stay active (they are in the firmware / bridge, not here); a motion refused by the robot is
fed back to the controller as a safety veto; plan_only robots (observe mode) only compute the next decision.
Macro-action -> command mapping uses the FollowerConfig nominal steps (NOT calibrated, see nav/executor.py).
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

import numpy as np

STEP_MS = {"FORWARD_10CM": 1100, "FORWARD_20CM": 2200, "BACKWARD_10CM": 1000}   # FollowerConfig short / long (50 mm)


@dataclass
class RunLimits:
    """Hard bounds of ONE real navigation run (no endless loop / auto restart on a real robot)."""
    max_steps: int = 80
    max_travel_m: float | None = None     # straight-line distance from the start pose; beyond it -> stop
    max_duration_s: float | None = None
    pose_wait_s: float = 0.0              # after each motion: wait this long for a FRESH valid pose (settle + marker
                                          # fix); none -> stop. 0 = use whatever pose is there (simulation / tests)


def real_limits(max_travel_m: float = 0.5, max_steps: int = 15, max_duration_s: float = 180.0,
                pose_wait_s: float = 4.0) -> RunLimits:
    return RunLimits(max_steps, max_travel_m, max_duration_s, pose_wait_s)


def report_age_s(r: dict, now: float | None = None) -> float:
    """Age of another robot's pose report from the world message (pose_timestamp, ISO UTC). Unknown -> large."""
    from datetime import datetime
    ts = r.get("pose_timestamp")
    if not ts:
        return 1e3 if r.get("pose_stale") else 0.0
    try:
        t = datetime.fromisoformat(str(ts).replace("Z", "+00:00")).timestamp()
    except ValueError:
        return 1e3
    return max(0.0, (now if now is not None else time.time()) - t)


def marker_view_constraint(markers_xy, cam_x_m: float = 0.12, half_fov_deg: float = 16.0, margin_deg: float = 4.0,
                           min_range_m: float = 0.55, max_range_m: float = 0.80):
    """Action constraint for a pose that exists only through marker fixes (registration without scale): after the
    motion at least one anchoring marker must stay inside the camera's horizontal field of view (minus a margin) and
    inside the usable range band; otherwise the robot would be blind after the step (12-01 T1: a 30 deg turn lost
    marker 3 -> safety stop). Returns {action name: why} for the actions to mask."""
    from .motion_safety import _spec_motion, sweep_poses

    def fn(v, specs, motion):
        bad = {}
        for sp in specs:
            if sp.kind == "stop":
                continue
            dist, turn, _ = _spec_motion(sp, motion)
            x, y, th = sweep_poses(v.pose, dist, turn)[-1]
            cx, cy = x + cam_x_m * math.cos(th), y + cam_x_m * math.sin(th)
            ok = False
            for mx, my in markers_xy:
                rng = math.hypot(mx - cx, my - cy)
                off = math.degrees(abs((math.atan2(my - cy, mx - cx) - th + math.pi) % (2 * math.pi) - math.pi))
                if off <= half_fov_deg - margin_deg and min_range_m <= rng <= max_range_m:
                    ok = True
                    break
            if not ok:
                bad[sp.name] = "anchoring marker would leave the camera view / usable range (registration has no scale)"
        return bad
    return fn


class LivePolicy:
    def __init__(self, mode: str = "hybrid", checkpoint: str | None = None, algorithm: str = "mappo"):
        from .controllers import make_controller
        from .marl.env import EnvConfig, MultiRobotNavEnv

        self.env = MultiRobotNavEnv(EnvConfig())          # action table, slots, encoder: no simulation runs here
        self.mode = mode
        self.ctl = make_controller(mode, checkpoint=checkpoint, env_spec=self.env.spec() if mode != "astar" else None,
                                   algorithm=algorithm if mode != "astar" else None)
        self.ctl.reset(self.env)
        sf = getattr(self.ctl, "safety", None)
        if sf is not None:                    # real robots slide during in-place turns (12-01 rotation survey)
            from .live_exec import MOTION_BOUND
            sf.cfg.turn_drift_m_per_30deg = MOTION_BOUND["turn_drift_m_per_30deg"]
        self.names = self.env.cfg.motion.names
        self.prev: dict[str, int] = {}
        self.t0 = time.time()
        self.goal_tol = self.env.cfg.goal_tolerance_m
        import threading
        self.lock = threading.Lock()          # one controller instance for all robots (arbitration sees every robot)
        self.rec_holder: dict = {}            # {"rec": RunRecorder} when a run is being recorded
        self.marker_hold: dict = {}           # rid -> () -> [(x, y)] anchoring markers while the registration has no
                                              # scale (None / [] = metric registration: no view constraint)

    # ------------------------------------------------------------------ view from the live robot
    def view(self, robot, goal):
        from .marl.env import AgentView
        from .multisim import VirtualRobot

        rid = robot.robot_id
        s = robot.poses.inner.latest(rid) or robot.poses.inner.request(rid, "policy")
        ok = s is not None and getattr(s, "valid", True) and robot.poses.trusted()
        loc = robot.loc.get(rid).status.value if ok else "lost"
        pose = (s.x_m, s.y_m, s.yaw_rad) if ok else None
        known = VirtualRobot.knowledge_state(robot)            # shared snapshot + own obs, WITHOUT robot bodies
        mates = {}
        for oid, r in (robot.others or {}).items():
            p = r.get("pose") or {}
            if p.get("x_m") is None:
                continue
            # a stale position is NOT dropped: its age makes the pre-action check grow that robot's reachable region
            mates[oid] = {"pose": (float(p["x_m"]), float(p["y_m"]), float(p.get("heading_rad") or 0.0)),
                          "status": r.get("localization_status"), "age_s": report_age_s(r),
                          "arrived": r.get("navigation_status") == "arrived", "sweep": None, "action": None}
        sonar = robot.sonar_reader() if robot.sonar_reader else None
        arrived = pose is not None and math.dist(pose[:2], goal) <= self.goal_tol
        return AgentView(rid, time.time() - self.t0, robot.base, known, pose, loc, 0.0, tuple(goal), arrived, True,
                         0.0, self.prev.get(rid, 0), mates, robot.shared_map_version, 0.0, True, sonar)

    # ------------------------------------------------------------------ one decision (+ execution)
    def step(self, robot, goal, execute: bool = True) -> dict:
        rid = robot.robot_id
        v = self.view(robot, goal)
        hold = self.marker_hold.get(rid)
        markers = hold() if hold is not None else None
        cons = getattr(self.ctl, "action_constraints", None)
        if cons is None:
            cons = self.ctl.action_constraints = {}
        if markers:
            cons[rid] = marker_view_constraint(markers)
        else:
            cons.pop(rid, None)
        if v.arrived:
            return {"status": "arrived", "pose": v.pose}
        if v.pose is None:
            return {"status": "stopped", "reason": f"pose {v.loc_status}: no motion"}
        with self.lock:
            d = self.ctl.decide({rid: v})[rid]
            ref = getattr(self.ctl, "ref", {}).get(rid)
        out = {"status": "decided", "action": d.name, "meta": {k: d.meta.get(k) for k in ("hybrid", "by", "xte",
                                                                                          "stall", "reason",
                                                                                          "safety_block", "wanted")}}
        rec = self.rec_holder.get("rec")
        if rec is not None:
            rec.event("nav_decision", rid, execute=execute, pose=list(v.pose), goal=list(goal), action=d.name,
                      **out["meta"], map_version=v.shared_version,
                      reference=[list(w) for w in ref.waypoints] if ref is not None and ref.valid else None,
                      teammates={k: {"pose": t["pose"], "age_s": round(t["age_s"], 2)} for k, t in v.teammates.items()})
            hy = out["meta"].get("hybrid")
            if hy in ("GUIDED", "RECOVERY", "SAFETY_STOP") or out["meta"].get("safety_block"):
                rec.event({"GUIDED": "hybrid_guided", "RECOVERY": "hybrid_recovery"}.get(hy, "safety_block"), rid,
                          mode=hy, why=out["meta"].get("safety_block") or out["meta"].get("stall"))
            rec.track(rid, pose=list(v.pose), loc=v.loc_status, sonar=v.sonar_m, mode=hy, action=d.name)
        if not execute:
            return out
        self.prev[rid] = d.action
        r = self._execute(robot, d.name)
        veto = None
        if r is not None and getattr(r, "status", "completed") not in ("completed", "stopped"):
            veto = {"ok": False, "reason": f"robot refused: {getattr(r, 'reason', None)}"}
        with self.lock:
            self.ctl.feedback({rid: {"safety": veto, "requested": d.action}})
        out.update(result=None if r is None else getattr(r, "status", None), veto=veto)
        return out

    def _execute(self, robot, name: str):
        a = robot.actuator
        if name == "STOP":
            return None
        if name.startswith("FORWARD"):
            return a.move_forward(50, STEP_MS[name])
        if name.startswith("BACKWARD"):
            return a.move_backward(50, STEP_MS[name]) if hasattr(a, "move_backward") else None
        deg = float(name.split("_")[2].replace("DEG", ""))
        return a.turn_left(deg) if "LEFT" in name else a.turn_right(deg)

    def _fresh_pose(self, robot, after: float, wait_s: float):
        """A valid pose sample stamped after `after` (the end of the motion), within wait_s. None = not re-acquired."""
        rid = robot.robot_id
        t_end = time.time() + wait_s
        while True:
            s = robot.poses.inner.latest(rid)
            if s is not None and getattr(s, "valid", True) and s.stamp >= after:
                return s
            if time.time() >= t_end:
                return None
            time.sleep(0.1)

    def _halt(self, robot, rec, why):
        try:
            robot.actuator.stop()
        except Exception:  # noqa: BLE001
            pass
        if rec is not None:
            rec.event("safety_stop", robot.robot_id, why=why)

    def run(self, robot, goal, max_steps: int = 80, should_abort=lambda: False, limits: RunLimits | None = None) -> dict:
        lim = limits or RunLimits(max_steps=max_steps)
        rid = robot.robot_id
        steps = []
        t0 = time.time()
        v0 = self.view(robot, goal)
        start = None if v0.pose is None else tuple(v0.pose)
        for _ in range(lim.max_steps):
            rec = self.rec_holder.get("rec")
            if should_abort():
                return {"status": "failed", "reason": "preempted / stopped", "steps": steps}
            if lim.max_duration_s is not None and time.time() - t0 > lim.max_duration_s:
                self._halt(robot, rec, f"run time limit {lim.max_duration_s} s")
                return {"status": "failed", "reason": f"time limit {lim.max_duration_s} s", "steps": steps}
            before = self.view(robot, goal).pose
            st = self.step(robot, goal)
            steps.append(st)
            if st["status"] == "arrived":
                return {"status": "arrived", "reason": f"within {self.goal_tol} m", "steps": steps}
            if st["status"] == "stopped":
                return {"status": "failed", "reason": st["reason"], "steps": steps}
            moved = st.get("action") not in (None, "STOP")
            if lim.pose_wait_s > 0 and moved:
                t_end = time.time()
                s = self._fresh_pose(robot, t_end, lim.pose_wait_s)
                after = None if s is None else (s.x_m, s.y_m, s.yaw_rad)
                if rec is not None:
                    rec.event("pose_change", rid, action=st.get("action"), result=st.get("result"),
                              before=None if before is None else [round(v, 4) for v in before],
                              after=None if after is None else [round(v, 4) for v in after],
                              moved_m=None if before is None or after is None else round(math.dist(before[:2], after[:2]), 4),
                              source=None if s is None else s.source, std=None if s is None else s.position_std_m)
                if s is None:
                    self._halt(robot, rec, f"no fresh valid pose within {lim.pose_wait_s} s after {st.get('action')}")
                    return {"status": "failed", "reason": f"pose not re-acquired after {st.get('action')}", "steps": steps}
            elif not moved:
                time.sleep(0.5)                  # STOP decision: give the world a moment instead of spinning
            if lim.max_travel_m is not None and start is not None:
                p = self.view(robot, goal).pose
                if p is not None and math.dist(p[:2], start[:2]) > lim.max_travel_m:
                    self._halt(robot, rec, f"travel limit {lim.max_travel_m} m from the start pose")
                    return {"status": "failed", "reason": f"travel limit {lim.max_travel_m} m", "steps": steps}
            hy = (st.get("meta") or {}).get("hybrid")
            if hy == "SAFETY_STOP" and len(steps) >= 3 and all((s_.get("meta") or {}).get("hybrid") == "SAFETY_STOP"
                                                              for s_ in steps[-3:]):
                return {"status": "failed", "reason": "supervisor SAFETY_STOP", "steps": steps}
            robot.publish_pose()
        self._halt(robot, self.rec_holder.get("rec"), f"step limit {lim.max_steps}")
        return {"status": "failed", "reason": f"max_steps {lim.max_steps}", "steps": steps}


__all__ = ["LivePolicy", "RunLimits", "STEP_MS", "marker_view_constraint", "real_limits"]

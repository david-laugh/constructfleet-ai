"""Real-robot A* path follower: Turn -> short Forward -> REAL pose re-check (Part B B-06, first closed loop).

    plan (plan_footprint_safe: 237 x 126 mm body swept through the planned macro-actions)
      loop:  fresh REAL pose (PoseSource, newer than the last motion)  -> pose sanity (field, body footprint)
             goal within goal_tolerance_m?                              -> arrived
             off the planned path / no progress / motion mismatch?      -> stop + re-plan (bounded)
             bearing to the next waypoint off by > heading_tol?         -> ONE turn (<= max_turn_deg, robot IMU stops it)
             else                                                       -> ONE short forward (10 / 20 cm NOMINAL)
             robot result: completed / stopped (budget, obstacle ...) / rejected / lost -> decide

What it does NOT assume: the commanded distance or angle. FORWARD step/ms values are the motioncal M1/M2 NOMINAL
settings (not calibrated: no motioncal data exists yet); the turn is stopped by the robot's gyro yaw. Progress and
arrival are judged ONLY from the pose source. The robot's "completed" means "the command ran", never "arrived".
Without a pose source there is no motion (the follower refuses to start).

Actuator = anything with move_forward(step_mm, ms) / turn_left(deg) / turn_right(deg) / stop() / get_status()
returning robot.bridge.MotionResult - MechDogMqttLink (Arduino 0.4.0-a4 or MicroPython dgmqtt) or a test fake.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from localization.nav.body_geometry import BodyModel, ExactObstacles
from localization.nav.controllers import AStarNavigationController
from localization.nav.footprint_nav import FootprintConfig, FootprintGrid, plan_footprint_safe, turn_clearance
from localization.nav.grid import NavGrid
from localization.nav.pose_source import PoseSample, PoseSource, check_pose


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass(frozen=True)
class ForwardStep:
    name: str
    nominal_m: float  # what the step is MEANT to cover; used only for safety sweeps and mismatch checks
    step_mm: int
    ms: int


@dataclass
class FollowerConfig:
    goal_tolerance_m: float = 0.12   # = FootprintConfig / EnvConfig goal_tolerance_m (Part D sim uses 0.10: README)
    reach_wp_m: float = 0.08         # = AStarFollowConfig.reach_wp_m
    heading_tol_deg: float = 10.0    # = AStarFollowConfig.heading_tol_deg
    max_turn_deg: float = 30.0       # one turn command at most (firmware allows 90; small steps, then re-measure)
    min_turn_deg: float = 3.0        # firmware minimum is 1 deg; smaller errors are within heading_tol anyway
    # motioncal M1 / M2 settings (schema.py). NOMINAL, NOT CALIBRATED: replace after M1/M2 data exist.
    short: ForwardStep = ForwardStep("FORWARD_10CM", 0.10, 50, 1100)
    long: ForwardStep = ForwardStep("FORWARD_20CM", 0.20, 50, 2200)
    long_step_m: float = 0.17        # = AStarFollowConfig.long_step_m
    pose_max_age_s: float = 1.0      # = LocConfig.stale_after_s
    max_steps: int = 40
    max_replans: int = 6
    deviation_replan_m: float = 0.10
    no_progress_m: float = 0.02      # a completed forward that moved less than this is "no progress"
    max_no_progress: int = 3
    overshoot_factor: float = 2.0    # forward moved more than factor * nominal + extra -> stop, fail (unsafe)
    overshoot_extra_m: float = 0.05
    turn_mismatch_fail_deg: float = 60.0  # measured heading change vs commanded turn
    required_clearance_m: float = 0.01    # = FootprintConfig.required_clearance_m (swept forward check)
    pose_body_overlap_fail: bool = True   # measured body overlapping an obstacle -> stop, fail
    turn_overlap_ok_m: float = 0.0        # 0 = a turn whose body sweep touches anything is refused. > 0 (operator
                                          # approved, unknown start x): sweeps overlapping by less are allowed
    wall_contact_ok: bool = False         # 11-28 operator decision (report 11-27 H-5): the body may touch the FIELD
                                          # EDGE (walls). Edge overlap is not a pose failure, turns near a wall are
                                          # allowed, and in a field without obstacles the plan is the straight line.
                                          # Pose / goal outside the field are still refused. Obstacles keep all checks.
    no_abort: bool = False                # 11-28 operator: no stop rules on the pose. Motion mismatch, no progress
                                          # and body overlap do not end the run; a pose outside the field is clamped
                                          # inside. Still ends on: arrival, max_steps, link lost, robot refusal / STOP


@dataclass
class StepLog:
    i: int
    kind: str                 # turn | forward | stop
    pose_before: dict
    command: dict
    result: dict | None
    pose_after: dict | None = None
    note: str | None = None


@dataclass
class FollowResult:
    status: str               # arrived | failed | blocked  (navigation-status.v1 terminal statuses)
    reason: str
    goal: tuple[float, float]
    final_pose: dict | None
    distance_to_goal_m: float | None
    steps: list[StepLog] = field(default_factory=list)
    replans: int = 0
    plans: list[dict] = field(default_factory=list)

    def to_dict(self) -> dict:
        return {"status": self.status, "reason": self.reason, "goal": list(self.goal), "final_pose": self.final_pose,
                "distance_to_goal_m": None if self.distance_to_goal_m is None else round(self.distance_to_goal_m, 3),
                "replans": self.replans, "n_steps": len(self.steps), "plans": self.plans,
                "steps": [s.__dict__ for s in self.steps],
                "arrival_basis": "pose source (see final_pose.source); robot 'completed' is not arrival"}


def _res(r) -> dict:
    return {"status": r.status, "reason": r.reason, "run_ms": r.run_ms, "yaw_deg": r.yaw_deg,
            "sonar_cm_before": r.sonar_cm_before, "sonar_cm_after": r.sonar_cm_after}


def cross_track_m(wps: list[tuple[float, float]], x: float, y: float) -> float:
    """Distance from (x, y) to the planned polyline."""
    best = math.inf
    for (ax, ay), (bx, by) in zip(wps, wps[1:]):
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
        best = min(best, math.hypot(x - (ax + t * dx), y - (ay + t * dy)))
    return best if math.isfinite(best) else 0.0


class PathFollower:
    def __init__(self, grid: NavGrid, actuator, poses: PoseSource, robot_id: str = "mechdog-01",
                 cfg: FollowerConfig | None = None, fcfg: FootprintConfig | None = None,
                 on_event: Callable[[dict], None] | None = None, clock: Callable[[], float] = time.time,
                 should_abort: Callable[[], bool] | None = None):
        self.grid = grid if isinstance(grid, FootprintGrid) else FootprintGrid.from_grid(grid, fcfg)
        self.fcfg = fcfg or FootprintConfig()
        self.exact: ExactObstacles = self.grid.exact_obstacles()
        self.body = BodyModel()
        self.robot = actuator
        self.poses = poses
        self.rid = robot_id
        self.cfg = cfg or FollowerConfig()
        self.on_event = on_event or (lambda e: None)
        self.clock = clock
        self.should_abort = should_abort or (lambda: False)

    # ------------------------------------------------------------------ helpers
    def _event(self, status: str, **kw) -> None:
        self.on_event({"robot_id": self.rid, "status": status, "t": self.clock(), **kw})

    def _pose(self, reason: str, after: float | None) -> tuple[PoseSample | None, str | None]:
        s = self.poses.request(self.rid, reason)
        # operator ground truth is valid until the next motion (invalidate()), not for pose_max_age_s
        max_age = math.inf if getattr(self.poses, "hold_until_motion", False) else self.cfg.pose_max_age_s
        why = check_pose(s, self.clock(), max_age, after)
        return (None, why) if why else (s, None)

    def _pose_problem(self, p: PoseSample) -> str | None:
        """Measured pose outside the field or with the body overlapping a known obstacle."""
        bp = self.grid.bp
        if not (0.0 <= p.x_m < bp.width_m and 0.0 <= p.y_m < bp.height_m):
            return "pose_outside_field"
        pose = np.array([[p.x_m, p.y_m, p.yaw_rad]])
        clr, who = self.exact.body_clearance(self.body, pose)
        edge = self.exact.edge_clearance(self.body, pose)
        if self.cfg.wall_contact_ok:
            edge = np.array([math.inf])
        if self.cfg.pose_body_overlap_fail and (clr[0] <= 0.0 or edge[0] <= 0.0):
            return f"body_overlaps_{who[0] or 'field_edge'}"
        return None

    def _forward_clear(self, p: PoseSample, length_m: float) -> bool:
        """Body swept straight ahead for the NOMINAL length (+ goal-free margin) keeps required clearance."""
        n = max(2, int(length_m / 0.01) + 1)
        d = np.linspace(0.0, length_m, n)
        poses = np.stack([p.x_m + d * math.cos(p.yaw_rad), p.y_m + d * math.sin(p.yaw_rad),
                          np.full(n, p.yaw_rad)], axis=1)
        clr, _ = self.exact.body_clearance(self.body, poses)
        if self.cfg.wall_contact_ok:  # walls may be touched; the body CENTRE must stay inside the field
            bp = self.grid.bp
            inside = bool(np.all((poses[:, 0] >= 0) & (poses[:, 0] <= bp.width_m) & (poses[:, 1] >= 0)
                                 & (poses[:, 1] <= bp.height_m)))
            return inside and bool(clr.min() >= self.cfg.required_clearance_m)
        edge = self.exact.edge_clearance(self.body, poses)
        return bool(min(clr.min(), edge.min()) >= self.cfg.required_clearance_m)

    def _no_obstacles(self) -> bool:
        return not self.exact.polygons and not self.exact.circles

    def _plan(self, p: PoseSample, goal) -> dict:
        if self.cfg.wall_contact_ok and self._no_obstacles():
            # empty field, walls may be touched: the straight line is the plan (the field is convex)
            wps = [(p.x_m, p.y_m), (float(goal[0]), float(goal[1]))]
            return {"ok": True, "error_code": None, "reason": "straight line (wall contact allowed, no obstacles)",
                    "waypoints": [[round(x, 3), round(y, 3)] for x, y in wps], "length_m": math.dist(*wps),
                    "repairs": 0, "check": None, "_wps": wps}
        # start / goal on a non-traversable (inflated) cell are snapped to the nearest traversable cell within 0.2 m,
        # exactly as the simulation controllers do; the real pose / goal stay the first / last waypoint
        snap = AStarNavigationController._nearest_trav
        sp = plan_footprint_safe(self.grid, (p.x_m, p.y_m, p.yaw_rad), goal, self.fcfg,
                                 plan_start=snap(self.grid, (p.x_m, p.y_m)), plan_goal=snap(self.grid, goal))
        d = {"ok": sp.ok, "error_code": sp.plan.error_code, "reason": sp.plan.reason,
             "waypoints": [[round(x, 3), round(y, 3)] for x, y in sp.plan.waypoints],
             "length_m": sp.plan.length_m, "repairs": len(sp.repairs),
             "check": None if sp.check is None else sp.check.to_dict()}
        d["_wps"] = list(sp.plan.waypoints)
        return d

    def _stop(self) -> None:
        try:
            self.robot.stop()
        except Exception:  # noqa: BLE001 - best effort; the robot's own heartbeat timeout stops it anyway
            pass

    # ------------------------------------------------------------------ main loop
    def follow(self, goal_xy: tuple[float, float]) -> FollowResult:
        cfg = self.cfg
        goal = (float(goal_xy[0]), float(goal_xy[1]))
        res = FollowResult("failed", "", goal, None, None)
        t_motion_end: float | None = None
        plan: dict | None = None
        wp = 1
        no_progress = 0
        last: PoseSample | None = None
        last_cmd: dict | None = None

        def end(status: str, reason: str, pose: PoseSample | None) -> FollowResult:
            if status != "arrived":
                self._stop()
            res.status, res.reason = status, reason
            if pose is not None:
                res.final_pose = pose.to_dict()
                res.distance_to_goal_m = math.dist((pose.x_m, pose.y_m), goal)
            self._event(status, reason=reason, execution="done", final_pose=res.final_pose)
            return res

        for i in range(cfg.max_steps + 1):
            if self.should_abort():
                return end("failed", "operator_abort", last)
            p, why = self._pose("before step %d" % i, t_motion_end)
            if p is None:
                return end("failed", f"pose: {why}", last)  # never move without a fresh real pose
            if cfg.no_abort:
                bp = self.grid.bp
                cx, cy = min(max(p.x_m, 0.01), bp.width_m - 0.01), min(max(p.y_m, 0.01), bp.height_m - 0.01)
                if (cx, cy) != (p.x_m, p.y_m):
                    p = PoseSample(p.robot_id, cx, cy, p.yaw_rad, p.stamp, p.source, p.valid, p.position_std_m,
                                   p.heading_std_rad)
            prob = None if cfg.no_abort else self._pose_problem(p)
            if prob:
                return end("failed", prob, p)
            # judge the previous motion against the measured pose (not against what was commanded)
            if last is not None and last_cmd is not None and not cfg.no_abort:
                moved = math.dist((last.x_m, last.y_m), (p.x_m, p.y_m))
                res.steps[-1].pose_after = p.to_dict()
                if last_cmd["kind"] == "forward":
                    lim = cfg.overshoot_factor * last_cmd["nominal_m"] + cfg.overshoot_extra_m
                    if moved > lim:
                        return end("failed", f"motion_mismatch: forward moved {moved:.3f} m > {lim:.3f} m", p)
                    if moved < cfg.no_progress_m:
                        no_progress += 1
                        res.steps[-1].note = f"no progress ({moved:.3f} m)"
                        if no_progress >= cfg.max_no_progress:
                            return end("blocked", f"no_progress x{no_progress}", p)
                    else:
                        no_progress = 0
                elif last_cmd["kind"] == "turn":
                    dyaw = math.degrees(wrap(p.yaw_rad - last.yaw_rad))
                    if abs(dyaw - last_cmd["deg"]) > cfg.turn_mismatch_fail_deg:
                        return end("failed", f"motion_mismatch: turned {dyaw:.1f} deg for {last_cmd['deg']:.1f}", p)
            last = p
            dist_goal = math.dist((p.x_m, p.y_m), goal)
            if dist_goal <= cfg.goal_tolerance_m:
                return end("arrived", f"within {cfg.goal_tolerance_m:.2f} m of the goal ({dist_goal:.3f} m)", p)
            if i == cfg.max_steps:
                return end("failed", f"max_steps {cfg.max_steps}", p)
            # plan / re-plan
            replan = None
            if plan is None:
                replan = "initial"
            elif cross_track_m(plan["_wps"], p.x_m, p.y_m) > cfg.deviation_replan_m:
                replan = "off_path"
            elif last_cmd and last_cmd.get("replan"):
                replan = last_cmd["replan"]
            if replan:
                if plan is not None:
                    res.replans += 1
                    if res.replans > cfg.max_replans and not cfg.no_abort:
                        return end("failed", f"max_replans ({replan})", p)
                plan = self._plan(p, goal)
                res.plans.append({k: v for k, v in plan.items() if k != "_wps"} | {"why": replan})
                if not plan["ok"]:
                    return end("blocked" if plan["error_code"] == "NO_PATH" else "failed",
                               f"plan: {plan['error_code']} {plan['reason']}", p)
                wp = 1
                self._event("planned", reason=replan, plan={k: v for k, v in plan.items() if k != "_wps"})
            wps = plan["_wps"]
            while wp < len(wps) - 1 and math.dist(wps[wp], (p.x_m, p.y_m)) < cfg.reach_wp_m:
                wp += 1
            tgt = wps[min(wp, len(wps) - 1)]
            d = math.dist(tgt, (p.x_m, p.y_m))
            err = math.degrees(wrap(math.atan2(tgt[1] - p.y_m, tgt[0] - p.x_m) - p.yaw_rad))
            if abs(err) > cfg.heading_tol_deg:
                deg = max(cfg.min_turn_deg, min(cfg.max_turn_deg, abs(err)))
                wall_ok = cfg.wall_contact_ok and self._no_obstacles()
                if not wall_ok and turn_clearance(self.exact, self.body, p.x_m, p.y_m) <= min(0.0,
                                                                                            -cfg.turn_overlap_ok_m):
                    return end("failed", "turn_in_place_unsafe_here", p)
                cmd = {"kind": "turn", "deg": deg if err > 0 else -deg, "waypoint": list(tgt),
                       "bearing_err_deg": round(err, 1)}
                self._event("moving", execution="executing", command=cmd)
                self.poses.invalidate(self.rid)
                r = self.robot.turn_left(deg) if err > 0 else self.robot.turn_right(deg)
            else:
                step = cfg.long if d >= cfg.long_step_m else cfg.short
                if not self._forward_clear(p, step.nominal_m):
                    step = cfg.short
                    if not self._forward_clear(p, step.nominal_m):
                        cmd = {"kind": "stop", "replan": "forward_sweep_blocked"}
                        res.steps.append(StepLog(i, "stop", p.to_dict(), cmd, None, note="forward sweep blocked"))
                        last_cmd = {"kind": "stop", "replan": "forward_sweep_blocked"}
                        t_motion_end = None
                        continue
                cmd = {"kind": "forward", "action": step.name, "step_mm": step.step_mm, "ms": step.ms,
                       "nominal_m": step.nominal_m, "waypoint": list(tgt), "dist_wp_m": round(d, 3)}
                self._event("moving", execution="executing", command=cmd)
                self.poses.invalidate(self.rid)
                r = self.robot.move_forward(step.step_mm, step.ms)
            t_motion_end = self.clock()
            res.steps.append(StepLog(i, cmd["kind"], p.to_dict(), cmd, _res(r)))
            last_cmd = dict(cmd)
            if r.status == "lost":
                return end("failed", f"robot_link_lost ({r.reason})", p)
            if r.status == "rejected":
                if r.reason in ("obstacle", "sonar_invalid", "sonar_suspect"):
                    last_cmd["replan"] = f"robot_rejected_{r.reason}"
                    if r.reason != "obstacle":
                        return end("blocked", f"robot rejected forward: {r.reason}", p)
                    continue
                return end("failed", f"robot rejected: {r.reason}", p)
            if r.status == "stopped":
                if r.reason in ("stop", "link_timeout", "timeout"):
                    return end("failed", f"robot stopped: {r.reason}", p)
                last_cmd["replan"] = f"robot_stopped_{r.reason}"  # budget / obstacle / sonar_*: re-measure, re-plan
        return end("failed", "loop_end", last)


__all__ = ["PathFollower", "FollowerConfig", "FollowResult", "ForwardStep", "cross_track_m"]

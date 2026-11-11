"""Exploration state machine: Observe -> Select Frontier -> Turn -> check range -> Move Short -> Stop -> Relocalize
-> Update Map, with every motion behind the safety gate.

One `tick()` executes at most ONE robot primitive (a turn, a forward step, or an observation stop), so the dashboard
can show every step and STOP / E-STOP take effect between primitives. The adapter calls block until the robot
reports a final status (as both team interfaces do).

Motion is refused (and the reason recorded) when any of these hold:
    not ARMED / not STARTED / paused / emergency stop latched
    link lost or stale, robot e-stop
    pose not tracking, SLAM map not valid, pose scale not metric (metre-based motion needs a metric scale)
    position / heading uncertainty above limits, localisation confidence too low
    forward: ultrasonic NO_ECHO / invalid / stale, or the allowance (range - margins) below the minimum step
    path through cells that are not known free (unknown or inflated obstacle)
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .config import ExploreConfig, wrap
from .frontier import evaluate, next_step
from .map import ExplorationMap, Pose2D, RawRange

def largest_gap(headings):
    """(start_heading, width) of the widest angular gap between measured reading headings."""
    if len(headings) < 2:
        return None
    hs = sorted(h % (2 * math.pi) for h in headings)
    gaps = [(hs[i], hs[i + 1] - hs[i]) for i in range(len(hs) - 1)] + [(hs[-1], hs[0] + 2 * math.pi - hs[-1])]
    return max(gaps, key=lambda g: g[1])


def step_total_is_full(cfg) -> bool:
    return cfg.scan_total_deg >= 360.0


UNC = "uncertainty: "  # prefix of reasons that re-anchoring can resolve

TERMINAL = ("completed", "completed_candidate", "blocked", "failed", "estop")


@dataclass
class Arming:
    armed: bool = False
    started: bool = False
    paused: bool = False
    estop: bool = False
    allow_init_steps: bool = False  # SLAM initialisation micro-steps before a pose exists (separate approval)

    def to_dict(self):
        return dict(self.__dict__)


@dataclass
class StepRecord:
    i: int
    t: float
    state: str
    command: dict | None
    outcome: dict | None
    reasons: list
    pose: dict | None
    tracking: str


class ExplorationController:
    def __init__(self, robot, pose_source, cfg: ExploreConfig | None = None):
        self.robot = robot
        self.pose_src = pose_source
        self.cfg = cfg or ExploreConfig()
        self.map = ExplorationMap(self.cfg)
        self.arm = Arming()
        self.state = "idle"
        self.result: dict | None = None
        self.i = 0
        self.log: list[StepRecord] = []
        self.events: list[dict] = []
        self.goal = None  # Frontier
        self.goal_best_d = math.inf
        self.no_progress = 0
        self.blacklist: list[tuple] = []
        self.goal_attempts: dict = {}
        self.observe_left_deg = self.cfg.scan_total_deg  # start with a full sweep
        self.last_eval = None
        self.last_plan = None
        self.traj: list[dict] = []
        self.init_travel = 0.0
        self.lost_ticks = 0
        self.blocked_ticks = 0
        self.last_reasons: list[str] = []
        self.last_range = None
        self.current_command = None
        self.visited_goals: list[tuple] = []
        self.reanchor = None  # (x, y) of an earlier sweep spot while re-anchoring
        self.reanchor_tries = 0
        self.sweeps_at: list[tuple] = []  # positions where a full observation sweep was completed
        self.sweep_headings: list[float] = []
        self.gap_fill = None  # extra turns used to close coverage gaps of the current sweep

    # ------------------------------------------------------------------ operator controls
    def do_arm(self):
        self.arm.armed = True
        self._event("armed")

    def do_start(self):
        if not self.arm.armed:
            self._event("start_refused", reason="not armed")
            return False
        if self.arm.estop:
            self._event("start_refused", reason="emergency stop latched")
            return False
        self.arm.started, self.arm.paused = True, False
        if self.state == "idle":
            self.state = "running"
        self._event("started")
        return True

    def do_pause(self):
        self.arm.paused = True
        self.robot.stop()
        self._event("paused")

    def do_stop(self):
        self.arm.started = False
        self.robot.stop()
        self._event("stopped")
        if self.state not in TERMINAL:
            self.state = "idle"

    def do_estop(self):
        self.arm.estop = True
        self.arm.started = False
        self.arm.armed = False
        self.robot.stop()
        self.state = "estop"
        self._event("emergency_stop")

    def _event(self, name, **kw):
        self.events.append({"i": self.i, "t": self.robot.now(), "event": name, **kw})

    # ------------------------------------------------------------------ gate
    def _general_reasons(self, est, hard_only: bool = False) -> list[str]:
        s = self.cfg.safety
        r = []
        if not self.arm.armed:
            r.append("not ARMED")
        if not self.arm.started:
            r.append("not STARTED")
        if self.arm.paused:
            r.append("paused")
        if self.arm.estop:
            r.append("emergency stop latched")
        h = self.robot.health()
        if not h.link_ok or h.link_age_s is None or h.link_age_s > s.max_comm_age_s:
            r.append("robot link lost or stale")
        if h.estop:
            r.append("robot reports emergency stop")
        if est.tracking != "tracking":
            r.append(f"pose {est.tracking}")
        elif not est.map_valid:
            r.append("SLAM map not valid (Map Validity)")
        if est.scale_status != "metric":
            r.append(f"pose scale {est.scale_status}: metre-based motion not allowed")
        if est.pose is not None:
            k = 2.0 if hard_only else 1.0  # re-anchoring may continue up to twice the soft limit
            if est.pose.pos_sigma > s.max_pos_sigma_m * k:
                r.append(f"{UNC}position uncertainty {est.pose.pos_sigma:.2f} m > {s.max_pos_sigma_m * k:.2f}")
            if math.degrees(est.pose.h_sigma) > s.max_heading_sigma_deg * k:
                r.append(f"{UNC}heading uncertainty {math.degrees(est.pose.h_sigma):.1f} deg > {s.max_heading_sigma_deg * k:.0f}")
            if est.confidence < self.cfg.min_loc_confidence / k:
                r.append(f"{UNC}localisation confidence {est.confidence:.2f} < {self.cfg.min_loc_confidence / k:.2f}")
        return r

    def _read_range(self, pose: Pose2D | None):
        rd = self.robot.read_range()
        self.last_range = rd
        if pose is not None:
            p = Pose2D(rd.t, pose.x, pose.y, pose.h, pose.pos_sigma, pose.h_sigma)
            self.map.add_range(RawRange(rd.t, rd.range_m, rd.valid, rd.reason), p)
        return rd

    def _record(self, cmd, out, reasons, est):
        self.current_command = cmd
        self.log.append(StepRecord(self.i, self.robot.now(), self.state, cmd, out.to_dict() if out else None,
                                   list(reasons), est.pose.to_dict() if est and est.pose else None,
                                   est.tracking if est else "?"))

    # ------------------------------------------------------------------ main step
    def tick(self) -> str:
        if self.state in TERMINAL:
            return self.state
        self.i += 1
        if self.i > self.cfg.max_iterations:
            return self._finish("failed", "iteration budget exhausted")
        if self.arm.estop:
            self.state = "estop"
            return self.state
        if not self.arm.started or self.arm.paused:
            self.last_reasons = ["not STARTED" if not self.arm.started else "paused"]
            return self.state
        est = self.pose_src.estimate()
        if hasattr(self.pose_src, "take_correction") and self.pose_src.take_correction():
            info = self.map.rebuild(self.pose_src.pose_at)
            self._event("map_rebuilt_after_pose_correction", **info)
        if est.pose is not None:
            self.map.add_footprint(est.pose)
            self.traj.append(est.pose.to_dict())
        h = self.robot.health()
        if not h.link_ok:
            self.state = "halted_link"
            self.robot.stop()
            self.lost_ticks += 1
            self._record(None, None, ["robot link lost"], est)
            if self.lost_ticks > self.cfg.relocalize_timeout_ticks:
                return self._finish("failed", "robot link lost")
            return self.state

        # ---------------- SLAM initialisation (no pose yet)
        if est.tracking == "initializing":
            return self._init_step(est)
        # ---------------- lost: stop and wait for relocalisation
        if est.tracking != "tracking":
            if self.state != "relocalize":
                self.robot.stop()
                self._event("tracking_lost_stop")
            self.state = "relocalize"
            self.lost_ticks += 1
            if self.cfg.allow_lost_recovery_turn and self.lost_ticks >= 2 and self._spin_safe_here():
                out = self.robot.turn(math.radians(30))
                self._record({"kind": "turn", "deg": 30, "why": "lost: look at mapped texture"}, out,
                             [f"pose {est.tracking}"], est)
                if out.status != "completed":
                    return self._motion_failed(out)
            else:
                self._record({"kind": "stop"}, None, [f"pose {est.tracking}"], est)
            if self.lost_ticks > self.cfg.relocalize_timeout_ticks:
                return self._finish("failed", "relocalisation did not succeed in time")
            return self.state
        if self.state == "relocalize":
            self._event("relocalised_resume")
        self.lost_ticks = 0

        reasons = self._general_reasons(est)
        if reasons and all(x.startswith(UNC) for x in reasons) and self.sweeps_at:
            hard = self._general_reasons(est, hard_only=True)
            if not hard:
                # only the pose uncertainty is too high: drive back to an earlier observation spot (known free space,
                # forward range still checked) so that the SLAM front end can relocalise / close the loop
                if self.reanchor is None:
                    self.reanchor = self._pick_reanchor(est.pose)
                    self._event("reanchor_start", target=self.reanchor, reasons=reasons)
                reasons = []
            else:
                reasons = hard
        elif not reasons and self.reanchor is not None:
            self._event("reanchor_done", target=self.reanchor)
            self.reanchor = None
        self.last_reasons = reasons
        if reasons:
            self.state = "blocked_safety"
            self._record(None, None, reasons, est)
            self.blocked_ticks += 1
            if self.blocked_ticks > self.cfg.max_blocked_ticks:
                return self._finish("failed", "safety gate kept refusing motion: " + "; ".join(reasons))
            return self.state
        self.blocked_ticks = 0
        pose = est.pose

        # ---------------- observation sweep
        if self.observe_left_deg > 0 or self.gap_fill is not None:
            self.state = "observe"
            self._read_range(pose)
            self.sweep_headings.append(pose.h)
            if self.observe_left_deg > 0:
                step = min(self.cfg.scan_step_deg, self.observe_left_deg)
                self.observe_left_deg -= step
                why = "observe"
                if self.observe_left_deg <= 0 and step_total_is_full(self.cfg):
                    self.gap_fill = 0
            else:
                # sweep coverage from the MEASURED headings: fill gaps wider than the free wedge (turn error, slip)
                gap = largest_gap(self.sweep_headings)
                wedge = 2 * self.cfg.sensor.beam_half_deg * self.cfg.sensor.free_wedge_frac
                if gap is None or math.degrees(gap[1]) <= wedge or self.gap_fill >= 6:
                    self.sweeps_at.append((pose.x, pose.y))
                    self.map.add_footprint(pose, self.cfg.robot.spin_radius_m)
                    self._event("sweep_done", readings=len(self.sweep_headings), extra_turns=self.gap_fill,
                                largest_gap_deg=None if gap is None else round(math.degrees(gap[1]), 1))
                    self.gap_fill = None
                    self.sweep_headings = []
                    return self.state
                self.gap_fill += 1
                target = gap[0] + gap[1] / 2
                step = math.degrees(wrap(target - pose.h)) % 360  # left turns only
                why = "observe: fill gap"
            if step <= 0.5:
                return self.state
            if step > self.cfg.safety.max_turn_deg:
                step = self.cfg.safety.max_turn_deg
            out = self.robot.turn(math.radians(step))
            self._record({"kind": "turn", "deg": round(step, 1), "why": why}, out, [], est)
            if out.status != "completed":
                return self._motion_failed(out)
            return self.state

        # ---------------- select frontier
        conf = est.confidence
        ev = evaluate(self.map, (pose.x, pose.y), self.cfg, conf, self.blacklist, observed_from=self.sweeps_at)
        self.last_eval = ev
        if self.reanchor is not None:
            return self._go_to(est, pose, ev, self.map.cell(*self.reanchor), self.reanchor, "re-anchor")
        if ev["status"] != "selected":
            fr = ev["frontiers"]
            detail = {"unreachable": sum(f.status == "unreachable" for f in fr),
                      "map_boundary": sum(f.status == "map_boundary" for f in fr),
                      "blacklisted": sum(f.status == "blacklisted" for f in fr),
                      "observed_from_here": sum(f.status == "observed_from_here" for f in fr)}
            if ev["status"] == "no_frontier":
                return self._finish("completed", "no frontier left in the observed map", **detail)
            if detail["unreachable"]:
                return self._finish("blocked", "frontiers remain but none is reachable through known-free space "
                                    "wide enough for the robot", **detail)
            return self._finish("completed_candidate", "no reachable frontier: the remaining ones were already observed "
                                "from their goal, failed repeatedly, or lie on the grid border", **detail)
        f = ev["selected"]
        key = (round(f.goal_xy[0], 2), round(f.goal_xy[1], 2))
        if self.goal is None or self.goal.goal_xy != f.goal_xy:
            self.goal = f
            self.goal_best_d = math.inf
            self.no_progress = 0
            self.goal_attempts[key] = self.goal_attempts.get(key, 0) + 1
        d_goal = math.hypot(f.goal_xy[0] - pose.x, f.goal_xy[1] - pose.y)
        if d_goal <= self.cfg.goal_tolerance_m:
            self._event("goal_reached", goal=f.goal_xy)
            self.visited_goals.append(f.goal_xy)
            self.goal = None
            self.observe_left_deg = self.cfg.scan_total_deg
            return self._observe_now(est)
        if d_goal < self.goal_best_d - 0.01:
            self.goal_best_d = d_goal
            self.no_progress = 0
        else:
            self.no_progress += 1
            if self.no_progress >= self.cfg.max_no_progress_steps:
                self.blacklist.append(f.goal_xy)
                self._event("goal_blacklisted", goal=f.goal_xy, reason="no progress")
                self.goal = None
                return self.state
        return self._go_to(est, pose, ev, f.goal_cell, f.goal_xy, "frontier")

    def _spin_safe_here(self) -> bool:
        """Last known position is a traversable cell (obstacles inflated by the spin radius)."""
        if not self.traj:
            return False
        from .frontier import traversable
        p = self.traj[-1]
        cy, cx = self.map.cell(p["x"], p["y"])
        tr = traversable(self.map.classes(), self.cfg.inflation_m / self.cfg.resolution_m)
        return self.map.inside(cy, cx) and bool(tr[cy, cx] or self._near_sweep(p))

    def _near_sweep(self, p) -> bool:
        return any(math.hypot(p["x"] - x, p["y"] - y) < 0.03 for x, y in self.sweeps_at)

    def _pick_reanchor(self, pose):
        """Earliest sweep spot (most likely to be well anchored in the map) that is at least 0.3 m away."""
        far = [p for p in self.sweeps_at if math.hypot(p[0] - pose.x, p[1] - pose.y) >= 0.3]
        return (far or self.sweeps_at)[0]

    def _go_to(self, est, pose, ev, goal_cell, goal_xy, why):
        if why == "re-anchor":
            if math.hypot(goal_xy[0] - pose.x, goal_xy[1] - pose.y) <= self.cfg.goal_tolerance_m:
                # arrived; the pose source did not correct -> look around once, then give up re-anchoring
                self.reanchor_tries += 1
                if self.reanchor_tries > 2:
                    return self._finish("failed", "pose uncertainty stayed high after returning to a known place")
                self.observe_left_deg = self.cfg.scan_total_deg
                self.state = "observe"
                return self.state
            if not np.isfinite(ev["dist"][goal_cell]):
                return self._finish("failed", "pose uncertainty high and no known-free path back to an anchored place")
        plan = next_step(self.map, pose, goal_cell, ev["dist"], ev["trav"], self.cfg.safety.max_step_m, ev["turn_ok"])
        self.last_plan = plan
        if plan is None:
            if why == "re-anchor":
                return self._finish("failed", "no path back to an anchored place")
            self.blacklist.append(goal_xy)
            self._event("goal_blacklisted", goal=goal_xy, reason="no path")
            self.goal = None
            return self.state
        dh = wrap(plan["bearing"] - pose.h)
        if abs(math.degrees(dh)) > 10:
            self.state = "turn"
            ang = self._choose_turn(dh, pose, ev["turn_ok"])
            ang = max(-math.radians(self.cfg.safety.max_turn_deg), min(math.radians(self.cfg.safety.max_turn_deg), ang))
            out = self.robot.turn(ang)
            self._record({"kind": "turn", "deg": round(math.degrees(ang), 1), "why": "face path"}, out, [], est)
            if out.status != "completed":
                return self._motion_failed(out)
            return self.state
        # ---------------- forward step behind the range check
        rd = self._read_range(pose)
        if not rd.valid:
            self.state = "observe"
            self._record(None, None, [f"forward range invalid ({rd.reason}): forward space unverified"], est)
            # look elsewhere: a small left turn and re-plan (no echo is not proof of free space)
            out = self.robot.turn(math.radians(self.cfg.scan_step_deg))
            self._record({"kind": "turn", "deg": self.cfg.scan_step_deg, "why": "no echo ahead"}, out, [], est)
            self.no_progress += 1
            return self.state
        allow = self.cfg.safety.forward_allowance(rd.range_m, self.cfg.robot, self.cfg.sensor)
        step = min(plan["distance"], allow)
        if step < self.cfg.safety.min_step_m:
            self.state = "observe"
            self._record(None, None, [f"obstacle ahead: range {rd.range_m:.2f} m allows {allow:.3f} m"], est)
            self.no_progress += 1
            self.observe_left_deg = 90.0  # look around: the map now knows the obstacle, re-plan after
            return self.state
        self.state = "move"
        out = self.robot.forward(step)
        self._record({"kind": "forward", "m": round(step, 3), "range_m": round(rd.range_m, 3),
                      "allowance_m": round(allow, 3)}, out, [], est)
        if out.status != "completed":
            return self._motion_failed(out)
        return self.state

    def _motion_failed(self, out):
        self._event("motion_failed", error=out.error)
        if out.error == "collision":
            return self._finish("failed", "collision (simulation)")
        if out.error in ("robot_unreachable", "emergency_stop"):
            self.robot.stop()
            return self._finish("failed" if out.error == "robot_unreachable" else "estop", out.error)
        if out.error == "safety_stop":
            # firmware stopped below 15 cm: the map missed an obstacle; look around before re-planning
            self.observe_left_deg = 90.0
        return self.state

    def _observe_now(self, est):
        self.state = "observe"
        return self.state

    def _choose_turn(self, dh, pose, trav) -> float:
        """Right turns shift the body sideways (measured). Use one only if the shifted footprint is traversable."""
        if dh >= 0 or not self.cfg.prefer_left_turns:
            return dh
        if abs(math.degrees(dh)) <= self.cfg.max_right_turn_deg:
            # small right turn: the measured sideways shift must land on a traversable cell
            shift = self.cfg.robot.right_turn_shift_m_per_rad * abs(dh)
            sx, sy = pose.x - math.sin(pose.h) * shift, pose.y + math.cos(pose.h) * shift
            cy, cx = self.map.cell(sx, sy)
            if self.map.inside(cy, cx) and trav[cy, cx]:
                return dh
        return min(math.radians(self.cfg.safety.max_turn_deg), 2 * math.pi + dh)  # turn left instead, in steps

    def _init_step(self, est):
        self.state = "init_slam"
        if not self.arm.allow_init_steps:
            self.last_reasons = ["SLAM not initialised; initialisation steps not approved"]
            self._record(None, None, self.last_reasons, est)
            return self._finish("failed", "SLAM not initialised and initialisation steps not approved")
        base = [r for r in self._general_reasons(est) if not r.startswith("pose ")
                and not r.startswith("SLAM map") and "scale" not in r]
        if base:
            self._record(None, None, base, est)
            self.state = "blocked_safety"
            return self.state
        if self.init_travel >= self.cfg.safety.max_init_travel_m:
            self.robot.stop()
            return self._finish("failed", f"SLAM did not initialise within {self.cfg.safety.max_init_travel_m} m")
        rd = self._read_range(None)
        if not rd.valid:
            out = self.robot.turn(math.radians(self.cfg.scan_step_deg))
            self._record({"kind": "turn", "deg": self.cfg.scan_step_deg, "why": "init: no echo"}, out,
                         ["init: forward space unverified"], est)
            return self.state
        allow = self.cfg.safety.forward_allowance(rd.range_m, self.cfg.robot, self.cfg.sensor)
        step = min(0.03, allow)
        if step < self.cfg.safety.min_step_m:
            out = self.robot.turn(math.radians(self.cfg.scan_step_deg))
            self._record({"kind": "turn", "deg": self.cfg.scan_step_deg, "why": "init: obstacle"}, out, [], est)
            return self.state
        out = self.robot.forward(step)
        self.init_travel += step
        self._record({"kind": "forward", "m": step, "why": "init parallax", "range_m": round(rd.range_m, 3)}, out, [], est)
        return self.state

    def _finish(self, state, reason, **kw):
        self.robot.stop()
        self.state = state
        self.result = {"state": state, "reason": reason, **kw}
        self._event("finished", state=state, reason=reason, **kw)
        return state

    # ------------------------------------------------------------------ snapshot for API / dashboard
    def snapshot(self, with_grid=True) -> dict:
        ev = self.last_eval
        d = {"state": self.state, "result": self.result, "iteration": self.i, "arming": self.arm.to_dict(),
             "reasons": self.last_reasons, "current_command": self.current_command,
             "last_range": self.last_range.to_dict() if self.last_range else None,
             "trajectory": self.traj[-2000:], "visited_goals": self.visited_goals, "blacklist": self.blacklist,
             "goal": self.goal.to_dict(self.map) if self.goal else None,
             "plan": {"path": self.last_plan["path"], "target": self.last_plan["target_xy"]} if self.last_plan else None,
             "frontiers": [f.to_dict(self.map) for f in ev["frontiers"]] if ev else [],
             "events": self.events[-30:], "reanchor": self.reanchor, "map_rebuilds": self.map.rebuilds,
             "rejected_ranges": self.map.rejected, "observations": len(self.map.ranges),
             "robot_adapter": getattr(self.robot, "name", "?"), "real_robot": bool(getattr(self.robot, "real", False))}
        if with_grid:
            d["grid"] = self.map.grid.to_dict()
        return d

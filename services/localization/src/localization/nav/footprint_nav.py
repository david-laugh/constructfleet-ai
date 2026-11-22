"""Footprint-safe A* (opt-in "footprint" safety profile): plan on the grid, then PROVE the plan with the real body.

Problem (2026-11-21 review, 1.2 m x 1.8 m field): the baseline grid A* keeps the robot CENTRE 0.083 m from obstacle
CELLS. Measured against the exact shapes a continuous path may come within ~0.048 m (half a cell diagonal is lost),
which is less than the half body width 0.063 m; and the planner never looks at heading, the 0.237 m body length or
the in-place turns the waypoint follower makes. The safety checker then vetoes steps the planner thought were fine
(and, with the two-disc body model, it misses the box corners and sides).

This module, used only when asked for (baseline A* / MARL runs are unchanged):

1. FootprintGrid      the same NavGrid, but cell classes from the EXACT distance (body_geometry.ExactObstacles) between
                      the cell centre and the blueprint shapes, not from dilated 5 cm cells:
                        inflated (not traversable)   clearance < half body width + lateral_margin_m
                        turn_restricted (penalty)    clearance < turn radius + turn_margin_m
                      where turn radius = max(body corner radius 0.134 m, RobotSpec spin radius 0.145 m). Map cells
                      without an exact shape (shared-map observations, dynamic obstacles) count as 5 cm squares.
2. rollout_follow()   drives the REAL A* follower (controllers.AStarNavigationController decision rule) over the plan
                      with the deterministic motion model: the macro-actions the robot would actually take.
3. check_rollout()    sweeps the 237 x 126 mm body through every macro-action (1 cm / 1 deg) against the exact shapes
                      and the field edge: body contacts while moving, contacts while turning, clearance violations.
4. plan_footprint_safe()  plan -> rollout -> check; on a violation the place where it happened is blocked for the
                      planner and the plan is redone (at most max_repairs times). If no plan passes, the answer is
                      NO_PATH with the reason - a path is never forced through.

Limits (stated, not hidden): the rollout keeps the SYSTEMATIC motion biases of the active motion model (overshoot,
lateral drift, right-turn shift) but not the random parts (turn error, stop slip) nor pose error; real execution
needs the runtime safety checker and the firmware ultrasonic stop as before. Grid inflation alone does not capture the
non-holonomic body: the rollout check is what makes the guarantee, for the follower as it is today.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from types import SimpleNamespace

import numpy as np

from localization.explore.config import RobotSpec

from .astar import AStarConfig, plan_on_grid
from .body_geometry import BodyModel, ExactObstacles, exact_sonar
from .collision import CollisionValidator, Footprint
from .controllers import AStarFollowConfig, AStarNavigationController
from .grid import FREE, INFLATED, KEEP_OUT, OCCUPIED, TURN_RESTRICTED, GridConfig, NavGrid, PlanResult
from .motion import MotionConfig, MotionModel


@dataclass
class FootprintConfig:
    lateral_margin_m: float = 0.02  # same nominal reserve as GridConfig.inflation_margin_m (ASSUMED)
    turn_margin_m: float = 0.02  # same as the baseline turn_radius margin (ASSUMED)
    required_clearance_m: float = 0.01  # exact body clearance every swept pose must keep (= SafetyConfig.margin_m)
    goal_tolerance_m: float = 0.12  # rollout ends here (= EnvConfig.goal_tolerance_m)
    max_repairs: int = 12
    repair_radius_m: float = 0.05  # blocked disc around a violating spot (one grid cell around it)
    max_actions: int = 400
    predict_ultrasonic: bool = True  # follower reacts to the PREDICTED ultrasonic (simulate_sonar on the known map)

    @property
    def turn_radius_m(self) -> float:
        return max(BodyModel().circumradius, RobotSpec.spin_radius_m)

    def to_dict(self) -> dict:
        return {"lateral_margin_m": self.lateral_margin_m, "turn_margin_m": self.turn_margin_m,
                "required_clearance_m": self.required_clearance_m, "goal_tolerance_m": self.goal_tolerance_m,
                "max_repairs": self.max_repairs, "repair_radius_m": self.repair_radius_m,
                "turn_radius_m": round(self.turn_radius_m, 4), "body": "237 x 126 mm rectangle (RobotSpec)",
                "margins_provenance": "assumed"}


# ---------------------------------------------------------------------------------------------- grid
class FootprintGrid(NavGrid):
    """NavGrid with cell classes from exact distances to the blueprint shapes (see module docstring)."""

    def __init__(self, blueprint, cfg: GridConfig | None = None, fcfg: FootprintConfig | None = None,
                 exact: ExactObstacles | None = None):
        self.fcfg = fcfg or FootprintConfig()
        self.body = BodyModel()
        self.exact_static = exact or ExactObstacles.from_blueprint(blueprint)
        self._static_clear = None
        super().__init__(blueprint, cfg)

    @classmethod
    def from_grid(cls, g: NavGrid, fcfg: FootprintConfig | None = None) -> "FootprintGrid":
        """Same blueprint, dynamic obstacles and observed cells as `g` (e.g. a planning_view of the shared map)."""
        fg = cls(g.bp, g.cfg, fcfg)
        fg.dynamic = dict(g.dynamic)
        fg.dynamic_revision = g.dynamic_revision
        fg.observed = g.observed.copy()
        fg.rebuild()
        return fg

    def _compute_classes(self) -> np.ndarray:
        if self._static_clear is None:
            pts = np.c_[self._cx.ravel(), self._cy.ravel()]
            self._static_clear = self.exact_static.point_clearance(pts).reshape(self._cx.shape)
        clear = self._static_clear
        extra = (self._dynamic_mask() | self.observed) & ~self.static
        if extra.any():
            cells = ExactObstacles.from_blueprint(_EmptyBP(self.bp), cells=extra, resolution_m=self.cfg.resolution_m)
            clear = np.minimum(clear, cells.point_clearance(np.c_[self._cx.ravel(), self._cy.ravel()])
                               .reshape(self._cx.shape))
        f = self.fcfg
        lethal_r = self.body.half_width + f.lateral_margin_m
        turn_r = f.turn_radius_m + f.turn_margin_m
        ed = self._edge_distance()
        cls = np.full((self.ny, self.nx), FREE, np.uint8)
        turn = clear < turn_r
        lethal = clear < lethal_r
        if self.cfg.boundary_is_obstacle:
            turn |= ed < turn_r
            lethal |= ed < lethal_r
        cls[turn] = TURN_RESTRICTED
        cls[lethal] = INFLATED
        cls[self.static | self._dynamic_mask() | self.observed | (clear <= 0.0)] = OCCUPIED
        cls[self.keepout] = KEEP_OUT
        return cls

    def exact_obstacles(self) -> ExactObstacles:
        """Blueprint shapes + (dynamic | observed) cells as squares: what a check of this grid's world uses."""
        extra = (self._dynamic_mask() | self.observed) & ~self.static
        if not extra.any():
            return self.exact_static
        cells = ExactObstacles.from_blueprint(_EmptyBP(self.bp), cells=extra, resolution_m=self.cfg.resolution_m)
        return ExactObstacles(self.exact_static.polygons + cells.polygons, list(self.exact_static.circles),
                              self.bp.width_m, self.bp.height_m)


class _EmptyBP:
    def __init__(self, bp):
        self.width_m, self.height_m = bp.width_m, bp.height_m
        self.obstacles, self.objects, self.zones = [], [], []


# ---------------------------------------------------------------------------------------------- rollout
@dataclass
class RolloutStep:
    action: str
    kind: str  # move | turn | stop
    start: tuple
    end: tuple
    min_clearance_m: float = math.inf
    min_edge_m: float = math.inf
    nearest: str | None = None
    worst_pose: tuple | None = None
    ex: object = field(default=None, repr=False)  # motion.ActionExecution (for the body sweep)


@dataclass
class Rollout:
    steps: list = field(default_factory=list)
    arrived: bool = False
    final_pose: tuple | None = None
    reason: str = ""
    stop: dict | None = None  # ultrasonic STOP predicted on the way (the follower would halt and re-plan there)

    @property
    def travel_m(self) -> float:
        return sum(math.dist(s.start[:2], s.end[:2]) for s in self.steps if s.kind == "move")


def rollout_follow(plan: PlanResult, start_pose, goal, follow: AStarFollowConfig | None = None,
                   motion: MotionConfig | None = None, tol_m: float = 0.12, max_actions: int = 400,
                   robot_id: str = "mechdog-01", sonar_fn=None) -> Rollout:
    """The macro-actions the baseline A* follower takes on `plan`, executed with the deterministic motion model.
    sonar_fn(pose) -> metres | None: PREDICTED forward ultrasonic reading on the known map; the follower then reacts
    to it exactly as at runtime (20 -> 10 cm step, STOP when something is closer than the firmware stop + 10 cm)."""
    # Deterministic: the SYSTEMATIC part of the motion model is kept (forward overshoot bias, lateral drift per m,
    # right-turn centre shift - the same biases the runtime safety checker predicts with); only the random parts
    # (std's) are dropped. With the default MotionConfig all of them are zero.
    m = motion or MotionConfig()
    motion = replace(m, noise=replace(m.noise, forward_scale_std=0.0, turn_err_std_deg=0.0, stop_slip_std_deg=0.0))
    ctl = AStarNavigationController(follow=follow)
    ctl.reset(SimpleNamespace(cfg=SimpleNamespace(motion=motion), possible_agents=[robot_id]))
    st = ctl.r[robot_id]
    goal = (float(goal[0]), float(goal[1]))
    st.update(plan=plan, version=0, goal=goal, wp=1)
    mm = MotionModel(motion)
    pose = tuple(float(v) for v in start_pose)
    out = Rollout(final_pose=pose)
    stops = 0
    t = 0.0
    for _ in range(max_actions):
        if math.dist(pose[:2], goal) <= tol_m:
            out.arrived, out.reason = True, "goal reached"
            break
        sonar = sonar_fn(pose) if sonar_fn is not None else None
        view = SimpleNamespace(pose=pose, loc_status="localized", goal=goal, shared_version=0, sonar_m=sonar,
                               teammates={}, base=None, known=None, pose_age_s=0.0)
        d = ctl._decide_one(robot_id, view)
        ex = mm.start(d.action, pose, t)
        if ex.spec.kind == "stop":
            if str(d.meta.get("reason", "")).startswith("ultrasonic"):
                out.stop = {"kind": "ultrasonic_stop", "pose": pose, "sonar_m": sonar,
                            "reason": d.meta.get("reason")}
                out.reason = f"follower stops: {d.meta.get('reason')}"
                break
            stops += 1
            if stops >= 3:
                out.reason = f"follower stops: {d.meta.get('reason')}"
                break
            continue
        stops = 0
        out.steps.append(RolloutStep(ex.spec.name, ex.spec.kind, pose, ex.end, ex=ex))
        t = ex.end_t
        pose = ex.end
    else:
        out.reason = f"not at the goal after {max_actions} macro-actions"
    out.final_pose = pose
    return out


@dataclass
class RolloutCheck:
    ok: bool
    body_contacts: int  # move actions whose swept body touches an obstacle
    rotation_contacts: int  # turn actions whose swept body touches an obstacle
    boundary_exits: int  # actions whose body leaves the field
    ultrasonic_stops: int  # predicted ultrasonic STOP on the way (follower halts, marks an obstacle, re-plans)
    clearance_violations: int  # actions closer than required_clearance_m (but not touching)
    min_clearance_m: float
    min_edge_m: float
    first_violation: dict | None
    arrived: bool
    actions: int
    turns: int
    travel_m: float

    def to_dict(self) -> dict:
        d = dict(self.__dict__)
        d["min_clearance_m"] = None if not math.isfinite(self.min_clearance_m) else round(self.min_clearance_m, 4)
        d["min_edge_m"] = None if not math.isfinite(self.min_edge_m) else round(self.min_edge_m, 4)
        d["travel_m"] = round(self.travel_m, 3)
        return d


def check_rollout(ro: Rollout, exact: ExactObstacles, body: BodyModel | None = None,
                  required_clearance_m: float = 0.01) -> RolloutCheck:
    body = body or BodyModel()
    body_c = rot_c = edge_c = viol = 0
    first = None
    mn, me = math.inf, math.inf
    for i, s in enumerate(ro.steps):
        sweep = np.asarray(s.ex.sweep(step_m=0.01, step_rad=math.radians(1.0)), float)
        clr, who = exact.body_clearance(body, sweep)
        edge = exact.edge_clearance(body, sweep)
        k = int(np.argmin(clr)) if len(clr) else 0
        s.min_clearance_m, s.nearest, s.worst_pose = float(clr[k]), who[k], tuple(sweep[k])
        s.min_edge_m = float(edge.min())
        mn, me = min(mn, s.min_clearance_m), min(me, s.min_edge_m)
        kind = None
        if s.min_clearance_m <= 0.0:
            kind = "rotation_contact" if s.kind == "turn" else "body_contact"
            if s.kind == "turn":
                rot_c += 1
            else:
                body_c += 1
        if s.min_edge_m < 0.0:
            edge_c += 1
            kind = kind or "boundary_exit"
        if kind is None and s.min_clearance_m < required_clearance_m:
            viol += 1
            kind = "clearance"
        if kind and first is None:
            j = int(np.argmin(edge)) if kind == "boundary_exit" else k
            first = {"action_index": i, "action": s.action, "kind": kind, "obstacle": s.nearest,
                     "clearance_m": round(s.min_clearance_m, 4), "edge_m": round(s.min_edge_m, 4),
                     "pose": [round(float(v), 4) for v in sweep[j]], "start": [round(float(v), 4) for v in s.start]}
    us = 0
    if ro.stop is not None:
        us = 1
        if first is None:
            p = ro.stop["pose"]
            first = {"action_index": len(ro.steps), "action": "STOP", "kind": "ultrasonic_stop", "obstacle": None,
                     "clearance_m": None, "edge_m": None, "sonar_m": ro.stop["sonar_m"],
                     "pose": [round(float(v), 4) for v in p], "start": [round(float(v), 4) for v in p]}
    ok = first is None and ro.arrived
    return RolloutCheck(ok, body_c, rot_c, edge_c, us, viol, mn, me, first, ro.arrived, len(ro.steps),
                        sum(1 for s in ro.steps if s.kind == "turn"), ro.travel_m)


# ---------------------------------------------------------------------------------------------- planner
@dataclass
class SafePlan:
    plan: PlanResult
    check: RolloutCheck | None
    repairs: list = field(default_factory=list)  # [{"at": [x, y], "kind", "obstacle"}]
    attempts: int = 0

    @property
    def ok(self) -> bool:
        return self.plan.ok and self.check is not None and self.check.ok


def plan_footprint_safe(grid: NavGrid, start_pose, goal, fcfg: FootprintConfig | None = None,
                        astar: AStarConfig | None = None, follow: AStarFollowConfig | None = None,
                        motion: MotionConfig | None = None, plan_start=None, plan_goal=None) -> SafePlan:
    """Plan on a FootprintGrid of `grid` and keep re-planning around violating spots until the follower's macro-action
    rollout keeps the body clear. Returns a failed PlanResult (NO_PATH / START_BLOCKED / GOAL_BLOCKED ...) when no
    plan passes; plan.ok is then False and the reason says why.
    plan_start / plan_goal: grid points to plan between when the real start / goal are not on a traversable cell
    (snapped like the baseline controller does); the real pose / goal become the first / last waypoint and the rollout
    always starts from the real pose."""
    fcfg = fcfg or FootprintConfig()
    astar = astar or AStarConfig(turn_restricted_penalty=2.0)  # = AStarNavigationController default
    fg = grid if isinstance(grid, FootprintGrid) else FootprintGrid.from_grid(grid, fcfg)
    exact = fg.exact_obstacles()  # the KNOWN world (blueprint shapes + observed cells), before any repair
    body = BodyModel()
    sx, sy, syaw = (float(v) for v in start_pose)
    goal = (float(goal[0]), float(goal[1]))

    def sonar_fn(pose):  # predicted reading: same cone as the simulated sensor, exact shapes of the known world
        return exact_sonar(exact, pose)

    repairs: list = []
    blocked = fg.observed.copy()
    last_check = None
    escape = None  # straight-ahead point from which the first turn is body-safe (see _escape_point)
    for attempt in range(1, fcfg.max_repairs + 2):
        ps = escape if escape is not None else (tuple(plan_start) if plan_start is not None else (sx, sy))
        pg = tuple(plan_goal) if plan_goal is not None else goal
        res = plan_on_grid(fg, ps, pg, astar, start_yaw=syaw)
        if not res.ok:
            if repairs:
                res.reason = (f"{res.reason}; {len(repairs)} body-unsafe spot(s) of earlier plans blocked "
                              f"({', '.join(sorted({r['kind'] for r in repairs}))})")
            return SafePlan(res, last_check, repairs, attempt)
        wps = list(res.waypoints)
        if math.dist(ps, (sx, sy)) > 1e-6:
            wps = [(sx, sy)] + wps
        if math.dist(pg, goal) > 1e-6:
            wps = wps + [goal]
        res.waypoints = wps
        res.length_m = sum(math.dist(wps[i], wps[i + 1]) for i in range(len(wps) - 1))
        ro = rollout_follow(res, (sx, sy, syaw), goal, follow, motion, fcfg.goal_tolerance_m, fcfg.max_actions,
                            sonar_fn=sonar_fn if fcfg.predict_ultrasonic else None)
        chk = check_rollout(ro, exact, body, fcfg.required_clearance_m)
        last_check = chk
        res.warnings = [w for w in res.warnings if not w.startswith("grid path only")] + [
            "footprint profile: follower macro-actions checked with the 237 x 126 mm body against exact shapes and "
            "the predicted ultrasonic (deterministic motion; drift / pose error are NOT covered)"]
        if escape is not None:
            res.warnings.append(f"straight-ahead escape waypoint {tuple(round(v, 3) for v in escape)}: the first "
                                "turn is made there, not at the start")
        if chk.ok:
            res.planner = f"{res.planner}+footprint"
            return SafePlan(res, chk, repairs, attempt)
        fv = chk.first_violation
        if fv is None:  # follower did not arrive and nothing was violated (e.g. it keeps stopping)
            res.ok, res.error_code = False, "NO_PATH"
            res.reason = f"follower cannot complete the plan: {ro.reason}"
            return SafePlan(res, chk, repairs, attempt)
        at = fv["start"] if fv["action"].startswith("TURN") or fv["kind"] == "ultrasonic_stop" else fv["pose"]
        near_start = math.hypot(at[0] - sx, at[1] - sy) < fcfg.repair_radius_m + 0.03
        if near_start and escape is None:
            escape = _escape_point(exact, body, (sx, sy, syaw), fcfg)
            if escape is not None:
                continue
        if near_start:
            res.ok, res.error_code = False, "NO_PATH"
            what = ("the predicted ultrasonic stops the robot right at the start"
                    if fv["kind"] == "ultrasonic_stop" else
                    f"{fv['kind']} with {fv['obstacle']} (clearance {fv['clearance_m']} m)")
            res.reason = (f"no body-safe first move from the start: {what}; no straight-ahead point lets it turn "
                          "safely. Move / turn the robot by hand or choose another start")
            return SafePlan(res, chk, repairs, attempt)
        repairs.append({"at": [round(at[0], 3), round(at[1], 3)], "kind": fv["kind"], "obstacle": fv["obstacle"],
                        "action": fv["action"]})
        blocked |= ((fg._cx - at[0]) ** 2 + (fg._cy - at[1]) ** 2) <= fcfg.repair_radius_m ** 2
        fg.set_observed_obstacles(blocked)
    res = PlanResult(False, "NO_PATH", f"no body-safe plan after {fcfg.max_repairs} repairs "
                                       f"({', '.join(sorted({r['kind'] for r in repairs}))})",
                     planner=f"astar-{astar.connectivity}+footprint", map_version=fg.version())
    return SafePlan(res, last_check, repairs, fcfg.max_repairs + 1)


def turn_clearance(exact: ExactObstacles, body: BodyModel, x: float, y: float) -> float:
    """Smallest exact clearance of a full in-place turn at (x, y) (field edge included as a wall)."""
    poses = np.array([(x, y, a) for a in np.radians(np.arange(0.0, 180.0, 2.0))])  # box is symmetric: 180 deg
    clr, _ = exact.body_clearance(body, poses)
    return float(min(clr.min(), exact.edge_clearance(body, poses).min()))


def _escape_point(exact: ExactObstacles, body: BodyModel, start, fcfg: FootprintConfig):
    """First point straight AHEAD of the start (5 cm steps, up to 0.4 m) that the body reaches without touching
    anything and where a full turn keeps required_clearance_m. The follower can only drive forward to a waypoint,
    so nothing behind the robot is tried."""
    sx, sy, yaw = start
    c, s = math.cos(yaw), math.sin(yaw)
    for k in range(1, 9):
        d = 0.05 * k
        x, y = sx + d * c, sy + d * s
        line = np.array([(sx + t * c, sy + t * s, yaw) for t in np.arange(0.0, d + 1e-9, 0.01)])
        clr, _ = exact.body_clearance(body, line)
        if clr.min() < fcfg.required_clearance_m or exact.edge_clearance(body, line).min() < 0.0:
            return None
        son = exact_sonar(exact, (sx, sy, yaw))
        if son is None or (son < 0.762 and son - 0.015 < 0.15 + d):
            return None
        if turn_clearance(exact, body, x, y) >= fcfg.required_clearance_m:
            return (round(x, 4), round(y, 4))
    return None


# ---------------------------------------------------------------------------------------------- simulator truth
class ExactCollisionValidator(CollisionValidator):
    """SIMULATOR ONLY. Contacts judged with the 237 x 126 mm box against the EXACT shapes (blueprint + truth-only
    extras) and the field edge; robot-robot as box against box. Records which macro-action kind (move / turn) was
    running at each contact, so body and rotation contacts can be counted separately."""

    def __init__(self, bp, extra: dict, width_m: float, height_m: float):
        self.fp = Footprint(shape="rect")
        self.body = BodyModel()
        self.static_exact = ExactObstacles.from_blueprint(bp)
        self.dynamic_exact = ExactObstacles.from_blueprint(_EmptyBP(bp), extra=dict(extra))
        self.events: list[dict] = []

    def classify(self, pose) -> str | None:
        if self.static_exact.edge_clearance(self.body, [pose])[0] < 0.0:
            return "boundary"
        if self.static_exact.body_clearance(self.body, [pose])[0][0] <= 0.0:
            return "static"
        if (self.dynamic_exact.polygons or self.dynamic_exact.circles) and \
                self.dynamic_exact.body_clearance(self.body, [pose])[0][0] <= 0.0:
            return "dynamic"
        return None

    def run_tick(self, poses: dict, executions: dict, t0: float, t1: float, substeps: int):
        res = super().run_tick(poses, executions, t0, t1, substeps)
        for rid, kinds in res.collisions.items():
            ex = executions.get(rid)
            for k in kinds:
                self.events.append({"t": round(t0, 2), "robot_id": rid, "contact": k.split(":")[0],
                                    "action": None if ex is None else ex.spec.name,
                                    "action_kind": None if ex is None else ex.spec.kind})
        return res

    def counts(self, rid: str) -> dict:
        ev = [e for e in self.events if e["robot_id"] == rid]
        return {"body_contacts": sum(1 for e in ev if e["action_kind"] == "move"),
                "rotation_contacts": sum(1 for e in ev if e["action_kind"] == "turn"),
                "passive_contacts": sum(1 for e in ev if e["action_kind"] not in ("move", "turn"))}


__all__ = ["FootprintConfig", "ExactCollisionValidator", "FootprintGrid", "rollout_follow", "check_rollout", "plan_footprint_safe", "SafePlan",
           "RolloutCheck", "Rollout"]

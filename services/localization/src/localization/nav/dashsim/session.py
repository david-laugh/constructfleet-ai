"""One A* navigation simulation session: plan -> macro-actions -> collision check -> pose update -> goal check.

Reused as is (not modified): MultiRobotNavEnv (marl/env.py), AStarNavigationController (controllers.py), MotionModel /
MotionNoise (motion.py), CollisionValidator + ExecutionSafetyChecker (collision.py), SharedWorldModel (world_model.py),
simulated camera observations (observation.py). Added here, in Part B's own package:

    ScriptedNavEnv      subclass of the env: operator events applied between ticks (obstacle appears / disappears,
                        localization lost, goal change, blueprint version change), optional localization error and
                        pose delay, per-robot goal tolerance, who observed which truth-only obstacle first.
    GuardedAStarController  subclass of the A* controller: STOP when the own pose estimate is older than
                        `max_pose_age_s` (POSE_STALE). The base controller only checks the localization status.
    SimSession          run control (plan / step / run / stop), robot status, end conditions, result records.

Ground truth (true poses, truth-only obstacles) is used ONLY by the simulator (motion, contacts, goal check, display).
The controller gets env.agent_view() (blueprint + shared map + own observations + own pose estimate), never truth.
"""

from __future__ import annotations

import base64
import copy
import json
import math
import time
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path

import numpy as np

from localization.explore.config import RobotSpec

from ..blueprint import parse_blueprint
from ..body_geometry import ExactObstacles, exact_sonar
from ..collision import Footprint
from ..controllers import AStarNavigationController
from ..footprint_nav import ExactCollisionValidator, FootprintConfig, plan_footprint_safe
from ..frames import wrap
from ..grid import NavGrid, parse_blueprint_shape
from ..marl.env import EnvConfig, MultiRobotNavEnv
from ..world_model import planning_view
from ..mission import Mission, clearance_map
from ..motion import MotionConfig, MotionNoise
from ..multisim import ROBOT_IDS
from ..observation import CONFLICT, FREE, OCCUPIED, UNKNOWN, GroundTruth, cells_from_message

LABEL = "SIMULATION - virtual MechDog, no robot moved"
FINAL_STATUSES = ("arrived", "blocked", "failed", "timeout", "localization_lost", "stopped", "rejected")
UI_STATES = ("IDLE", "PLANNING", "EXECUTING", "ARRIVED", "BLOCKED", "FAILED", "STOPPED")
GOAL_CLEARANCE_M = 0.32  # = MissionConfig.goal_clearance_m (ultrasonic stop keeps the centre ~0.28 m from walls)


def measured_motion_noise() -> MotionNoise:
    """MotionNoise from the MEASURED MechDog numbers in explore/config.py RobotSpec (no new values defined here).
    std's for turn error / stop slip: the measured spread (+-1 deg, mostly +-2 deg) is used as 1 sigma (ASSUMED)."""
    s = RobotSpec()
    return MotionNoise(forward_scale_bias=s.fwd_overshoot_frac, lateral_drift_per_m=s.fwd_lateral_drift_per_m,
                       turn_err_std_deg=s.turn_err_deg, right_turn_shift_m_per_rad=s.right_turn_shift_m_per_rad,
                       stop_slip_std_deg=2.0)


# ============================================================================================ environment
class ScriptedNavEnv(MultiRobotNavEnv):
    """MultiRobotNavEnv + operator events (applied between ticks) + localization error / delay + observation log."""

    def __init__(self, cfg: EnvConfig | None = None, n_slots: int = 4, loc_noise_std_m: float = 0.0,
                 loc_noise_yaw_deg: float = 0.0, pose_delay_ticks: int = 0, seed: int = 0,
                 body_model: str = "discs", truth_model: str = "grid"):
        """body_model   discs (default: the env's two-disc Footprint) | rect (237 x 126 mm box; blueprint shapes
                        exact, shared-map cells as squares) for the EXECUTION SAFETY CHECKER.
        truth_model  grid (default: two discs vs occupied 5 cm cells) | exact (box vs exact shapes) for the
                        simulator's own contact judgement."""
        if body_model not in ("discs", "rect") or truth_model not in ("grid", "exact"):
            raise ValueError("body_model discs|rect, truth_model grid|exact")
        self.body_model, self.truth_model = body_model, truth_model
        self.contact_events: list[dict] = []
        super().__init__(cfg, n_slots)
        self.loc_noise_std_m = loc_noise_std_m
        self.loc_noise_yaw_deg = loc_noise_yaw_deg
        self.pose_delay_ticks = pose_delay_ticks
        self._loc_rng = np.random.default_rng(seed + 7919)
        self.extra_kind: dict[str, str] = {}
        self.seen_by: dict[str, dict[str, int]] = {}
        self._masks: dict[str, np.ndarray] = {}

    def reset(self, seed=None, options=None):
        self.seen_by, self._masks = {}, {}
        self.contact_events = []
        self.extra_kind = {k: "hidden" for k in (options or {}).get("mission").hidden}
        return super().reset(seed, options)

    # ---------------------------------------------------------------- observation provenance (display / tests only)
    def _post(self, kind, payload):
        if kind == "observation" and getattr(self, "truth", None) is not None:
            occ = [c for c, s in cells_from_message(payload).items() if s == OCCUPIED]
            if occ:
                ys, xs = np.array(occ).T
                for oid, shape in self.truth.extra.items():
                    if oid not in self._masks:
                        self._masks[oid] = self.truth.base.shape_mask(shape)
                    if self._masks[oid][ys, xs].any():
                        self.seen_by.setdefault(oid, {}).setdefault(payload["robot_id"], self.tick)
        super()._post(kind, payload)

    # ---------------------------------------------------------------- localization error / delay
    def _update_localization(self):
        super()._update_localization()
        for r in self.robots.values():
            if not r.active or r.loc_status != "localized":
                continue
            if self.pose_delay_ticks:
                t_, x, y, yaw = r.trajectory[max(0, len(r.trajectory) - 1 - self.pose_delay_ticks)]
                r.est, r.est_t = (x, y, yaw), t_
            if self.loc_noise_std_m or self.loc_noise_yaw_deg:
                x, y, yaw = r.est
                n = self._loc_rng.normal(0.0, 1.0, 3)
                r.est = (x + n[0] * self.loc_noise_std_m, y + n[1] * self.loc_noise_std_m,
                         wrap(yaw + math.radians(n[2] * self.loc_noise_yaw_deg)))

    def _rebuild_truth(self):
        super()._rebuild_truth()
        if self.truth_model == "exact":
            self.validator = ExactCollisionValidator(self.truth.base.bp, self.truth.extra, self.W, self.H)
            self.validator.events = self.contact_events  # one log across truth rebuilds
        if self.body_model == "rect":
            self.fp = Footprint(shape="rect", exact=ExactObstacles.from_blueprint(self.base.bp),
                                static_cells=self.base.static | self.base.keepout)

    def _sonar(self, rid):
        """Exact truth: the same 3-ray cone as simulate_sonar, but against the exact shapes (not 5 cm cells, which
        narrow a 0.24 m hopper passage enough to fake an echo 22 cm ahead)."""
        if self.truth_model != "exact":
            return super()._sonar(rid)
        r = self.robots[rid]
        if not r.active:
            return None
        v = self.validator
        others = [o.pose for o in self.robots.values() if o.active and o.rid != rid]
        world = ExactObstacles(v.static_exact.polygons + v.dynamic_exact.polygons,
                               v.static_exact.circles + v.dynamic_exact.circles, self.W, self.H)
        return exact_sonar(world, r.pose, others)

    # ---------------------------------------------------------------- events (called between ticks)
    def _after_truth_change(self):
        self._rebuild_truth()
        for o in self.agents:
            self._phi[o] = self._potential(o) if not self.robots[o].arrived else 0.0

    def add_obstacle(self, oid: str, shape: dict, kind: str = "dynamic") -> dict:
        s = parse_blueprint_shape(shape)
        self.truth.add(oid, s)
        self._masks.pop(oid, None)
        self.extra_kind[oid] = kind
        self._after_truth_change()
        if kind == "dynamic":
            self.counters["dynamic_spawned"] += 1
        return {"obstacle_id": oid, "shape": s.to_dict(), "kind": kind}

    def remove_obstacle(self, oid: str) -> dict:
        if oid not in self.truth.extra:
            raise KeyError(f"no truth-only obstacle {oid!r}")
        self.truth.remove(oid)
        self.extra_kind.pop(oid, None)
        self._after_truth_change()
        self.counters["dynamic_removed"] += 1
        return {"obstacle_id": oid}

    def lose_localization(self, rid: str, duration_s: float | None) -> dict:
        r = self.robots[rid]
        n = 10 ** 9 if duration_s is None else max(1, int(math.ceil(duration_s / self.cfg.dt_s)))
        r.lost_until = self.tick + n  # env._update_localization freezes the estimate while tick <= lost_until
        r.loc_status = "lost"
        return {"robot_id": rid, "until_tick": None if duration_s is None else r.lost_until}

    def set_goal(self, rid: str, x: float, y: float) -> dict:
        r = self.robots[rid]
        r.goal = (float(x), float(y))
        r.goal_meta = {"x_m": float(x), "y_m": float(y), "kind": "reassigned", "zone_id": None}
        r.arrived, r.arrive_tick = False, None
        self._rebuild_truth()
        self._phi[rid] = self._potential(rid)
        self.counters["goal_changes"] += 1
        return {"robot_id": rid, "goal": [x, y]}

    def apply_blueprint(self, msg: dict) -> dict:
        """New blueprint VERSION of the same map (same id + size): everyone gets it now (shared world snapshot)."""
        bp = parse_blueprint(msg)
        if bp.frame_signature() != self.base.bp.frame_signature():
            raise ValueError("a different map (id / size) needs a new session, not a version update")
        self.base.apply_blueprint(bp)
        self.truth.base.apply_blueprint(bp)
        self.truth._recompute()
        self._masks = {}
        self.world.set_blueprint(bp)
        self.mission = Mission(self.mission.mission_id, self.mission.seed, copy.deepcopy(msg), self.mission.hidden,
                               self.mission.starts, self.mission.goals, self.mission.report)
        self._after_truth_change()
        snap = {"state": self.world.state.copy(), "version": self.world.shared_map_version, "t": self.t}
        if self.cfg.comm_delay_ticks == 0:
            for o in self.robots.values():
                if o.active:
                    o.known_shared, o.shared_version, o.shared_t = snap["state"], snap["version"], snap["t"]
        else:
            self._post("snapshot", snap)
        return {"map_id": bp.map_id, "map_version": bp.map_version, "shared_map_version": snap["version"]}

    def check_arrivals(self, tol: dict[str, float]) -> list[str]:
        """Per-robot goal tolerance (the env itself uses one tolerance = the smallest one)."""
        new = []
        for rid in self.agents:
            r = self.robots[rid]
            t = tol.get(rid)
            if t is not None and not r.arrived and r.goal is not None and math.dist(r.pose[:2], r.goal) <= t:
                r.arrived, r.arrive_tick, r.ex = True, self.tick, None
                new.append(rid)
        return new


# ============================================================================================ controller
class GuardedAStarController(AStarNavigationController):
    """The A* baseline + two Part B additions found necessary by this dashboard test (proposals for the base class):

    pose gate        STOP when the own pose estimate is older than max_pose_age_s (POSE_STALE). The base controller
                     only checks loc_status, so a delayed but 'localized' pose would be driven on.
    corner recovery  (corner_recovery=True) a FORWARD move vetoed by the safety checker because the body sweep meets
                     a known obstacle: mark a small obstacle 0.14 m ahead for this robot's planner, back off 10 cm,
                     re-plan. Without it the base follower can loop forever next to an obstacle corner: the grid A*
                     keeps 0.083 m (half width + margin) from obstacles, the checker tests the 0.237 m long body, the
                     re-plan returns the same path and the same step is vetoed again (S2 / C scenarios)."""

    def __init__(self, max_pose_age_s: float = 1.0, corner_recovery: bool = True, **kw):
        super().__init__(**kw)
        self.max_pose_age_s = max_pose_age_s
        self.corner_recovery = corner_recovery

    def reset(self, env) -> None:
        super().reset(env)
        self.stale_stops = {rid: 0 for rid in env.possible_agents}
        self.corner_recoveries = {rid: 0 for rid in env.possible_agents}

    def feedback(self, decisions: dict) -> None:
        super().feedback(decisions)
        if not self.corner_recovery:
            return
        for rid, d in decisions.items():
            s = d.get("safety")
            if (s and not s["ok"] and (s.get("reason") or "").startswith("sweep meets known")
                    and self.names[d["requested"]].startswith("FORWARD") and rid in self.r):
                self.r[rid]["corner_veto"] = True

    def _decide_one(self, rid, v):
        if v.pose is not None and v.loc_status in ("localized", "degraded") and v.pose_age_s > self.max_pose_age_s:
            self.stale_stops[rid] += 1
            return self._act("STOP", reason=f"POSE_STALE: pose {v.pose_age_s:.1f} s old (> {self.max_pose_age_s} s)")
        st = self.r[rid]
        if st.pop("corner_veto", False) and v.pose is not None and v.loc_status in ("localized", "degraded"):
            x, y, yaw = v.pose
            st["extra"].append((x + 0.14 * math.cos(yaw), y + 0.14 * math.sin(yaw), 0.05))
            del st["extra"][:-20]
            st["backoff"] = True  # base follower: BACKWARD_10CM now, then the pending re-plan (replan_mates)
            self.corner_recoveries[rid] += 1
        return super()._decide_one(rid, v)

class FootprintAStarController(GuardedAStarController):
    """Footprint safety profile (opt-in): the guarded A* follower, but every (re-)plan comes from
    footprint_nav.plan_footprint_safe - exact-distance grid + the follower's own macro-actions swept with the
    237 x 126 mm body; spots where the body would touch / come closer than required are blocked and the plan redone.
    No plan passes -> NO_PATH (the robot STOPs; the session ends it as blocked). Nothing is forced through.
    (self.fcfg is the base class's follow config; the footprint settings are self.fp_cfg.)"""

    def __init__(self, fp_cfg: FootprintConfig | None = None, **kw):
        # corner recovery (an invented obstacle 0.14 m ahead after a sweep veto) works around the OLD planner /
        # checker mismatch; with one body model it would only close passages (e.g. the hopper entrance). Off here.
        kw["corner_recovery"] = False
        super().__init__(**kw)
        self.fp_cfg = fp_cfg or FootprintConfig()
        self._known_exact: dict = {}

    def note_sonar(self, rid, view):
        """Ultrasonic STOP: mark an obstacle at the echo only when the KNOWN map does not explain it (an echo from a
        blueprint wall / box is not new information; marking it again inflates it and closes corridors)."""
        st = self.r[rid]
        if st.get("sonar_veto") and view.sonar_m is not None and view.pose is not None:
            key = view.base.bp.content_hash()
            if key not in self._known_exact:
                self._known_exact = {key: ExactObstacles.from_blueprint(view.base.bp)}
            known = self._known_exact[key]
            if abs((exact_sonar(known, view.pose) or 0.0) - view.sonar_m) <= 0.03:
                st.pop("sonar_veto", None)
                self.explained_echoes[rid] = self.explained_echoes.get(rid, 0) + 1
                return
        super().note_sonar(rid, view)

    def reset(self, env) -> None:
        super().reset(env)
        self.motion = env.cfg.motion
        self.safe_checks: dict[str, list] = {rid: [] for rid in env.possible_agents}
        self.explained_echoes: dict[str, int] = {}

    def _plan(self, rid, v, reason, avoid_mates=False):
        from ..footprint_nav import FootprintGrid

        st = self.r[rid]
        g, unk = planning_view(v.base, v.known.copy())
        extra = list(st["extra"])
        if avoid_mates:
            extra += [(tm["pose"][0], tm["pose"][1], self.fcfg.teammate_radius_m) for tm in v.teammates.values()
                      if tm.get("pose") is not None]
        if extra:
            m = g.observed.copy()
            for x, y, rr in extra:
                m |= g.shape_mask(parse_blueprint_shape({"type": "circle", "cx_m": x, "cy_m": y, "radius_m": rr}))
            g.set_observed_obstacles(m)
        fg = FootprintGrid.from_grid(g, self.fp_cfg)
        ps, pg = self._nearest_trav(fg, v.pose[:2]), self._nearest_trav(fg, v.goal)
        sp = plan_footprint_safe(fg, v.pose, v.goal, self.fp_cfg, self.acfg, self.fcfg, self.motion,
                                 plan_start=ps, plan_goal=pg)
        res = sp.plan
        self.safe_checks[rid].append({"reason": reason, "ok": sp.ok, "repairs": len(sp.repairs),
                                      "error_code": res.error_code,
                                      "check": None if sp.check is None else sp.check.to_dict()})
        st["plan"], st["version"], st["wp"], st["goal"] = res, v.shared_version, 1, v.goal
        if reason != "initial":
            st["replans"] += 1
        if not res.ok:
            st["plan_fail"] += 1
        st["reason"] = reason
        return res


# ============================================================================================ session
@dataclass
class RobotSetup:
    robot_id: str
    start: tuple  # x [m], y [m], yaw [rad]
    goal: tuple  # x [m], y [m]
    goal_yaw: float | None = None  # [rad], optional: reported as heading error, not part of `arrived`
    tol_m: float = 0.12  # = EnvConfig.goal_tolerance_m default

    @classmethod
    def from_dict(cls, d: dict) -> "RobotSetup":
        st = d["start"]
        yaw = st[2] if len(st) > 2 else 0.0
        if "start_yaw_deg" in d:
            yaw = math.radians(d["start_yaw_deg"])
        gy = d.get("goal_yaw")
        if d.get("goal_yaw_deg") is not None:
            gy = math.radians(d["goal_yaw_deg"])
        return cls(d["robot_id"], (float(st[0]), float(st[1]), float(yaw)), (float(d["goal"][0]), float(d["goal"][1])),
                   None if gy is None else float(gy), float(d.get("tol_m", 0.12)))


@dataclass
class SessionConfig:
    blueprint: dict
    robots: list
    name: str = "custom"
    seed: int = 0
    hidden: dict = field(default_factory=dict)  # obstacle_id -> shape dict, truth only, present from the start
    events: list = field(default_factory=list)  # [{"at_s", "kind", ...}] see SimSession.apply_event
    max_time_s: float = 300.0
    comm_delay_ticks: int = 0
    motion_noise: bool = False  # measured MechDog error model (measured_motion_noise)
    loc_noise_std_m: float = 0.0  # ASSUMED localization error (1 sigma)
    loc_noise_yaw_deg: float = 0.0
    pose_delay_ticks: int = 0
    max_pose_age_s: float = 1.0  # ASSUMED gate (pose older than this -> STOP)
    corner_recovery: bool = True  # GuardedAStarController rule (False = the unmodified base follower behaviour)
    stall_s: float = 60.0  # no robot movement for this long -> blocked (deadlock when two robots are stuck together)
    loc_lost_abort_s: float = 15.0  # lost / stale this long -> robot ends as localization_lost / failed
    no_path_abort_s: float = 10.0
    collision_abort: int = 3  # contact events (simulator truth) -> robot ends as failed (COLLISION)
    heading_tol_deg: float = 15.0
    # 2026-11-21 footprint safety review. Defaults = the behaviour before it (reproducible comparisons):
    safety_profile: str = "baseline"  # baseline | footprint (FootprintAStarController + 237 x 126 mm box in the checker)
    truth_model: str = "grid"  # grid (two discs vs 5 cm cells) | exact (box vs exact shapes; for evaluations)
    motion_noise_overrides: dict = field(default_factory=dict)  # e.g. {"lateral_drift_per_m": 0.05} (sensitivity runs)
    request: dict = field(default_factory=dict)  # robot_id -> {"map_id", "map_version"} carried by the nav request
    description: str = ""
    expect: dict = field(default_factory=dict)  # scenario expectation (documentation / evaluation)

    def __post_init__(self):
        self.robots = [r if isinstance(r, RobotSetup) else RobotSetup.from_dict(r) for r in self.robots]

    def to_dict(self) -> dict:
        d = asdict(self)
        d["robots"] = [asdict(r) for r in self.robots]
        return d


def _r3(v):
    return None if v is None else round(float(v), 3)


def _pose(p):
    return None if p is None else {"x_m": _r3(p[0]), "y_m": _r3(p[1]), "yaw_deg": round(math.degrees(p[2]), 1)}


def check_goal(bp_msg: dict, hidden: dict, xy, kind: str = "goal") -> dict:
    """Is (x, y) a usable navigation point on the KNOWN map? (blueprint only; hidden obstacles are not known)"""
    bp = parse_blueprint(bp_msg)
    g = NavGrid(bp)
    c = g.world_to_cell(*xy)
    if c is None:
        return {"ok": False, "code": "OUT_OF_MAP", "reason": f"{kind} outside the map", "clearance_m": None}
    if not g.traversable()[c]:
        return {"ok": False, "code": f"{kind.upper()}_BLOCKED", "reason": f"{kind} is on / too close to a blueprint "
                f"obstacle or the field edge (robot footprint)", "clearance_m": None}
    clr = float(clearance_map(GroundTruth(g, {}))[c])
    out = {"ok": True, "code": None, "reason": None, "clearance_m": round(clr, 3)}
    if kind == "goal" and clr < GOAL_CLEARANCE_M:
        out["warning"] = (f"goal clearance {clr:.2f} m < {GOAL_CLEARANCE_M} m: under the real ultrasonic stop "
                          "(15 cm + nose) it may not be reachable head-on")
    return out


class SimSession:
    """Single-threaded; the web server serialises calls with a lock."""

    def __init__(self, cfg: SessionConfig):
        self.cfg = cfg
        self.seq = 0
        self.log: list[dict] = []
        self.created = time.time()
        self._build()

    # ---------------------------------------------------------------- setup
    def _build(self):
        c = self.cfg
        if not 1 <= len(c.robots) <= 4:
            raise ValueError("1 to 4 robots")
        ids = [r.robot_id for r in c.robots]
        if len(set(ids)) != len(ids) or any(i not in ROBOT_IDS for i in ids):
            raise ValueError(f"robot ids must be distinct, from {ROBOT_IDS}")
        self.bp = parse_blueprint(c.blueprint)
        self.rejected: dict[str, dict] = {}
        self.checks: dict[str, dict] = {}
        for r in c.robots:
            req = c.request.get(r.robot_id) or {}
            if req and (req.get("map_id", self.bp.map_id) != self.bp.map_id
                        or req.get("map_version", self.bp.map_version) != self.bp.map_version):
                self.rejected[r.robot_id] = {"code": "MAP_MISMATCH", "reason": (
                    f"nav request for {req.get('map_id', self.bp.map_id)} v{req.get('map_version')}, current map "
                    f"{self.bp.map_id} v{self.bp.map_version}")}
                continue
            sc, gc = check_goal(c.blueprint, c.hidden, r.start[:2], "start"), check_goal(c.blueprint, c.hidden, r.goal)
            self.checks[r.robot_id] = {"start": sc, "goal": gc}
            if not sc["ok"] or not gc["ok"]:
                bad = sc if not sc["ok"] else gc
                self.rejected[r.robot_id] = {"code": bad["code"], "reason": bad["reason"]}
        active = [r for r in c.robots if r.robot_id not in self.rejected]
        self.setup = {r.robot_id: r for r in c.robots}
        mission = Mission(c.name, c.seed, copy.deepcopy(c.blueprint), copy.deepcopy(c.hidden),
                          {r.robot_id: tuple(r.start) for r in active},
                          {r.robot_id: {"x_m": r.goal[0], "y_m": r.goal[1], "kind": "operator", "zone_id": None}
                           for r in active}, {"status": "ok", "source": "dashboard simulation"})
        if c.motion_noise_overrides and not c.motion_noise:
            raise ValueError("motion_noise_overrides need motion_noise=True")
        motion = (MotionConfig(noise=replace(measured_motion_noise(), **c.motion_noise_overrides)) if c.motion_noise
                  else MotionConfig())
        tol = min([r.tol_m for r in active] or [0.12])
        env_cfg = EnvConfig(max_ticks=int(math.ceil(c.max_time_s / 0.5)) + 1, goal_tolerance_m=tol,
                            comm_delay_ticks=c.comm_delay_ticks, motion=motion)
        if c.safety_profile not in ("baseline", "footprint"):
            raise ValueError("safety_profile must be baseline | footprint")
        self.env = ScriptedNavEnv(env_cfg, loc_noise_std_m=c.loc_noise_std_m, loc_noise_yaw_deg=c.loc_noise_yaw_deg,
                                  pose_delay_ticks=c.pose_delay_ticks, seed=c.seed,
                                  body_model="rect" if c.safety_profile == "footprint" else "discs",
                                  truth_model=c.truth_model)
        ctl_cls = FootprintAStarController if c.safety_profile == "footprint" else GuardedAStarController
        self.ctl = ctl_cls(max_pose_age_s=c.max_pose_age_s, corner_recovery=c.corner_recovery)
        self.active = [r.robot_id for r in active]
        self.final: dict[str, dict] = {rid: {"status": "rejected", "reason": f"{v['code']}: {v['reason']}",
                                             "t": 0.0} for rid, v in self.rejected.items()}
        self.pending = sorted([dict(e) for e in c.events], key=lambda e: e.get("at_s", 0.0))
        self.run_state = "ready"
        self.planned = False
        for rid, v in self.rejected.items():
            self._log("rejected", rid, f"{v['code']}: {v['reason']}")
        if not self.active:
            self.run_state = "finished"
            self.info = {}
            return
        _, self.info = self.env.reset(seed=c.seed, options={"mission": mission})
        self.ctl.reset(self.env)
        self.rt = {rid: {"initial_plan": None, "lost_since": None, "stale_since": None, "nopath_since": None,
                         "last_move_t": 0.0, "last_xy": tuple(self.env.robots[rid].pose[:2]), "replans_seen": 0,
                         "plan_reason": None, "macro": 0, "stops": 0, "action": None, "waypoint": None,
                         "safety": None, "moved_while_lost_m": 0.0, "lost_ticks": 0, "nonstop_while_lost": 0,
                         "mate_vetoes": [], "status": "IDLE", "wp_reached": 0}
                   for rid in self.active}
        for rid, ch in self.checks.items():
            if ch["goal"].get("warning") and rid in self.active:
                self._log("goal_warning", rid, ch["goal"]["warning"])
        self._log("session", None, f"session '{c.name}' ready: map {self.bp.map_id} v{self.bp.map_version}, "
                                   f"{len(self.active)} robot(s), A* (fixed), seed {c.seed}")

    def _log(self, kind, rid, msg, **extra):
        self.seq += 1
        t = self.env.t if hasattr(self, "env") and getattr(self.env, "mission", None) else 0.0
        e = {"seq": self.seq, "tick": getattr(self.env, "tick", 0) if hasattr(self, "env") else 0,
             "t_s": round(t, 1), "kind": kind, "robot_id": rid, "msg": msg, **extra}
        self.log.append(e)
        return e

    @property
    def finished(self) -> bool:
        return self.run_state in ("finished", "stopped")

    # ---------------------------------------------------------------- planning
    def plan(self) -> dict:
        """'Generate A* Path': each robot plans on ITS OWN view (blueprint + shared map + own observations)."""
        out = {}
        for rid in self.active:
            if rid in self.final:
                continue
            v = self.env.agent_view(rid)
            res = self.ctl._plan(rid, v, "initial")
            self.rt[rid]["initial_plan"] = res
            self.rt[rid]["status"] = "PLANNING"
            out[rid] = res.to_dict()
            if res.ok:
                self._log("plan", rid, f"A* path {res.length_m:.2f} m, {len(res.waypoints)} waypoints",
                          path=[[_r3(x), _r3(y)] for x, y in res.waypoints])
            else:
                self._log("plan_failed", rid, f"{res.error_code}: {res.reason}")
        self.planned = True
        return out

    # ---------------------------------------------------------------- events
    def _point_ahead(self, rid: str, ahead_m: float) -> tuple[float, float]:
        """Point on the robot's current A* path `ahead_m` metres ahead of it (to block the path on purpose)."""
        st = self.ctl.r[rid]
        x, y = self.env.robots[rid].pose[:2]
        wps = st["plan"].waypoints if st.get("plan") is not None and st["plan"].ok else [self.env.robots[rid].goal]
        pts = [(x, y)] + list(wps[min(st.get("wp", 1), len(wps) - 1):])
        left = ahead_m
        for a, b in zip(pts, pts[1:]):
            d = math.dist(a, b)
            if d >= left:
                f = left / d
                return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
            left -= d
        return pts[-1]

    def apply_event(self, ev: dict) -> dict:
        """kinds: add_obstacle {shape | on_path_of + ahead_m + radius_m, id, obstacle_kind}, remove_obstacle {id},
        loc_lost {robot_id, duration_s (null = until the end)}, set_goal {robot_id, x_m, y_m},
        map_update {blueprint | add_obstacle shape (+ on_path_of)}, pose_delay {ticks}."""
        env, k = self.env, ev["kind"]
        if k == "add_obstacle":
            shape = ev.get("shape")
            if shape is None:
                px, py = self._point_ahead(ev["on_path_of"], float(ev.get("ahead_m", 0.5)))
                shape = {"type": "circle", "cx_m": round(px, 3), "cy_m": round(py, 3),
                         "radius_m": float(ev.get("radius_m", 0.08))}
            s = parse_blueprint_shape(shape)
            for rid in self.active:  # never drop an obstacle onto a robot (that is a collision test, not navigation)
                x0, y0, x1, y1 = s.bbox()
                px, py = env.robots[rid].pose[:2]
                if x0 - 0.16 < px < x1 + 0.16 and y0 - 0.16 < py < y1 + 0.16:
                    raise ValueError(f"obstacle would overlap {rid}")
            oid = ev.get("id") or f"dyn-{len(env.truth.extra) + 1}"
            res = env.add_obstacle(oid, shape, ev.get("obstacle_kind", "dynamic"))
            self._log("event", None, f"obstacle {oid} appeared (truth only, robots must observe it)", event=res)
        elif k == "remove_obstacle":
            res = env.remove_obstacle(ev["id"])
            self._log("event", None, f"obstacle {ev['id']} removed (truth)", event=res)
        elif k == "loc_lost":
            res = env.lose_localization(ev["robot_id"], ev.get("duration_s"))
            d = ev.get("duration_s")
            self._log("event", ev["robot_id"], f"localization LOST {'until the end' if d is None else f'for {d} s'}",
                      event=res)
        elif k == "set_goal":
            res = env.set_goal(ev["robot_id"], ev["x_m"], ev["y_m"])
            ch = check_goal(env.mission.blueprint, {}, (ev["x_m"], ev["y_m"]))
            self.setup[ev["robot_id"]].goal = (float(ev["x_m"]), float(ev["y_m"]))
            self.final.pop(ev["robot_id"], None)
            self._log("event", ev["robot_id"], f"goal changed to ({ev['x_m']:.2f}, {ev['y_m']:.2f})"
                      + ("" if ch["ok"] else f" - INVALID: {ch['reason']}"), event=res)
        elif k == "map_update":
            msg = copy.deepcopy(ev.get("blueprint") or env.mission.blueprint)
            if ev.get("blueprint") is None:
                msg["map_version"] = int(msg["map_version"]) + 1
                msg["blueprint_id"] = f"{msg['map_id']}@v{msg['map_version']}"
                shape = ev.get("add_obstacle")
                if shape is None and ev.get("on_path_of"):
                    px, py = self._point_ahead(ev["on_path_of"], float(ev.get("ahead_m", 0.6)))
                    w = float(ev.get("size_m", 0.3))
                    shape = {"type": "rect", "cx_m": round(px, 3), "cy_m": round(py, 3), "width_m": w, "height_m": w}
                if shape is not None:
                    msg["obstacles"] = list(msg.get("obstacles") or []) + [
                        {"obstacle_id": ev.get("id") or f"bp-obs-v{msg['map_version']}", "kind": "static",
                         "shape": shape}]
            res = env.apply_blueprint(msg)
            self.bp = parse_blueprint(msg)
            self._log("event", None, f"map updated to {res['map_id']} v{res['map_version']} (shared map "
                                     f"v{res['shared_map_version']})", event=res)
        elif k == "pose_delay":
            env.pose_delay_ticks = int(ev["ticks"])
            res = {"pose_delay_ticks": env.pose_delay_ticks}
            self._log("event", None, f"pose updates delayed by {env.pose_delay_ticks} tick(s)", event=res)
        else:
            raise ValueError(f"unknown event kind {k!r}")
        return res

    # ---------------------------------------------------------------- stepping
    def step(self) -> dict:
        if self.finished:
            return self.snapshot(light=True)
        if not self.planned:
            self.plan()
        if self.run_state == "ready":
            self.run_state = "running"
        env, c = self.env, self.cfg
        while self.pending and self.pending[0].get("at_s", 0.0) <= env.t + 1e-9:
            ev = self.pending.pop(0)
            try:
                self.apply_event(ev)
            except (ValueError, KeyError) as e:
                self._log("event_error", ev.get("robot_id"), f"{ev.get('kind')}: {e}")
        need = [r for r in env.possible_agents if self.info[r]["needs_decision"]]
        views = {r: env.agent_view(r) for r in need}
        dec = self.ctl.decide(views) if need else {}
        for rid in list(dec):
            if rid in self.final:  # robot ended (failed / lost): hold STOP
                dec[rid] = self.ctl._act("STOP", reason=f"ended: {self.final[rid]['status']}")
        lost_now = {rid for rid in self.active if env.robots[rid].loc_status == "lost"}
        _, _, _, _, self.info = env.step({r: d.action for r, d in dec.items()})
        self.ctl.feedback(env.last_decisions)
        new_arr = set(env.check_arrivals({r: self.setup[r].tol_m for r in self.active}))
        for rid in self.active:
            r, rt = env.robots[rid], self.rt[rid]
            if r.arrived and (rid in new_arr or r.arrive_tick == env.tick) and rid not in self.final:
                self.final[rid] = {"status": "arrived", "reason": None, "t": env.t}
                self._log("arrived", rid, f"goal reached: error {math.dist(r.pose[:2], r.goal) * 100:.1f} cm "
                                          f"(tolerance {self.setup[rid].tol_m * 100:.0f} cm)")
            d = env.last_decisions.get(rid)
            if d is not None:
                meta = dec[rid].meta if rid in dec else {}
                rt["action"], rt["waypoint"] = d["name"], meta.get("waypoint")
                rt["safety"] = d["safety"]
                rt["decision_reason"] = meta.get("reason")
                if d["name"] == "STOP":
                    rt["stops"] += 1
                else:
                    rt["macro"] += 1
                    if rid in lost_now:
                        rt["nonstop_while_lost"] += 1
                if d["safety"] and not d["safety"]["ok"]:
                    self._log("safety_veto", rid, f"{d['requested_kind']} {env.cfg.motion.names[d['requested']]} "
                                                  f"vetoed: {d['safety'].get('reason')}")
                    if "teammate" in (d["safety"].get("reason") or ""):
                        rt["mate_vetoes"].append(env.t)
            st = self.ctl.r[rid]
            if st["replans"] != rt["replans_seen"]:
                rt["replans_seen"] = st["replans"]
                p = st["plan"]
                self._log("replan", rid, f"{st.get('reason')}: " + (f"new path {p.length_m:.2f} m" if p.ok
                                                                    else f"{p.error_code}"),
                          path=[[_r3(x), _r3(y)] for x, y in p.waypoints] if p.ok else [])
            xy = r.pose[:2]
            if math.dist(xy, rt["last_xy"]) > 0.02:
                rt["last_xy"], rt["last_move_t"] = tuple(xy), env.t
            if rid in lost_now:
                rt["lost_ticks"] += 1
                if len(r.trajectory) >= 2:
                    rt["moved_while_lost_m"] += math.dist(r.trajectory[-1][1:3], r.trajectory[-2][1:3])
            self._end_conditions(rid)
            rt["status"] = self._ui_state(rid)
        self._session_end()
        return self.snapshot(light=True)

    def _end_conditions(self, rid):
        env, c, rt, r = self.env, self.cfg, self.rt[rid], self.env.robots[rid]
        if rid in self.final:
            return
        t = env.t
        # contacts (ground truth): the robot itself has no contact sensor, so it would keep pushing
        if len(r.collisions) >= c.collision_abort:
            kinds = sorted({k.split(":")[0] for _, k in r.collisions})
            self.final[rid] = {"status": "failed", "t": t, "reason": (
                f"COLLISION: {len(r.collisions)} contact events ({', '.join(kinds)}); the obstacle was not in the "
                "robot's map (outside camera FOV / ultrasonic cone), no contact sensor")}
            self._log("ended", rid, self.final[rid]["reason"])
            return
        # localization lost
        if r.loc_status == "lost":
            rt["lost_since"] = rt["lost_since"] if rt["lost_since"] is not None else t
            if t - rt["lost_since"] >= c.loc_lost_abort_s:
                self.final[rid] = {"status": "localization_lost", "t": t, "reason": (
                    f"LOCALIZATION_LOST: no valid pose for {t - rt['lost_since']:.1f} s; robot held STOP "
                    f"(moved {rt['moved_while_lost_m'] * 100:.1f} cm while lost, finishing the running action)")}
                self._log("ended", rid, self.final[rid]["reason"])
                return
        else:
            rt["lost_since"] = None
        # stale pose (guard)
        if (rt.get("decision_reason") or "").startswith("POSE_STALE"):
            rt["stale_since"] = rt["stale_since"] if rt["stale_since"] is not None else t
            if t - rt["stale_since"] >= c.loc_lost_abort_s:
                self.final[rid] = {"status": "failed", "t": t, "reason": f"POSE_STALE: pose older than "
                                   f"{c.max_pose_age_s} s for {t - rt['stale_since']:.1f} s; robot held STOP"}
                self._log("ended", rid, self.final[rid]["reason"])
                return
        else:
            rt["stale_since"] = None
        # no path on the robot's own map
        p = self.ctl.r[rid].get("plan")
        if p is not None and not p.ok:
            rt["nopath_since"] = rt["nopath_since"] if rt["nopath_since"] is not None else t
            if t - rt["nopath_since"] >= c.no_path_abort_s:
                why = self.ctl.r[rid].get("reason") or ""
                mates = [o for o in self.active if o != rid and math.dist(env.robots[o].pose[:2], r.pose[:2]) < 1.0]
                if "teammates" in why and mates:
                    self.final[rid] = {"status": "blocked", "t": t, "reason": (
                        f"DEADLOCK with {', '.join(mates)}: re-planning around the teammate found no path "
                        f"({p.error_code}); independent A*, no MAPF")}
                    self._log("deadlock", rid, self.final[rid]["reason"])
                else:
                    self.final[rid] = {"status": "blocked", "t": t, "reason": f"{p.error_code}: {p.reason}"}
                    self._log("ended", rid, self.final[rid]["reason"])
                return
        else:
            rt["nopath_since"] = None
        # stall / deadlock
        if t - rt["last_move_t"] >= c.stall_s:
            mates = [o for o in self.active if o != rid and o not in self.final
                     and t - self.rt[o]["last_move_t"] >= c.stall_s * 0.5
                     and math.dist(env.robots[o].pose[:2], r.pose[:2]) < 0.8]
            recent_veto = any(t - v <= c.stall_s for v in rt["mate_vetoes"])
            parked = [o for o in self.active if o != rid and self.final.get(o, {}).get("status") == "arrived"
                      and math.dist(env.robots[o].pose[:2], r.pose[:2]) < 0.6]
            dead = bool(mates) and recent_veto
            if parked:
                reason = (f"BLOCKED_BY_PARKED_TEAMMATE {', '.join(parked)}: the arrived robot stays on its goal "
                          f"and blocks this robot's turn / path (no yield rule, no MAPF); no movement for "
                          f"{c.stall_s:.0f} s")
            elif dead:
                reason = (f"DEADLOCK with {', '.join(mates)}: neither robot moved for {c.stall_s:.0f} s (independent "
                          "A* + safety checker, no MAPF)")
            else:
                reason = (f"STALLED: no movement for {c.stall_s:.0f} s (last decision: "
                          f"{rt.get('decision_reason') or rt.get('action')})")
            self.final[rid] = {"status": "blocked", "t": t, "reason": reason}
            self._log("deadlock" if (dead or parked) else "ended", rid, reason)
            return
        if t - rt["last_move_t"] >= 20.0 and not rt.get("stall_warned"):
            rt["stall_warned"] = True
            self._log("stall_warning", rid, "no movement for 20 s"
                      + (" (teammate vetoes: possible deadlock)" if rt["mate_vetoes"] else ""))
        if t >= c.max_time_s:
            self.final[rid] = {"status": "timeout", "t": t, "reason": f"TIMEOUT after {c.max_time_s:.0f} s, "
                               f"{math.dist(r.pose[:2], r.goal):.2f} m from the goal"}
            self._log("ended", rid, self.final[rid]["reason"])

    def _session_end(self):
        if all(rid in self.final for rid in self.setup) and self.run_state != "finished":
            self.run_state = "finished"
            res = self.results()
            ok = sum(1 for x in res["robots"] if x["final_status"] == "arrived")
            self._log("finished", None, f"session finished: {ok}/{len(res['robots'])} robot(s) arrived")

    def stop(self) -> None:
        """Operator STOP: every robot still running ends as `stopped` (the simulation is not advanced further)."""
        if self.finished:
            return
        for rid in self.setup:
            if rid not in self.final:
                self.final[rid] = {"status": "stopped", "t": self.env.t if self.active else 0.0,
                                   "reason": "STOPPED by the operator"}
        self.run_state = "finished"
        self._log("stopped", None, "operator STOP: simulation ended")

    def run(self, max_steps: int | None = None) -> dict:
        n = 0
        while not self.finished and (max_steps is None or n < max_steps):
            self.step()
            n += 1
        return self.results()

    # ---------------------------------------------------------------- status / results
    def _ui_state(self, rid) -> str:
        f = self.final.get(rid)
        if f:
            return {"arrived": "ARRIVED", "stopped": "STOPPED", "blocked": "BLOCKED", "rejected": "FAILED"}.get(
                f["status"], "FAILED")
        if not self.active or rid not in self.active:
            return "IDLE"
        r, rt = self.env.robots[rid], self.rt[rid]
        p = self.ctl.r[rid].get("plan")
        if r.loc_status == "lost" or (rt.get("decision_reason") or "").startswith("POSE_STALE") or (
                p is not None and not p.ok):
            return "BLOCKED"
        if self.env.tick == 0:
            return "PLANNING" if self.planned else "IDLE"
        return "EXECUTING"

    def _nav_status(self, rid) -> str:
        """navigation-status.v1 vocabulary (messages.NAV_STATUSES) for what Part D would receive."""
        f = self.final.get(rid)
        if f:
            return {"arrived": "arrived", "rejected": "rejected", "blocked": "blocked", "stopped": "failed",
                    "timeout": "failed", "localization_lost": "failed", "failed": "failed"}[f["status"]]
        s = self.rt[rid]["status"] if rid in self.rt else "IDLE"
        return {"IDLE": "idle", "PLANNING": "planned", "EXECUTING": "moving", "BLOCKED": "blocked"}.get(s, "moving")

    def robot_result(self, rid: str) -> dict:
        s, c = self.setup[rid], self.cfg
        base = {"robot_id": rid, "mission_id": c.name, "map_id": self.bp.map_id, "map_version": self.bp.map_version,
                "start_pose": _pose(s.start), "goal_pose": {"x_m": _r3(s.goal[0]), "y_m": _r3(s.goal[1]),
                                                            "yaw_deg": None if s.goal_yaw is None else
                                                            round(math.degrees(s.goal_yaw), 1)},
                "goal_tolerance_m": s.tol_m, "localization_source": "simulated", "label": LABEL}
        f = self.final.get(rid)
        if rid not in self.active:
            return {**base, "final_status": "rejected", "failure_reason": f["reason"] if f else None,
                    "goal_reached": False}
        env, rt, r, st = self.env, self.rt[rid], self.env.robots[rid], self.ctl.r[rid]
        err = math.dist(r.pose[:2], r.goal)
        herr = None if s.goal_yaw is None else math.degrees(wrap(r.pose[2] - s.goal_yaw))
        ip, lp = rt["initial_plan"], st.get("plan")
        status = f["status"] if f else ("running" if not self.finished else "stopped")
        return {**base,
                "final_pose": _pose(r.pose), "final_pose_estimate": _pose(r.est),
                "estimate_error_m": _r3(math.dist(r.pose[:2], r.est[:2])),
                "goal_position_error_m": _r3(err), "goal_heading_error_deg": None if herr is None else round(herr, 1),
                "heading_ok": None if herr is None else abs(herr) <= c.heading_tol_deg,
                "goal_reached": bool(r.arrived and err <= s.tol_m + 1e-9),
                "planned_path_length_m": _r3(ip.length_m) if ip is not None and ip.ok else None,
                "final_plan_length_m": _r3(lp.length_m) if lp is not None and lp.ok else None,
                "actual_travel_m": _r3(r.travel_m),
                "sim_time_s": round((r.arrive_tick * env.cfg.dt_s) if r.arrived and r.arrive_tick is not None
                                    else (f or {}).get("t", env.t), 2),
                "macro_action_count": rt["macro"], "stop_count": rt["stops"], "decisions": r.decisions,
                "replanning_count": st["replans"], "waits_after_veto": st["waits"], "plan_failures": st["plan_fail"],
                "pose_stale_stops": self.ctl.stale_stops.get(rid, 0),
                "corner_recoveries": self.ctl.corner_recoveries.get(rid, 0),
                "safety_intervention_count": r.interventions, "collision_count": len(r.collisions),
                **self._contact_split(rid),
                "collision_kinds": sorted({k.split(":")[0] for _, k in r.collisions}),
                "waypoints_total": len(lp.waypoints) - 1 if lp is not None and lp.ok else None,
                "waypoints_reached": (len(lp.waypoints) - 1 if r.arrived and lp is not None and lp.ok
                                      else max(0, st.get("wp", 1) - 1)),
                "lost_ticks": rt["lost_ticks"], "moved_while_lost_m": _r3(rt["moved_while_lost_m"]),
                "nonstop_actions_while_lost": rt["nonstop_while_lost"],
                "final_status": status, "failure_reason": None if status == "arrived" else (f or {}).get("reason"),
                "goal_check": self.checks.get(rid, {}).get("goal")}

    def _contact_split(self, rid: str) -> dict:
        """Exact truth only: contacts while moving / turning / standing (None with the grid truth model)."""
        if self.cfg.truth_model != "exact":
            return {"body_contact_count": None, "rotation_contact_count": None}
        ev = [e for e in self.env.contact_events if e["robot_id"] == rid]
        return {"body_contact_count": sum(1 for e in ev if e["action_kind"] == "move"),
                "rotation_contact_count": sum(1 for e in ev if e["action_kind"] == "turn")}

    def results(self) -> dict:
        robots = [self.robot_result(rid) for rid in self.setup]
        env = self.env if self.active else None
        world = {}
        if env is not None:
            world = {"shared_map_version": env.world.shared_map_version,
                     "observations_accepted": env.world.counters["accepted"],
                     "observations_rejected": env.world.counters["rejected"],
                     "first_observed_by": {k: dict(v) for k, v in env.seen_by.items()},
                     "truth_only_obstacles": {k: env.extra_kind.get(k, "hidden") for k in env.truth.extra}}
        return {"label": LABEL, "session": self.cfg.name, "description": self.cfg.description,
                "map_id": self.bp.map_id, "map_version": self.bp.map_version, "seed": self.cfg.seed,
                "navigation_mode": "astar", "run_state": self.run_state,
                "sim_time_s": round(env.t, 2) if env else 0.0, "ticks": env.tick if env else 0,
                "config": {k: v for k, v in self.cfg.to_dict().items() if k not in ("blueprint", "robots")},
                "motion": (env.cfg.motion.to_dict() if env else None), "world": world,
                "all_arrived": all(r["final_status"] == "arrived" for r in robots), "robots": robots,
                "replans": {rid: [{"tick": e["tick"], "t_s": e["t_s"], "msg": e["msg"]} for e in self.log
                                  if e["kind"] == "replan" and e["robot_id"] == rid] for rid in self.setup},
                "expect": self.cfg.expect}

    # ---------------------------------------------------------------- snapshot for the page
    def _shared_png(self) -> str | None:
        import cv2

        st = self.env.world.state
        img = np.zeros((*st.shape, 4), np.uint8)  # BGRA
        img[st == UNKNOWN] = (70, 62, 55, 120)
        img[st == FREE] = (0, 0, 0, 0)
        img[st == OCCUPIED] = (60, 60, 235, 210)
        img[st == CONFLICT] = (30, 160, 240, 220)
        ok, buf = cv2.imencode(".png", np.flipud(img))
        return "data:image/png;base64," + base64.b64encode(buf.tobytes()).decode() if ok else None

    def snapshot(self, light: bool = False) -> dict:
        robots = []
        for i, rid in enumerate(self.setup):
            s = self.setup[rid]
            d = {"robot_id": rid, "slot": ROBOT_IDS.index(rid), "start": _pose(s.start),
                 "goal": {"x_m": s.goal[0], "y_m": s.goal[1]}, "tol_m": s.tol_m,
                 "final": self.final.get(rid)}
            if rid in self.active:
                r, rt, st = self.env.robots[rid], self.rt[rid], self.ctl.r[rid]
                p = st.get("plan")
                wps = p.waypoints if p is not None and p.ok else []
                tr = r.trajectory[:: max(1, len(r.trajectory) // 400)] + [r.trajectory[-1]]
                remaining = None
                if wps:
                    k = min(st.get("wp", 1), len(wps) - 1)
                    pts = [r.pose[:2]] + list(wps[k:])
                    remaining = sum(math.dist(pts[j], pts[j + 1]) for j in range(len(pts) - 1))
                d.update({
                    "goal": {"x_m": r.goal[0], "y_m": r.goal[1]},
                    "pose": _pose(r.pose), "estimate": _pose(r.est), "loc_status": r.loc_status,
                    "pose_age_s": round(self.env.t - r.est_t, 2),
                    "status": rt["status"], "nav_status": self._nav_status(rid),
                    "action": rt["action"],
                    "running": r.ex.spec.name if r.ex is not None else None,
                    "reason": rt.get("decision_reason"), "waypoint": rt["waypoint"],
                    "path": [[_r3(x), _r3(y)] for x, y in wps],
                    "initial_path": [[_r3(x), _r3(y)] for x, y in rt["initial_plan"].waypoints]
                    if rt["initial_plan"] is not None and rt["initial_plan"].ok else [],
                    "trajectory": [[_r3(q[1]), _r3(q[2])] for q in tr],
                    "dist_to_goal_m": _r3(math.dist(r.pose[:2], r.goal)), "remaining_path_m": _r3(remaining),
                    "safety": rt["safety"], "interventions": r.interventions, "collisions": len(r.collisions),
                    "replans": st["replans"], "arrived": r.arrived, "localization_source": "simulated"})
            else:
                d.update({"status": "FAILED", "nav_status": "rejected"})
            robots.append(d)
        out = {"label": LABEL, "seq": self.seq, "session": self.cfg.name, "description": self.cfg.description,
               "run_state": self.run_state, "tick": self.env.tick if self.active else 0,
               "t_s": round(self.env.t, 2) if self.active else 0.0, "planned": self.planned, "robots": robots,
               "map": {"map_id": self.bp.map_id, "map_version": self.bp.map_version, "width_m": self.bp.width_m,
                       "height_m": self.bp.height_m, "resolution_m": 0.05}}
        if self.active:
            env = self.env
            out["truth_only"] = [{"id": k, "kind": env.extra_kind.get(k, "hidden"), "shape": s.to_dict(),
                                  "seen_by": env.seen_by.get(k, {})} for k, s in env.truth.extra.items()]
            out["shared_map_version"] = env.world.shared_map_version
            out["shared_png"] = self._shared_png()
        out["events"] = self.log[-60:]
        if self.finished:
            out["result"] = self.results()
        return out

    # ---------------------------------------------------------------- saving
    def save(self, out_root: str | Path) -> Path:
        stamp = time.strftime("%Y%m%d-%H%M%S", time.localtime(self.created))
        out = Path(out_root) / f"{stamp}_{self.cfg.name}"
        out.mkdir(parents=True, exist_ok=True)
        (out / "result.json").write_text(json.dumps(self.results(), indent=1, ensure_ascii=False, default=str),
                                         encoding="utf-8")
        (out / "config.json").write_text(json.dumps(self.cfg.to_dict(), indent=1, ensure_ascii=False, default=str),
                                         encoding="utf-8")
        with (out / "events.jsonl").open("w", encoding="utf-8") as f:
            for e in self.log:
                f.write(json.dumps(e, ensure_ascii=False, default=str) + "\n")
        if self.active:
            traj = {rid: [[round(q[0], 2), _r3(q[1]), _r3(q[2]), round(q[3], 4)] for q in self.env.robots[rid].trajectory]
                    for rid in self.active}
            (out / "trajectories.json").write_text(json.dumps(traj), encoding="utf-8")
        return out

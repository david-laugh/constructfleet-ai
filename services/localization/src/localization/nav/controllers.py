"""Navigation strategies behind one interface: `astar` (grid A* + waypoint following) and `marl` (QMIX policy).

    Mission Blueprint -> Shared World Model -> NavigationModeSelector -> {AStar, MARL}NavigationController
                      -> ExecutionSafetyChecker (env) -> motion (simulator now, robot bridge later)

Common contract (Strategy pattern):
    input   AgentView per robot that must decide (env.agent_view: blueprint, received shared map + own observations,
            own pose estimate + localization status, goal, teammates' shared status, sonar reading). Never truth.
    output  Decision per robot: macro-action index + metadata (mode, path / waypoint or Q-values, reason).
    feedback(decisions)  what the safety layer did with the last decisions (vetoes), so a controller can react.
    stats()              mode-specific counters (A*: replans / waits; MARL: decisions).
A* keeps its own output (a path) inside the metadata; it is not forced into the MARL shape and vice versa.

No silent fallback: `make_controller("marl", checkpoint=...)` raises CheckpointError when the checkpoint is missing
or does not match the environment. Falling back to A* happens only with fallback="astar" set explicitly, and it is
logged and recorded in the controller (`fallback_from`).
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass, field

import numpy as np

from .astar import AStarConfig, path_blocked, plan_on_grid
from .collision import SONAR_MAX_M, SONAR_OFFSET_M, SONAR_STOP_M
from .frames import wrap
from .grid import parse_blueprint_shape
from .world_model import planning_view

NAV_MODES = ("astar", "marl", "hybrid")
log = logging.getLogger("localization.nav.controllers")


@dataclass
class Decision:
    action: int
    name: str
    meta: dict = field(default_factory=dict)


class NavigationController:
    mode = "base"
    fallback_from: str | None = None

    def reset(self, env) -> None:  # env gives slot order / action table only (no truth access)
        self.names = env.cfg.motion.names
        self.slots = {rid: i for i, rid in enumerate(env.possible_agents)}

    def decide(self, views: dict) -> dict:
        raise NotImplementedError

    def feedback(self, decisions: dict) -> None:
        pass

    def stats(self) -> dict:
        return {}

    def describe(self) -> dict:
        return {"mode": self.mode, "fallback_from": self.fallback_from}


# ============================================================================================ A*
@dataclass
class AStarFollowConfig:
    heading_tol_deg: float = 10.0  # turn first when the target bearing is off by more than this
    big_turn_deg: float = 22.5  # >= this -> 30 deg turn, else 15 deg
    long_step_m: float = 0.17  # >= this -> 20 cm forward, else 10 cm
    reach_wp_m: float = 0.08  # waypoint counts as passed
    wait_before_replan: int = 4  # after a teammate veto: STOP this many decisions, then re-plan around teammates
    teammate_radius_m: float = 0.20  # teammates as temporary obstacles in such a re-plan
    sonar_obstacle_r_m: float = 0.06  # an ultrasonic veto adds a small obstacle where the echo came from


class AStarNavigationController(NavigationController):
    """Baseline = INDEPENDENT A* per robot + the shared execution safety checker. Rules on top (explicit):
    re-plan when the shared map version changes and the path is blocked; after a veto, wait (STOP) up to
    `wait_before_replan` decisions, then re-plan treating teammates as obstacles; an ultrasonic veto marks the echo
    point as an obstacle for this robot's planner. No time coordination between robots (that is MAPF)."""

    mode = "astar"

    def __init__(self, astar: AStarConfig | None = None, follow: AStarFollowConfig | None = None):
        # baseline prefers corridors where the 237 mm body can turn (stronger than the planner default 0.5)
        self.acfg = astar or AStarConfig(turn_restricted_penalty=2.0)
        self.fcfg = follow or AStarFollowConfig()

    def reset(self, env) -> None:
        super().reset(env)
        self.r: dict[str, dict] = {rid: {"plan": None, "version": None, "wp": 1, "wait_left": 0, "extra": [],
                                         "replans": 0, "waits": 0, "plan_fail": 0} for rid in env.possible_agents}
        self.idx = {n: i for i, n in enumerate(self.names)}

    def _plan(self, rid, v, reason, avoid_mates=False):
        st = self.r[rid]
        known = v.known.copy()
        g, unk = planning_view(v.base, known)
        extra = list(st["extra"])
        if avoid_mates:
            extra += [(tm["pose"][0], tm["pose"][1], self.fcfg.teammate_radius_m) for tm in v.teammates.values()
                      if tm.get("pose") is not None]
        if extra:
            m = g.observed.copy()
            for x, y, rr in extra:
                m |= g.shape_mask(parse_blueprint_shape({"type": "circle", "cx_m": x, "cy_m": y, "radius_m": rr}))
            g.set_observed_obstacles(m)
        start = self._nearest_trav(g, v.pose[:2])
        goal = self._nearest_trav(g, v.goal)
        res = plan_on_grid(g, start, goal, self.acfg, unknown_mask=unk, start_yaw=v.pose[2])
        if res.ok and math.dist(start, v.pose[:2]) > 1e-6:
            res.waypoints = [tuple(v.pose[:2])] + res.waypoints
        if res.ok and math.dist(goal, v.goal) > 1e-6:
            res.waypoints = res.waypoints + [tuple(v.goal)]
        st["plan"], st["version"], st["wp"], st["goal"] = res, v.shared_version, 1, v.goal
        if st["plan"] is not None and reason != "initial":
            st["replans"] += 1
        if not res.ok:
            st["plan_fail"] += 1
        st["reason"] = reason
        return res

    @staticmethod
    def _nearest_trav(g, xy, max_m=0.2):
        trav = g.traversable()
        c = g.world_to_cell(*xy)
        if c is not None and trav[c]:
            return tuple(xy)
        r = g.cfg.resolution_m
        best = None
        n = int(max_m / r) + 1
        cy, cx = (c if c is not None else (int(xy[1] / r), int(xy[0] / r)))
        for dy in range(-n, n + 1):
            for dx in range(-n, n + 1):
                yy, xx = cy + dy, cx + dx
                if 0 <= yy < g.ny and 0 <= xx < g.nx and trav[yy, xx]:
                    d = math.hypot(dy, dx)
                    if best is None or d < best[0]:
                        best = (d, g.cell_to_world(yy, xx))
        return best[1] if best else tuple(xy)

    def decide(self, views: dict) -> dict:
        out = {}
        for rid, v in views.items():
            out[rid] = self._decide_one(rid, v)
        return out

    def _act(self, name, **meta):
        return Decision(self.idx[name], name, {"mode": self.mode, **meta})

    def _decide_one(self, rid, v) -> Decision:
        st = self.r[rid]
        f = self.fcfg
        self.note_sonar(rid, v)
        if v.pose is None or v.loc_status not in ("localized", "degraded"):
            return self._act("STOP", reason=f"waiting for localization ({v.loc_status})")
        if st.pop("backoff", False):
            return self._act("BACKWARD_10CM", reason="turn vetoed by a known obstacle: back off 10 cm, then turn")
        if st["wait_left"] > 0:
            st["wait_left"] -= 1
            st["waits"] += 1
            return self._act("STOP", reason=f"wait after safety veto ({st['wait_left']} more)")
        plan = st["plan"]
        if plan is not None and st.get("goal") is not None and v.goal != st["goal"]:
            plan = self._plan(rid, v, "goal changed: re-plan")
        elif plan is None:
            plan = self._plan(rid, v, "initial")
        elif st.pop("replan_mates", False):
            plan = self._plan(rid, v, "vetoed and waited: re-plan around teammates", avoid_mates=True)
        elif v.shared_version != st["version"]:
            g, _ = planning_view(v.base, v.known)
            remaining = plan.cells if plan.ok else []
            if not plan.ok or path_blocked(g, remaining):
                plan = self._plan(rid, v, f"shared map v{v.shared_version}: path blocked")
            else:
                st["version"] = v.shared_version
        if not plan.ok:
            return self._act("STOP", reason=f"no path ({plan.error_code})")
        wps = plan.waypoints
        x, y, yaw = v.pose
        while st["wp"] < len(wps) - 1 and math.dist(wps[st["wp"]], (x, y)) < f.reach_wp_m:
            st["wp"] += 1
        tgt = wps[min(st["wp"], len(wps) - 1)]
        d = math.dist(tgt, (x, y))
        room = None if (v.sonar_m is None or v.sonar_m >= SONAR_MAX_M) else v.sonar_m - SONAR_OFFSET_M - SONAR_STOP_M
        if room is not None and room < 0.10 and d < 0.15 and st["wp"] < len(wps) - 1:
            st["wp"] += 1  # blocked ahead and the waypoint is nearly reached: head for the next one instead
            tgt = wps[st["wp"]]
            d = math.dist(tgt, (x, y))
        err = wrap(math.atan2(tgt[1] - y, tgt[0] - x) - yaw)
        meta = {"waypoint": [round(tgt[0], 3), round(tgt[1], 3)], "bearing_err_deg": round(math.degrees(err), 1),
                "path_len_m": round(plan.length_m or 0, 3), "plan_reason": st.get("reason")}
        if abs(math.degrees(err)) > f.heading_tol_deg:
            big = abs(math.degrees(err)) >= f.big_turn_deg
            name = f"TURN_{'LEFT' if err > 0 else 'RIGHT'}_{30 if big else 15}DEG"
            return self._act(name, **meta)
        want = "FORWARD_20CM" if d >= f.long_step_m else "FORWARD_10CM"
        if room is not None:  # own ultrasonic: take the step the firmware allows
            if want == "FORWARD_20CM" and room < 0.20:
                want = "FORWARD_10CM"
            if room < 0.10:
                st["sonar_veto"] = True  # something close ahead: mark it, re-plan next time
                st["replan_mates"] = True
                return self._act("STOP", reason=f"ultrasonic {v.sonar_m * 100:.0f} cm ahead", **meta)
        return self._act(want, **meta)

    def feedback(self, decisions: dict) -> None:
        for rid, d in decisions.items():
            s = d.get("safety")
            st = self.r.get(rid)
            if st is None:
                continue
            if s and not s["ok"]:
                reason = s.get("reason") or ""
                if reason.startswith("ultrasonic"):
                    st["sonar_veto"] = True  # obstacle ahead: mark it and re-plan right away, no waiting
                    st["replan_mates"] = True
                elif "teammate" in reason:
                    st["wait_left"] = self.fcfg.wait_before_replan  # let the other robot pass, then re-plan
                    st["replan_mates"] = True
                else:  # known obstacle on the body sweep (grid path vs 237 mm body)
                    st["replan_mates"] = True
                    if d.get("requested_kind") == "turn":
                        st["backoff"] = True

    def note_sonar(self, rid, view):
        """Ultrasonic veto: remember an obstacle at the echo (sensor information) for this robot's planner."""
        st = self.r[rid]
        if st.pop("sonar_veto", False) and view.sonar_m is not None and view.pose is not None:
            x, y, yaw = view.pose
            d = 0.12 + view.sonar_m
            p = (x + d * math.cos(yaw), y + d * math.sin(yaw))
            if all(math.dist(p, e[:2]) > 0.05 for e in st["extra"]):
                st["extra"].append((*p, self.fcfg.sonar_obstacle_r_m))
                del st["extra"][:-20]

    def stats(self) -> dict:
        return {"replans": sum(s["replans"] for s in self.r.values()), "waits": sum(s["waits"] for s in self.r.values()),
                "plan_failures": sum(s["plan_fail"] for s in self.r.values())}


# ============================================================================================ MARL
class MARLNavigationController(NavigationController):
    """Decentralised execution of a trained QMIX / COMA / MAPPO policy: each robot's action from its OWN observation
    vector and agent id only (the mixer / critics are not loaded)."""

    mode = "marl"

    def __init__(self, checkpoint: str | None, env_spec: dict | None = None, encoder=None, policy=None,
                 algorithm: str | None = None):
        """policy: an object with .spec / .train_state / .act(vec, slot, avail) (training-time validation uses the
        learner's network in memory); otherwise the decentralised network is loaded from `checkpoint`.
        algorithm: if given, the checkpoint must have been trained with it."""
        from .marl.base import DecentralizedPolicy

        self.policy = policy if policy is not None else DecentralizedPolicy(checkpoint, env_spec, algorithm)
        self.algorithm = getattr(self.policy, "algorithm", algorithm)
        self.encoder = encoder
        self.checkpoint = str(checkpoint) if checkpoint else "in-memory"
        self.n_decisions = 0

    def reset(self, env) -> None:
        super().reset(env)
        if self.encoder is None:
            self.encoder = env.encoder
        if self.policy.spec["obs_dim"] != self.encoder.obs_dim:
            from .marl.qmix import CheckpointError

            raise CheckpointError(f"checkpoint obs_dim {self.policy.spec['obs_dim']} != encoder {self.encoder.obs_dim}")

    def decide(self, views: dict) -> dict:
        out = {}
        for rid, v in views.items():
            vec = self.encoder.encode(v)
            avail = np.ones(len(self.names), bool)
            a, q = self.policy.act(vec, self.slots[rid], avail)
            self.n_decisions += 1
            out[rid] = Decision(a, self.names[a], {"mode": self.mode, "algorithm": self.algorithm,
                                                   "score_max": round(float(q.max()), 3),
                                                   "score_chosen": round(float(q[a]), 3)})
        return out

    def stats(self) -> dict:
        return {"decisions": self.n_decisions}

    def describe(self) -> dict:
        ts = self.policy.train_state or {}
        return {**super().describe(), "algorithm": self.algorithm, "checkpoint": self.checkpoint,
                "trained": {k: ts.get(k) for k in ("total_episodes", "env_steps", "stage_index", "seed")}}


# ============================================================================================ hybrid
class HybridNavigationController(NavigationController):
    """MAPPO (or another trained policy) drives; an A* reference path on the SHARED map supervises.

        NORMAL       the policy's own action (unchanged checkpoint, unchanged observation)
        GUIDED       the policy still chooses, but only among actions that make progress along the A* reference
                     (action mask over the 8 macro-actions; the policy interface already takes `avail`)
        RECOVERY     the A* follower drives for a bounded time (re-planned from the current pose, teammates as
                     obstacles), then control returns to the policy
        SAFETY_STOP  STOP (pose lost, no path, recovery limit)
    One Decision per robot per step: the policy and A* never both command the same robot.
    The reference path is re-checked whenever the shared map version changes (re-planned if blocked)."""

    mode = "hybrid"

    def __init__(self, checkpoint: str | None, env_spec: dict | None = None, algorithm: str | None = None,
                 cfg=None, astar: AStarConfig | None = None, policy=None):
        from .path_supervisor import HybridConfig, PathSupervisor

        self.cfg = cfg or HybridConfig.load()
        self.policy_ctl = MARLNavigationController(checkpoint, env_spec, algorithm=algorithm, policy=policy)
        self.algorithm = self.policy_ctl.algorithm
        self.astar = AStarNavigationController(astar)
        self.sup = PathSupervisor(self.cfg)
        self.checkpoint = self.policy_ctl.checkpoint

    def reset(self, env) -> None:
        from .path_supervisor import PathSupervisor

        super().reset(env)
        self.policy_ctl.reset(env)
        self.astar.reset(env)
        self.sup = PathSupervisor(self.cfg)
        self.specs = list(env.cfg.motion.actions)
        self.env_motion = env.cfg.motion
        self.ref: dict = {}
        self.counts = {m: 0 for m in ("NORMAL", "GUIDED", "RECOVERY", "SAFETY_STOP")}
        self.guided_overrides = 0
        self.recovery_replans = 0
        self.yield_astar = AStarNavigationController(self.astar.acfg)
        self.yield_astar.reset(env)
        self.yld: dict = {}
        self.yield_events = 0
        self.vetoed: dict = {}
        from .motion_safety import PreActionSafety
        self.safety = PreActionSafety(env.cfg.motion) if self.cfg.pre_action_safety else None
        self.task_fp: dict = getattr(self, "task_fp", {})       # rid -> motion_safety.TaskFootprint (set by a task)
        self.groups: dict = getattr(self, "groups", {})         # rid -> formation group id (partners stop together)
        self.safety_blocks = 0
        self._safe = None
        from .passage import PassageManager
        self.passages = PassageManager() if self.cfg.passage_leases else None
        self.passage_blocks = 0
        self.last_fwd: dict = {}
        self.bumps: dict = {}
        self.bump_events = 0

    # ---------------------------------------------------------------- reference path (A* on the shared map)
    def _ref(self, rid, v, force: str | None = None):
        from .path_supervisor import ReferencePath

        st = self.astar.r[rid]
        plan = st["plan"]
        if force:
            plan = self.astar._plan(rid, v, force, avoid_mates=True)
        elif plan is None:
            plan = self.astar._plan(rid, v, "initial")
        elif not plan.ok and v.t - st.get("retry_t", -1e9) >= 2.0:
            st["retry_t"] = v.t        # no path (e.g. a teammate in the only passage): try again every 2 s
            plan = self.astar._plan(rid, v, "no path: retry")
        elif st.get("goal") is not None and v.goal != st["goal"]:
            plan = self.astar._plan(rid, v, "goal changed: re-plan")
        elif self.cfg.replan_on_map_version and v.shared_version != st["version"]:
            g, _ = planning_view(v.base, v.known)
            if not plan.ok or path_blocked(g, plan.cells):
                plan = self.astar._plan(rid, v, f"shared map v{v.shared_version}: reference blocked")
            else:
                st["version"] = v.shared_version
        cur = self.ref.get(rid)
        if cur is None or cur._plan is not plan:
            cur = ReferencePath(rid, tuple(v.goal), [tuple(w) for w in plan.waypoints] if plan.ok else [],
                                v.shared_version, v.t, valid=bool(plan.ok), reason=plan.error_code)
            cur._plan = plan
            self.ref[rid] = cur
        return cur

    # ---------------------------------------------------------------- guided action mask
    def _guided_mask(self, v, ref) -> np.ndarray:
        x, y, yaw = v.pose
        e, s = ref.project((x, y))
        tgt = ref.point_at(s + self.cfg.guided_lookahead_m)
        if math.dist(tgt, (x, y)) < 0.03:
            tgt = ref.waypoints[-1]
        err0 = wrap(math.atan2(tgt[1] - y, tgt[0] - x) - yaw)
        c0 = ref.cost((x, y))
        avail = np.zeros(len(self.names), bool)
        for i, sp in enumerate(self.specs):
            if sp.distance_m and sp.distance_m > 0:
                nx_, ny_ = x + sp.distance_m * math.cos(yaw), y + sp.distance_m * math.sin(yaw)
                avail[i] = abs(math.degrees(err0)) < 35.0 and ref.cost((nx_, ny_)) <= c0 - self.cfg.guided_min_gain_m
            elif sp.turn_deg:
                err1 = wrap(err0 - math.radians(sp.turn_deg))
                avail[i] = abs(math.degrees(err0)) > 10.0 and abs(err1) < abs(err0) - math.radians(5.0)
        return avail

    # ---------------------------------------------------------------- contact detection (forward without motion)
    def _bump_check(self, rid, v):
        last = self.last_fwd.pop(rid, None)
        if last is None or v.pose is None:
            return
        if math.dist(last["pose"][:2], v.pose[:2]) < self.cfg.bump_min_move_m:
            x, y, a = last["pose"]
            front = (x + 0.20 * math.cos(a), y + 0.20 * math.sin(a))
            self.bumps[rid] = {"t": float(v.t), "at": front}
            self.bump_events += 1
            st = self.astar.r.get(rid)
            if st is not None:                        # the planner gets the contact point as an obstacle
                st["extra"].append((*front, 0.08))
                del st["extra"][:-20]
            self._ref(rid, v, force="contact ahead: re-plan around it")

    def _note_forward(self, rid, v, d):
        if v.pose is not None and self.specs[d.action].kind == "move" and self.specs[d.action].distance_m > 0:
            self.last_fwd[rid] = {"pose": tuple(v.pose), "t": float(v.t)}

    # ---------------------------------------------------------------- narrow-passage leases
    def _passage_mask(self, rid, v):
        from .motion_safety import _spec_motion, sweep_poses

        pm = self.passages
        pm.update_map(v.base, v.known, v.shared_version)
        ref = self._ref(rid, v)
        blocked = pm.step(rid, v, ref, self._remaining(rid, v.pose), v.teammates or {}, float(v.t))
        if not blocked:
            return
        keep = self.cfg.passage_keepout_m
        cells = np.isin(pm.labels, list(blocked))
        ys, xs = np.nonzero(cells)
        pts = np.array([v.base.cell_to_world(int(a), int(b)) for a, b in zip(ys, xs)])
        holder = next((pm.holder(p) for p in blocked if pm.holder(p)), None)
        for i, sp in enumerate(self.specs):
            if not self._safe[i] or sp.kind == "stop":
                continue
            dist, turn, _ = _spec_motion(sp, self.env_motion)
            for p in sweep_poses(v.pose, dist, turn)[1:]:
                if len(pts) and np.min(np.hypot(pts[:, 0] - p[0], pts[:, 1] - p[1])) < keep:
                    # entering / staying near a passage another robot holds: allowed only when moving away
                    d0 = np.min(np.hypot(pts[:, 0] - v.pose[0], pts[:, 1] - v.pose[1]))
                    d1 = np.min(np.hypot(pts[:, 0] - p[0], pts[:, 1] - p[1]))
                    if d1 < d0 - 1e-4:
                        self._safe[i] = False
                        self._safe_why[sp.name] = f"passage {sorted(blocked)} held by {holder}"
                        self.passage_blocks += 1
                        break
        if holder:
            self.sup.state(rid).blocked_by_mate = holder

    # ---------------------------------------------------------------- deadlock arbitration (two robots waiting)
    def _remaining(self, rid, pose) -> float:
        r = self.ref.get(rid)
        if r is None or not r.valid or pose is None:
            return math.inf
        return r.length_m - r.project(pose[:2])[1]

    def _retreat_spot(self, v, oid):
        g, _ = planning_view(v.base, v.known)
        trav = g.traversable()
        other_ref = self.ref.get(oid)
        op = v.teammates[oid]["pose"]
        x, y = v.pose[:2]
        best = None
        r = 0.15
        while r <= self.cfg.yield_retreat_search_m + 1e-9:
            for k in range(16):
                a = 2 * math.pi * k / 16
                c = (x + r * math.cos(a), y + r * math.sin(a))
                cell = g.world_to_cell(*c)
                if cell is None or not trav[cell]:
                    continue
                if math.dist(c, op[:2]) < self.cfg.yield_retreat_clear_m:
                    continue
                if other_ref is not None and other_ref.valid and other_ref.project(c)[0] < self.cfg.yield_retreat_clear_m:
                    continue
                return c
            r += 0.05
        return best

    def _yield(self, rid, v, sv, ref):
        """Both robots waiting on each other (stall cause 'yield') for yield_deadlock_s: the robot with MORE remaining
        reference length (tie: later slot) steps to a side spot off the other's reference path and waits until the
        other is yield_release_m away / arrived (or yield_wait_max_s). One rule for any pair, any mission."""
        import dataclasses

        c, t = self.cfg, float(v.t)
        st = self.yld.setdefault(rid, {"since": None, "active": False})
        if st["active"]:
            tm = v.teammates.get(st["other"]) or {}
            op = tm.get("pose")
            if (tm.get("arrived") or op is None or math.dist(op[:2], v.pose[:2]) >= c.yield_release_m
                    and self._remaining(st["other"], op) < st["other_rem0"] - 0.15) or t - st["t0"] > c.yield_wait_max_s:
                st.update(active=False, since=None)
                self._ref(rid, v, force="yield released: re-plan from the side spot")
                return None
            if st["spot"] is None or math.dist(st["spot"], v.pose[:2]) < 0.08:
                return Decision(self.idx_stop, "STOP", {"by": "yield_wait", "other": st["other"]})
            hist = st.setdefault("hist", [])
            hist.append(tuple(v.pose[:2]))
            # face-to-face: a turn towards the side spot sweeps into the other robot and gets vetoed -> back off
            # straight first (at most 3 x 10 cm), then try the side spot again
            if len(hist) >= 3 and math.dist(hist[-3], hist[-1]) < 0.03 and st.get("backs", 0) < 3:
                st["backs"] = st.get("backs", 0) + 1
                hist.clear()
                return Decision(self.names.index("BACKWARD_10CM"), "BACKWARD_10CM", {"by": "yield_backoff",
                                                                                   "other": st["other"]})
            vv = dataclasses.replace(v, goal=st["spot"])
            d = self.yield_astar._decide_one(rid, vv)
            return Decision(d.action, d.name, {"by": "yield_move", "other": st["other"], **d.meta})
        if sv.get("stall") != "yield":
            st["since"] = None
            return None
        st["since"] = st["since"] if st["since"] is not None else t
        if t - st["since"] < c.yield_deadlock_s:
            return None
        mates = [(math.dist(tm["pose"][:2], v.pose[:2]), oid) for oid, tm in v.teammates.items()
                 if tm.get("pose") is not None and not tm.get("arrived")]
        if not mates:
            return None
        oid = self.sup.state(rid).blocked_by_mate or min(mates)[1]
        if oid not in v.teammates or v.teammates[oid].get("pose") is None:
            oid = min(mates)[1]
        op = v.teammates[oid]["pose"]
        mine, theirs = self._remaining(rid, v.pose), self._remaining(oid, op)
        lower = mine > theirs + 1e-6 or (abs(mine - theirs) <= 1e-6 and self.slots[rid] > self.slots[oid])
        if not lower:
            return None
        spot = self._retreat_spot(v, oid)
        st.update(active=True, other=oid, spot=spot, t0=t, other_rem0=theirs, safe_backs=0, backs=0)
        self.yield_events += 1
        if spot is not None:
            self.yield_astar._plan(rid, dataclasses.replace(v, goal=spot), "yield: side spot", avoid_mates=True)
        return Decision(self.idx_stop, "STOP", {"by": "yield_start", "other": oid, "spot": spot})

    # ---------------------------------------------------------------- decide
    def decide(self, views: dict) -> dict:
        out = {}
        for rid, v in views.items():
            out[rid] = self._decide_one(rid, v)
        return out

    def _decide_one(self, rid, v) -> Decision:
        """Pre-action safety mask first (whole motion sweep vs map, reachable regions of other robots, sonar, task
        footprint); the core decision only chooses among safe actions; a final guard turns anything unsafe into STOP."""
        self._safe = None
        self._bump_check(rid, v)
        if self.safety is not None and v.pose is not None:
            self._safe, why = self.safety.safe_mask(v, self.task_fp.get(rid))
            self._safe_why = why
            bump = self.bumps.get(rid)
            if bump is not None and v.t - bump["t"] < self.cfg.bump_block_s:
                # a forward step that did not move = contact with something the map and the sonar do not show:
                # no forward until the A* reference has been re-planned around it and the hold time is over
                fresh = not bump.get("backed")
                ib = self.names.index("BACKWARD_10CM")
                for i, sp in enumerate(self.specs):
                    # just touched: back away first (turning in place while touching keeps the contact)
                    blocked = (sp.kind == "move" and sp.distance_m > 0) or (fresh and self._safe[ib] and i not in (ib, 0))
                    if blocked and self._safe[i]:
                        self._safe[i] = False
                        self._safe_why[sp.name] = f"contact ahead (forward did not move at t={bump['t']:.1f})"
                if fresh:
                    bump["backed"] = True
            # which teammate blocks the motions that would make progress (forward): for the stall cause / arbitration
            mates = [r.split(" ")[0] for n, r in why.items() if n.startswith("FORWARD") and r and
                     (" reachable region" in r or " lost (" in r)]
            self.sup.state(rid).blocked_by_mate = mates[0] if mates else None
            if self.passages is not None and v.goal is not None:
                self._passage_mask(rid, v)
        fn = (getattr(self, "action_constraints", None) or {}).get(rid)
        if fn is not None and v.pose is not None:
            # external, robot-specific constraints (e.g. live: keep the anchoring marker in view while the SLAM
            # registration has no scale). Only masks actions; the policy / checkpoint are unchanged.
            bad = fn(v, self.specs, self.env_motion) or {}
            if bad:
                if self._safe is None:
                    self._safe, self._safe_why = np.ones(len(self.specs), dtype=bool), {}
                for i, sp in enumerate(self.specs):
                    if sp.name in bad and self._safe[i]:
                        self._safe[i] = False
                        self._safe_why[sp.name] = bad[sp.name]
        grp = (getattr(self, "groups", None) or {}).get(rid)
        if grp is not None:          # formation (e.g. two carriers): if a partner is stopped for safety, stop too
            for oid, g in self.groups.items():
                if oid != rid and g == grp and (self.sup.state(oid).mode == "SAFETY_STOP" or self.sup.state(oid).terminal):
                    return Decision(self.idx_stop, "STOP", {"mode": self.mode, "hybrid": "SAFETY_STOP",
                                                            "why": f"formation partner {oid} stopped"})
        d = self._decide_core(rid, v)
        if self._safe is not None and not self._safe[d.action]:
            self.safety_blocks += 1
            alt = None
            ib = self.names.index("BACKWARD_10CM")
            st = self.yld.get(rid) or {}
            if d.meta.get("hybrid") in ("RECOVERY", "YIELD") and self._safe[ib] and st.get("safe_backs", 0) < 4:
                # yielding / recovering and the wanted motion is unsafe: make room by backing off (bounded)
                alt = ib
                if d.meta.get("hybrid") == "YIELD":
                    st["safe_backs"] = st.get("safe_backs", 0) + 1
            a = alt if alt is not None else self.idx_stop
            d = Decision(a, self.names[a], {**d.meta, "safety_block": self._safe_why.get(d.name), "wanted": d.name})
        self._note_forward(rid, v, d)
        return d

    def _decide_core(self, rid, v) -> Decision:
        if v.pose is None or v.loc_status not in ("localized", "degraded") or v.goal is None:
            sv = self.sup.update(v, self.ref.get(rid))
            self.counts["SAFETY_STOP"] += 1
            return Decision(self.idx_stop, "STOP", {"mode": self.mode, "hybrid": sv.get("mode"), "why": sv.get("why")})
        ref = self._ref(rid, v)
        prev_mode = self.sup.state(rid).mode
        sv = self.sup.update(v, ref)
        m = sv["mode"]
        if m == "RECOVERY" and prev_mode != "RECOVERY":
            ref = self._ref(rid, v, force="recovery: re-plan from the current pose around teammates")
            self.recovery_replans += 1
        meta = {"mode": self.mode, "hybrid": m, **{k: sv.get(k) for k in ("xte", "remaining", "stall", "detour")}}
        y = self._yield(rid, v, sv, ref)
        if y is not None:
            self.counts["YIELD"] = self.counts.get("YIELD", 0) + 1
            return Decision(y.action, y.name, {**meta, "hybrid": "YIELD", **y.meta, "mode": self.mode})
        self.counts[m] += 1
        if m == "SAFETY_STOP":
            return Decision(self.idx_stop, "STOP", {**meta, "why": sv.get("why")})
        if m == "RECOVERY":
            d = self.astar._decide_one(rid, v)
            bad = self.vetoed.get(rid)
            rs = self.sup.state(rid)
            if (bad is not None and v.t - bad[1] <= 1.5 and self._kind(bad[0]) == "fwd" and self._kind(d.action) == "fwd"
                    and getattr(rs, "rec_backs", 0) < 2):
                # the A* step repeats a refused forward: back off 10 cm and re-plan around teammates (bounded)
                rs.rec_backs = getattr(rs, "rec_backs", 0) + 1
                self.astar.r[rid]["replan_mates"] = True
                i = self.names.index("BACKWARD_10CM")
                return Decision(i, "BACKWARD_10CM", {**meta, "by": "recovery_backoff"})
            if self._kind(d.action) != "fwd" or bad is None or v.t - bad[1] > 1.5:
                rs.rec_backs = 0
            return Decision(d.action, d.name, {**meta, "by": "astar", **d.meta, "mode": self.mode})
        vec = self.policy_ctl.encoder.encode(v)
        slot = self.slots[rid]
        if m == "GUIDED":
            avail = self._guided_mask(v, ref)
            bad = self.vetoed.get(rid)
            if bad is not None and v.t - bad[1] <= 3.0:
                # do not offer the refused action, nor any action of the same kind (forward 10 / 20 both hit it)
                k = self._kind(bad[0])
                for i in range(len(avail)):
                    if self._kind(i) == k:
                        avail[i] = False
            if self._safe is not None:
                avail &= self._safe
            if avail.any():
                a, q = self.policy_ctl.policy.act(vec, slot, avail)
                a0 = int(np.argmax(q))
                if a0 != a:
                    self.guided_overrides += 1
                d = Decision(a, self.names[a], {**meta, "by": "policy_masked", "policy_first": self.names[a0]})
                return self._astar_if_policy_stops(rid, v, d)
            d = self.astar._decide_one(rid, v)          # no progressing action left: the A* step (still one command)
            return Decision(d.action, d.name, {**meta, "by": "astar_step"})
        safe = self._safe if self._safe is not None else np.ones(len(self.names), bool)
        a, q = self.policy_ctl.policy.act(vec, slot, safe)
        d = Decision(a, self.names[a], {**meta, "by": "policy", "policy_first": self.names[int(np.argmax(q))]})
        return self._astar_if_policy_stops(rid, v, d)

    def _astar_if_policy_stops(self, rid, v, d: Decision) -> Decision:
        """MAPPO decides; if it chooses STOP before the goal while the robot is free to move, the A* step is
        executed instead (no stall timer). Safety still decides: the A* action must pass the same pre-action mask
        (map sweep, teammates' reachable regions, sonar, live view constraints), otherwise STOP stays."""
        at_goal = v.goal is not None and v.pose is not None and math.dist(v.pose[:2], v.goal[:2]) <= self.goal_tol_m()
        if (d.action != self.idx_stop or v.arrived or at_goal or not self.cfg.astar_on_policy_stop
                or d.meta.get("hybrid") in ("SAFETY_STOP", "YIELD")
                or (getattr(self, "groups", None) or {}).get(rid) is not None):
            # formation members (e.g. two cargo carriers) keep the policy's joint STOP: one partner stepping alone
            # would break the pair
            return d
        near = [oid for oid, t in (v.teammates or {}).items() if t.get("pose") is not None and not t.get("arrived")
                and math.dist(t["pose"][:2], v.pose[:2]) < self.cfg.astar_on_stop_clear_m]
        if near:
            # another robot close by: the policy's STOP is likely a deliberate yield (narrow passages) -> keep it;
            # the stall supervisor (GUIDED / RECOVERY / YIELD) handles a real deadlock
            return Decision(d.action, d.name, {**d.meta, "astar_fallback": f"kept STOP: {near} within "
                                                                         f"{self.cfg.astar_on_stop_clear_m} m"})
        s = self.astar._decide_one(rid, v)
        if s.action == self.idx_stop or (self._safe is not None and not self._safe[s.action]):
            return Decision(d.action, d.name, {**d.meta, "astar_fallback": f"A* {s.name} not allowed"})
        self.counts["ASTAR_ON_STOP"] = self.counts.get("ASTAR_ON_STOP", 0) + 1
        return Decision(s.action, s.name, {**d.meta, "by": "astar_on_policy_stop", "policy_first": "STOP"})

    def goal_tol_m(self) -> float:
        env = getattr(self, "env", None)
        return float(getattr(getattr(env, "cfg", None), "goal_tolerance_m", 0.12) or 0.12)

    def _kind(self, a: int) -> str:
        sp = self.specs[a]
        if sp.distance_m and sp.distance_m > 0:
            return "fwd"
        if sp.distance_m and sp.distance_m < 0:
            return "back"
        if sp.turn_deg:
            return "turn_l" if sp.turn_deg > 0 else "turn_r"
        return "stop"

    @property
    def idx_stop(self) -> int:
        return self.names.index("STOP")

    def feedback(self, decisions: dict) -> None:
        self.astar.feedback(decisions)
        self.yield_astar.feedback(decisions)
        for rid, d in decisions.items():
            s = d.get("safety")
            if s and not s["ok"]:
                self.sup.note_veto(rid, s.get("reason") or "veto")
                st = self.sup.state(rid)
                self.vetoed[rid] = (int(d["requested"]), st.last_t if st.last_t is not None else 0.0)

    def stats(self) -> dict:
        return {"hybrid": {"decisions_by_mode": dict(self.counts), "guided_overrides": self.guided_overrides,
                           "yield_events": self.yield_events, "safety_blocks": self.safety_blocks,
                           "passage_blocks": self.passage_blocks, "bump_events": self.bump_events,
                           "passage_events": (self.passages.events[-30:] if self.passages else None),
                           "safety_reasons": dict(self.safety.counts) if self.safety else None,
                           "recovery_replans": self.recovery_replans,
                           "robots": {rid: self.sup.summary(rid) for rid in self.sup.r}},
                "replans": self.astar.stats()["replans"]}

    def describe(self) -> dict:
        return {**super().describe(), "algorithm": self.algorithm, "checkpoint": self.checkpoint,
                "supervisor": self.cfg.to_dict()}


# ============================================================================================ selector
def make_controller(mode: str, checkpoint: str | None = None, env_spec: dict | None = None,
                    fallback: str | None = None, astar: AStarConfig | None = None,
                    algorithm: str | None = None) -> NavigationController:
    """NavigationModeSelector. mode: astar | marl (+ algorithm: qmix | coma | mappo, checked against the checkpoint).
    Errors are raised, not hidden."""
    from .marl.base import ALGORITHMS, CheckpointError

    if mode not in NAV_MODES:
        raise ValueError(f"unknown navigation mode {mode!r}: choose one of {', '.join(NAV_MODES)}")
    if fallback not in (None, "astar"):
        raise ValueError("fallback must be None or 'astar'")
    if algorithm is not None and algorithm not in ALGORITHMS:
        raise ValueError(f"unknown MARL algorithm {algorithm!r}: choose one of {', '.join(ALGORITHMS)}")
    if mode == "astar" and algorithm is not None:
        raise ValueError("--marl-algorithm only applies to --navigation-mode marl")
    if mode == "astar":
        c = AStarNavigationController(astar)
        log.info("navigation mode: astar")
        return c
    if mode == "hybrid":   # no silent fallback: a missing / mismatched checkpoint raises
        c = HybridNavigationController(checkpoint, env_spec, algorithm=algorithm, astar=astar)
        log.info("navigation mode: hybrid / %s + A* supervisor (checkpoint %s)", c.algorithm, checkpoint)
        return c
    try:
        c = MARLNavigationController(checkpoint, env_spec, algorithm=algorithm)
        log.info("navigation mode: marl / %s (checkpoint %s)", c.algorithm, checkpoint)
        return c
    except CheckpointError as e:
        if fallback != "astar":
            raise
        log.warning("navigation mode marl unavailable (%s): EXPLICIT fallback to astar", e)
        c = AStarNavigationController(astar)
        c.fallback_from = f"marl: {e}"
        return c


__all__ = ["NAV_MODES", "Decision", "NavigationController", "AStarNavigationController", "MARLNavigationController",
           "HybridNavigationController", "make_controller"]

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

NAV_MODES = ("astar", "marl")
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
           "make_controller"]

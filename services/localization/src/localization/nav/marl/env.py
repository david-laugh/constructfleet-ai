"""Dec-POMDP for 4 virtual MechDogs: shared mission map, shared world model, macro-actions, common clock.

API shaped like PettingZoo's ParallelEnv (reset / step / agents / possible_agents / observation_space / action_space
/ state) WITHOUT depending on pettingzoo or gymnasium: the repo has neither, the policy code needs only arrays, and
a thin wrapper can be added later if a PettingZoo trainer is wanted. Spaces are described as dicts (shape, dtype).

Information boundary (the point of CTDE):
    AgentView / observation   blueprint (mission map) + shared world snapshot RECEIVED over the (delayed) bus + the
                              robot's own observations + teammates' pose/status messages RECEIVED over the bus + own
                              pose ESTIMATE + own goal. Built by `agent_view()`, which never touches self.truth.
    state()                   global state for the QMIX mixer ONLY (training): true occupancy, true poses, goals.
    reward / termination      judged by the simulator with the ground truth (CollisionValidator, geodesic distance).

Time: common clock, tick dt_s (default 0.5 s). A macro-action runs over several ticks (durations from the measured
MechDog speeds, motion.py); an agent decides only when it is idle. Busy agents' entries in `actions` are ignored and
their action mask allows only the running action (what the learner records for them).
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field

import numpy as np

from localization.common import utc_iso
from localization.explore.frontier import dijkstra, dilate

from ..blueprint import parse_blueprint
from ..collision import (CollisionValidator, ExecutionSafetyChecker, Footprint, ObstacleField, SafetyConfig,
                         simulate_sonar)
from ..grid import NavGrid, parse_blueprint_shape
from ..mission import Mission
from ..motion import ActionExecution, MotionConfig, MotionModel
from ..multisim import ROBOT_IDS
from ..observation import (CONFLICT, FREE, OCCUPIED, UNKNOWN, GroundTruth, LocalObservationMap, ObservationNoise,
                           SensorModel, observation_message, observe)
from ..world_model import FusionPolicy, SharedWorldModel

LOC_STATES = ("localized", "degraded", "stale", "lost")
T_EPOCH = 1_800_000_000.0  # simulated wall clock origin for message timestamps


@dataclass
class RewardConfig:
    progress_per_m: float = 2.0  # potential-based: Phi = -geodesic distance to goal (true map), r = Phi' - Phi
    goal: float = 5.0  # once per robot on arrival
    all_goals: float = 10.0  # once, when every active robot has arrived
    collision: float = -5.0  # per contact event (validator)
    intervention: float = -0.5  # action vetoed by the execution safety checker (risky choice)
    time_per_tick: float = -0.01  # per not-yet-arrived active robot and tick
    turn: float = -0.01  # per turn action started (unnecessary rotation)
    oscillation: float = -0.1  # turn right after a turn the other way
    backward: float = -0.02  # per backward action (blind side)


@dataclass
class EnvConfig:
    dt_s: float = 0.5
    substeps: int = 5
    max_ticks: int = 600  # 300 s of simulated time
    goal_tolerance_m: float = 0.12
    crop_cells: int = 11  # egocentric window crop_cells x crop_cells ...
    crop_res_m: float = 0.10  # ... at this spacing (1.1 m wide), rotated into the robot frame
    state_cells: int = 20  # global state map: 20 x 20 over a 3 m x 3 m frame (0.15 m)
    frame_m: float = 3.0  # largest field (inputs are normalised to it)
    knowledge: str = "shared"  # shared | blueprint_full (stage 2: blueprint is complete, no hidden obstacles)
    observe: bool = True  # robots publish camera observations when idle
    comm_delay_ticks: int = 0  # bus delay for observations, snapshots and teammate status
    loc_dropout_prob: float = 0.0  # per robot and tick: localization lost for a few ticks
    loc_dropout_ticks: tuple = (4, 10)
    obs_false_occupied: float = 0.0
    obs_missed_occupied: float = 0.0
    dynamic_obstacles: tuple = (0, 0)  # obstacles appearing during the episode (truth only)
    dynamic_spawn_ticks: tuple = (20, 150)
    dynamic_remove_prob: float = 0.0  # per episode: one truth-only obstacle (hidden / spawned) disappears mid-episode
    goal_change_prob: float = 0.0  # per episode: one robot gets a new goal mid-episode (Part D re-assignment)
    safety: bool = True  # execution safety checker on
    max_collisions: int | None = None  # terminate (fatal) after this many contact events
    reward: RewardConfig = field(default_factory=RewardConfig)
    motion: MotionConfig = field(default_factory=MotionConfig)
    sensor: SensorModel = field(default_factory=SensorModel)
    fusion: FusionPolicy = field(default_factory=FusionPolicy)

    def __post_init__(self):  # blocks given as plain dicts (JSON config files) -> typed configs
        if isinstance(self.motion, dict):
            self.motion = MotionConfig.from_dict(self.motion)
        if isinstance(self.reward, dict):
            self.reward = RewardConfig(**self.reward)
        if isinstance(self.sensor, dict):
            self.sensor = SensorModel(**self.sensor)
        if isinstance(self.fusion, dict):
            self.fusion = FusionPolicy(**self.fusion)

    def to_dict(self) -> dict:
        d = {k: v for k, v in asdict(self).items() if k not in ("motion", "reward", "sensor", "fusion")}
        d.update(reward=asdict(self.reward), motion=self.motion.to_dict(), sensor=asdict(self.sensor),
                 fusion=asdict(self.fusion))
        return d

    @classmethod
    def from_dict(cls, d: dict) -> "EnvConfig":
        kw = {k: (tuple(v) if isinstance(v, list) else v) for k, v in d.items()
              if k not in ("motion", "reward", "sensor", "fusion")}
        if "reward" in d:
            kw["reward"] = RewardConfig(**d["reward"])
        if "motion" in d:
            kw["motion"] = MotionConfig.from_dict(d["motion"])
        if "sensor" in d:
            kw["sensor"] = SensorModel(**d["sensor"])
        if "fusion" in d:
            kw["fusion"] = FusionPolicy(**d["fusion"])
        return cls(**kw)


@dataclass
class AgentView:
    """Everything a deployed robot (or the PC acting for it) may use. No ground truth in here."""

    robot_id: str
    t: float
    base: NavGrid  # blueprint grid (static + keep-out), shared by all
    known: np.ndarray  # UNKNOWN / FREE / OCCUPIED / CONFLICT on non-static cells (shared snapshot + own)
    pose: tuple | None  # own pose ESTIMATE (last one when lost)
    loc_status: str
    pose_age_s: float
    goal: tuple | None
    arrived: bool
    idle: bool
    remaining_s: float
    prev_action: int
    teammates: dict  # rid -> {"pose", "status", "age_s", "arrived", "sweep", "action"}
    shared_version: int | None
    shared_age_s: float
    active: bool = True
    sonar_m: float | None = None  # forward ultrasonic (sensor reading)

    def blocked(self) -> np.ndarray:
        return self.base.static | self.base.keepout | (self.known == OCCUPIED) | (self.known == CONFLICT)


class ObservationEncoder:
    """AgentView -> fixed-length vector. Needs only the view (usable on the execution side without a simulator)."""

    def __init__(self, cfg: EnvConfig, n_actions: int, fp: Footprint | None = None):
        self.cfg, self.n_actions, self.fp = cfg, n_actions, fp or Footprint()

    @property
    def obs_dim(self) -> int:
        k = self.cfg.crop_cells
        return 4 * k * k + 2 + 2 + len(LOC_STATES) + 3 + self.n_actions + 1 + 5 + 3 * 8 + 4

    def encode(self, v: AgentView) -> np.ndarray:
        """AgentView -> fixed-length float32 vector (map size independent: egocentric, normalised to frame_m)."""
        c = self.cfg
        k, res, F = c.crop_cells, c.crop_res_m, c.frame_m
        out = []
        if not v.active or v.pose is None:
            return np.zeros(self.obs_dim, np.float32)
        x, y, yaw = v.pose
        cy, sy = math.cos(yaw), math.sin(yaw)
        u = (np.arange(k) - k // 2) * res
        U, V = np.meshgrid(u, u)  # U forward, V left
        wx = x + cy * U - sy * V
        wy = y + sy * U + cy * V
        W, H = v.base.bp.width_m, v.base.bp.height_m
        inside = (wx >= 0) & (wx < W) & (wy >= 0) & (wy < H)
        r = v.base.cfg.resolution_m
        iy = np.clip((wy / r).astype(int), 0, v.base.ny - 1)
        ix = np.clip((wx / r).astype(int), 0, v.base.nx - 1)
        blocked = dilate(v.blocked(), 1.0)
        unknown = (v.known == UNKNOWN) & ~v.base.static
        mate = np.zeros_like(wx, bool)
        for tm in v.teammates.values():
            if tm.get("pose") is not None:
                for cx_, cy_ in self.fp.centres(tm["pose"]):
                    mate |= np.hypot(wx - cx_, wy - cy_) < self.fp.radius + res / 2
        out += [(blocked[iy, ix] & inside).ravel(), (unknown[iy, ix] & inside).ravel(), mate.ravel(), (~inside).ravel()]
        loc = np.zeros(len(LOC_STATES))
        if v.loc_status in LOC_STATES:
            loc[LOC_STATES.index(v.loc_status)] = 1
        prev = np.zeros(self.n_actions)
        prev[v.prev_action] = 1
        own = [cy, sy, x / F, y / F, *loc, float(not v.idle), min(v.remaining_s, 5.0) / 5.0, min(v.pose_age_s, 5.0) / 5.0,
               *prev, float(v.arrived)]
        if v.goal is not None:
            dx, dy = v.goal[0] - x, v.goal[1] - y
            gx, gy = cy * dx + sy * dy, -sy * dx + cy * dy
            dist = math.hypot(dx, dy)
            goal = [gx / F, gy / F, dist / F, gx / max(dist, 1e-6), gy / max(dist, 1e-6)]
        else:
            goal = [0.0] * 5
        mates = []
        for oid, tm in sorted(v.teammates.items(), key=lambda kv: math.inf if kv[1].get("pose") is None else
                              math.dist(kv[1]["pose"][:2], (x, y)))[:3]:
            p = tm.get("pose")
            if p is None:
                mates.append([0.0] * 8)
                continue
            dx, dy = p[0] - x, p[1] - y
            rel = p[2] - yaw
            mates.append([1.0, (cy * dx + sy * dy) / F, (-sy * dx + cy * dy) / F, math.hypot(dx, dy) / F,
                          math.cos(rel), math.sin(rel), float(tm.get("arrived", False)), min(tm["age_s"], 5.0) / 5.0])
        while len(mates) < 3:
            mates.append([0.0] * 8)
        win = (unknown[iy, ix] & inside).mean()
        meta = [min(v.shared_age_s, 10.0) / 10.0, float(((v.known == CONFLICT)[iy, ix] & inside).any()), win,
                1.0 if v.sonar_m is None else min(v.sonar_m, 1.0)]
        vec = np.concatenate([np.concatenate(out).astype(np.float32), np.asarray(own, np.float32),
                              np.asarray(goal, np.float32), np.asarray(mates, np.float32).ravel(),
                              np.asarray(meta, np.float32)])
        assert vec.size == self.obs_dim, (vec.size, self.obs_dim)
        return vec



@dataclass
class _Robot:
    rid: str
    active: bool
    pose: tuple  # TRUE pose (simulator only)
    goal: tuple | None
    goal_meta: dict
    est: tuple
    loc_status: str = "localized"
    est_t: float = 0.0
    lost_until: int = -1
    arrived: bool = False
    arrive_tick: int | None = None
    ex: ActionExecution | None = None
    prev_action: int = 0
    last_turn_sign: int = 0
    local: LocalObservationMap | None = None
    seq: int = 0
    known_shared: np.ndarray | None = None
    shared_version: int | None = None
    shared_t: float = -1e9
    mates: dict = field(default_factory=dict)
    collisions: list = field(default_factory=list)
    interventions: int = 0
    travel_m: float = 0.0
    decisions: int = 0
    trajectory: list = field(default_factory=list)
    actions_log: list = field(default_factory=list)
    observe_next: bool = True


def _fin(v):
    return round(float(v), 3) if v is not None and math.isfinite(v) else None


def _moved(traj, n) -> float:
    tail = traj[-n:]
    return sum(math.dist(tail[i][1:3], tail[i + 1][1:3]) for i in range(len(tail) - 1))


class MultiRobotNavEnv:
    metadata = {"name": "dogistics_multi_mechdog_nav_v0"}

    def __init__(self, cfg: EnvConfig | None = None, n_slots: int = 4):
        self.cfg = cfg or EnvConfig()
        self.possible_agents = list(ROBOT_IDS[:n_slots])
        self.n_slots = n_slots
        self.n_actions = self.cfg.motion.n_actions
        self.fp = Footprint()
        self.encoder = ObservationEncoder(self.cfg, self.n_actions, self.fp)
        self.mission: Mission | None = None
        self.agents: list[str] = []

    # ------------------------------------------------------------------ spaces
    @property
    def obs_dim(self) -> int:
        return self.encoder.obs_dim

    @property
    def state_dim(self) -> int:
        return self.cfg.state_cells ** 2 + 10 * self.n_slots + 2

    def observation_space(self, agent: str) -> dict:
        return {"shape": (self.obs_dim,), "dtype": "float32"}

    def action_space(self, agent: str) -> dict:
        return {"n": self.n_actions, "names": self.cfg.motion.names}

    def spec(self) -> dict:
        """Identity of the tensor layout; a checkpoint is only usable when this matches."""
        return {"obs_dim": self.obs_dim, "state_dim": self.state_dim, "n_actions": self.n_actions,
                "actions": self.cfg.motion.names, "n_slots": self.n_slots, "crop_cells": self.cfg.crop_cells,
                "crop_res_m": self.cfg.crop_res_m, "frame_m": self.cfg.frame_m, "layout": "nav-obs.v1"}

    # ------------------------------------------------------------------ reset
    def reset(self, seed: int | None = None, options: dict | None = None):
        opts = options or {}
        m: Mission = opts["mission"]
        self.mission = m
        self.rng = np.random.default_rng(seed if seed is not None else (m.seed or 0))
        self.motion = MotionModel(self.cfg.motion, seed=int(self.rng.integers(1 << 30)))
        bp = parse_blueprint(m.blueprint)
        self.base = NavGrid(bp)
        if self.cfg.knowledge == "blueprint_full" and m.hidden:
            raise ValueError("knowledge=blueprint_full needs a mission without hidden obstacles")
        self.truth = GroundTruth(NavGrid(bp), m.hidden_shapes())
        self.W, self.H = bp.width_m, bp.height_m
        self.t, self.tick = 0.0, 0
        self.world = SharedWorldModel(self.cfg.fusion, clock=lambda: T_EPOCH + self.t)
        self.world.set_blueprint(bp)
        self.bus: list = []  # (deliver_tick, kind, payload)
        self.events: list = []
        self.robots: dict[str, _Robot] = {}
        for rid in self.possible_agents:
            act = rid in m.starts
            p = tuple(m.starts[rid]) if act else (-1.0, -1.0, 0.0)
            g = m.goals.get(rid)
            self.robots[rid] = _Robot(rid, act, p, (g["x_m"], g["y_m"]) if g else None, g or {}, est=p,
                                      local=LocalObservationMap(self.base.ny, self.base.nx))
            self.robots[rid].trajectory.append((0.0, *p))
        self.agents = [r for r in self.possible_agents if self.robots[r].active]
        self._noise = ObservationNoise(p_false_occupied=self.cfg.obs_false_occupied,
                                       p_missed_occupied=self.cfg.obs_missed_occupied,
                                       seed=int(self.rng.integers(1 << 30)))
        self._rebuild_truth()
        self._phi = {r: self._potential(r) for r in self.agents}
        self._schedule_events()
        self.counters = {"collisions": 0, "interventions": 0, "unsolvable": False, "fatal": False,
                         "dynamic_spawned": 0, "dynamic_removed": 0, "goal_changes": 0,
                         "msg_observation": 0, "msg_status": 0, "msg_snapshot": 0, "cells_sent": 0, "bytes_est": 0}
        self.last_decisions: dict = {}
        self._publish_all(observe_all=True)
        self._deliver()
        return self._observations(), self._infos()

    def _rebuild_truth(self):
        tg = self.truth.base
        static = tg.static | tg.keepout
        self.validator = CollisionValidator(static, self.truth.extra_mask, tg.cfg.resolution_m, self.W, self.H, self.fp)
        hard = static | self.truth.extra_mask
        self.passable = ~dilate(hard, (self.fp.width_m / 2) / tg.cfg.resolution_m)
        self._geo = {}
        for rid, r in self.robots.items():
            if r.active and r.goal is not None:
                c = tg.world_to_cell(*r.goal)
                field_ = dijkstra(self.passable, c) if c is not None and self.passable[c] else None
                self._geo[rid] = field_ * tg.cfg.resolution_m if field_ is not None else None

    def geodesic(self, rid: str, xy) -> float:
        f = self._geo.get(rid)
        if f is None:
            return math.inf
        c = self.base.world_to_cell(*xy)
        if c is None:
            return math.inf
        v = f[c]
        if np.isfinite(v):
            return float(v)
        y, x = c
        win = f[max(0, y - 2): y + 3, max(0, x - 2): x + 3]
        fin = win[np.isfinite(win)]
        return float(fin.min() + 0.1) if fin.size else math.inf

    def _potential(self, rid):
        r = self.robots[rid]
        d = self.geodesic(rid, r.pose[:2])
        return -min(d, 2 * self.cfg.frame_m) * self.cfg.reward.progress_per_m

    def _schedule_events(self):
        lo, hi = self.cfg.dynamic_obstacles
        n = int(self.rng.integers(lo, hi + 1)) if hi > 0 else 0
        for i in range(n):
            self.events.append({"tick": int(self.rng.integers(*self.cfg.dynamic_spawn_ticks)), "kind": "spawn",
                                "id": f"dyn-{i + 1}"})
        if self.cfg.dynamic_remove_prob and self.rng.random() < self.cfg.dynamic_remove_prob:
            self.events.append({"tick": int(self.rng.integers(*self.cfg.dynamic_spawn_ticks)), "kind": "remove"})
        if self.cfg.goal_change_prob and self.rng.random() < self.cfg.goal_change_prob and self.agents:
            self.events.append({"tick": int(self.rng.integers(*self.cfg.dynamic_spawn_ticks)), "kind": "goal",
                                "rid": self.agents[int(self.rng.integers(len(self.agents)))]})

    # ------------------------------------------------------------------ views (NO ground truth below)
    def agent_view(self, rid: str) -> AgentView:
        r = self.robots[rid]
        if self.cfg.knowledge == "blueprint_full":
            known = np.where(self.base.static, UNKNOWN, FREE).astype(np.uint8)
        else:
            known = r.known_shared.copy() if r.known_shared is not None else np.full(
                (self.base.ny, self.base.nx), UNKNOWN, np.uint8)
            own = r.local.state
            known[(own == OCCUPIED) & (known != CONFLICT)] = OCCUPIED
            known[(own == FREE) & (known == UNKNOWN)] = FREE
        mates = {}
        for oid, msg in r.mates.items():
            mates[oid] = {**msg, "age_s": self.t - msg["t"]}
        return AgentView(rid, self.t, self.base, known, r.est, r.loc_status, self.t - r.est_t, r.goal, r.arrived,
                         r.ex is None, 0.0 if r.ex is None else r.ex.remaining(self.t), r.prev_action, mates,
                         r.shared_version, self.t - r.shared_t, r.active, self._sonar(rid))

    def _sonar(self, rid):
        """Simulated forward ultrasonic SENSOR reading (computed from the true world like a real echo)."""
        r = self.robots[rid]
        if not r.active:
            return None
        others = [o.pose for o in self.robots.values() if o.active and o.rid != rid]
        return simulate_sonar(self.truth.occupied, self.base.cfg.resolution_m, self.W, self.H, r.pose, others, self.fp)

    def encode(self, v: AgentView) -> np.ndarray:
        return self.encoder.encode(v)

    def state(self) -> np.ndarray:
        """GLOBAL state for the centralised mixer (training only): true occupancy + true robot states."""
        c = self.cfg
        n = c.state_cells
        cell = c.frame_m / n
        occ = np.ones((n, n), np.float32)  # outside the field = blocked
        r = self.base.cfg.resolution_m
        tm = self.truth.occupied | self.truth.base.keepout
        ys, xs = np.nonzero(np.ones_like(tm))
        bx = np.minimum((xs * r / cell).astype(int), n - 1)
        by = np.minimum((ys * r / cell).astype(int), n - 1)
        occ[by, bx] = 0.0
        np.maximum.at(occ, (by, bx), tm[ys, xs].astype(np.float32))
        rob = []
        F = c.frame_m
        for rid in self.possible_agents:
            ro = self.robots[rid]
            if not ro.active:
                rob += [0.0] * 10
                continue
            x, y, yaw = ro.pose
            g = ro.goal or (x, y)
            rob += [x / F, y / F, math.cos(yaw), math.sin(yaw), g[0] / F, g[1] / F, float(ro.arrived), 1.0,
                    float(ro.ex is None), float(ro.loc_status == "lost")]
        cov = self.shared_coverage()
        return np.concatenate([occ.ravel(), np.asarray(rob, np.float32),
                               np.asarray([self.tick / c.max_ticks, cov], np.float32)])

    def shared_coverage(self) -> float:
        free = ~self.truth.occupied & ~self.base.static
        return float(((self.world.state != UNKNOWN) & free).sum() / max(1, free.sum()))

    # ------------------------------------------------------------------ masks
    def needs_decision(self, rid: str) -> bool:
        r = self.robots[rid]
        return r.active and not r.arrived and r.ex is None

    def action_mask(self, rid: str) -> np.ndarray:
        m = np.zeros(self.n_actions, bool)
        r = self.robots[rid]
        if self.needs_decision(rid):
            m[:] = True
        elif r.active and r.ex is not None and not r.arrived:
            m[r.ex.index] = True
        else:
            m[0] = True
        return m

    # ------------------------------------------------------------------ step
    def step(self, actions: dict):
        c = self.cfg
        rw = c.reward
        reward = 0.0
        decided = {}
        checker = ExecutionSafetyChecker(self.fp, SafetyConfig())
        for rid in self.possible_agents:
            if not self.needs_decision(rid):
                continue
            r = self.robots[rid]
            a = int(actions.get(rid, 0))
            if not 0 <= a < self.n_actions:
                raise ValueError(f"{rid}: action {a} outside 0..{self.n_actions - 1}")
            ex = self.motion.start(a, r.pose, self.t)
            safety = None
            if c.safety and ex.spec.kind != "stop":
                v = self.agent_view(rid)
                known = ObstacleField(v.blocked(), self.base.cfg.resolution_m, self.W, self.H)
                est_ex = self.motion.start(a, v.pose, self.t) if v.pose is not None else ex
                mates = {o: {"pose": tm.get("pose"), "age_s": tm["age_s"], "sweep": tm.get("sweep") or []}
                         for o, tm in v.teammates.items()}
                safety = checker.check(rid, est_ex, known, v.loc_status, mates, v.sonar_m, self.t)
                if not safety.ok:
                    r.interventions += 1
                    self.counters["interventions"] += 1
                    reward += rw.intervention
                    a = 0
                    ex = self.motion.start(0, r.pose, self.t)
                else:
                    checker.commit(rid, est_ex.sweep()[::4] + [est_ex.end])
            spec = ex.spec
            if spec.kind == "turn":
                reward += rw.turn
                sign = 1 if spec.turn_deg > 0 else -1
                if r.last_turn_sign and sign != r.last_turn_sign and r.prev_action and \
                        self.cfg.motion.actions[r.prev_action].kind == "turn":
                    reward += rw.oscillation
                r.last_turn_sign = sign
            if spec.kind == "move" and spec.distance_m < 0:
                reward += rw.backward
            r.ex = ex
            r.prev_action = a
            r.decisions += 1
            r.actions_log.append((self.tick, a, None if safety is None else safety.reason))
            decided[rid] = {"action": a, "name": spec.name, "requested": int(actions.get(rid, 0)),
                            "requested_kind": self.cfg.motion.actions[int(actions.get(rid, 0))].kind,
                            "safety": None if safety is None else safety.to_dict()}
            self._announce(rid)
        self.last_decisions = decided
        # ---- motion + true contacts
        poses = {rid: r.pose for rid, r in self.robots.items() if r.active}
        exs = {rid: r.ex for rid, r in self.robots.items() if r.active}
        res = self.validator.run_tick(poses, exs, self.t, self.t + c.dt_s, c.substeps)
        self.t += c.dt_s
        self.tick += 1
        for rid, p in res.poses.items():
            r = self.robots[rid]
            r.travel_m += math.dist(r.pose[:2], p[:2])
            r.pose = p
            if rid in res.collisions:
                r.collisions += [(self.tick, k) for k in res.collisions[rid]]
                n = len(res.collisions[rid])
                self.counters["collisions"] += n
                reward += rw.collision * n
                r.ex = None
                r.observe_next = True
            elif r.ex is not None and r.ex.done(self.t):
                r.ex = None
                r.observe_next = True
            r.trajectory.append((self.t, *r.pose))
        # ---- arrivals
        for rid in self.agents:
            r = self.robots[rid]
            if not r.arrived and r.goal is not None and math.dist(r.pose[:2], r.goal) <= c.goal_tolerance_m:
                r.arrived, r.arrive_tick, r.ex = True, self.tick, None  # navigation layer issues STOP at the goal
                reward += rw.goal
        # ---- events (truth changes)
        for ev in [e for e in self.events if e["tick"] == self.tick]:
            self._apply_event(ev)
        # ---- localization, observations, bus
        self._update_localization()
        self._publish_all()
        self._deliver()
        # ---- potential-based progress + time
        for rid in self.agents:
            r = self.robots[rid]
            phi = self._potential(rid) if not r.arrived else 0.0
            reward += phi - self._phi.get(rid, phi)
            self._phi[rid] = phi
            if not r.arrived:
                reward += rw.time_per_tick
        done_all = all(self.robots[r].arrived for r in self.agents)
        if done_all:
            reward += rw.all_goals
        unsolvable = any(not self.robots[r].arrived and not math.isfinite(self.geodesic(r, self.robots[r].pose[:2]))
                         for r in self.agents)
        fatal = c.max_collisions is not None and self.counters["collisions"] >= c.max_collisions
        self.counters["unsolvable"] |= unsolvable
        self.counters["fatal"] |= fatal
        term = done_all or unsolvable or fatal
        trunc = (not term) and self.tick >= c.max_ticks
        self.team_reward = reward
        obs = self._observations()
        infos = self._infos()
        return (obs, {a: reward for a in self.possible_agents}, {a: term for a in self.possible_agents},
                {a: trunc for a in self.possible_agents}, infos)

    def _apply_event(self, ev):
        if ev["kind"] == "remove":  # an obstacle the blueprint does not know is taken away (truth only)
            if self.truth.extra:
                oid = sorted(self.truth.extra)[int(self.rng.integers(len(self.truth.extra)))]
                self.truth.remove(oid)
                self._rebuild_truth()
                for o in self.agents:
                    self._phi[o] = self._potential(o) if not self.robots[o].arrived else 0.0
                self.counters["dynamic_removed"] += 1
            return
        if ev["kind"] == "goal":
            r = self.robots[ev["rid"]]
            if r.arrived:
                return
            tg = self.truth.planning_grid()
            cand = np.argwhere(tg.classes == 0)
            for _ in range(50):
                iy, ix = cand[self.rng.integers(len(cand))]
                p = tg.cell_to_world(int(iy), int(ix))
                if math.dist(p, r.pose[:2]) > 0.6 and all(math.dist(p, o.goal) > 0.35 for o in self.robots.values()
                                                          if o.goal and o.rid != r.rid):
                    r.goal = p
                    r.goal_meta = {"x_m": p[0], "y_m": p[1], "kind": "reassigned", "zone_id": None}
                    self._rebuild_truth()
                    self._phi[r.rid] = self._potential(r.rid)
                    self.counters["goal_changes"] += 1
                    return
            return
        # spawn a truth-only obstacle ahead of a moving robot (never on a robot / goal, never cutting a goal off)
        movers = [r for r in self.robots.values() if r.active and not r.arrived]
        if not movers:
            return
        r = movers[int(self.rng.integers(len(movers)))]
        for _ in range(30):
            ang = r.pose[2] + self.rng.uniform(-0.6, 0.6)
            d = self.rng.uniform(0.35, 0.8)
            p = (r.pose[0] + d * math.cos(ang), r.pose[1] + d * math.sin(ang))
            if not (0.15 < p[0] < self.W - 0.15 and 0.15 < p[1] < self.H - 0.15):
                continue
            if any(math.dist(p, o.pose[:2]) < 0.3 for o in self.robots.values() if o.active):
                continue
            if any(o.goal and math.dist(p, o.goal) < 0.3 for o in self.robots.values() if o.active):
                continue
            shape = {"type": "circle", "cx_m": round(p[0], 3), "cy_m": round(p[1], 3),
                     "radius_m": round(float(self.rng.uniform(0.05, 0.09)), 3)}
            self.truth.add(ev["id"], parse_blueprint_shape(shape))
            self._rebuild_truth()
            if any(self._geo.get(o) is None or not math.isfinite(self.geodesic(o, self.robots[o].pose[:2]))
                   for o in self.agents if not self.robots[o].arrived):
                self.truth.remove(ev["id"])  # would make a goal unreachable: do not spawn
                self._rebuild_truth()
                continue
            for o in self.agents:
                self._phi[o] = self._potential(o) if not self.robots[o].arrived else 0.0
            self.counters["dynamic_spawned"] += 1
            return

    def _update_localization(self):
        c = self.cfg
        for r in self.robots.values():
            if not r.active:
                continue
            if r.lost_until < self.tick and c.loc_dropout_prob and self.rng.random() < c.loc_dropout_prob:
                r.lost_until = self.tick + int(self.rng.integers(*c.loc_dropout_ticks))
            if self.tick <= r.lost_until:
                r.loc_status = "lost"  # estimate frozen at the last fix
            else:
                r.loc_status = "localized"
                r.est, r.est_t = r.pose, self.t  # simulated localization: exact when available

    # ------------------------------------------------------------------ messages
    def _post(self, kind, payload):
        """Every message is counted (communication cost). Size estimate: JSON header ~400 B + ~10 B per cell for
        observations (local-observation.v1), ~250 B per status (robot-pose.v1 + nav status)."""
        if kind == "observation":
            n = len(payload["cells"]["free"]) + len(payload["cells"]["occupied"])
            self.counters["msg_observation"] += 1
            self.counters["cells_sent"] += n
            self.counters["bytes_est"] += 400 + 10 * n
        elif kind == "status":
            self.counters["msg_status"] += 1
            self.counters["bytes_est"] += 250
        self.bus.append((self.tick + self.cfg.comm_delay_ticks, kind, payload))

    def _announce(self, rid):
        r = self.robots[rid]
        sweep = r.ex.sweep()[::4] + [r.ex.end] if r.ex is not None and r.ex.spec.kind != "stop" else []
        self._post("status", {"rid": rid, "pose": r.est if r.loc_status != "lost" else None, "status": r.loc_status,
                              "t": self.t, "arrived": r.arrived, "sweep": sweep,
                              "action": None if r.ex is None else r.ex.spec.name})

    def _publish_all(self, observe_all: bool = False):
        for rid in self.agents:
            r = self.robots[rid]
            self._announce(rid)
            if self.cfg.observe and (observe_all or (r.observe_next and r.ex is None)):
                r.observe_next = False
                cells = observe(self.truth, r.pose, self.cfg.sensor,
                                self._noise if (self.cfg.obs_false_occupied or self.cfg.obs_missed_occupied) else None)
                r.local.apply(cells, self.t)
                r.seq += 1
                pm = {"x_m": r.est[0] if r.loc_status != "lost" else None, "y_m": r.est[1], "heading_rad": r.est[2],
                      "localization_status": r.loc_status, "source": "simulated"}
                msg = observation_message(rid, r.seq, T_EPOCH + self.t, self.base, pm, cells, self.cfg.sensor)
                self._post("observation", msg)

    def _deliver(self):
        due = [m for m in self.bus if m[0] <= self.tick]
        self.bus = [m for m in self.bus if m[0] > self.tick]
        changed = False
        for _, kind, p in due:
            if kind == "observation":
                res = self.world.handle_observation(p)
                changed |= bool(res.get("cells_changed"))
            elif kind == "status":
                for o in self.robots.values():
                    if o.active and o.rid != p["rid"]:
                        o.mates[p["rid"]] = p
            elif kind == "snapshot":
                for o in self.robots.values():
                    if o.active:
                        o.known_shared, o.shared_version, o.shared_t = p["state"], p["version"], p["t"]
        if changed or self.tick == 0:
            snap = {"state": self.world.state.copy(), "version": self.world.shared_map_version, "t": self.t}
            n_rx = sum(1 for o in self.robots.values() if o.active)
            self.counters["msg_snapshot"] += n_rx  # shared-world.v1 (zlib grid ~ 1-2 kB) to every robot
            self.counters["bytes_est"] += 1500 * n_rx
            if self.cfg.comm_delay_ticks == 0:
                for o in self.robots.values():
                    if o.active:
                        o.known_shared, o.shared_version, o.shared_t = snap["state"], snap["version"], snap["t"]
            else:
                self._post("snapshot", snap)

    # ------------------------------------------------------------------ outputs
    def _observations(self):
        return {rid: self.encode(self.agent_view(rid)) for rid in self.possible_agents}

    def _infos(self):
        return {rid: {"action_mask": self.action_mask(rid), "needs_decision": self.needs_decision(rid),
                      "active": self.robots[rid].active, "arrived": self.robots[rid].arrived}
                for rid in self.possible_agents}

    def metrics(self) -> dict:
        act = [self.robots[r] for r in self.agents]
        arrived = [r for r in act if r.arrived]
        return {
            "mission_id": self.mission.mission_id, "success": all(r.arrived for r in act),
            "goals_reached": len(arrived), "robots": len(act), "ticks": self.tick, "sim_time_s": round(self.t, 2),
            "collisions": self.counters["collisions"],
            "collision_kinds": sorted({k.split(":")[0] for r in act for _, k in r.collisions}),
            "safety_interventions": self.counters["interventions"],
            "travel_m": round(sum(r.travel_m for r in act), 3),
            "mean_ticks_to_goal": None if not arrived else round(float(np.mean([r.arrive_tick for r in arrived])), 1),
            "shared_map_coverage": round(self.shared_coverage(), 4),
            "observation_conflicts": self.world.counters["conflicts_detected"],
            "unsolvable": self.counters["unsolvable"], "fatal": self.counters["fatal"],
            "dynamic_spawned": self.counters["dynamic_spawned"], "dynamic_removed": self.counters["dynamic_removed"],
            "goal_changes": self.counters["goal_changes"],
            "decisions": sum(r.decisions for r in act),
            "comm": {k: self.counters[k] for k in ("msg_observation", "msg_status", "msg_snapshot", "cells_sent",
                                                   "bytes_est")},
            "robots_detail": {r.rid: {"arrived": r.arrived, "remaining_geo_m": None if r.arrived else
                                      _fin(self.geodesic(r.rid, r.pose[:2])),
                                      "moved_last_60_ticks_m": round(_moved(r.trajectory, 60), 3),
                                      "interventions": r.interventions, "collisions": len(r.collisions),
                                      "travel_m": round(r.travel_m, 3)} for r in act},
            "failure": None if all(r.arrived for r in act) else self._failure(act),
        }

    def _failure(self, act) -> str:
        """Main reason the episode did not complete (heuristic, for the failure analysis)."""
        if self.counters["fatal"]:
            return "collision_limit"
        if self.counters["unsolvable"]:
            return "unsolvable"
        left = [r for r in act if not r.arrived]
        if any(r.collisions for r in left):
            return "collided"
        if all(_moved(r.trajectory, 60) < 0.02 for r in left):
            return "stuck_or_idle"  # no robot still on its way moved in the last 30 s
        if all((_fin(self.geodesic(r.rid, r.pose[:2])) or 9) < 0.5 for r in left):
            return "timeout_near_goal"
        return "timeout_far"

    def timestamp(self) -> str:
        return utc_iso(T_EPOCH + self.t)


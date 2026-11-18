"""PC simulation: 4 virtual MechDogs, local observations, Shared World Model, A* re-planning. NO real robot.

Who knows what (the point of this module):
    MultiRobotSim     owns the GroundTruth and the simulated sensor. It hands each robot ONLY the cells its own
                      sensor saw (observation.observe) and moves robots by setting simulated poses.
    VirtualRobot      knows: the blueprint (retained bus message), its own local map, the shared-world snapshots it
                      receives over the bus. It has no reference to GroundTruth or to the SharedWorldModel object.
    SharedWorldModel  gets observations / poses / nav status as bus messages only (world_model.WorldModelNode).
Transport: LoopbackBroker (in-process fake MQTT with the real topic names and JSON payloads).

Robot ids: contracts require `mechdog-NN`; the task's names dog1..dog4 are display aliases (ALIASES).
Poses are `source: simulated` in robot-pose.v1 (LocalizationManager with MapPoseObservation): never a SLAM result.
Robots do not move along their paths here: a plan is a plan, not a driven trajectory (B-06 is not implemented).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field

import numpy as np

from . import messages as M
from .astar import AStarConfig, path_blocked, plan_on_grid, segments_blocked
from .blueprint import Shape, parse_blueprint
from .frames import Pose2D
from .grid import FREE as CLS_FREE
from .grid import GridConfig, NavGrid, PlanResult
from .localization import LocalizationManager, LocConfig, MapPoseObservation
from .mqtt_node import LoopbackBroker
from .observation import (CONFLICT, FREE, OCCUPIED, UNKNOWN, GroundTruth, LocalObservationMap, ObservationNoise,
                          SensorModel, clusters, observation_message, observe)
from .world_model import FusionPolicy, SharedWorldModel, WorldModelNode, planning_view, state_from_world_message

ROBOT_IDS = ("mechdog-01", "mechdog-02", "mechdog-03", "mechdog-04")
ALIASES = {"mechdog-01": "dog1", "mechdog-02": "dog2", "mechdog-03": "dog3", "mechdog-04": "dog4"}
PLACEMENT_CLEARANCE_M = 0.10  # ASSUMED extra gap between robot bodies at placement


class SimClock:
    def __init__(self, t: float):
        self.t = t

    def __call__(self) -> float:
        return self.t


# ============================================================================================ placement
def min_separation_m(cfg: GridConfig) -> float:
    """Two robots may spin in place without touching: body length (237 mm, measured) + assumed clearance."""
    return max(cfg.robot.length_m, 2 * cfg.robot.spin_radius_m) + PLACEMENT_CLEARANCE_M


def place_robots(truth: GroundTruth, robot_ids=ROBOT_IDS, seed: int = 0, min_sep_m: float | None = None,
                 max_tries: int = 20000) -> dict[str, tuple[float, float, float]]:
    """Random, reproducible start poses: centre on a FREE cell of the TRUE grid (robot can stand and turn there,
    inflated by the robot size), inside the map, at least min_sep_m from every other robot. Yaw uniform."""
    g = truth.planning_grid()
    sep = min_separation_m(g.cfg) if min_sep_m is None else min_sep_m
    cand = np.argwhere(g.classes == CLS_FREE)
    if len(cand) == 0:
        raise ValueError("no free cell to place a robot")
    rng = np.random.default_rng(seed)
    out: dict[str, tuple[float, float, float]] = {}
    tries = 0
    for rid in robot_ids:
        while True:
            tries += 1
            if tries > max_tries:
                raise ValueError(f"could not place {len(robot_ids)} robots {sep:.2f} m apart")
            iy, ix = cand[rng.integers(len(cand))]
            x, y = g.cell_to_world(int(iy), int(ix))
            if all(math.dist((x, y), p[:2]) >= sep for p in out.values()):
                out[rid] = (round(x, 3), round(y, 3), round(float(rng.uniform(-math.pi, math.pi)), 4))
                break
    return out


def validate_placement(truth: GroundTruth, poses: dict, min_sep_m: float | None = None) -> list[str]:
    g = truth.planning_grid()
    sep = min_separation_m(g.cfg) if min_sep_m is None else min_sep_m
    problems = []
    for rid, (x, y, _) in poses.items():
        c = g.class_at(x, y)
        if c is None:
            problems.append(f"{rid}: outside the map")
        elif c != CLS_FREE:
            problems.append(f"{rid}: cell class {c} (not free: obstacle / inflated / no room to turn)")
    ids = sorted(poses)
    for i, a in enumerate(ids):
        for b in ids[i + 1:]:
            d = math.dist(poses[a][:2], poses[b][:2])
            if d < sep:
                problems.append(f"{a}-{b}: {d:.3f} m apart < {sep:.3f} m")
    return problems


# ============================================================================================ robot
@dataclass
class ReplanRecord:
    trigger: str
    shared_map_version: int | None
    blocked_cells: int
    before: PlanResult
    after: PlanResult


class VirtualRobot:
    def __init__(self, robot_id: str, transport, clock, sensor: SensorModel, astar: AStarConfig | None = None,
                 auto_replan: bool = True):
        self.robot_id = robot_id
        self.alias = ALIASES.get(robot_id, robot_id)
        self.t = transport
        self.clock = clock
        self.sensor = sensor
        self.astar = astar or AStarConfig()
        self.auto_replan = auto_replan
        self.loc = LocalizationManager(LocConfig(), clock)
        self.base: NavGrid | None = None
        self.local: LocalObservationMap | None = None
        self.shared_state: np.ndarray | None = None
        self.shared_map_version: int | None = None
        self.shared_rejections: list[str] = []
        self.simulated_pose: tuple[float, float, float] | None = None
        self.visible_obstacles: list[dict] = []
        self.last_observation_time: float | None = None
        self.current_goal: tuple[float, float] | None = None
        self.planned_path: PlanResult | None = None
        self.replans: list[ReplanRecord] = []
        self.seq = 0
        self.errors: list[str] = []
        transport.on_message = self._on_message
        transport.subscribe(M.T_BLUEPRINT, 1)
        transport.subscribe(M.T_WORLD, 1)

    # ------------------------------------------------------------------ bus
    def _pub(self, topic, msg, qos=1, retain=False):
        self.t.publish(topic, json.dumps(msg, ensure_ascii=False, allow_nan=False), qos, retain)

    def _on_message(self, topic: str, payload: bytes):
        try:
            msg = json.loads(payload)
            if topic == M.T_BLUEPRINT:
                bp = parse_blueprint(msg)
                self.base = NavGrid(bp)
                self.loc.set_map(bp.map_id, bp.map_version, bp.frame_signature(), bp.width_m, bp.height_m)
                self.local = LocalObservationMap(self.base.ny, self.base.nx)
            elif topic == M.T_WORLD and self.base is not None:
                try:
                    st = state_from_world_message(msg, self.base)
                except ValueError as e:
                    self.shared_rejections.append(str(e))  # other map version: do not plan on it
                    return
                self.shared_state, self.shared_map_version = st, msg["shared_map_version"]
                if self.auto_replan:
                    self.check_and_replan(f"shared map v{msg['shared_map_version']}")
        except Exception as e:
            self.errors.append(f"{topic}: {type(e).__name__}: {e}")

    # ------------------------------------------------------------------ pose
    def set_pose(self, x: float, y: float, yaw: float) -> dict:
        self.simulated_pose = (x, y, yaw)
        return self.publish_pose()

    def publish_pose(self) -> dict:
        if self.simulated_pose is not None and self.base is not None:
            x, y, yaw = self.simulated_pose
            self.loc.update(MapPoseObservation(self.robot_id, self.clock(), Pose2D(x, y, yaw), self.base.bp.map_id,
                                               self.base.bp.map_version, source="simulated",
                                               timestamp_basis="simulated"))
        msg = M.robot_pose_message(self.loc.get(self.robot_id))
        self._pub(M.T_POSE.format(robot_id=self.robot_id), msg, 0)
        return msg

    @property
    def localization_status(self) -> str:
        return self.loc.get(self.robot_id).status.value

    # ------------------------------------------------------------------ observation
    def ingest_sensor(self, cells: dict, stamp: float, publish: bool = True) -> dict:
        """Own sensor output -> own local map -> local-observation.v1 on the bus."""
        self.local.apply(cells, stamp)
        self.last_observation_time = stamp
        occ = [c for c, s in cells.items() if s == OCCUPIED]
        self.visible_obstacles = [{k: v for k, v in o.items() if k not in ("label", "k")}
                                  for o in clusters(self.base, occ)]
        self.seq += 1
        pose = self.publish_pose()
        msg = observation_message(self.robot_id, self.seq, stamp, self.base, pose, cells, self.sensor,
                                  objects=self.visible_obstacles)
        if publish:
            self._pub(M.T_OBSERVATION.format(robot_id=self.robot_id), msg)
        return msg

    # ------------------------------------------------------------------ planning
    def knowledge_state(self) -> np.ndarray:
        """Shared snapshot + own observations. Own 'occupied' is added; own 'free' only fills unknown (one robot's
        free view does not override what the shared map holds as an obstacle / conflict)."""
        st = self.shared_state.copy() if self.shared_state is not None else np.full(
            (self.base.ny, self.base.nx), UNKNOWN, np.uint8)
        own = self.local.state
        st[(own == OCCUPIED) & (st != CONFLICT)] = OCCUPIED
        st[(own == FREE) & (st == UNKNOWN)] = FREE
        return st

    def knowledge_view(self):
        return planning_view(self.base, self.knowledge_state())

    def plan_to(self, goal_xy, request_id: str | None = None, reason: str | None = None) -> PlanResult:
        self.current_goal = (float(goal_xy[0]), float(goal_xy[1]))
        g, unk = self.knowledge_view()
        x, y, yaw = self.simulated_pose
        res = plan_on_grid(g, (x, y), self.current_goal, self.astar, unknown_mask=unk, start_yaw=yaw)
        if res.map_version is not None:
            res.map_version["shared_map_version"] = self.shared_map_version
        self.planned_path = res
        st = "planned" if res.ok else "failed"
        goal = {"map_id": self.base.bp.map_id, "x_m": self.current_goal[0], "y_m": self.current_goal[1]}
        self._pub(M.T_NAV_STATUS.format(robot_id=self.robot_id), M.nav_status_message(
            self.robot_id, st, self.base.bp.map_id, self.base.bp.map_version, request_id=request_id,
            current=self.loc.get(self.robot_id), goal=goal, error_code=res.error_code,
            reason=reason or res.reason or "simulation plan; motion execution not implemented",
            plan=res.to_dict()))
        return res

    def path_still_valid(self) -> tuple[bool, int]:
        if self.planned_path is None or not self.planned_path.ok:
            return True, 0
        g, _ = self.knowledge_view()
        blocked = path_blocked(g, self.planned_path.cells)
        seg = segments_blocked(g, self.planned_path.waypoints)
        return not (blocked or seg), len(blocked)

    def check_and_replan(self, trigger: str) -> ReplanRecord | None:
        if self.planned_path is None or self.current_goal is None:
            return None
        ok, n = self.path_still_valid()
        if ok:
            return None
        before = self.planned_path
        after = self.plan_to(self.current_goal, reason=f"replanned: previous path blocked ({n} cells) after {trigger}")
        rec = ReplanRecord(trigger, self.shared_map_version, n, before, after)
        self.replans.append(rec)
        return rec

    def summary(self) -> dict:
        return {"robot_id": self.robot_id, "alias": self.alias,
                "simulated_pose": None if self.simulated_pose is None else [round(v, 4) for v in self.simulated_pose],
                "localization_status": self.localization_status, "pose_source": "simulated",
                "local_map": self.local.counts() if self.local else None,
                "visible_obstacles": self.visible_obstacles, "last_observation_time": self.last_observation_time,
                "current_goal": self.current_goal,
                "planned_path": None if self.planned_path is None else self.planned_path.to_dict(),
                "shared_map_version_seen": self.shared_map_version, "replans": len(self.replans),
                "errors": self.errors}


# ============================================================================================ simulator
@dataclass
class Frame:
    title: str
    caption: str
    truth: np.ndarray
    robots: dict  # rid -> {pose, local_state, path_cells, path_wps, goal}
    shared: np.ndarray | None
    paths: dict = field(default_factory=dict)  # label -> list of waypoints (map m)
    highlight: str | None = None
    panels: tuple = ("truth", "local", "shared")


class MultiRobotSim:
    def __init__(self, blueprint: dict, truth_extra: dict[str, Shape] | None = None, sensor: SensorModel | None = None,
                 policy: FusionPolicy | None = None, noise: dict[str, ObservationNoise] | None = None,
                 robot_ids=ROBOT_IDS, t0: float = 1_800_000_000.0, broker: LoopbackBroker | None = None,
                 astar: AStarConfig | None = None):
        self.clock = SimClock(t0)
        self.br = broker or LoopbackBroker()
        self.sensor = sensor or SensorModel()
        self.noise = noise or {}
        self.world = SharedWorldModel(policy, self.clock, astar=astar)
        self.node = WorldModelNode(self.world, self.br.client())
        self.ops = self.br.client()  # dashboard / operator side
        self.ops.publish(M.T_BLUEPRINT, json.dumps(blueprint, ensure_ascii=False), 1, True)
        self.truth = GroundTruth(NavGrid(parse_blueprint(blueprint)), truth_extra)
        self.robots = {rid: VirtualRobot(rid, self.br.client(), self.clock, self.sensor, astar) for rid in robot_ids}
        self.frames: list[Frame] = []
        self.observations: dict[str, list[dict]] = {rid: [] for rid in robot_ids}

    def advance(self, dt: float):
        self.clock.t += dt

    def place(self, poses: dict[str, tuple[float, float, float]]):
        for rid, p in poses.items():
            self.robots[rid].set_pose(*p)

    def observe(self, rids=None, publish: bool = True) -> dict[str, dict]:
        out = {}
        for rid in rids or self.robots:
            r = self.robots[rid]
            cells = observe(self.truth, r.simulated_pose, self.sensor, self.noise.get(rid))
            out[rid] = r.ingest_sensor(cells, self.clock(), publish=publish)
            self.observations[rid].append(out[rid])
        return out

    def capture(self, title: str, caption: str, paths: dict | None = None, highlight: str | None = None,
                panels=("truth", "local", "shared")) -> Frame:
        rs = {}
        for rid, r in self.robots.items():
            pp = r.planned_path
            rs[rid] = {"alias": r.alias, "pose": r.simulated_pose,
                       "local": None if r.local is None else r.local.state.copy(),
                       "path": list(pp.waypoints) if pp and pp.ok else None, "goal": r.current_goal}
        f = Frame(title, caption, self.truth.occupied.copy(), rs, self.world.state.copy(), dict(paths or {}),
                  highlight, panels)
        self.frames.append(f)
        return f


def shape(d: dict) -> Shape:
    from .grid import parse_blueprint_shape

    return parse_blueprint_shape(d)


__all__ = ["MultiRobotSim", "VirtualRobot", "place_robots", "validate_placement", "SimClock", "ROBOT_IDS", "ALIASES",
           "shape"]

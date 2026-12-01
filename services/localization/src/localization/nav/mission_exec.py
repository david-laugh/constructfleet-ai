"""Common mission execution layer: one shared world (occupancy via the nav env + a semantic object registry), one
navigation layer (A* | MAPPO | MAPPO + A* supervisor), task-specific controllers on top.

    PERCEIVE -> PLAN -> NAVIGATE -> APPROACH_ALIGN -> EXECUTE -> VERIFY -> UPDATE

A task controller declares: target / zone, roles (count + required capabilities), start conditions, navigation legs
(goals per role, in the world frame), navigation constraints (keep-out zones are enforced in the planner grid; speed /
footprint scale are passed with the request and reported, NOT enforced by the simulator), alignment tolerances,
execution steps, whether a spotter is needed, the evidence that proves completion, recovery (retries) and the world
updates. Nothing here is hopper-specific: hopper is one controller among five.

Physical actions go through an ActionExecutor. Only MockExecutor exists for blade / earthmoving / cargo / material
(no physical controller in the repository): its evidence is marked mock=True and VERIFY reports "mock_verified",
never "verified". A task is only "verified" with real evidence (mock=False) for every required item.

PC SIMULATION for navigation (nav/marl/env.MultiRobotNavEnv with the project's controllers); no robot is moved.
"""

from __future__ import annotations

import copy
import math
from dataclasses import asdict, dataclass, field

PHASES = ("PERCEIVE", "PLAN", "NAVIGATE", "APPROACH_ALIGN", "EXECUTE", "VERIFY", "UPDATE")


# ================================================================================================ world / registry
@dataclass
class WorldObject:
    oid: str
    kind: str                       # hopper | blade_station | earthwork_zone | box | material | bin | ...
    pose: tuple                     # (x, y, yaw) world frame
    size: tuple = (0.2, 0.2)        # (w along x, h along y) when relevant
    state: str = "unknown"
    attrs: dict = field(default_factory=dict)
    verified: bool = False          # position confirmed by a sensor (not only by the operator / map file)
    source: str = "map"


@dataclass
class RobotInfo:
    rid: str
    capabilities: set
    pose: tuple
    busy: str | None = None


class SemanticRegistry:
    """Task-level world model next to the occupancy grid: objects, their state, robot capabilities and poses."""

    def __init__(self, blueprint: dict):
        self.blueprint = blueprint
        self.objects: dict[str, WorldObject] = {}
        self.robots: dict[str, RobotInfo] = {}
        self.history: list[dict] = []

    def add(self, o: WorldObject) -> None:
        self.objects[o.oid] = o

    def robot(self, rid: str, caps, pose) -> None:
        self.robots[rid] = RobotInfo(rid, set(caps), tuple(pose))

    def update(self, oid: str, by: str, **kw) -> None:
        o = self.objects[oid]
        before = {k: getattr(o, k) if hasattr(o, k) else o.attrs.get(k) for k in kw}
        for k, v in kw.items():
            if hasattr(o, k):
                setattr(o, k, v)
            else:
                o.attrs[k] = v
        self.history.append({"object": oid, "by": by, "before": before, "after": kw})

    def to_dict(self) -> dict:
        return {"objects": {k: {**asdict(v)} for k, v in self.objects.items()},
                "robots": {k: {"capabilities": sorted(v.capabilities), "pose": v.pose, "busy": v.busy}
                           for k, v in self.robots.items()}}


# ================================================================================================ task spec
@dataclass
class RoleSpec:
    name: str
    count: int = 1
    capabilities: tuple = ()
    optional: bool = False


@dataclass
class NavConstraints:
    """Applied, not only reported (12-01 P1): keep-out -> planner grid; footprint -> simulator collision body, safety
    sweep and planning clearance of the task robots; speed -> simulator motion speeds and safety durations;
    max_turn_deg -> actions above it are masked; formation -> partners stop together."""
    keepout: list = field(default_factory=list)       # blueprint shapes -> keep_out zones (planner)
    speed_scale: float = 1.0
    footprint_scale: float = 1.0                      # body (length and width) x this: tool / cargo
    length_scale: float | None = None                 # overrides footprint_scale along the body axis (blade ahead)
    extra_margin_m: float = 0.0
    max_turn_deg: float | None = None
    formation: str | None = None                      # e.g. "pair" for cooperative carrying


@dataclass
class AlignSpec:
    pos_tol_m: float = 0.12
    yaw_tol_deg: float = 15.0
    fine: bool = False                                # needs a task-specific fine alignment (marker / legs / ...)


@dataclass
class Leg:
    label: str
    goals: dict                                       # role-instance key ("worker", "carrier#1") -> (x, y, yaw|None)


@dataclass
class Outcome:
    status: str                                       # verified | mock_verified | failed | unverified
    evidence: dict = field(default_factory=dict)
    note: str = ""


class ActionExecutor:
    def run(self, task_kind: str, step: str, robots: dict, params: dict) -> dict:
        raise NotImplementedError


class MockExecutor(ActionExecutor):
    """Stands in for physical actions that have no controller here. Evidence is ALWAYS marked mock."""

    def __init__(self, fail_steps: set | None = None):
        self.fail_steps = set(fail_steps or ())
        self.calls: list = []

    def run(self, task_kind, step, robots, params):
        self.calls.append((task_kind, step, sorted(robots)))
        ok = f"{task_kind}:{step}" not in self.fail_steps
        return {"step": step, "ok": ok, "mock": True}


# ================================================================================================ controllers
class TaskController:
    kind = "base"
    phases = PHASES

    def __init__(self, task_id: str, target: str, spotter: str = "never", max_retries: int = 1, **params):
        self.task_id, self.target, self.spotter, self.max_retries = task_id, target, spotter, max_retries
        self.params = params

    # ---- declarations (override)
    def roles(self, reg) -> list[RoleSpec]:
        raise NotImplementedError

    def start_ok(self, reg, assign) -> tuple[bool, str | None]:
        return True, None

    def constraints(self, reg) -> NavConstraints:
        return NavConstraints()

    def legs(self, reg, assign) -> list[Leg]:
        raise NotImplementedError

    def align_spec(self) -> AlignSpec:
        return AlignSpec()

    def steps(self) -> list[str]:
        raise NotImplementedError

    def evidence_required(self) -> list[str]:
        raise NotImplementedError

    def world_updates(self, reg, assign, outcome: Outcome) -> None:
        pass

    # ---- generic helpers
    def describe(self, reg) -> dict:
        return {"task_id": self.task_id, "kind": self.kind, "target": self.target, "spotter": self.spotter,
                "roles": [asdict(r) for r in self.roles(reg)], "constraints": asdict(self.constraints(reg)),
                "align": asdict(self.align_spec()), "steps": self.steps(), "evidence": self.evidence_required(),
                "max_retries": self.max_retries}


def _front(o: WorldObject, d: float, side: float = 0.0):
    """Point d in FRONT of an object along -heading (approach side), `side` to its right; facing the object."""
    x, y, yaw = o.pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (x - d * c + side * s, y - d * s - side * c, yaw)


class HopperTaskController(TaskController):
    """Reuses robot/hopper_local geometry (staging on the axis, spotter behind). Spotter only if asked / needed."""
    kind = "hopper"

    def roles(self, reg):
        r = [RoleSpec("worker", 1, ("walk", "crouch", "camera"))]
        if self.spotter in ("always", "on_blind"):
            r.append(RoleSpec("spotter", 1, ("walk", "camera"), optional=self.spotter == "on_blind"))
        return r

    def legs(self, reg, assign):
        from localization.robot.hopper_local import HopperGeometry, Pose2D, spotter_pose, staging_pose
        h = reg.objects[self.target]
        hp = Pose2D(*h.pose)
        g = HopperGeometry()
        st = staging_pose(hp, g)
        goals = {"worker": (st.x, st.y, st.yaw)}
        if "spotter" in assign:
            sp = spotter_pose(hp, g, back_m=self.params.get("spotter_back_m", 1.05))
            goals["spotter"] = (sp.x, sp.y, sp.yaw)
        return [Leg("to staging (+ spotter stand)", goals)]

    def constraints(self, reg):
        h = reg.objects[self.target]
        # the hopper body (legs + funnel) is a keep-out for everyone except the final entry (not navigated here)
        return NavConstraints(keepout=[{"type": "rect", "cx_m": h.pose[0] + 0.17 * math.cos(h.pose[2]),
                                        "cy_m": h.pose[1] + 0.17 * math.sin(h.pose[2]), "width_m": 0.30,
                                        "height_m": 0.30, "yaw_rad": h.pose[2]}])

    def align_spec(self):
        return AlignSpec(pos_tol_m=0.12, yaw_tol_deg=15.0, fine=True)   # fine: legs 8/9 (robot/hopper_run.py)

    def steps(self):
        return ["fine_align_legs", "crouch_enter", "trigger", "exit"]

    def evidence_required(self):
        return ["entry_lateral_ok", "trigger_contact"] + (["spotter_axis_obs"] if self.spotter == "always" else [])

    def world_updates(self, reg, assign, outcome):
        if outcome.status in ("verified", "mock_verified"):
            reg.update(self.target, self.task_id, state="triggered" if outcome.status == "verified" else "triggered(mock)")


class BladeAttachmentController(TaskController):
    kind = "blade_attachment"

    def roles(self, reg):
        return [RoleSpec("worker", 1, ("walk", "blade_mount"))]

    def legs(self, reg, assign):
        return [Leg("to blade station approach", {"worker": _front(reg.objects[self.target], 0.35)})]

    def align_spec(self):
        return AlignSpec(pos_tol_m=0.02, yaw_tol_deg=3.0, fine=True)

    def steps(self):
        return ["fine_align_marker", "lower", "latch", "lift_check"]

    def evidence_required(self):
        return ["latch_sensor", "blade_seen_on_camera"]

    def world_updates(self, reg, assign, outcome):
        if outcome.status in ("verified", "mock_verified"):
            rid = assign["worker"]
            reg.robots[rid].capabilities.add("blade_attached")
            reg.history.append({"robot": rid, "by": self.task_id, "capability": "blade_attached",
                                "evidence": outcome.status})
            reg.update(self.target, self.task_id, state="empty")


class EarthmovingTaskController(TaskController):
    """Boustrophedon passes over the zone: several waypoints (one leg each) for the worker."""
    kind = "earthmoving"

    def roles(self, reg):
        return [RoleSpec("worker", 1, ("walk", "blade_attached"))]   # a blade_attachment task must come first

    def legs(self, reg, assign):
        z = reg.objects[self.target]
        (cx, cy, _), (w, h) = z.pose, z.size
        lanes = self.params.get("lanes", 3)
        m = self.params.get("margin_m", 0.15)
        out = []
        for i in range(lanes):
            y = cy - h / 2 + m + i * (h - 2 * m) / max(1, lanes - 1)
            xs = (cx - w / 2 + m, cx + w / 2 - m) if i % 2 == 0 else (cx + w / 2 - m, cx - w / 2 + m)
            out.append(Leg(f"lane {i + 1} start", {"worker": (xs[0], y, None)}))
            out.append(Leg(f"lane {i + 1} end", {"worker": (xs[1], y, None)}))
        return out

    def constraints(self, reg):
        # blade mounted in front: body longer (x1.5 along the axis, blade not yet measured), slower while pushing
        return NavConstraints(speed_scale=0.6, length_scale=1.5, footprint_scale=1.2)

    def steps(self):
        return ["blade_down_per_lane", "blade_up"]

    def evidence_required(self):
        return ["coverage_ge_0.9", "height_map_flat"]

    def world_updates(self, reg, assign, outcome):
        if outcome.status in ("verified", "mock_verified"):
            reg.update(self.target, self.task_id, state="leveled" if outcome.status == "verified" else "leveled(mock)")


class CargoTransportController(TaskController):
    """Two carriers on both sides of a box, then both sides of the destination (pair formation)."""
    kind = "cargo_transport"

    def roles(self, reg):
        return [RoleSpec("carrier", self.params.get("carriers", 2), ("walk", "carry"))]

    def legs(self, reg, assign):
        box = reg.objects[self.target]
        dst = reg.objects[self.params["destination"]]
        d = self.params.get("side_m", 0.30)

        def sides(o):
            x, y, yaw = o.pose
            return {f"carrier#{k + 1}": (x + s * d * -math.sin(yaw), y + s * d * math.cos(yaw), yaw)
                    for k, s in enumerate((1, -1))}
        return [Leg("to box sides", sides(box)), Leg("carry to destination sides", sides(dst))]

    def constraints(self, reg):
        # each carrier's body grown for the shared load (combined footprint not modelled as one rigid body yet),
        # slower, small turns only, partners stop together
        return NavConstraints(speed_scale=0.5, footprint_scale=1.3, max_turn_deg=15.0, formation="pair")

    def steps(self):
        return ["grip_both", "lift_sync", "release_both"]

    def evidence_required(self):
        return ["box_at_destination_camera", "both_grips_released"]

    def world_updates(self, reg, assign, outcome):
        if outcome.status in ("verified", "mock_verified"):
            dst = reg.objects[self.params["destination"]]
            reg.update(self.target, self.task_id, pose=dst.pose,
                       state="delivered" if outcome.status == "verified" else "delivered(mock)")


class MaterialHandlingController(TaskController):
    """Perceive -> classify -> carry to the bin of its category."""
    kind = "material_handling"

    def roles(self, reg):
        return [RoleSpec("handler", 1, ("walk", "grip", "camera"))]

    def legs(self, reg, assign):
        m = reg.objects[self.target]
        cat = m.attrs.get("category")
        bins = [o for o in reg.objects.values() if o.kind == "bin" and o.attrs.get("category") == cat]
        if not bins:
            return []
        return [Leg("to material", {"handler": _front(m, 0.25)}), Leg(f"to bin {bins[0].oid}", {"handler": _front(bins[0], 0.25)})]

    def start_ok(self, reg, assign):
        m = reg.objects[self.target]
        if not m.attrs.get("category"):
            return False, "material not classified (PERCEIVE has no category)"
        return True, None

    def steps(self):
        return ["classify_confirm", "grip", "place"]

    def evidence_required(self):
        return ["category_confirmed_camera", "placed_in_bin_camera"]

    def world_updates(self, reg, assign, outcome):
        if outcome.status in ("verified", "mock_verified"):
            reg.update(self.target, self.task_id, state="placed" if outcome.status == "verified" else "placed(mock)")


CONTROLLERS = {c.kind: c for c in (HopperTaskController, BladeAttachmentController, EarthmovingTaskController,
                                    CargoTransportController, MaterialHandlingController)}


# ================================================================================================ runner
class MissionRunner:
    """Runs tasks in order on one registry + one blueprint. Navigation legs use the common navigation layer
    (`nav_mode` astar | marl | hybrid) in the simulator; every robot of the fleet is in every leg (idle robots stay
    put and are obstacles for the others)."""

    def __init__(self, blueprint: dict, nav_mode: str = "hybrid", checkpoint: str | None = None,
                 env_over: dict | None = None, executor: ActionExecutor | None = None, max_ticks: int = 400,
                 seed: int = 0):
        self.bp = blueprint
        self.nav_mode, self.checkpoint = nav_mode, checkpoint
        self.env_over = {"knowledge": "blueprint_full", **(env_over or {})}
        self.exec = executor or MockExecutor()
        self.max_ticks, self.seed = max_ticks, seed
        self.log: list[dict] = []

    # ---- PLAN: role assignment (capabilities, free, nearest to the target)
    def assign(self, reg, ctl) -> tuple[dict | None, str | None]:
        out, used = {}, set()
        tgt = reg.objects[ctl.target].pose[:2]
        for role in ctl.roles(reg):
            cand = sorted((math.dist(r.pose[:2], tgt), rid) for rid, r in reg.robots.items()
                          if rid not in used and r.busy is None and set(role.capabilities) <= r.capabilities)
            if len(cand) < role.count:
                if role.optional:
                    continue
                return None, f"role {role.name}: need {role.count} robot(s) with {list(role.capabilities)}, " \
                             f"have {len(cand)}"
            for k in range(role.count):
                key = role.name if role.count == 1 else f"{role.name}#{k + 1}"
                out[key] = cand[k][1]
                used.add(cand[k][1])
        return out, None

    # ---- NAVIGATE one leg with the common navigation layer
    def navigate(self, reg, ctl, leg: Leg, assign: dict) -> dict:
        from .controllers import make_controller
        from .hybrid_eval import run_detailed
        from .marl.env import EnvConfig, MultiRobotNavEnv
        from .mission import Mission

        bp = copy.deepcopy(self.bp)
        cons = ctl.constraints(reg)
        for i, shape in enumerate(cons.keepout):
            bp.setdefault("zones", []).append({"zone_id": f"{ctl.task_id}-keepout-{i}", "kind": "keep_out",
                                               "shape": shape})
        bp["map_id"] = f"{bp.get('map_id', 'map')}-{ctl.task_id}"
        bp["blueprint_id"] = f"{bp['map_id']}@v1"
        starts = {rid: r.pose for rid, r in reg.robots.items()}
        bp["robot_starts"] = [{"robot_id": rid, "x_m": p[0], "y_m": p[1], "heading_rad": p[2]} for rid, p in starts.items()]
        goals = {}
        for rid, r in reg.robots.items():
            g = next((leg.goals[k] for k, a in assign.items() if a == rid and k in leg.goals), None)
            gx, gy = (g[0], g[1]) if g else r.pose[:2]
            goals[rid] = {"x_m": gx, "y_m": gy, "kind": "goal" if g else "hold", "zone_id": ctl.task_id}
        m = Mission(f"{ctl.task_id}:{leg.label}", self.seed, bp, {}, starts, goals, {"status": "ok"})
        from dataclasses import replace as _rep

        from .collision import Footprint
        from .motion import MotionConfig
        from .motion_safety import TaskFootprint
        mc = MotionConfig()
        sp = cons.speed_scale
        motion = _rep(mc, forward_speed_mps=mc.forward_speed_mps * sp, backward_speed_mps=mc.backward_speed_mps * sp,
                      turn_rate_left_dps=mc.turn_rate_left_dps * sp, turn_rate_right_dps=mc.turn_rate_right_dps * sp)
        env = MultiRobotNavEnv(EnvConfig(**{"max_ticks": self.max_ticks, **self.env_over, "motion": motion}))
        ls = cons.length_scale if cons.length_scale is not None else cons.footprint_scale
        if ls != 1.0 or cons.footprint_scale != 1.0:      # simulator collision body of the task (truth check)
            f0 = Footprint()
            env.fp = _rep(f0, length_m=f0.length_m * ls, width_m=f0.width_m * cons.footprint_scale)
        if self.nav_mode == "astar":
            nav = make_controller("astar")
        else:
            nav = make_controller(self.nav_mode, checkpoint=self.checkpoint, env_spec=env.spec(), algorithm="mappo")
        movers = [assign[k] for k in leg.goals if k in assign]
        tf = TaskFootprint(length_scale=ls, width_scale=cons.footprint_scale, extra_margin_m=cons.extra_margin_m,
                           speed_scale=1.0, max_turn_deg=cons.max_turn_deg)   # speeds already scaled in `motion`
        if self.nav_mode != "astar":
            # set BEFORE run_detailed: the controller's reset() keeps these (getattr). 12-01 fix: the old
            # hasattr(nav, "task_fp") check was False before reset, so footprint / turn limit / formation were
            # never applied to hybrid navigation in missions.
            nav.task_fp = {rid: tf for rid in movers}
            nav.groups = {rid: ctl.task_id for rid in movers} if cons.formation else {}
        e = run_detailed(env, nav, m, seed=self.seed)
        for rid in reg.robots:
            p = env.robots[rid].pose
            reg.robots[rid].pose = (p[0], p[1], p[2])
        ok = all(e["robots"][rid]["goal_success"] for rid in movers)
        hyb = (e["metrics"].get("controller_stats") or {}).get("hybrid") or {}
        return {"leg": leg.label, "ok": ok, "movers": movers, "nav_mode": self.nav_mode,
                "robots": {rid: {k: e["robots"][rid][k] for k in ("goal_success", "path_length_m", "recoveries",
                                                                   "policy_stalls", "failure_reason")}
                           for rid in movers},
                "collisions": e["metrics"]["collisions"], "hybrid_modes": hyb.get("decisions_by_mode"),
                "constraints": asdict(cons)}

    # ---- APPROACH / ALIGN
    def align(self, reg, ctl, leg: Leg, assign: dict) -> dict:
        spec = ctl.align_spec()
        res = {}
        for key, g in leg.goals.items():
            rid = assign.get(key)
            if rid is None:
                continue
            p = reg.robots[rid].pose
            pos_err = math.dist(p[:2], g[:2])
            yaw_err = None if g[2] is None else abs(math.degrees((p[2] - g[2] + math.pi) % (2 * math.pi) - math.pi))
            coarse_ok = pos_err <= max(spec.pos_tol_m, 0.12) and (yaw_err is None or yaw_err <= 180)
            res[rid] = {"pos_err_m": round(pos_err, 3), "yaw_err_deg": None if yaw_err is None else round(yaw_err, 1),
                        "coarse_ok": coarse_ok, "fine_needed": spec.fine or pos_err > spec.pos_tol_m}
        return res

    # ---- one task
    def run_task(self, reg, ctl) -> dict:
        rep = {"task": ctl.describe(reg), "phases": [], "status": None}

        def ph(name, **kw):
            rep["phases"].append({"phase": name, **kw})
        ph("PERCEIVE", target=ctl.target, target_state=reg.objects[ctl.target].state,
           target_verified=reg.objects[ctl.target].verified)
        assign, why = self.assign(reg, ctl)
        if assign is None:
            ph("PLAN", ok=False, why=why)
            rep["status"] = "failed"
            return rep
        ok, why = ctl.start_ok(reg, assign)
        legs = ctl.legs(reg, assign) if ok else []
        ph("PLAN", ok=ok and bool(legs), assign=assign, why=why if not ok else (None if legs else "no legs"),
           legs=[{"label": lg.label, "goals": lg.goals} for lg in legs])
        if not ok or not legs:
            rep["status"] = "failed"
            return rep
        for rid in assign.values():
            reg.robots[rid].busy = ctl.task_id
        try:
            for lg in legs:
                for attempt in range(ctl.max_retries + 1):
                    self.seed += attempt          # a retry is a new attempt, not a replay
                    nv = self.navigate(reg, ctl, lg, assign)
                    nv["attempt"] = attempt + 1
                    ph("NAVIGATE", **nv)
                    if nv["ok"]:
                        break
                if not nv["ok"]:
                    rep["status"] = "failed"
                    return rep
            al = self.align(reg, ctl, legs[-1], assign)
            ph("APPROACH_ALIGN", robots=al, fine_alignment="by the task's own controller (executor step)")
            if not all(a["coarse_ok"] for a in al.values()):
                rep["status"] = "failed"
                return rep
            ev, all_ok = {}, True
            for step in ctl.steps():
                r = self.exec.run(ctl.kind, step, assign, ctl.params)
                ev[step] = r
                all_ok &= r["ok"]
            ph("EXECUTE", steps=ev)
            mock = any(r.get("mock") for r in ev.values())
            if not all_ok:
                out = Outcome("failed", ev, "an execution step failed")
            elif mock:
                out = Outcome("mock_verified", ev, "MOCK executor: evidence " + ", ".join(ctl.evidence_required())
                              + " NOT measured by a sensor")
            else:
                got = {}
                for r in ev.values():
                    got.update(r.get("evidence") or {})        # sensor-backed items reported by a real executor
                missing = [k for k in ctl.evidence_required() if not got.get(k)]
                out = Outcome("unverified" if missing else "verified", {**ev, "evidence": got},
                              f"missing evidence {missing}" if missing else "")
            ph("VERIFY", status=out.status, required=ctl.evidence_required(), note=out.note)
            ctl.world_updates(reg, assign, out)
            ph("UPDATE", registry_changes=reg.history[-3:])
            rep["status"] = out.status
            return rep
        finally:
            for rid in assign.values():
                reg.robots[rid].busy = None

    def run(self, reg, tasks: list) -> dict:
        reports = [self.run_task(reg, t) for t in tasks]
        return {"label": "PC SIMULATION (navigation) + MOCK execution unless stated", "nav_mode": self.nav_mode,
                "tasks": reports, "registry": reg.to_dict()}


__all__ = ["PHASES", "WorldObject", "SemanticRegistry", "RoleSpec", "NavConstraints", "AlignSpec", "Leg", "Outcome",
           "ActionExecutor", "MockExecutor", "TaskController", "HopperTaskController", "BladeAttachmentController",
           "EarthmovingTaskController", "CargoTransportController", "MaterialHandlingController", "CONTROLLERS",
           "MissionRunner"]


# ================================================================================================ demo site
def demo_site(n_robots: int = 4):
    """site-demo blueprint (3 x 3 m) + one object per mission kind. Coordinates are scenario data, not code."""
    import json
    from pathlib import Path

    bp = json.loads((Path(__file__).resolve().parents[3] / "config" / "blueprints" / "site-demo.v1.json")
                    .read_text(encoding="utf-8"))
    reg = SemanticRegistry(bp)
    caps = {"mechdog-01": ("walk", "crouch", "camera", "blade_mount"), "mechdog-02": ("walk", "camera", "carry", "grip"),
            "mechdog-03": ("walk", "carry", "crouch", "camera"), "mechdog-04": ("walk", "grip", "camera", "carry")}
    for s in bp["robot_starts"][:n_robots]:
        reg.robot(s["robot_id"], caps[s["robot_id"]], (s["x_m"], s["y_m"], s["heading_rad"]))
    bp["robot_starts"] = bp["robot_starts"][:n_robots]
    reg.add(WorldObject("hopper-1", "hopper", (0.40, 1.30, math.pi)))
    reg.add(WorldObject("blade-1", "blade_station", (2.70, 0.90, 0.0), state="blade_ready"))
    reg.add(WorldObject("earth-1", "earthwork_zone", (1.50, 1.30, 0.0), size=(1.2, 1.2), state="rough"))
    reg.add(WorldObject("box-1", "box", (0.60, 2.00, 0.0), size=(0.2, 0.2)))
    reg.add(WorldObject("dest-1", "drop_zone", (2.30, 2.00, 0.0)))
    reg.add(WorldObject("mat-B", "material", (1.50, 2.00, math.pi / 2), attrs={"category": "B"}))
    reg.add(WorldObject("bin-B", "bin", (1.50, 2.60, math.pi / 2), attrs={"category": "B"}))
    tasks = [BladeAttachmentController("T1-blade", "blade-1"),
             EarthmovingTaskController("T2-earth", "earth-1", lanes=2),
             HopperTaskController("T3-hopper", "hopper-1", spotter="always"),
             CargoTransportController("T4-cargo", "box-1", destination="dest-1"),
             MaterialHandlingController("T5-material", "mat-B")]
    return bp, reg, tasks

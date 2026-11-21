"""Collision checking shared by the A* and MARL navigation modes (independent of any policy).

Footprint   MechDog body 237 x 126 mm (RobotSpec, measured) approximated by two discs of radius width/2 on the body
            axis (centres +-(length - width)/2 from the body centre). The approximation follows the body when it
            turns, so the sweep of an in-place turn is checked by sampling intermediate yaws.

Two checkers with DIFFERENT information (do not mix them up):

    CollisionValidator      SIMULATOR ONLY. Uses the ground truth (all static + hidden / dynamic obstacles) and the
                            true poses of all robots. Decides what really happened in a tick: robot-static,
                            robot-dynamic, robot-robot, robot-boundary contacts, sampled along every robot's motion at
                            common sub-step times (catches crossing paths and simultaneous entry). Used for rewards and
                            evaluation, never as an input to a policy.

    ExecutionSafetyChecker  What a real deployment could know: the robot's own pose estimate, the blueprint, the
                            shared world model (+ own observations), teammates' last shared poses and announced
                            actions, and the forward ultrasonic reading. Vetoes a proposed action BEFORE it runs
                            (the action becomes STOP and counts as a safety intervention). It mirrors, but does not
                            replace, the firmware ultrasonic stop (dgbridge: stop when sonar - 1.5 cm < 15 cm, walk
                            budget (distance - 16.5 cm)); the firmware stays the last line of defence on a real robot.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import numpy as np

from localization.explore.config import RobotSpec

from .motion import ActionExecution

# --- firmware ultrasonic stop (dgbridge.py, read-only mirror; values from the firmware / its calibration) -----------
SONAR_STOP_M = 0.15  # stop_cm
SONAR_OFFSET_M = 0.015  # "distance - 1.5 cm"
SONAR_BUDGET_M = 0.165  # walk budget subtracts 16.5 cm
SONAR_MIN_M = 0.10  # blind zone: below ~10 cm the sensor returns false values (measured 11-11)
SONAR_MAX_M = 0.762  # calibrated range end (measured 10 - 76.2 cm); beyond = unverified -> treated as "far"
SONAR_HALF_ANGLE_DEG = 12.5  # ASSUMED (explore/config.py)


@dataclass(frozen=True)
class Footprint:
    """Body model used by the collision checks.

    shape "discs" (DEFAULT, unchanged since 11-18; keeps A* / MARL comparison runs reproducible): two discs of radius
          width/2 on the body axis. KNOWN GAP (2026-11-21 review): at the body centre the discs are only +-0.030 m wide
          (true body +-0.063 m) and the box corners are outside them.
    shape "rect"  the true 237 x 126 mm box (nav/body_geometry.BodyModel), opt-in (footprint safety profile).
          `exact` (body_geometry.ExactObstacles) = the blueprint shapes the robot KNOWS; with it, blueprint obstacles
          are checked exactly and only map cells NOT in `static_cells` (shared-map observations, dynamic obstacles)
          are checked as 5 cm squares."""

    length_m: float = RobotSpec.length_m
    width_m: float = RobotSpec.width_m
    margin_m: float = 0.0
    shape: str = "discs"
    exact: object = field(default=None, compare=False, repr=False)
    static_cells: object = field(default=None, compare=False, repr=False)

    def body(self):
        from .body_geometry import BodyModel

        return BodyModel(self.length_m, self.width_m, self.margin_m)

    @property
    def radius(self) -> float:
        return self.width_m / 2 + self.margin_m

    @property
    def half_axis(self) -> float:
        return max(0.0, (self.length_m - self.width_m) / 2)

    def centres(self, pose) -> np.ndarray:
        x, y, yaw = pose
        c, s, h = math.cos(yaw), math.sin(yaw), self.half_axis
        return np.array([[x + c * h, y + s * h], [x - c * h, y - s * h]])


class ObstacleField:
    """Distance [m] from a point to the nearest occupied cell (as a square) and to the field edge.

    The nearest occupied cell is looked up per cell (distance transform with labels) and the distance is then measured
    exactly from the point to that cell's square, so the answer is not quantised to the 5 cm grid."""

    def __init__(self, occupied: np.ndarray, resolution_m: float, width_m: float, height_m: float):
        import cv2

        self.r, self.w, self.h = resolution_m, width_m, height_m
        self.ny, self.nx = occupied.shape
        self.any = bool(occupied.any())
        self.occupied = occupied
        if self.any:
            src = (~occupied).astype(np.uint8)
            _, lab = cv2.distanceTransformWithLabels(src, cv2.DIST_L2, cv2.DIST_MASK_5, labelType=cv2.DIST_LABEL_PIXEL)
            zy, zx = np.nonzero(src == 0)  # labels number the zero pixels in row-major order
            order = np.zeros(lab.max() + 1, np.int64)
            order[1:len(zy) + 1] = np.arange(len(zy))
            idx = order[lab]
            self.ny_occ, self.nx_occ = zy[idx], zx[idx]  # nearest occupied cell for every cell

    def clearance(self, pts: np.ndarray) -> np.ndarray:
        """pts (n, 2) -> distance to the nearest obstacle square (inf when there is none; 0 inside one)."""
        if not self.any:
            return np.full(len(pts), np.inf)
        r = self.r
        ix = np.clip((pts[:, 0] / r).astype(int), 0, self.nx - 1)
        iy = np.clip((pts[:, 1] / r).astype(int), 0, self.ny - 1)
        oy, ox = self.ny_occ[iy, ix], self.nx_occ[iy, ix]
        dx = np.maximum(np.maximum(ox * r - pts[:, 0], pts[:, 0] - (ox + 1) * r), 0.0)
        dy = np.maximum(np.maximum(oy * r - pts[:, 1], pts[:, 1] - (oy + 1) * r), 0.0)
        return np.hypot(dx, dy)

    def edge(self, pts: np.ndarray) -> np.ndarray:
        return np.minimum(np.minimum(pts[:, 0], self.w - pts[:, 0]), np.minimum(pts[:, 1], self.h - pts[:, 1]))


def _rect_hits(field: ObstacleField | None, fp: Footprint, pose, check_edge: bool) -> str | None:
    body = fp.body()
    if check_edge and field is not None:
        c = body.corners([pose])[0]
        if (c[:, 0] < 0).any() or (c[:, 0] > field.w).any() or (c[:, 1] < 0).any() or (c[:, 1] > field.h).any():
            return "boundary"
    if fp.exact is not None and fp.exact.body_clearance(body, [pose])[0][0] <= 0.0:
        return "obstacle"
    if field is not None and field.any:
        occ = field.occupied if fp.exact is None or fp.static_cells is None else (field.occupied & ~fp.static_cells)
        if occ.any():
            r = field.r
            u = np.linspace(-body.half_length, body.half_length, int(math.ceil(2 * body.half_length / 0.01)) + 1)
            v = np.linspace(-body.half_width, body.half_width, int(math.ceil(2 * body.half_width / 0.01)) + 1)
            U, V = np.meshgrid(u, v)
            x, y, yaw = pose
            cs, sn = math.cos(yaw), math.sin(yaw)
            px, py = x + cs * U - sn * V, y + sn * U + cs * V
            ok = (px >= 0) & (px < field.w) & (py >= 0) & (py < field.h)
            ix = np.clip((px[ok] / r).astype(int), 0, field.nx - 1)
            iy = np.clip((py[ok] / r).astype(int), 0, field.ny - 1)
            if occ[iy, ix].any():
                return "obstacle"
    return None


def pose_hits(field: ObstacleField | None, fp: Footprint, pose, check_edge: bool = True) -> str | None:
    if fp.shape == "rect":
        return _rect_hits(field, fp, pose, check_edge)
    c = fp.centres(pose)
    if check_edge and (field is not None) and (field.edge(c) < fp.radius).any():
        return "boundary"
    if field is not None and field.any and (field.clearance(c) < fp.radius).any():
        return "obstacle"
    return None


def robots_touch(fp: Footprint, a, b, extra_m: float = 0.0) -> bool:
    if fp.shape == "rect":
        from .body_geometry import bodies_clearance

        return bool(bodies_clearance(fp.body(), np.asarray([a], float), np.asarray([b], float))[0] < extra_m + 1e-12)
    ca, cb = fp.centres(a), fp.centres(b)
    d = np.linalg.norm(ca[:, None, :] - cb[None, :, :], axis=2)
    return bool((d < 2 * fp.radius + extra_m).any())


# ============================================================================================ simulator validator
@dataclass
class TickResult:
    poses: dict  # rid -> pose at the end of the tick (frozen at the last free sample on contact)
    collisions: dict  # rid -> list of contact kinds this tick
    aborted: set = field(default_factory=set)  # robots whose action was cut short by a contact


class CollisionValidator:
    """SIMULATOR ONLY (ground truth)."""

    def __init__(self, static_occ: np.ndarray, dynamic_occ: np.ndarray, resolution_m: float, width_m: float,
                 height_m: float, footprint: Footprint | None = None):
        self.fp = footprint or Footprint()
        self.static = ObstacleField(static_occ, resolution_m, width_m, height_m)
        self.dynamic = ObstacleField(dynamic_occ, resolution_m, width_m, height_m)

    def classify(self, pose) -> str | None:
        if pose_hits(self.static, self.fp, pose) == "boundary":
            return "boundary"
        if pose_hits(self.static, self.fp, pose, check_edge=False):
            return "static"
        if pose_hits(self.dynamic, self.fp, pose, check_edge=False):
            return "dynamic"
        return None

    def run_tick(self, poses: dict, executions: dict, t0: float, t1: float, substeps: int) -> TickResult:
        """Advance every robot from t0 to t1 along its execution (None = standing still), checking contacts at
        `substeps` common times. A robot in contact stops at its last contact-free sample for the rest of the tick
        (its action is aborted); both robots of a robot-robot contact stop."""
        cur = dict(poses)
        frozen: set = set()
        coll: dict = {rid: [] for rid in poses}
        for k in range(1, substeps + 1):
            t = t0 + (t1 - t0) * k / substeps
            cand = {}
            for rid in cur:
                ex = executions.get(rid)
                cand[rid] = cur[rid] if (rid in frozen or ex is None) else ex.pose_at(t)
            hit = {}
            for rid, p in cand.items():
                if rid in frozen or executions.get(rid) is None or p == cur[rid]:
                    continue
                kind = self.classify(p)
                if kind:
                    hit[rid] = [kind]
            ids = sorted(cand)
            for i, a in enumerate(ids):
                for b in ids[i + 1:]:
                    moving = (a not in frozen and executions.get(a) is not None) or \
                             (b not in frozen and executions.get(b) is not None)
                    if moving and robots_touch(self.fp, cand[a], cand[b]):
                        hit.setdefault(a, []).append(f"robot:{b}")
                        hit.setdefault(b, []).append(f"robot:{a}")
            for rid, kinds in hit.items():
                coll[rid] += kinds
                frozen.add(rid)  # keep cur[rid] (last free sample)
            for rid, p in cand.items():
                if rid not in hit:
                    cur[rid] = p
        return TickResult(cur, {k: v for k, v in coll.items() if v}, frozen)


# ============================================================================================ execution safety
@dataclass
class SafetyResult:
    ok: bool
    reason: str | None = None

    def to_dict(self) -> dict:
        return {"ok": self.ok, "reason": self.reason}


@dataclass
class SafetyConfig:
    margin_m: float = 0.01  # extra clearance to known obstacles / teammates
    use_ultrasonic: bool = True
    block_translation_when_unlocalized: bool = True
    teammate_pose_max_age_s: float = 3.0  # older teammate poses are inflated by the distance they could have moved
    teammate_speed_mps: float = RobotSpec.fwd_speed_mps


class ExecutionSafetyChecker:
    """Uses ONLY deployable information (see module docstring). One instance per decision round: `commit()` records
    actions accepted earlier in the same round so two robots cannot claim the same space at once."""

    def __init__(self, footprint: Footprint | None = None, cfg: SafetyConfig | None = None):
        self.fp = footprint or Footprint()
        self.cfg = cfg or SafetyConfig()
        self._claims: dict[str, list] = {}

    def new_round(self):
        self._claims = {}

    def commit(self, rid: str, sweep: list):
        self._claims[rid] = sweep

    def check(self, rid: str, ex: ActionExecution, known: ObstacleField, own_status: str,
              teammates: dict, sonar_m: float | None, now: float) -> SafetyResult:
        """teammates: rid -> {"pose": (x,y,yaw) | None, "age_s": float, "sweep": [poses] (announced action)}"""
        if ex.spec.kind == "stop":
            return SafetyResult(True)
        if ex.spec.kind == "move" and self.cfg.block_translation_when_unlocalized and \
                own_status not in ("localized", "degraded"):
            return SafetyResult(False, f"own pose {own_status}: no translation without localization")
        if ex.spec.kind == "move" and ex.spec.distance_m > 0 and self.cfg.use_ultrasonic:
            if sonar_m is None:
                return SafetyResult(False, "ultrasonic invalid (blind zone / no echo reading)")
            if sonar_m < SONAR_MAX_M and sonar_m - SONAR_OFFSET_M < SONAR_STOP_M + ex.spec.distance_m:
                return SafetyResult(False, f"ultrasonic {sonar_m * 100:.0f} cm: forward {ex.spec.distance_m * 100:.0f} "
                                           "cm would end inside the firmware stop distance")
        fp = replace(self.fp, margin_m=self.fp.margin_m + self.cfg.margin_m)
        sweep = ex.sweep()
        for p in sweep[1:]:
            k = pose_hits(known, fp, p)
            if k:
                return SafetyResult(False, f"sweep meets known {k}")
        others = {}
        for oid, tm in teammates.items():
            if oid == rid:
                continue
            ps = list(tm.get("sweep") or [])
            if tm.get("pose") is not None:
                ps.append(tm["pose"])
            grow = 0.0
            if tm.get("age_s") and tm["age_s"] > self.cfg.teammate_pose_max_age_s:
                grow = min(0.3, (tm["age_s"] - self.cfg.teammate_pose_max_age_s) * self.cfg.teammate_speed_mps)
            others[oid] = (ps, grow)
        for oid, sw in self._claims.items():
            if oid != rid:
                others.setdefault(oid, ([], 0.0))[0].extend(sw)
        for oid, (ps, grow) in others.items():
            for q in ps[:: max(1, len(ps) // 12)] + ps[-1:]:
                for p in sweep[1:]:
                    if robots_touch(fp, p, q, extra_m=grow):
                        return SafetyResult(False, f"sweep meets teammate {oid}")
        return SafetyResult(True)


def simulate_sonar(truth_occ: np.ndarray, resolution_m: float, width_m: float, height_m: float, pose,
                   other_poses: list, fp: Footprint, max_m: float = 1.0) -> float | None:
    """SIMULATED forward ultrasonic: shortest echo within +-12.5 deg (assumed beam) from the nose, against the true
    world and other robots. Returns metres, None inside the blind zone (< 10 cm, invalid like the real sensor),
    max_m when nothing is in range. This is a simulated SENSOR reading (allowed input for the safety checker)."""
    x, y, yaw = pose
    nose = fp.length_m / 2
    step = resolution_m / 2
    d = np.arange(0.0, max_m, step)
    ang = yaw + np.radians([-SONAR_HALF_ANGLE_DEG, 0.0, SONAR_HALF_ANGLE_DEG])[:, None]
    c, s = np.cos(ang), np.sin(ang)
    px = x + c * nose + c * d[None, :]
    py = y + s * nose + s * d[None, :]
    outside = ~((px >= 0) & (px < width_m) & (py >= 0) & (py < height_m))  # the field edge is a wall here
    ny, nx = truth_occ.shape
    iy = np.clip((np.where(outside, 0, py) / resolution_m).astype(int), 0, ny - 1)
    ix = np.clip((np.where(outside, 0, px) / resolution_m).astype(int), 0, nx - 1)
    hit = outside | (truth_occ[iy, ix] & ~outside)
    if other_poses:
        cen = np.concatenate([fp.centres(q) for q in other_poses])  # (2k, 2)
        dd = np.hypot(px[..., None] - cen[:, 0], py[..., None] - cen[:, 1]).min(axis=-1)
        hit |= dd < fp.radius
    first = np.where(hit.any(axis=1), hit.argmax(axis=1), d.size)
    best = min(max_m, float(min(d[k] if k < d.size else max_m for k in first)))
    return None if best < SONAR_MIN_M else best

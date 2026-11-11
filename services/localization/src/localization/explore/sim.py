"""2D simulation for Phase 2: rooms made of wall segments, a MechDog-like robot and a pose source that behaves like
the visual SLAM front end (initialisation only after translation, drift, loss near blank close-ups, relocalisation
and loop-closure corrections of the past trajectory).

Motion and sensor errors use the measured MechDog numbers in config.RobotSpec (overshoot, left drift on forward
walking, right-turn body shift, stop slip). Ultrasonic: cone of rays, nearest echo; rays hitting a surface at a
grazing angle return nothing, random dropouts, NO_ECHO beyond max range. Everything here is SIMULATED.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field

import numpy as np

from .config import ExploreConfig, wrap
from .map import Pose2D
from .robot import Health, Outcome, RangeReading

# ------------------------------------------------------------------------------------------------ worlds


def rect(x0, y0, x1, y1):
    return [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]


def worlds() -> dict:
    """name -> {walls, start (x, y, h), bounds, note}. Start = robot body centre, metres."""
    w = {}
    w["empty_1x2"] = {"walls": rect(-0.3, -0.5, 1.7, 0.5), "start": (0.0, 0.0, 0.0),
                      "note": "P0-2 test field 1 m x 2 m"}
    w["boxes_2x2"] = {"walls": rect(-0.4, -1.0, 1.6, 1.0) + rect(0.5, 0.2, 0.75, 0.45) + rect(0.9, -0.6, 1.1, -0.35),
                      "start": (0.0, 0.0, 0.0), "note": "2 m x 2 m with two boxes"}
    w["l_shape"] = {"walls": [((-0.3, -0.4), (1.8, -0.4)), ((1.8, -0.4), (1.8, 1.6)), ((1.8, 1.6), (1.1, 1.6)),
                              ((1.1, 1.6), (1.1, 0.4)), ((1.1, 0.4), (-0.3, 0.4)), ((-0.3, 0.4), (-0.3, -0.4))],
                    "start": (0.0, 0.0, 0.0), "note": "corridor 0.8 m wide turning left into a second leg"}
    w["closed_room_inside"] = {"walls": rect(-0.4, -0.8, 1.6, 0.8) + rect(0.6, -0.25, 1.1, 0.25),
                               "start": (0.0, 0.0, 0.0),
                               "note": "closed box inside the room: its interior is unreachable and must stay unknown"}
    w["narrow_gap"] = {"walls": rect(-0.3, -0.6, 2.2, 0.6) + [((0.9, -0.6), (0.9, -0.09)), ((0.9, 0.09), (0.9, 0.6))],
                       "start": (0.0, 0.0, 0.0),
                       "note": "18 cm gap (narrower than robot + inflation): the far half must be reported unreachable"}
    for k in range(3):
        w[f"random_{k}"] = random_room(100 + k)
    return w


def random_room(seed: int) -> dict:
    """New layout, never seen before by the code: 2.0-2.6 m x 1.6-2.2 m room with 2-3 boxes, start kept clear."""
    rng = random.Random(seed)
    W, H = rng.uniform(2.0, 2.6), rng.uniform(1.6, 2.2)
    x0, y0 = -0.4, -H / 2
    walls = rect(x0, y0, x0 + W, y0 + H)
    boxes = []
    while len(boxes) < rng.randint(2, 3):
        bw, bh = rng.uniform(0.15, 0.4), rng.uniform(0.15, 0.4)
        bx, by = rng.uniform(x0 + 0.3, x0 + W - 0.3 - bw), rng.uniform(y0 + 0.3, y0 + H - 0.3 - bh)
        if math.hypot(bx + bw / 2, by + bh / 2) < 0.6:
            continue  # keep the start area free
        if any(not (bx + bw + 0.4 < ox or ox + ow + 0.4 < bx or by + bh + 0.4 < oy or oy + oh + 0.4 < by)
               for ox, oy, ow, oh in boxes):
            continue  # boxes 40 cm apart (the robot needs ~35 cm passages)
        boxes.append((bx, by, bw, bh))
        walls += rect(bx, by, bx + bw, by + bh)
    return {"walls": walls, "start": (0.0, 0.0, rng.uniform(-math.pi, math.pi)),
            "note": f"random layout seed {seed}: {W:.2f} x {H:.2f} m, {len(boxes)} boxes"}


def _ray_hit(walls, ox, oy, ang, max_r):
    dx, dy = math.cos(ang), math.sin(ang)
    best, nrm = None, None
    for (ax, ay), (bx, by) in walls:
        ex, ey = bx - ax, by - ay
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            continue
        t = ((ax - ox) * ey - (ay - oy) * ex) / den
        u = ((ax - ox) * dy - (ay - oy) * dx) / den
        if t > 1e-6 and 0 <= u <= 1 and t <= max_r and (best is None or t < best):
            best = t
            L = math.hypot(ex, ey)
            nrm = (-ey / L, ex / L)
    return best, nrm


def _seg_dist(px, py, a, b):
    (ax, ay), (bx, by) = a, b
    ex, ey = bx - ax, by - ay
    L2 = ex * ex + ey * ey
    t = 0 if L2 == 0 else max(0, min(1, ((px - ax) * ex + (py - ay) * ey) / L2))
    return math.hypot(px - (ax + t * ex), py - (ay + t * ey))


# ------------------------------------------------------------------------------------------------ robot


@dataclass
class SimParams:
    seed: int = 0
    range_noise_m: float = 0.01
    dropout_p: float = 0.03
    grazing_deg: float = 60.0  # rays hitting a surface at more than this from the normal give no echo
    echo_max_m: float = 3.0
    motion_noise: bool = True
    link_loss_at_cmd: int | None = None  # simulate a link loss before this command index
    estop_at_cmd: int | None = None


class SimRobotAdapter:
    real = False
    name = "sim"

    def __init__(self, world: dict, cfg: ExploreConfig, p: SimParams | None = None):
        self.world = world
        self.walls = world["walls"]
        self.cfg = cfg
        self.p = p or SimParams()
        self.rng = random.Random(self.p.seed)
        x, y, h = world["start"]
        self.true = [x, y, h]
        self.t = 0.0
        self.collisions = 0
        self.safety_stops = 0
        self.min_clearance = math.inf
        self.ncmd = 0
        self.link_ok = True
        self.estop = False
        self.true_traj = [(self.t, x, y, h)]
        self.travel_m = 0.0

    def now(self):
        return self.t

    def _check(self) -> str | None:
        self.ncmd += 1
        if self.p.link_loss_at_cmd is not None and self.ncmd >= self.p.link_loss_at_cmd:
            self.link_ok = False
        if self.p.estop_at_cmd is not None and self.ncmd >= self.p.estop_at_cmd:
            self.estop = True
        if not self.link_ok:
            return "robot_unreachable"
        if self.estop:
            return "emergency_stop"
        return None

    def _clear(self, x, y):
        return min(_seg_dist(x, y, a, b) for a, b in self.walls)

    def _log(self):
        self.true_traj.append((self.t, *self.true))

    def turn(self, a):
        err = self._check()
        if err:
            return Outcome("failed", err, a)
        r = self.cfg.robot
        noise = self.rng.gauss(0, math.radians(r.turn_err_deg) / 2) if self.p.motion_noise else 0
        slip = self.rng.gauss(0, math.radians(2)) if self.p.motion_noise else 0
        x, y, h = self.true
        if a < 0 and self.p.motion_noise:  # right turns shift the body (measured 13-15 cm per ~35 deg), to the left
            shift = r.right_turn_shift_m_per_rad * abs(a)
            x += -math.sin(h) * shift
            y += math.cos(h) * shift
        h = wrap(h + a + noise + slip)
        hit = self._clear(x, y) < self.cfg.robot.width_m / 2 or self._nose_hits(x, y, h)
        if hit:
            self.collisions += 1
        else:
            self.true = [x, y, h]
        rate = r.turn_rate_left_dps if a >= 0 else r.turn_rate_right_dps
        self.t += abs(math.degrees(a)) / rate + r.settle_s
        self.min_clearance = min(self.min_clearance, self._clear(*self.true[:2]))
        self._log()
        return Outcome("failed", "collision", a) if hit else Outcome("completed", None, a)

    def forward(self, d):
        err = self._check()
        if err:
            return Outcome("failed", err, d)
        r = self.cfg.robot
        actual = d * (1 + (self.rng.uniform(0, r.fwd_overshoot_frac) if self.p.motion_noise else 0)) + (
            self.rng.uniform(-r.fwd_overshoot_abs_m / 2, r.fwd_overshoot_abs_m / 2) if self.p.motion_noise else 0)
        lat = (r.fwd_lateral_drift_per_m * actual * self.rng.uniform(0.3, 1.0)) if self.p.motion_noise else 0
        x, y, h = self.true
        n = max(2, int(actual / 0.005))
        status, error = "completed", None
        for k in range(1, n + 1):
            s = actual * k / n
            nx = x + math.cos(h) * s - math.sin(h) * lat * k / n
            ny = y + math.sin(h) * s + math.cos(h) * lat * k / n
            # firmware safety stop: forward sonar < 15 cm (sensor at the nose)
            sx, sy = nx + math.cos(h) * self.cfg.sensor.sensor_offset_m, ny + math.sin(h) * self.cfg.sensor.sensor_offset_m
            hit, _ = _ray_hit(self.walls, sx, sy, h, 1.0)
            if hit is not None and hit < self.cfg.safety.firmware_safety_cm / 100:
                status, error = "failed", "safety_stop"
                self.safety_stops += 1
                break
            if self._clear(nx, ny) < self.cfg.robot.width_m / 2 or self._nose_hits(nx, ny, h):
                self.collisions += 1
                status, error = "failed", "collision"
                break
            self.true = [nx, ny, h]
        self.travel_m += math.hypot(self.true[0] - x, self.true[1] - y)
        slip = self.rng.gauss(0, math.radians(1.5)) if self.p.motion_noise else 0
        self.true[2] = wrap(self.true[2] + slip)
        self.t += actual / r.fwd_speed_mps + r.settle_s
        self.min_clearance = min(self.min_clearance, self._clear(*self.true[:2]))
        self._log()
        return Outcome(status, error, d)

    def _nose_hits(self, x, y, h):
        nx, ny = x + math.cos(h) * self.cfg.robot.centre_to_nose_m, y + math.sin(h) * self.cfg.robot.centre_to_nose_m
        return self._clear(nx, ny) < 0.01

    def stop(self):
        return Outcome("completed")

    def read_range(self):
        self.t += 0.1
        if not self.link_ok:
            return RangeReading(self.t, None, False, "stale")
        s = self.cfg.sensor
        x, y, h = self.true
        ox, oy = x + math.cos(h) * s.sensor_offset_m, y + math.sin(h) * s.sensor_offset_m
        vals = []
        for _ in range(s.samples):
            best = None
            half = math.radians(s.beam_half_deg)
            for k in range(-12, 13):
                ang = h + half * k / 12
                hit, nrm = _ray_hit(self.walls, ox, oy, ang, self.p.echo_max_m)
                if hit is None:
                    continue
                inc = math.degrees(math.acos(min(1.0, abs(math.cos(ang) * nrm[0] + math.sin(ang) * nrm[1]))))
                if inc > self.p.grazing_deg:
                    continue
                if best is None or hit < best:
                    best = hit
            if best is None or self.rng.random() < self.p.dropout_p:
                vals.append(None)
            else:
                vals.append(best + self.rng.gauss(0, self.p.range_noise_m))
        good = [v for v in vals if v is not None]
        if len(good) * 2 <= len(vals):
            return RangeReading(self.t, None, False, "no_echo", vals)
        return RangeReading(self.t, float(np.median(good)), True, None, vals)

    def health(self):
        return Health(self.link_ok, 0.1 if self.link_ok else None, self.estop)


# ------------------------------------------------------------------------------------------------ pose source


@dataclass
class SimPoseParams:
    init_parallax_m: float = 0.05  # SLAM needs this much translation before the map is valid
    drift_pos_per_m: float = 0.03  # estimate error growth per metre travelled
    drift_head_per_rad: float = 0.002  # ASSUMED: rotating in place against an existing map drifts little
    lost_close_m: float = 0.06  # camera (nose) this close to a surface -> lost (C5: close-up of a blank cloth)
    lost_p_per_cmd: float = 0.01
    reloc_ticks: int = 2  # pose queries after which relocalisation succeeds (when not too close)
    loop_closure_radius_m: float = 0.25
    loop_closure_min_path_m: float = 0.5  # a loop needs this much travel between the two visits
    seed: int = 0
    scale_status: str = "metric"  # simulation ground truth is metric; real SLAM is not until scale is calibrated


@dataclass
class PoseEstimate:
    pose: Pose2D | None
    tracking: str  # initializing | tracking | lost | relocalizing
    map_valid: bool
    scale_status: str
    confidence: float
    note: str = ""

    def to_dict(self):
        return {"pose": self.pose.to_dict() if self.pose else None, "tracking": self.tracking, "map_valid": self.map_valid,
                "scale_status": self.scale_status, "confidence": round(self.confidence, 3), "note": self.note}


class SimPoseSource:
    """Visual-SLAM-like pose source driven by the simulated robot's true pose."""

    def __init__(self, robot: SimRobotAdapter, p: SimPoseParams | None = None):
        self.robot = robot
        self.p = p or SimPoseParams()
        self.rng = random.Random(self.p.seed + 101)
        self.state = "initializing"
        self.err = [0.0, 0.0, 0.0]  # estimate - truth
        self.last_true = list(robot.true)
        self.start_true = list(robot.true)
        self.init_travel = 0.0
        self.history: list[Pose2D] = []
        self.true_at: dict[float, tuple] = {}
        self.travel_total = 0.0
        self.travel_at: dict[float, float] = {}
        self.corrections: list[dict] = []
        self.pending_correction = False
        self.lost_ticks = 0
        self.events: list[dict] = []
        self.last_ncmd = 0
        self.travel_since = 0.0  # since the last correction: drives the REPORTED uncertainty (not the true error)
        self.rot_since = 0.0

    def _sigma(self):
        # reported uncertainty grows with motion since the last correction; the true error is never used for it
        ps = 0.01 + 2 * self.p.drift_pos_per_m * self.travel_since
        hs = math.radians(1) + 2 * self.p.drift_head_per_rad * self.rot_since + 0.05 * self.travel_since
        return ps, hs

    def _advance(self):
        tx, ty, th = self.robot.true
        lx, ly, lh = self.last_true
        dd = math.hypot(tx - lx, ty - ly)
        da = abs(wrap(th - lh))
        self.travel_total += dd
        if self.state == "tracking":
            self.travel_since += dd
            self.rot_since += da
            self.err[0] += self.rng.gauss(0, self.p.drift_pos_per_m * dd + 1e-4)
            self.err[1] += self.rng.gauss(0, self.p.drift_pos_per_m * dd + 1e-4)
            self.err[2] += self.rng.gauss(0, self.p.drift_head_per_rad * da + 1e-4)
        self.last_true = [tx, ty, th]
        new_cmd = self.robot.ncmd != self.last_ncmd
        self.last_ncmd = self.robot.ncmd
        nose = self.robot.cfg.robot.centre_to_nose_m
        hit, _ = _ray_hit(self.robot.walls, tx + math.cos(th) * nose, ty + math.sin(th) * nose, th, 1.0)
        too_close = hit is not None and hit < self.p.lost_close_m  # the camera looks at a surface right in front
        if self.state == "initializing":
            self.init_travel += dd
            if self.init_travel >= self.p.init_parallax_m:
                self.state = "tracking"
                self.events.append({"t": self.robot.t, "event": "map_initialised", "travel_m": round(self.init_travel, 3)})
        elif self.state == "tracking":
            if new_cmd and (too_close or self.rng.random() < self.p.lost_p_per_cmd):
                self.state = "lost"
                self.lost_ticks = 0
                self.events.append({"t": self.robot.t, "event": "tracking_lost", "reason": "close-up" if too_close else "random"})
        elif self.state == "lost":
            self.lost_ticks += 1
            if self.lost_ticks >= self.p.reloc_ticks and not too_close:
                # relocalisation against the map: error shrinks, the past is corrected
                self._correct("relocalisation", 0.3)
                self.state = "tracking"
        if self.state == "tracking" and len(self.history) > 20:
            for old in self.history[:-20]:
                if self.travel_total - self.travel_at[old.t] < self.p.loop_closure_min_path_m:
                    continue
                ot = self.true_at[old.t]
                ps, hs = self._sigma()
                if math.hypot(ot[0] - tx, ot[1] - ty) < self.p.loop_closure_radius_m and (ps > 0.02 or hs > math.radians(2)):
                    self._correct("loop_closure", 0.1)
                    break

    def _correct(self, kind, keep):
        """Shrink the current error and distribute the correction linearly over the trajectory since the last one."""
        old_err = list(self.err)
        self.err = [e * keep for e in self.err]
        delta = [o - n for o, n in zip(old_err, self.err)]
        last = self.corrections[-1]["t"] if self.corrections else -1.0
        seg = [p for p in self.history if p.t > last]
        n = len(seg)
        for i, p in enumerate(seg):
            w = (i + 1) / n
            p.x -= delta[0] * w
            p.y -= delta[1] * w
            p.h = wrap(p.h - delta[2] * w)
        self.travel_since *= keep
        self.rot_since *= keep
        self.corrections.append({"t": self.robot.t, "kind": kind, "delta": [round(v, 4) for v in delta], "poses": n})
        self.events.append({"t": self.robot.t, "event": kind, "correction_m": round(math.hypot(*delta[:2]), 4)})
        self.pending_correction = True

    def estimate(self) -> PoseEstimate:
        self._advance()
        tx, ty, th = self.robot.true
        if self.state != "tracking":
            return PoseEstimate(None, self.state, False, self.p.scale_status, 0.0,
                                "SLAM map not initialised" if self.state == "initializing" else "visual tracking lost")
        ps, hs = self._sigma()
        p = Pose2D(self.robot.t, tx + self.err[0], ty + self.err[1], wrap(th + self.err[2]), ps, hs)
        self.history.append(Pose2D(p.t, p.x, p.y, p.h, ps, hs))
        self.true_at[p.t] = (tx, ty, th)
        self.travel_at[p.t] = self.travel_total
        conf = float(max(0.0, 1.0 - ps / 0.2))
        return PoseEstimate(p, "tracking", True, self.p.scale_status, conf)

    def pose_at(self, t: float) -> Pose2D | None:
        best = None
        for p in self.history:
            if p.t <= t + 1e-9:
                best = p
            else:
                break
        return Pose2D(t, best.x, best.y, best.h, best.pos_sigma, best.h_sigma) if best else None

    def take_correction(self) -> bool:
        c, self.pending_correction = self.pending_correction, False
        return c


# ------------------------------------------------------------------------------------------------ truth metrics


def truth_free_reachable(world: dict, cfg: ExploreConfig) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Ground-truth grids on the exploration grid: (robot-centre reachable, free space connected to the start, wall)."""
    from .frontier import dijkstra

    n = int(round(2 * cfg.half_size_m / cfg.resolution_m))
    c = (np.arange(n) + 0.5) * cfg.resolution_m - cfg.half_size_m
    X, Y = np.meshgrid(c, c)
    d = np.full(X.shape, np.inf)
    for a, b in world["walls"]:
        (ax, ay), (bx, by) = a, b
        ex, ey = bx - ax, by - ay
        L2 = ex * ex + ey * ey
        t = np.clip(((X - ax) * ex + (Y - ay) * ey) / L2, 0, 1)
        d = np.minimum(d, np.hypot(X - (ax + t * ex), Y - (ay + t * ey)))
    wall = d <= cfg.resolution_m * 0.75
    centre_ok = d > cfg.inflation_m
    sx, sy, _ = world["start"]
    start = (int((sy + cfg.half_size_m) / cfg.resolution_m), int((sx + cfg.half_size_m) / cfg.resolution_m))
    reach = np.isfinite(dijkstra(centre_ok, start))
    # space the sensor could see from reachable positions: free cells (not wall) connected to the robot's region
    free = (~wall) & np.isfinite(dijkstra(~wall, start))
    return reach, free, wall

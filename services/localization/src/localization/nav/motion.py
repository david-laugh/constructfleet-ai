"""Virtual MechDog motion: discrete macro-actions executed as continuous, non-holonomic motion in the map frame.

Pose = (x [m], y [m], yaw [rad]) in `map`, continuous (the occupancy grid is only used for maps and collisions).
A macro-action is either a straight move along the current heading (forward / backward) or an in-place turn; it lasts
    duration = |distance| / speed   or   |angle| / turn_rate     (+ settle_s after it stops)
and the pose at any time inside the action is interpolated (no teleporting), so collision checks can sample the
whole sweep, including the body rotating during a turn.

Numbers (explore/config.py RobotSpec, provenance there):
    forward speed 0.091 m/s            MEASURED (calibration.json fwd50)
    backward speed 0.068 m/s           MEASURED (docs/reports/member-01/2026-11-09-p0-2-speed-and-turn.md: move(-50, 0) 6.8 cm/s,
                                       = calibration.json back50; 25 % slower than forward)
    turn rate left 11.0 / right 10.1 deg/s   MEASURED (calibration.json left30 / right30)
    settle after stop 0.6 s            MEASURED (P0-2: 361-563 ms, rounded up)
    action set (10 / 20 cm, 15 / 30 deg) ASSUMED learning-environment values; change in MotionConfig.actions
Error model (MotionNoise) is OFF by default (deterministic). Its knobs mirror measured MechDog effects so they can be
switched on later: forward overshoot (+9 %), left lateral drift (0.20 m per m), right-turn centre shift
(0.23 m per rad), stop slip (deg). Nothing here commands a real robot.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from localization.explore.config import RobotSpec

from .frames import wrap


@dataclass(frozen=True)
class ActionSpec:
    name: str
    distance_m: float = 0.0  # + forward, - backward (along the heading at the action start)
    turn_deg: float = 0.0  # + left (CCW), - right

    @property
    def kind(self) -> str:
        return "stop" if not self.distance_m and not self.turn_deg else ("move" if self.distance_m else "turn")


DEFAULT_ACTIONS = (
    ActionSpec("STOP"),
    ActionSpec("FORWARD_10CM", 0.10),
    ActionSpec("FORWARD_20CM", 0.20),
    ActionSpec("BACKWARD_10CM", -0.10),
    ActionSpec("TURN_LEFT_15DEG", 0.0, 15.0),
    ActionSpec("TURN_LEFT_30DEG", 0.0, 30.0),
    ActionSpec("TURN_RIGHT_15DEG", 0.0, -15.0),
    ActionSpec("TURN_RIGHT_30DEG", 0.0, -30.0),
)


@dataclass
class MotionNoise:
    """All zero = deterministic. Values are per action; std's are Gaussian."""

    forward_scale_bias: float = 0.0  # e.g. 0.09 = +9 % overshoot (measured P0-3)
    forward_scale_std: float = 0.0
    lateral_drift_per_m: float = 0.0  # + = to the left; measured worst 0.20 m/m
    turn_err_std_deg: float = 0.0  # measured gyro-stopped turns within +-1 deg
    right_turn_shift_m_per_rad: float = 0.0  # measured 0.23 (body centre shifts during right turns)
    stop_slip_std_deg: float = 0.0  # measured mostly +-2, max 5 deg

    @property
    def active(self) -> bool:
        return any(v != 0.0 for v in vars(self).values())


@dataclass
class MotionConfig:
    actions: tuple[ActionSpec, ...] = DEFAULT_ACTIONS
    forward_speed_mps: float = RobotSpec.fwd_speed_mps
    backward_speed_mps: float = RobotSpec.back_speed_mps  # MEASURED 6.8 cm/s (docs/reports/member-01/2026-11-09-p0-2-speed-and-turn.md)
    turn_rate_left_dps: float = RobotSpec.turn_rate_left_dps
    turn_rate_right_dps: float = RobotSpec.turn_rate_right_dps
    settle_s: float = RobotSpec.settle_s
    stop_hold_s: float = 0.5  # STOP = stand still this long (one decision tick by default)
    noise: MotionNoise = field(default_factory=MotionNoise)

    def __post_init__(self):
        names = [a.name for a in self.actions]
        if len(set(names)) != len(names) or "STOP" not in names:
            raise ValueError("action names must be unique and include STOP")
        if names[0] != "STOP":
            raise ValueError("STOP must be action index 0")

    @property
    def n_actions(self) -> int:
        return len(self.actions)

    @property
    def names(self) -> list[str]:
        return [a.name for a in self.actions]

    def index(self, name: str) -> int:
        return self.names.index(name)

    def motion_time(self, a: ActionSpec) -> float:
        if a.kind == "move":
            return abs(a.distance_m) / (self.forward_speed_mps if a.distance_m > 0 else self.backward_speed_mps)
        if a.kind == "turn":
            return abs(a.turn_deg) / (self.turn_rate_left_dps if a.turn_deg > 0 else self.turn_rate_right_dps)
        return 0.0

    def duration(self, a: ActionSpec) -> float:
        return self.stop_hold_s if a.kind == "stop" else self.motion_time(a) + self.settle_s

    def to_dict(self) -> dict:
        return {"actions": [[a.name, a.distance_m, a.turn_deg] for a in self.actions],
                "forward_speed_mps": self.forward_speed_mps, "backward_speed_mps": self.backward_speed_mps,
                "turn_rate_left_dps": self.turn_rate_left_dps, "turn_rate_right_dps": self.turn_rate_right_dps,
                "settle_s": self.settle_s, "stop_hold_s": self.stop_hold_s, "noise": vars(self.noise).copy(),
                "durations_s": {a.name: round(self.duration(a), 3) for a in self.actions},
                "provenance": {"forward_speed_mps": "measured (calibration.json fwd50)",
                               "backward_speed_mps": "measured (docs/reports/member-01/2026-11-09-p0-2-speed-and-turn.md, back50)",
                               "turn_rates": "measured", "settle_s": "measured", "actions": "assumed"}}

    @classmethod
    def from_dict(cls, d: dict) -> "MotionConfig":
        kw = {k: d[k] for k in ("forward_speed_mps", "backward_speed_mps", "turn_rate_left_dps",
                                "turn_rate_right_dps", "settle_s", "stop_hold_s") if k in d}
        if "actions" in d:
            kw["actions"] = tuple(ActionSpec(n, float(dist), float(t)) for n, dist, t in d["actions"])
        if "noise" in d:
            kw["noise"] = MotionNoise(**d["noise"])
        return cls(**kw)


@dataclass
class ActionExecution:
    """One running macro-action. pose_at(t) interpolates; the realised end pose (with noise) is fixed at start."""

    index: int
    spec: ActionSpec
    start_t: float
    start: tuple[float, float, float]
    end: tuple[float, float, float]
    motion_s: float
    duration_s: float

    @property
    def end_t(self) -> float:
        return self.start_t + self.duration_s

    def done(self, t: float) -> bool:
        return t >= self.end_t - 1e-9

    def remaining(self, t: float) -> float:
        return max(0.0, self.end_t - t)

    def pose_at(self, t: float) -> tuple[float, float, float]:
        if self.motion_s <= 0:
            return self.start if t < self.end_t else self.end
        f = min(1.0, max(0.0, (t - self.start_t) / self.motion_s))
        x0, y0, a0 = self.start
        x1, y1, a1 = self.end
        return (x0 + (x1 - x0) * f, y0 + (y1 - y0) * f, wrap(a0 + wrap(a1 - a0) * f))

    def sweep(self, step_m: float = 0.01, step_rad: float = math.radians(3.0)) -> list[tuple[float, float, float]]:
        """Poses along the whole motion (for safety checks before executing)."""
        x0, y0, a0 = self.start
        x1, y1, a1 = self.end
        n = max(1, int(math.ceil(max(math.hypot(x1 - x0, y1 - y0) / step_m, abs(wrap(a1 - a0)) / step_rad))))
        return [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n, wrap(a0 + wrap(a1 - a0) * k / n)) for k in range(n + 1)]


class MotionModel:
    def __init__(self, cfg: MotionConfig | None = None, seed: int = 0):
        self.cfg = cfg or MotionConfig()
        self.rng = np.random.default_rng(seed)

    def start(self, index: int, pose: tuple[float, float, float], t: float) -> ActionExecution:
        a = self.cfg.actions[index]
        x, y, yaw = pose
        n = self.cfg.noise
        if a.kind == "move":
            d = a.distance_m
            if n.active and d > 0:
                d *= 1.0 + n.forward_scale_bias + (self.rng.normal(0, n.forward_scale_std) if n.forward_scale_std else 0)
            lat = n.lateral_drift_per_m * abs(d)
            end = (x + d * math.cos(yaw) - lat * math.sin(yaw), y + d * math.sin(yaw) + lat * math.cos(yaw), yaw)
        elif a.kind == "turn":
            th = math.radians(a.turn_deg)
            if n.turn_err_std_deg:
                th += math.radians(self.rng.normal(0, n.turn_err_std_deg))
            shift = n.right_turn_shift_m_per_rad * abs(th) if th < 0 else 0.0
            ex, ey = x + shift * math.cos(yaw), y + shift * math.sin(yaw)
            slip = math.radians(self.rng.normal(0, n.stop_slip_std_deg)) if n.stop_slip_std_deg else 0.0
            end = (ex, ey, wrap(yaw + th + slip))
        else:
            end = (x, y, yaw)
        return ActionExecution(index, a, t, (x, y, yaw), end, self.cfg.motion_time(a), self.cfg.duration(a))

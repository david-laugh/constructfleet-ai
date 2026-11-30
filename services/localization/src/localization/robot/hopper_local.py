"""Hopper task: local frame, decision policies and phase tracking (pure logic, no I/O). 2026-11-30 (2판 후속).

Split of responsibilities (see docs/scenarios/hopper-coop-architecture.md):
  * Global navigation (each robot's own SLAM / AprilTag localization, A*) brings the worker near the hopper.
    It never runs here. This module only converts between the map frame and the Hopper Local Frame.
  * Hopper Local Frame (HLF): origin = entrance centre M (midpoint of leg markers 8/9), +u = axis INTO the hopper
    (towards wall marker 0), +v = right of the axis when facing +u. Geometry (leg gap, wall->entrance, trigger depth)
    comes from geometry.json and is the same for every mission map as long as the physical hopper is the same.
  * Policies decide; hopper_run.py executes motion and observation. Everything here is testable without hardware.

Why the policies exist (run 19, 11-30): the staging loop accepted only when the Euclidean distance to the staging
point A was <= 3 cm and backed off 20 cm whenever the body-frame bearing to A exceeded 30 deg. 7.3 cm from A, the
error was almost purely lateral, so the bearing was -88 deg -> back off -> worse observation (one leg) -> back off ...
5 times; there was no progress check, and after max_hops the old code *entered anyway* (aligned=True).
StagingPolicy separates axial/lateral error, accepts with hysteresis, allows at most one back-off, detects
no-progress and ends in RECOVERY_REQUIRED instead of a silent entry.
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path

# ----------------------------------------------------------------------------------------------- phases
# Sub-phases of the coordinator's hopper work. Role names follow the coordinator FSM (process_flow.py):
# worker == "laborer", observer == "spotter". The coordinator owns MISSION_ASSIGNED / GLOBAL_NAVIGATION /
# TASK_COMPLETED; hopper_run reports the phases in between with note("phase", ...).
PHASES = ("MISSION_ASSIGNED", "GLOBAL_NAVIGATION", "HOPPER_DETECTED", "SPOTTER_ASSIGNED", "STAGING_APPROACH",
          "SPOTTER_READY", "LOCAL_ALIGNMENT", "HOPPER_ENTRY", "HOPPER_ACTUATION", "HOPPER_RETREAT",
          "TASK_COMPLETED")
ERROR_PHASES = ("OBSERVATION_STALE", "ALIGNMENT_FAILED", "CAMERA_UNAVAILABLE", "SPOTTER_UNAVAILABLE",
                "SAFETY_STOP", "ACTUATION_FAILED", "RECOVERY_REQUIRED")
_ORDER = {p: i for i, p in enumerate(PHASES)}


class PhaseError(RuntimeError):
    pass


class PhaseTracker:
    """Forward-only phase sequence with per-phase entry limits.

    * a phase may be entered again only if it is listed in `reentry` (bounded by max_entries);
    * going back to an earlier phase is refused except STAGING_APPROACH <- LOCAL_ALIGNMENT (one retreat to staging);
    * any error phase is terminal for this run (the coordinator decides what happens next).
    """

    def __init__(self, max_entries: int = 2, reentry: tuple[str, ...] = ("STAGING_APPROACH", "LOCAL_ALIGNMENT")):
        self.phase: str | None = None
        self.history: list[tuple[str, str]] = []
        self.entries: dict[str, int] = {}
        self.max_entries = max_entries
        self.reentry = reentry

    @property
    def terminal(self) -> bool:
        return self.phase in ERROR_PHASES or self.phase == "TASK_COMPLETED"

    def go(self, phase: str, why: str = "") -> str:
        if phase not in _ORDER and phase not in ERROR_PHASES:
            raise PhaseError(f"unknown phase {phase}")
        if self.terminal:
            raise PhaseError(f"already terminal ({self.phase}), refused {phase}")
        if phase in ERROR_PHASES:
            self._set(phase, why)
            return phase
        n = self.entries.get(phase, 0)
        if n and phase not in self.reentry:
            raise PhaseError(f"{phase} may not be re-entered")
        if n >= self.max_entries:
            self._set("RECOVERY_REQUIRED", f"{phase} entered {n} times ({why})")
            return self.phase
        if self.phase is not None and self.phase in _ORDER and _ORDER[phase] < _ORDER[self.phase]:
            if not (phase == "STAGING_APPROACH" and self.phase == "LOCAL_ALIGNMENT"):
                raise PhaseError(f"backwards {self.phase} -> {phase} not allowed")
        self.entries[phase] = n + 1
        self._set(phase, why)
        return phase

    def _set(self, phase: str, why: str) -> None:
        self.phase = phase
        self.history.append((phase, why))


# ----------------------------------------------------------------------------------------------- geometry
@dataclass(frozen=True)
class HopperGeometry:
    """Physical hopper, independent of the mission map. Values from geometry.json (medians of measurements)."""
    leg_gap_m: float = 0.38            # marker 8 <-> 9
    wall_to_entrance_m: float = 0.34   # entrance line is this far in front of wall marker 0
    wall_marker_offset_m: float = -0.034  # marker 0 centre from the axis along the wall (+ right)
    trigger_in_m: float = 0.045        # actuator: this far inside the entrance
    staging_m: float = 0.45            # staging point A: body centre this far in front of the entrance, on the axis
    leg_ids: tuple[int, int] = (8, 9)
    wall_id: int = 0

    @classmethod
    def from_json(cls, path: Path, **over) -> "HopperGeometry":
        import statistics as st
        g = json.loads(Path(path).read_text(encoding="utf-8"))
        kw = {}
        if g.get("gap_s"):
            kw["leg_gap_m"] = float(st.median(g["gap_s"]))
        if g.get("w2e"):
            kw["wall_to_entrance_m"] = float(st.median(g["w2e"]))
        if g.get("off_s"):
            kw["wall_marker_offset_m"] = float(st.median(g["off_s"]))
        kw.update(over)
        return cls(**kw)


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float  # rad, map frame: +x = 0, counter-clockwise (dashboard maps.py convention)


def hopper_pose_from_map_item(item: dict) -> Pose2D:
    """Map/blueprint hopper item -> pose of the HLF origin in the map frame.

    dashboard maps.py: hopper pose {x, y, heading_deg} with heading = direction robots pass through (== +u).
    blueprint stations: x_m, y_m, heading_rad. ASSUMPTION (unverified on the real map): the item's (x, y) is the
    entrance centre. If it is the hopper centre, give `entrance_offset_m` (distance centre -> entrance along -u).
    """
    if "pose" in item:
        p = item["pose"]
        x, y, yaw = float(p["x"]), float(p["y"]), math.radians(float(p.get("heading_deg", 0.0)))
    else:
        x, y = float(item["x_m"]), float(item["y_m"])
        yaw = float(item.get("heading_rad", math.radians(float(item.get("heading_deg", 0.0)))))
    off = float(item.get("entrance_offset_m", 0.0))
    return Pose2D(x - off * math.cos(yaw), y - off * math.sin(yaw), yaw)


def hlf_to_map(hopper: Pose2D, u: float, v: float, yaw_local: float = 0.0) -> Pose2D:
    """Point (u along axis, v right of axis) and heading relative to the axis -> map frame."""
    c, s = math.cos(hopper.yaw), math.sin(hopper.yaw)
    # +v is to the RIGHT of +u; in a CCW map frame "right" is (sin, -cos)
    return Pose2D(hopper.x + u * c + v * s, hopper.y + u * s - v * c, hopper.yaw - yaw_local)


def map_to_hlf(hopper: Pose2D, p: Pose2D) -> tuple[float, float, float]:
    """Map pose -> (u, v, heading error rad, + = pointing right of the axis)."""
    dx, dy = p.x - hopper.x, p.y - hopper.y
    c, s = math.cos(hopper.yaw), math.sin(hopper.yaw)
    u = dx * c + dy * s
    v = dx * s - dy * c
    h = math.atan2(math.sin(hopper.yaw - p.yaw), math.cos(hopper.yaw - p.yaw))
    return u, v, h


def staging_pose(hopper: Pose2D, g: HopperGeometry) -> Pose2D:
    """Where global navigation should deliver the worker (on the axis, facing in)."""
    return hlf_to_map(hopper, -g.staging_m, 0.0)


def spotter_pose(hopper: Pose2D, g: HopperGeometry, back_m: float = 1.05, side_m: float = 0.0) -> Pose2D:
    """Observer stand point: `back_m` behind the entrance, on the axis by default (11-30 visibility calc: a side
    offset lets the worker hide leg 8 at staging; on the axis the legs stay clear while the worker is at u >= -0.45;
    only wall marker 0 is hidden, and the spotter can build the axis from the two legs). `side_m` to the side, facing a point midway between
    the staging point and the entrance (so legs and the worker are both in view). Candidate, not an optimum."""
    u, v = -back_m, side_m
    tu, tv = -g.staging_m / 2, 0.0
    look = math.atan2(tv - v, tu - u)          # local angle from +u, + = towards +v (right)
    return hlf_to_map(hopper, u, v, yaw_local=look)


# ----------------------------------------------------------------------------------------------- visibility
def spotter_visibility(g: HopperGeometry, back_m: float, side_m: float, look_u: float | None = None,
                       fov_deg: float = 32.0, worker_u: tuple[float, ...] = (-0.45, -0.30, -0.15, 0.0),
                       worker_w: float = 0.20, margin_deg: float = 1.5) -> dict:
    """Which hopper markers and worker positions an observer at (u=-back_m, v=side_m) sees (top view, no heights).

    Bearings are measured from the camera optical axis (+ = right). The worker (body width worker_w, on the axis at
    u in worker_u) occludes a marker if the marker bearing falls inside the worker's angular span AND the worker is
    closer than the marker.
    """
    cu, cv = -back_m, side_m
    tu = -g.staging_m / 2 if look_u is None else look_u
    ax = math.atan2(0.0 - cv, tu - cu)          # optical axis direction in HLF (angle from +u towards +v)

    def bearing(u, v):
        a = math.atan2(v - cv, u - cu) - ax
        return math.degrees(math.atan2(math.sin(a), math.cos(a)))

    def dist(u, v):
        return math.hypot(u - cu, v - cv)

    half = fov_deg / 2 - margin_deg
    pts = {g.leg_ids[0]: (0.0, -g.leg_gap_m / 2), g.leg_ids[1]: (0.0, g.leg_gap_m / 2),
           g.wall_id: (g.wall_to_entrance_m, g.wall_marker_offset_m)}
    res = {"camera": {"u": -back_m, "v": side_m, "look_u": tu, "fov_deg": fov_deg}, "markers": {}, "worker": {}}
    for k, (u, v) in pts.items():
        res["markers"][k] = {"bearing": round(bearing(u, v), 1), "in_fov": abs(bearing(u, v)) <= half,
                             "dist_m": round(dist(u, v), 2), "occluded_at_u": []}
    for wu in worker_u:
        b = bearing(wu, 0.0)
        d = dist(wu, 0.0)
        span = math.degrees(math.atan2(worker_w / 2, d))
        res["worker"][wu] = {"bearing": round(b, 1), "in_fov": abs(b) + span <= half + margin_deg,
                             "span_deg": round(2 * span, 1)}
        for k, (u, v) in pts.items():
            if abs(bearing(u, v) - b) < span and dist(u, v) > d:
                res["markers"][k]["occluded_at_u"].append(wu)
    legs_ok = all(res["markers"][k]["in_fov"] for k in g.leg_ids)
    res["both_legs_in_fov"] = legs_ok
    res["legs_clear_from_staging"] = legs_ok and not any(
        u0 <= -g.staging_m + 1e-9 for k in g.leg_ids for u0 in res["markers"][k]["occluded_at_u"])
    return res


# ----------------------------------------------------------------------------------------------- observations
@dataclass
class RelativeObservation:
    """Generic cooperative observation (hopper now, cargo later): target robot pose in a task-local frame.

    topic (when published): dogistics/robots/{target_robot}/assist  -- results only (~300 B), never frames.
    """
    task_frame: str               # "hopper" | "cargo"
    frame_id: str                 # e.g. "hopper-01"
    source_robot: str             # who observed (spotter / support)
    target_robot: str             # who is observed (worker)
    t_mono: float                 # observer-side monotonic time of the newest frame used [s]
    valid: bool
    lateral_m: float | None = None    # v in the task frame (+ right of the axis)
    axial_m: float | None = None      # u in the task frame (entrance = 0, negative = in front)
    heading_deg: float | None = None  # + = pointing right of the axis (None if not observable)
    confidence: float = 0.0           # 0..1
    n_frames: int = 0
    reason: str = ""
    extra: dict = field(default_factory=dict)

    def age(self, now_mono: float) -> float:
        return now_mono - self.t_mono

    def to_json(self) -> str:
        return json.dumps({"schema": "relative-observation.v1", **asdict(self)}, ensure_ascii=False)

    @classmethod
    def from_json(cls, s: str) -> "RelativeObservation":
        d = json.loads(s)
        d.pop("schema", None)
        return cls(**d)


def assist_topic(target_robot: str) -> str:
    return f"dogistics/robots/{target_robot}/assist"


# ----------------------------------------------------------------------------------------------- staging
@dataclass
class StagingError:
    axial_m: float      # + = robot is past A towards the hopper
    lateral_m: float    # + = robot is right of the axis
    heading_deg: float  # + = robot points right of the axis
    quality: str        # "both_legs" | "one_leg" | "none"

    @property
    def dist_m(self) -> float:
        return math.hypot(self.axial_m, self.lateral_m)


def staging_error_from_body(Mb, nb, staging_m: float, quality: str) -> StagingError:
    """hopper_run body frame (origin body centre, z forward, x right): Mb = entrance centre, nb = axis unit vector."""
    r = (nb[1], -nb[0])
    A = (Mb[0] - nb[0] * staging_m, Mb[1] - nb[1] * staging_m)       # body -> A
    rel = (-A[0], -A[1])                                               # A -> body
    axial = rel[0] * nb[0] + rel[1] * nb[1]
    lateral = rel[0] * r[0] + rel[1] * r[1]
    heading = -math.degrees(math.atan2(nb[0], nb[1]))                 # body forward vs axis
    return StagingError(axial, lateral, heading, quality)


@dataclass
class Decision:
    action: str          # accept | hop | back_off | remeasure | recovery
    reason: str
    params: dict = field(default_factory=dict)


@dataclass
class StagingPolicy:
    """Decides the next staging move. Staging tolerance != entry tolerance (EntryGate keeps +-2 cm)."""
    axial_tol: float = 0.10
    lateral_tol: float = 0.08
    near_m: float = 0.12          # inside this distance a bearing to A is meaningless -> never back off for bearing
    hop_angle_max: float = 30.0
    hop_max_m: float = 0.25
    max_steps: int = 6
    max_backoffs: int = 1
    max_remeasure: int = 2
    min_progress_m: float = 0.02
    stall_steps: int = 2
    steps: int = 0
    backoffs: int = 0
    remeasures: int = 0
    best: float = math.inf
    stalls: int = 0
    last_action: tuple | None = None
    same_action: int = 0
    accepted: bool = False

    def decide(self, e: StagingError) -> Decision:
        if self.accepted:                       # hysteresis: once accepted we never go back to approaching
            return Decision("accept", "already accepted")
        if e.quality == "none":
            self.remeasures += 1
            if self.remeasures > self.max_remeasure:
                return Decision("recovery", "observation_lost", {"remeasures": self.remeasures})
            return Decision("remeasure", "no hopper legs seen")
        self.remeasures = 0
        if abs(e.axial_m) <= self.axial_tol and abs(e.lateral_m) <= self.lateral_tol:
            self.accepted = True
            return Decision("accept", "within staging tolerance",
                            {"axial_cm": round(e.axial_m * 100, 1), "lateral_cm": round(e.lateral_m * 100, 1)})
        d = e.dist_m
        if d < self.best - self.min_progress_m:
            self.best, self.stalls = d, 0
        elif self.steps > 0:
            self.stalls += 1
            if self.stalls >= self.stall_steps:
                return Decision("recovery", "no_progress", {"best_cm": round(self.best * 100, 1),
                                                            "now_cm": round(d * 100, 1)})
        if self.steps >= self.max_steps:
            return Decision("recovery", "max_steps", {"steps": self.steps})
        # direction to A in the body frame: A is at -(rel) where rel is A->body in HLF; rotate by heading
        h = math.radians(e.heading_deg)
        du, dv = -e.axial_m, -e.lateral_m                                 # body -> A in HLF
        bx = dv * math.cos(h) - du * math.sin(h)                          # body x (right)
        bz = du * math.cos(h) + dv * math.sin(h)                          # body z (forward)
        bearing = math.degrees(math.atan2(bx, bz))
        side_deg = math.degrees(math.atan2(-e.lateral_m, -e.axial_m))     # where A is, relative to the axis (HLF)
        if d < self.near_m and abs(side_deg) <= self.hop_angle_max:
            pass                                # close and A is ahead along the axis: a short hop is fine
        elif abs(bearing) > self.hop_angle_max:
            if d < self.near_m:
                # close and sideways (e.g. 9 cm purely lateral): the bearing is meaningless, a big turn shoves the body
                # (run 17) and backing off made run 19 loop -> stop here and let the coordinator decide
                return Decision("recovery", "near_but_outside", {"axial_cm": round(e.axial_m * 100, 1),
                                                                 "lateral_cm": round(e.lateral_m * 100, 1)})
            if self.backoffs >= self.max_backoffs or e.quality != "both_legs":
                return Decision("recovery", "lateral_unreachable",
                                {"bearing": round(bearing, 1), "backoffs": self.backoffs, "quality": e.quality})
            self.backoffs += 1
            self.steps += 1
            return self._dedupe(Decision("back_off", "A is to the side", {"bearing": round(bearing, 1)}))
        self.steps += 1
        return self._dedupe(Decision("hop", "towards A", {"bearing": round(bearing, 1),
                                                          "go_m": round(min(d, self.hop_max_m), 3),
                                                          "then": round(-e.heading_deg - bearing, 1)}))

    def _dedupe(self, dec: Decision) -> Decision:
        key = (dec.action, round(dec.params.get("bearing", 0.0) / 5.0))
        self.same_action = self.same_action + 1 if key == self.last_action else 1
        self.last_action = key
        if self.same_action > 2:
            return Decision("recovery", "same_command_repeated", {"action": dec.action, **dec.params})
        return dec


# ----------------------------------------------------------------------------------------------- spotter readiness
@dataclass
class SpotterChecks:
    camera_fps: float | None = None
    newest_age_s: float | None = None
    axis_ok: bool = False
    worker_seen: bool = False
    relative_ok: bool = False
    obs_age_s: float | None = None
    worker_link_ok: bool = False
    spotter_link_ok: bool = False
    battery: str = "unknown"      # "ok" | "low" | "unknown" (firmware sends battery_mv null -> unknown)


@dataclass
class SpotterGate:
    min_fps: float = 0.5
    max_frame_age_s: float = 3.0
    max_obs_age_s: float = 4.0
    require_battery: bool = False   # cannot be checked yet (battery_mv null); enabling it blocks every run

    def ready(self, c: SpotterChecks) -> tuple[bool, list[str]]:
        bad = []
        if not c.camera_fps or c.camera_fps < self.min_fps:
            bad.append(f"camera_fps {c.camera_fps}")
        if c.newest_age_s is None or c.newest_age_s > self.max_frame_age_s:
            bad.append(f"frame_age {c.newest_age_s}")
        if not c.axis_ok:
            bad.append("hopper_axis")
        if not c.worker_seen:
            bad.append("worker_not_seen")
        if not c.relative_ok:
            bad.append("relative_pose")
        if c.obs_age_s is None or c.obs_age_s > self.max_obs_age_s:
            bad.append(f"obs_age {c.obs_age_s}")
        if not c.worker_link_ok:
            bad.append("worker_mqtt")
        if not c.spotter_link_ok:
            bad.append("spotter_mqtt")
        if c.battery == "low" or (self.require_battery and c.battery != "ok"):
            bad.append(f"battery {c.battery}")
        return (not bad), bad


# ----------------------------------------------------------------------------------------------- assist policy
@dataclass
class AssistPolicy:
    """Which observation steers the next short move, per zone.

    zone: "staging" (in front of A), "entry" (A -> crouch point), "inside" (crawling between the legs).
    mode: "cooperative" (spotter required for entry/inside) or "solo" (worker's own markers only, old behaviour).
    """
    mode: str = "cooperative"
    max_obs_age_s: float = 4.0
    min_conf: float = 0.5
    max_blind_steps: int = 1        # consecutive steps without any valid observation (only "inside", last cm)
    blind_from_m: float = 0.20
    blind: int = 0

    def choose(self, zone: str, spot: RelativeObservation | None, worker_ok: bool, now_mono: float,
               remain_m: float | None = None) -> Decision:
        spot_ok = (spot is not None and spot.valid and spot.confidence >= self.min_conf
                   and spot.age(now_mono) <= self.max_obs_age_s)
        if spot_ok:
            self.blind = 0
            return Decision("use_spotter", "fresh spotter observation", {"age_s": round(spot.age(now_mono), 2)})
        why = "no spotter" if spot is None else (spot.reason or ("stale" if spot.valid else "invalid"))
        if zone == "staging":
            # worker's own localization is primary here; cooperative mode waits for the spotter before entry
            return Decision("use_worker" if worker_ok else "remeasure", f"staging: {why}")
        if worker_ok:
            # worker sees hopper markers itself: safe to steer with them (both modes)
            self.blind = 0
            return Decision("use_worker", f"{zone}: worker markers ({why})")
        if (zone == "inside" and remain_m is not None and remain_m <= self.blind_from_m
                and self.blind < self.max_blind_steps):
            self.blind += 1
            return Decision("blind_step", f"inside, last {remain_m:.2f} m, nothing visible ({why})",
                            {"blind": self.blind})
        return Decision("stop", f"{zone}: no valid observation ({why})",
                        {"phase": "OBSERVATION_STALE" if spot is not None else "SPOTTER_UNAVAILABLE"})


# ----------------------------------------------------------------------------------------------- entry gate
@dataclass
class EntryGate:
    """Precise alignment before crouching. NOT relaxed with the staging tolerance."""
    lateral_tol: float = 0.02
    heading_tol_deg: float = 4.0
    abort_lateral: float = 0.08       # beyond this at the crouch point -> retreat (recovery), no correction attempts
    max_corrections: int = 3
    corrections: int = 0

    def decide(self, lateral_m: float | None, heading_deg: float | None) -> Decision:
        if lateral_m is None:
            return Decision("stop", "no lateral observation at the entry gate")
        if abs(lateral_m) > self.abort_lateral:
            return Decision("recovery", "entry_lateral_too_large", {"lateral_cm": round(lateral_m * 100, 1)})
        h_ok = heading_deg is None or abs(heading_deg) <= self.heading_tol_deg
        if abs(lateral_m) <= self.lateral_tol and h_ok:
            return Decision("enter", "aligned", {"lateral_cm": round(lateral_m * 100, 1), "heading": heading_deg})
        if self.corrections >= self.max_corrections:
            return Decision("recovery", "alignment_failed", {"lateral_cm": round(lateral_m * 100, 1),
                                                             "heading": heading_deg})
        self.corrections += 1
        return Decision("correct", "steer back to the axis", {"lateral_cm": round(lateral_m * 100, 1),
                                                              "heading": heading_deg, "n": self.corrections})

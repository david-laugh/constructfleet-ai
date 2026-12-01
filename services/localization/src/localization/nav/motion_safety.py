"""Pre-action safety check: every macro-action is checked BEFORE it becomes a motion command (simulator or MQTT).

Checked over the WHOLE motion (sweep from the current pose estimate to the nominal end pose, plus a distance margin
for over-travel), not only the current pose:
    own pose            translation only with a localized / degraded pose not older than pose_max_age_s
    map obstacles       the robot's known blocked cells (blueprint static + keep-out + shared OCCUPIED / CONFLICT)
    other robots        a REACHABLE region per robot: last reported pose (+ its announced sweep) grown by
                        loc_sigma_m + v_max * (age of that report + duration of MY action)
                        -> a robot whose reports stop is NOT dropped: its region keeps growing, so nearby motions are
                           refused (safety stop); a fresh report shrinks it again
    front sonar         forward needs a valid reading and room for the step (same rule as the firmware stop)
    task footprint      body length / width scaled per task (tool, cargo), extra margin
Speeds come from explore.config.RobotSpec (measured forward 0.091 m/s, backward 0.068 m/s, turn ~10-11 deg/s);
`speed_factor` covers unmeasured variation. These are NOT guarantees for the real robot.
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, fields, replace
from pathlib import Path

from .collision import SONAR_MAX_M, SONAR_OFFSET_M, SONAR_STOP_M, Footprint, ObstacleField, pose_hits, robots_touch
from .frames import wrap

DEFAULT_CONFIG = Path(__file__).resolve().parents[3] / "config" / "navigation" / "motion_safety.v1.json"


@dataclass
class MotionSafetyConfig:
    loc_sigma_m: float = 0.04           # pose uncertainty of a reported robot (marker / SLAM, 11-28..12-01 runs)
    speed_factor: float = 1.2           # on top of the measured speeds (unmeasured variation)
    pose_max_age_s: float = 2.0         # own pose older than this: no translation
    teammate_lost_s: float = 6.0        # report older than this: flagged "lost" (region still grows)
    latency_allowance_s: float = 0.5    # my own report reaches the others this late (they may still move meanwhile)
    overtravel: float = 0.15            # forward / backward may go this fraction further than nominal
    margin_m: float = 0.02              # extra body clearance
    require_sonar_forward: bool = True
    turn_drift_m_per_30deg: float = 0.0   # real robots: in-place turns translate the body (set by LivePolicy from
                                          # the 12-01 survey, ~0.3 m over 13 x 30 deg); the simulator has no drift

    @classmethod
    def load(cls, path=None) -> "MotionSafetyConfig":
        p = Path(path) if path else DEFAULT_CONFIG
        if not p.is_file():
            return cls()
        d = json.loads(p.read_text(encoding="utf-8"))
        names = {f.name for f in fields(cls)}
        bad = set(d) - names - {"schema", "note"}
        if bad:
            raise ValueError(f"{p}: unknown keys {sorted(bad)}")
        return cls(**{k: v for k, v in d.items() if k in names})


@dataclass
class TaskFootprint:
    """Per-task body: robot + tool / attachment / cargo. scale multiplies the robot body; extra_m adds clearance."""
    length_scale: float = 1.0
    width_scale: float = 1.0
    extra_margin_m: float = 0.0
    speed_scale: float = 1.0
    max_turn_deg: float | None = None   # e.g. 15 with a long load


def _spec_motion(spec, mcfg, speed_scale=1.0):
    """-> (distance_m, turn_rad, duration_s) nominal."""
    if spec.kind == "move":
        v = (mcfg.forward_speed_mps if spec.distance_m > 0 else mcfg.backward_speed_mps) * speed_scale
        return spec.distance_m, 0.0, abs(spec.distance_m) / max(v, 1e-6) + mcfg.settle_s
    if spec.kind == "turn":
        rate = mcfg.turn_rate_left_dps if spec.turn_deg > 0 else mcfg.turn_rate_right_dps
        return 0.0, math.radians(spec.turn_deg), abs(spec.turn_deg) / max(rate, 1e-6) + mcfg.settle_s
    return 0.0, 0.0, mcfg.stop_hold_s


def sweep_poses(pose, dist, turn, overtravel=0.0, step_m=0.02, step_rad=math.radians(5)):
    x, y, a = pose
    d = dist * (1.0 + overtravel)
    n = max(1, int(math.ceil(max(abs(d) / step_m, abs(turn) / step_rad))))
    return [(x + d * math.cos(a) * k / n, y + d * math.sin(a) * k / n, wrap(a + turn * k / n)) for k in range(n + 1)]


class PreActionSafety:
    def __init__(self, motion_cfg, cfg: MotionSafetyConfig | None = None, footprint: Footprint | None = None):
        self.m = motion_cfg
        self.cfg = cfg or MotionSafetyConfig.load()
        self.fp = footprint or Footprint()
        self.v_max = max(motion_cfg.forward_speed_mps, motion_cfg.backward_speed_mps) * self.cfg.speed_factor
        self.counts: dict[str, int] = {}

    def _fp(self, task: TaskFootprint | None):
        t = task or TaskFootprint()
        return replace(self.fp, length_m=self.fp.length_m * t.length_scale, width_m=self.fp.width_m * t.width_scale,
                       margin_m=self.fp.margin_m + self.cfg.margin_m + t.extra_margin_m)

    def teammate_regions(self, v, my_duration_s: float) -> list[dict]:
        out = []
        for oid, tm in (v.teammates or {}).items():
            p = tm.get("pose")
            if p is None:
                continue          # never reported a pose: cannot be placed (the world model shows it as unknown)
            age = float(tm.get("age_s") or 0.0)
            # the other robot checks MY announced motion before it moves (same rule on its side), so it can only have
            # moved for the age of its report + the delay of my report to it -- not for my whole action
            moving_time = 0.0 if tm.get("arrived") else age + self.cfg.latency_allowance_s
            grow = self.cfg.loc_sigma_m + self.v_max * moving_time
            pts = [tuple(p)] + [tuple(q) for q in (tm.get("sweep") or [])]
            out.append({"rid": oid, "pts": pts, "grow": grow, "age_s": age, "lost": age > self.cfg.teammate_lost_s})
        return out

    def check(self, v, action_index: int, task: TaskFootprint | None = None, known_field: ObstacleField | None = None):
        """-> (ok, reason). `v` is an AgentView (simulator) or the live equivalent."""
        spec = self.m.actions[action_index]
        if spec.kind == "stop":
            return True, None
        t = task or TaskFootprint()
        if spec.kind == "turn" and t.max_turn_deg is not None and abs(spec.turn_deg) > t.max_turn_deg + 1e-6:
            return self._no("task_turn_limit", f"turn {spec.turn_deg:+.0f} deg > task limit {t.max_turn_deg}")
        if v.pose is None or v.loc_status not in ("localized", "degraded"):
            return self._no("pose", f"own pose {v.loc_status}: no motion")
        if spec.kind == "move" and (v.pose_age_s or 0.0) > self.cfg.pose_max_age_s:
            return self._no("pose_age", f"own pose {v.pose_age_s:.1f} s old")
        dist, turn, dur = _spec_motion(spec, self.m, t.speed_scale)
        if spec.kind == "move" and dist > 0 and self.cfg.require_sonar_forward:
            if v.sonar_m is None:
                return self._no("sonar", "no valid ultrasonic reading for a forward step")
            if v.sonar_m < SONAR_MAX_M and v.sonar_m - SONAR_OFFSET_M < SONAR_STOP_M + dist * (1 + self.cfg.overtravel):
                return self._no("sonar", f"ultrasonic {v.sonar_m * 100:.0f} cm: no room for {dist * 100:.0f} cm")
        fp = self._fp(task)
        if turn:
            # a turn is not a pure rotation on the real robot: the body may slide by the measured drift
            fp = replace(fp, margin_m=fp.margin_m + self.cfg.turn_drift_m_per_30deg * abs(math.degrees(turn)) / 30.0)
        sw = sweep_poses(v.pose, dist, turn, self.cfg.overtravel)
        field = known_field or ObstacleField(v.blocked(), v.base.cfg.resolution_m, v.base.bp.width_m,
                                             v.base.bp.height_m)
        for p in sw[1:]:
            k = pose_hits(field, fp, p)
            if k:
                return self._no("map", f"sweep meets known {k}")
        for reg in self.teammate_regions(v, dur):
            for q in reg["pts"]:
                if robots_touch(fp, sw[0], q, extra_m=reg["grow"]):
                    # already inside the other robot's region: only motions that never get closer are allowed
                    # (backing away / turning away), so two close robots can still separate
                    d0 = self._gap(fp, sw[0], q)
                    if all(self._gap(fp, p, q) >= d0 - 1e-4 for p in sw[1:]):
                        continue
                    return self._no("teammate", f"{reg['rid']} inside reachable region (+{reg['grow']:.2f} m): "
                                                 "motion would get closer")
                for p in sw[1:]:
                    if robots_touch(fp, p, q, extra_m=reg["grow"]):
                        why = "lost (no report " if reg["lost"] else "reachable region (report "
                        return self._no("teammate_lost" if reg["lost"] else "teammate",
                                        f"{reg['rid']} {why}{reg['age_s']:.1f} s old, +{reg['grow']:.2f} m)")
        return True, None

    @staticmethod
    def _gap(fp, p, q) -> float:
        """smallest distance between the two robots' body discs (centre-to-centre minus radii)."""
        import numpy as np
        a, b = fp.centres(p), fp.centres(q)
        return float(np.min(np.linalg.norm(a[:, None, :] - b[None, :, :], axis=2))) - 2 * fp.radius

    def _no(self, kind, why):
        self.counts[kind] = self.counts.get(kind, 0) + 1
        return False, why

    def safe_mask(self, v, task: TaskFootprint | None = None):
        import numpy as np
        field = ObstacleField(v.blocked(), v.base.cfg.resolution_m, v.base.bp.width_m, v.base.bp.height_m)
        mask = np.zeros(len(self.m.actions), bool)
        why = {}
        for i in range(len(self.m.actions)):
            ok, r = self.check(v, i, task, field)
            mask[i] = ok
            if not ok:
                why[self.m.actions[i].name] = r
        return mask, why

    def describe(self) -> dict:
        return {**asdict(self.cfg), "v_max_mps": round(self.v_max, 3), "footprint": [self.fp.length_m, self.fp.width_m]}


__all__ = ["MotionSafetyConfig", "TaskFootprint", "PreActionSafety", "sweep_poses"]

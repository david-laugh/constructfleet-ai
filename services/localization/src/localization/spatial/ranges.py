"""Range observation contract + adapters + the gate that decides whether an occupancy grid may be built.

Contract `range-observation.v1` (local to localization; contracts/ in the repo root is shared and not changed):
    see contracts/range-observation.v1.schema.json next to this service.

Pose for an observation (`PoseSample`) carries its own scale status. An occupancy grid is built ONLY when every used
pair has: a valid reading, a pose with scale_status "metric", tracking pose, and |t_obs - t_pose| <= tolerance (or an
explicit pairing done upstream, e.g. the robot scan's still-frame matching). Otherwise nothing is generated and the
reason is reported.

Sources available today:
    * robot rotation scans (`data/outputs/scans/<id>/scan_result.json -> range_map`): real ultrasonic distances,
      bearing from the camera yaw tracker (loop-corrected when available), position = scan start (NOT estimated,
      sigma from the walking-turn radius). Metric: distances are metric and the pose has no length component.
    * stella_vslam runs: no ultrasonic data was recorded together with any SLAM run, and SLAM poses are unscaled.
      The pairing adapter exists (pair_with_slam) but is unverified on real data.
"""

from __future__ import annotations

import bisect
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from localization.common import read_json
from localization.spatial.frames import Extrinsics
from localization.spatial.occupancy import OccupancyGrid

SCHEMA = "range-observation.v1"


@dataclass
class RangeObservation:
    robot_id: str
    sensor_id: str
    t_s: float | None  # seconds on the pairing clock (PC monotonic / run time); None = paired upstream
    range_m: float | None
    valid: bool
    invalid_reason: str | None
    range_sigma_m: float
    beam_half_angle_deg: float
    min_range_m: float = 0.03
    max_range_m: float = 4.0
    source: str = "robot_ultrasonic"
    schema_version: str = SCHEMA

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass
class PoseSample:
    t_s: float | None
    x: float  # map frame M (metres only if scale_status == "metric")
    y: float
    heading_rad: float
    position_sigma_m: float | None
    heading_sigma_rad: float | None
    scale_status: str  # metric | estimated | unscaled
    tracking: bool
    source: str

    def to_dict(self) -> dict:
        return asdict(self)


# --------------------------------------------------------------------------------------------- adapters
def from_robot_scan(scan_dir: Path, robot_id: str = "mechdog-01") -> tuple[list, list, dict]:
    """Rotation scan -> (observations, poses, info). One pose per observation (already paired upstream)."""
    r = read_json(Path(scan_dir) / "scan_result.json")
    rm = r.get("range_map") or {}
    pts = rm.get("observations") or rm.get("points") or []
    if not pts:
        return [], [], {"reason": "scan has no range_map samples"}
    from localization.mapping.range_map import BEARING_SIGMA

    corrected = bool(rm.get("bearing_scale_corrected"))
    mode = rm.get("bearing_mode") or "camera_yaw"
    q = rm.get("quality") or {}
    # walking-turn radius sigma when the scan recorded it; otherwise the value measured on the enriched scan (0.15 m)
    pos_sig = q.get("robot_position_sigma_m") or 0.15
    if mode == "uniform_steps":
        bkey, src_key = "bearing_step_deg", ("uniform_steps_operator" if "operator" in str(rm.get("true_total_source"))
                                             else "uniform_steps_sonar_periodicity")
    else:
        bkey, src_key = "bearing_deg", ("camera_yaw_loop_corrected" if corrected else "camera_yaw_uncorrected")
    sig_fn = BEARING_SIGMA.get(src_key) or (lambda b: 2.0 + 0.05 * abs(b))
    obs, poses = [], []
    for p in pts:
        b = p.get(bkey)
        if p.get("bearing_sigma_deg") is None and b is not None:
            p = {**p, "bearing_sigma_deg": sig_fn(b)}
        valid = bool(p.get("usable", p.get("valid"))) and b is not None and p.get("distance_m") is not None
        obs.append(RangeObservation(
            robot_id=robot_id, sensor_id="ultrasonic_front", t_s=None, range_m=p.get("distance_m"), valid=valid,
            invalid_reason=p.get("invalid_reason") if not valid else None,
            range_sigma_m=float(p.get("distance_sigma_m") or 0.03),
            beam_half_angle_deg=float(p.get("beam_half_deg") or 12.5), source=rm.get("source") or "robot_ultrasonic"))
        poses.append(PoseSample(
            t_s=None, x=0.0, y=0.0, heading_rad=math.radians(b) if b is not None else float("nan"),
            position_sigma_m=pos_sig, heading_sigma_rad=math.radians(p["bearing_sigma_deg"]) if p.get("bearing_sigma_deg") else None,
            scale_status="metric", tracking=b is not None,
            source=f"rotscan bearing: {src_key}; position = scan start (not estimated)"))
    info = {"scan_id": r.get("scan_id"), "bearing_mode": mode, "bearing_source": src_key,
            "bearing_scale_corrected": corrected, "true_total_deg": rm.get("true_total_deg"),
            "true_total_source": rm.get("true_total_source"),
            "limitations": rm.get("limitations") or [], "frame": rm.get("frame"),
            "rebuilt_from_recording": rm.get("rebuilt_from_recording")}
    return obs, poses, info


def pair_with_slam(observations: list, slam_poses: list, tolerance_s: float = 0.1) -> list:
    """Nearest SLAM pose in time for each observation (both on the same clock). Returns (obs, pose|None, dt)."""
    ts = [p.t_s for p in slam_poses]
    out = []
    for o in observations:
        if o.t_s is None or not ts:
            out.append((o, None, None))
            continue
        i = bisect.bisect_left(ts, o.t_s)
        cand = [j for j in (i - 1, i) if 0 <= j < len(ts)]
        j = min(cand, key=lambda k: abs(ts[k] - o.t_s))
        dt = abs(ts[j] - o.t_s)
        out.append((o, slam_poses[j] if dt <= tolerance_s else None, dt))
    return out


# --------------------------------------------------------------------------------------------- gate + build
def check_pair(o: RangeObservation, p: PoseSample | None) -> str | None:
    """Reason why this pair must not update the grid, or None."""
    if p is None:
        return "no pose within the time tolerance"
    if not o.valid or o.range_m is None:
        return f"invalid reading ({o.invalid_reason or 'no value'})"
    if not (o.min_range_m <= o.range_m <= o.max_range_m):
        return "reading outside the sensor range"
    if not p.tracking or not all(math.isfinite(v) for v in (p.x, p.y, p.heading_rad)):
        return "pose not tracked"
    if p.scale_status != "metric":
        return f"pose scale is {p.scale_status}: metric ranges cannot be placed in an unscaled map"
    return None


def build_occupancy(pairs: list, ex: Extrinsics, resolution_m: float = 0.05, half_size_m: float = 2.0) -> dict:
    """pairs: [(RangeObservation, PoseSample|None)]. Returns {status, grid?, observations, rejected}."""
    grid = OccupancyGrid(resolution_m=resolution_m, half_size_m=half_size_m)
    used, rejected, drawn = 0, {}, []
    for o, p in pairs:
        why = check_pair(o, p)
        if why:
            rejected[why] = rejected.get(why, 0) + 1
            continue
        # sensor pose in M from the body pose and the (assumed) body->sensor extrinsics
        c, s = math.cos(p.heading_rad), math.sin(p.heading_rad)
        sx = p.x + c * ex.t_bu_m[0] - s * ex.t_bu_m[1]
        sy = p.y + s * ex.t_bu_m[0] + c * ex.t_bu_m[1]
        sh = p.heading_rad + math.radians(ex.u_yaw_deg)
        grid.integrate(sx, sy, sh, o.range_m, o.range_sigma_m, math.radians(o.beam_half_angle_deg),
                       pos_sigma_m=p.position_sigma_m or 0.0, heading_sigma_rad=p.heading_sigma_rad or 0.0,
                       max_range_m=o.max_range_m)
        used += 1
        drawn.append({"x": sx, "y": sy, "heading_rad": sh, "range_m": o.range_m,
                      "beam_half_deg": o.beam_half_angle_deg, "range_sigma_m": o.range_sigma_m})
    if used == 0:
        return {"status": "not_generated", "reason": "no observation passed the checks", "rejected": rejected,
                "observations": drawn}
    return {"status": "generated", "used_observations": used, "rejected": rejected, "grid": grid.to_dict(),
            "observations": drawn}


def scans_with_ranges(scans_dir: Path) -> list[dict]:
    out = []
    d = Path(scans_dir)
    if not d.is_dir():
        return out
    for s in sorted(d.iterdir(), reverse=True):
        f = s / "scan_result.json"
        if not f.is_file():
            continue
        try:
            rm = (read_json(f).get("range_map") or {})
        except Exception:
            continue
        n = len(rm.get("observations") or rm.get("points") or [])
        if n:
            out.append({"scan_id": s.name, "samples": n, "bearing_mode": rm.get("bearing_mode"),
                        "bearing_scale_corrected": bool(rm.get("bearing_scale_corrected")),
                        "recording": rm.get("rebuilt_from_recording")})
    return out


def finite(v) -> bool:
    return v is not None and np.isfinite(v)

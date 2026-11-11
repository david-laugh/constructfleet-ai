"""Range map from a commanded robot scan: robot ultrasonic distance + camera yaw.

The robot (rotscan.py >= 0.3.0) samples its forward ultrasonic sensor in the middle of every standstill
and logs ("dist_cm", [step, cm]) with its own ticks_ms. The PC knows when it started the run (`cmd_mono_ns`,
right after the REPL call returned, while the robot logged "countdown"), so robot time maps to PC time:

    pc_ns = cmd_mono_ns + (tick - countdown_tick) * 1e6        (error ~ REPL latency, < 0.5 s)

Each sample is paired with the camera yaw of the still frame closest in time (stepwise tracker, within
`max_dt_s`; the robot stands still for ~1.2 s, the sample is taken mid-standstill). If the loop-closure scale
is known, yaw is corrected (true = measured / scale).

Limitations (stated in the output):
- the sonar and camera are assumed to look in the same direction (mounting offset not calibrated)
- distances are measured from the sonar, which moves on a small circle while the robot walks the turn;
  the origin is the scan start position, robot translation is NOT estimated
- ultrasonic beam is wide (~15-30 deg): a reading is the nearest echo inside the cone, not a ray
- sensor range / semantics of `_SONER_DISTANCE` (cm) taken from the factory firmware, not calibrated

Each sample also carries an observation model (`enrich_range_map`): bearing source + sigma, distance sigma,
robot position (scan start, not estimated) + uncertainty, motion state, invalid reason. Samples observing the
same obstacle are fused (`obstacles`) instead of being added as new points.
"""

from __future__ import annotations

import bisect
import math

RANGE_SOURCE = "robot_ultrasonic (_SONER_DISTANCE, cm)"
MIN_VALID_CM = 3.0
MAX_VALID_CM = 400.0
NO_ECHO_CM = 6553.5  # 0xFFFF / 10: the firmware's "no echo" value

# Observation model (ASSUMED values, not calibrated on this robot - stated in the output):
BEAM_HALF_DEG = 12.5  # typical HC-SR04-class cone ~25 deg full width
DIST_SIGMA_BASE_M = 0.02
DIST_SIGMA_REL = 0.02
# bearing uncertainty of the source of the bearing (1 sigma)
BEARING_SIGMA = {
    "camera_yaw_loop_corrected": lambda yaw_deg: 1.0 + 0.02 * abs(yaw_deg),
    "uniform_steps_sonar_periodicity": None,  # from the period estimate, see _bearing_sigma
    "uniform_steps_operator": lambda yaw_deg: 2.0 + 0.05 * abs(yaw_deg),
    # assumed intrinsics + walking turn: real run measured 2.1x the true rotation -> magnitude unknown
    "camera_yaw_uncorrected": lambda yaw_deg: 5.0 + 0.5 * abs(yaw_deg),
}


def apply_true_rotation(rm: dict, true_total_deg: float, source: str = "operator visual estimate") -> dict:
    """Step-based bearings: the robot's gait repeats, so true rotation per step is ~constant, while the
    camera yaw of a walking (not in-place) turn is inflated by parallax of near objects (real run: camera
    707 deg vs < 360 deg seen). Sample after step k -> bearing = k * true_total / planned_steps."""
    n = rm.get("planned_steps") or max((p["step"] for p in rm["points"]), default=0)
    if not n:
        return rm
    for p in rm["points"]:
        b = p["step"] * true_total_deg / n
        p["bearing_step_deg"] = b
        p["bearing_step_wrapped_deg"] = ((b + 180.0) % 360.0) - 180.0
    rm.update(true_total_deg=true_total_deg, true_total_source=source, bearing_mode="uniform_steps",
              deg_per_step_true=true_total_deg / n)
    enrich_range_map(rm)
    return rm


# ============================================================ observation model + fusion
def _bearing_source(rm: dict) -> str:
    if rm.get("bearing_mode") == "uniform_steps":
        return ("uniform_steps_sonar_periodicity" if "periodicity" in str(rm.get("true_total_source", ""))
                else "uniform_steps_operator")
    return "camera_yaw_loop_corrected" if rm.get("bearing_scale_corrected") else "camera_yaw_uncorrected"


def _bearing_sigma(rm: dict, src: str, p: dict, b: float) -> float:
    if src == "uniform_steps_sonar_periodicity":
        per = rm.get("turn_period") or {}
        P = per.get("steps_per_turn") or 0
        # +-0.5 step in the period -> relative error 0.5 / P; plus the step-to-step gait variation (assumed 1 deg)
        return 1.0 + (abs(b) * 0.5 / P if P else 0.1 * abs(b))
    return BEARING_SIGMA[src](b)


def enrich_range_map(rm: dict, step_mm: float | None = None, scan_mode: str | None = None) -> dict:
    """Attach to every sample: bearing source + sigma, distance sigma, robot position (+ uncertainty), motion
    state and an invalid reason; then fuse samples that observe the same obstacle.

    Fusion rule (no blind accumulation): a valid sample with a TRUSTED bearing joins an existing obstacle only
    if its bearing is within the beam half-width of the obstacle AND the distance agrees within 3 sigma.
    Same direction but a different distance -> separate obstacles, both flagged `conflict` (e.g. chair legs
    vs the wall behind: the wide cone returns the nearest echo). Samples whose bearing magnitude is not
    trusted (camera yaw with assumed intrinsics and no loop correction) are kept as observations but are
    not fused into obstacles."""
    step_mm = step_mm if step_mm is not None else rm.get("step_mm")
    scan_mode = scan_mode or rm.get("scan_mode") or "commanded_stepwise"
    src = _bearing_source(rm)
    trusted = src != "camera_yaw_uncorrected"
    walking = scan_mode == "commanded_stepwise" and (step_mm or 0) > 0
    dps = rm.get("deg_per_step_true")
    if not dps and src == "camera_yaw_loop_corrected":
        steps_b = [(p["step"], p.get("bearing_deg")) for p in rm["points"] if p.get("bearing_deg") is not None]
        if steps_b:
            k, b = max(steps_b)
            dps = abs(b) / k if k else None  # loop-corrected camera yaw per step
    # walking turn: commanded forward step + turn traces a circle of radius step / dtheta (commanded geometry,
    # NOT measured). Position uncertainty = that circle's diameter; unknown if the true step angle is unknown.
    if walking and dps:
        radius = (step_mm / 1000.0) / math.radians(dps)
        pos_sigma = 2.0 * radius
    else:
        radius, pos_sigma = None, (None if walking else 0.0)
    obs = []
    for p in rm["points"]:
        b = p.get("bearing_step_deg", p.get("bearing_deg"))
        raw = p.get("raw_cm")
        reason = None
        if not p.get("valid"):
            reason = ("no_echo" if raw is not None and raw >= NO_ECHO_CM - 0.05
                      else "out_of_range" if raw is not None else "missing")
        elif b is None:
            reason = "no_bearing"
        d = p.get("distance_m")
        o = {
            "step": p["step"],
            "bearing_deg": b,
            "bearing_wrapped_deg": None if b is None else ((b + 180.0) % 360.0) - 180.0,
            "bearing_source": src,
            "bearing_sigma_deg": None if b is None else _bearing_sigma(rm, src, p, b),
            "beam_half_deg": BEAM_HALF_DEG,
            "distance_m": d,
            "distance_sigma_m": None if d is None else DIST_SIGMA_BASE_M + DIST_SIGMA_REL * d,
            "robot_position_m": [0.0, 0.0],  # scan start position: robot translation is NOT estimated
            "robot_position_sigma_m": pos_sigma,
            "motion_state": "walking_turn" if walking else "in_place_rotation_assumed",
            "usable": reason is None,
            "invalid_reason": reason,
            "fused": False,
            "obstacle_id": None,
        }
        p.update({k: o[k] for k in ("bearing_sigma_deg", "distance_sigma_m", "motion_state", "invalid_reason")})
        obs.append(o)
    obstacles: list[dict] = []
    duplicates = 0
    if trusted:
        for o in sorted((o for o in obs if o["usable"]), key=lambda o: o["step"]):
            best = None
            for ob in obstacles:
                # compare with the member closest in bearing (no running mean: a sloped wall must not chain)
                m = min(ob["_m"], key=lambda m: _bdiff(o["bearing_deg"], m["bearing_deg"]))
                db = _bdiff(o["bearing_deg"], m["bearing_deg"])
                # bearing gate from the bearing uncertainties: neighbouring steps of the same turn (well
                # known bearings, ~8 deg apart) stay separate; a revisit one turn later (larger sigma) merges
                gate = min(BEAM_HALF_DEG, max(3.0, 2.5 * math.hypot(o["bearing_sigma_deg"], m["bearing_sigma_deg"])))
                if db > gate:
                    continue
                sd = math.hypot(o["distance_sigma_m"], m["distance_sigma_m"])
                if abs(o["distance_m"] - m["distance_m"]) > 3.0 * sd:
                    ob["conflict"] = True  # same direction, different distance: keep both
                    o["conflict"] = True
                    continue
                if _span([x["bearing_deg"] for x in ob["_m"]] + [o["bearing_deg"]]) > BEAM_HALF_DEG:
                    continue
                if best is None or db < best[1]:
                    best = (ob, db)
            if best is not None:
                ob = best[0]
                ob["_m"].append(o)
                _update_obstacle(ob)
                o["fused"], o["obstacle_id"] = True, ob["id"]
                duplicates += 1
            else:
                ob = {"id": len(obstacles), "_m": [o], "beam_half_deg": BEAM_HALF_DEG,
                      "conflict": bool(o.get("conflict")),
                      "color_bgr": next((pt.get("color_bgr") for pt in rm["points"] if pt["step"] == o["step"]), None)}
                _update_obstacle(ob)
                obstacles.append(ob)
                o["fused"], o["obstacle_id"] = True, ob["id"]
        for ob in obstacles:
            ob.pop("_m", None)
    usable = [o for o in obs if o["usable"]]
    reasons: dict = {}
    for o in obs:
        if o["invalid_reason"]:
            reasons[o["invalid_reason"]] = reasons.get(o["invalid_reason"], 0) + 1
    rm["observations"] = obs
    rm["obstacles"] = obstacles
    rm["quality"] = {
        "samples": len(obs),
        "usable": len(usable),
        "invalid_reasons": reasons,
        "bearing_source": src,
        "bearing_trusted": trusted,
        "median_bearing_sigma_deg": _median([o["bearing_sigma_deg"] for o in usable]),
        "median_distance_sigma_m": _median([o["distance_sigma_m"] for o in usable]),
        "beam_half_deg": BEAM_HALF_DEG,
        "obstacles": len(obstacles),
        "fused_duplicates": duplicates,  # samples merged into an existing obstacle instead of a new point
        "conflicts": sum(bool(ob.get("conflict")) for ob in obstacles),
        "motion_state": "walking_turn" if walking else "in_place_rotation_assumed",
        "walking_circle_radius_m": radius,
        "robot_position_sigma_m": pos_sigma,
        "note": ("not fused: bearing magnitude unverified (assumed HFOV, no loop correction, no step-based total)"
                 if not trusted else "fused by bearing (beam half-width) + distance (3 sigma) compatibility"),
        "assumptions": [f"beam half-width {BEAM_HALF_DEG} deg (typical, not measured)",
                        f"distance sigma {DIST_SIGMA_BASE_M} m + {DIST_SIGMA_REL * 100:.0f}% (typical, not measured)",
                        "robot position = scan start; walking-turn radius from commanded step geometry, not measured"],
    }
    return rm


def _bdiff(a: float, b: float) -> float:
    return abs(((a - b + 180.0) % 360.0) - 180.0)


def _update_obstacle(ob: dict) -> None:
    """Inverse-variance distance; sigma never below the members' spread (no false confidence)."""
    ms = ob["_m"]
    w = [1.0 / m["distance_sigma_m"] ** 2 for m in ms]
    d = [m["distance_m"] for m in ms]
    ob["distance_m"] = sum(wi * di for wi, di in zip(w, d)) / sum(w)
    spread = (sum((di - ob["distance_m"]) ** 2 for di in d) / len(d)) ** 0.5
    ob["distance_sigma_m"] = max(math.sqrt(1.0 / sum(w)), spread)
    ang = [math.radians(m["bearing_deg"]) for m in ms]
    ob["bearing_deg"] = math.degrees(math.atan2(sum(map(math.sin, ang)), sum(map(math.cos, ang))))
    ob["bearing_span_deg"] = _span([m["bearing_deg"] for m in ms])
    ob["bearing_sigma_deg"] = math.sqrt(1.0 / sum(1.0 / m["bearing_sigma_deg"] ** 2 for m in ms))
    ob["observations"] = len(ms)
    ob["members"] = [m["step"] for m in ms]


def _span(bs: list[float]) -> float:
    ref = bs[0]
    rel = [((b - ref + 180.0) % 360.0) - 180.0 for b in bs]
    return max(rel) - min(rel)


def _median(xs: list) -> float | None:
    xs = sorted(x for x in xs if x is not None)
    if not xs:
        return None
    n = len(xs)
    return xs[n // 2] if n % 2 else 0.5 * (xs[n // 2 - 1] + xs[n // 2])


def estimate_turn_period(points: list[dict], min_pairs: int = 8, max_mean_diff_m: float = 0.10) -> dict | None:
    """Steps per true turn from the periodicity of the range profile (needs > 1 turn).

    The same direction seen one turn later gives the same sonar distance, so the period P minimises the mean
    |d(k) - d(k+P)|. Independent of camera yaw (works on textureless scenes). Real run (54 steps): P = 41-42
    (mean diff 5 cm) vs >= 9 cm for other shifts; matches the operator's "40 steps = a bit under 360 deg"."""
    d = {p["step"]: p["distance_m"] for p in points if p.get("valid") and p.get("distance_m") is not None}
    if len(d) < min_pairs + 2:
        return None
    n = max(d)
    errs = {}
    for P in range(max(6, n // 4), n - min_pairs + 1):
        pr = [(d[k], d[k + P]) for k in d if k + P in d]
        if len(pr) >= min_pairs:
            errs[P] = (sum(abs(a - b) for a, b in pr) / len(pr), len(pr))
    if not errs:
        return None
    P = min(errs, key=lambda k: errs[k][0])
    e, cnt = errs[P]
    if e > max_mean_diff_m:
        return None
    frac = 0.0  # parabolic refinement on the error curve
    if P - 1 in errs and P + 1 in errs:
        a, b, c = errs[P - 1][0], e, errs[P + 1][0]
        den = a - 2 * b + c
        if den > 1e-9:
            frac = max(-0.5, min(0.5, 0.5 * (a - c) / den))
    others = [v[0] for k, v in errs.items() if abs(k - P) > 3]
    return {"steps_per_turn": P + frac, "mean_abs_diff_m": e, "pairs": cnt,
            "contrast": (min(others) / e) if others and e > 0 else None,
            "method": "sonar range profile periodicity (min mean |d(k)-d(k+P)|)"}


def build_range_map(log: list, cmd_mono_ns: int, still_samples: list[tuple[int, float, tuple]],
                    scale: float | None = None, max_dt_s: float = 0.8, planned_steps: int | None = None,
                    step_mm: float | None = None) -> dict:
    """log: rotscan log [(ticks_ms, event, value)]; still_samples: [(recv_mono_ns, yaw_rad | None, (b, g, r))]
    (yaw None = still frame without a camera yaw; it still provides the colour)."""
    countdown_tick = next((e[0] for e in log if e[1] == "countdown"), None)
    samples = sorted(still_samples, key=lambda x: x[0])
    times = [s[0] for s in samples]
    points, unmatched = [], 0
    for e in log:
        if e[1] != "dist_cm" or countdown_tick is None:
            continue
        step, cm = e[2][0], float(e[2][1])
        pc_ns = cmd_mono_ns + int((e[0] - countdown_tick) * 1e6)
        k = bisect.bisect_left(times, pc_ns)
        best = None
        for j in (k - 1, k):
            if 0 <= j < len(samples) and (best is None or abs(times[j] - pc_ns) < abs(times[best] - pc_ns)):
                best = j
        near = best is not None and abs(times[best] - pc_ns) <= max_dt_s * 1e9
        yaw, color = (samples[best][1], samples[best][2]) if near else (None, None)
        if yaw is None:
            unmatched += 1  # no camera yaw for this sample (kept: step-based bearing still possible)
        yaw_deg = None if yaw is None else (math.degrees(yaw) / scale if scale else math.degrees(yaw))
        valid = MIN_VALID_CM <= cm < MAX_VALID_CM
        points.append({
            "step": step,
            "bearing_deg": yaw_deg,  # camera yaw, unwrapped (overshoot > 360 kept); None if not tracked
            "bearing_wrapped_deg": None if yaw_deg is None else ((yaw_deg + 180.0) % 360.0) - 180.0,
            "turn": None if yaw_deg is None else (int(math.floor(yaw_deg / 360.0)) if yaw_deg >= 0 else -1),
            "distance_m": cm / 100.0 if valid else None,
            "raw_cm": cm,
            "valid": valid,
            "dt_s": (times[best] - pc_ns) / 1e9 if near else None,
            "color_bgr": list(color) if color is not None else None,
        })
    valid = [p for p in points if p["valid"]]
    rm = {
        "planned_steps": planned_steps,
        "step_mm": step_mm,
        "scan_mode": "commanded_stepwise",
        "bearing_mode": "camera_yaw",
        "source": RANGE_SOURCE,
        "points": points,
        "n_samples": len(points),
        "n_matched": len(points) - unmatched,
        "n_valid": len(valid),
        "unmatched_samples": unmatched,
        "bearing_scale_corrected": bool(scale),
        "scale_measured_over_true": scale,
        "max_distance_m": max((p["distance_m"] for p in valid), default=None),
        "frame": "scan start position / direction (local experiment frame, not a shared map)",
        "limitations": [
            "sonar and camera assumed to face the same direction (offset not calibrated)",
            "origin = scan start position; robot translation while turning is not estimated",
            "ultrasonic cone (~15-30 deg): nearest echo in the cone, not a ray",
            "bearing magnitude uncorrected unless loop-closure scale is available",
        ],
    }
    per = estimate_turn_period(points)
    rm["turn_period"] = per
    if per and planned_steps:
        apply_true_rotation(rm, planned_steps * 360.0 / per["steps_per_turn"], source="sonar periodicity (auto)")
    else:
        enrich_range_map(rm)
    return rm

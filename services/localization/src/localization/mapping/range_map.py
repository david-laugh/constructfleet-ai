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
"""

from __future__ import annotations

import bisect
import math

RANGE_SOURCE = "robot_ultrasonic (_SONER_DISTANCE, cm)"
MIN_VALID_CM = 3.0
MAX_VALID_CM = 400.0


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
    return rm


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
                    scale: float | None = None, max_dt_s: float = 0.8, planned_steps: int | None = None) -> dict:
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
    return rm

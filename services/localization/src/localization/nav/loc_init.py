"""Localization readiness per robot: why a robot has no valid world pose and WHAT THE OPERATOR MUST DO (no motion).

Inputs are the robot's own AprilTag pipeline (apriltag/live.LivePipeline): the latest detection / PnP solve and the
TagLocalizer fused pose + SLAM<->map registration. Nothing here relaxes a gate or invents a pose; it only explains
the gate's decision in field terms.

Evidence behind the thresholds (12-01, see docs/reports/member-04/2026-12-01-real-localization-recovery.md):
    * 8.4 cm wall tags, 320x240 camera, HFOV ~32 deg: a single frontal tag constrains (lateral, yaw) weakly. The real
      estimator on rendered images (real layout + real mechdog-01 lens) gives std 4.9 / 7.0 / 9.7 / 13.1 cm at a
      camera-tag range of 0.6 / 0.7 / 0.8 / 0.9 m; real frames were ~2x worse (0.875 m -> 20-27 cm, all rejected by
      the 20 cm estimator limit). Below ~0.55 m the tag (centre 13 cm high) leaves the vertical field of view.
    * oblique single-tag views at >= 0.8 m produced mirror solutions 50-60 cm off with a claimed std of 15-17 cm
      (simulation) -> a single tag seen > 15 deg off its normal from far away is reported as risky.
    * 'rotation_only' registration (no SLAM scale): the pose exists only while the robot stands where the last fix
      was taken. Motion away from a marker needs the metric registration (fixes at >= 3 instants spread >= 0.30 m in
      ONE SLAM frame, leave-one-out scale spread <= 5 %).
"""

from __future__ import annotations

import math
import time

GOOD_RANGE_M = (0.68, 0.75)        # camera -> tag range where a single-tag fix passes the 0.15 m motion gate
                                   # (real 12-01: at ~0.66 m the tag's top edge was already cut by the image top
                                   # on mechdog-01 -> not decoded; the simulated 0.58 m lower bound was optimistic)
MAX_VIEW_DEG = 15.0
DETECTION_FRESH_S = 3.0


def readiness(pipe, gate_sample=None, now: float | None = None) -> dict:
    """{"stage", "ready_for_motion", "metric_registration", "fix", "guidance": [...]} for one robot."""
    now = time.time() if now is None else now
    if pipe is None:
        return {"stage": "no_pipeline", "ready_for_motion": False, "metric_registration": False, "fix": None,
                "guidance": ["no AprilTag pipeline for this robot"]}
    fp = pipe.loc.pose()
    al = fp.alignment or {}
    metric = al.get("mode") in ("se2", "sim2") and al.get("scale_status") not in (None, "unknown", "unscaled")
    det = pipe.last_detection or {}
    sol = pipe.last_solve or {}
    det_t = det.get("stamp")
    fresh = det_t is not None and now - float(det_t) <= DETECTION_FRESH_S
    cands = [c for c in (sol.get("candidates") or []) if c]
    best = min(cands, key=lambda c: c.get("pos_std_m") or 9.0) if cands else None
    fix = None if best is None else {k: best.get(k) for k in ("marker_id", "range_m", "view_angle_deg", "side_px",
                                                              "pos_std_m", "reason", "ambiguity")}
    gate_ok = gate_sample is not None and getattr(gate_sample, "valid", False)
    g: list[str] = []
    if not fresh:
        stage = "no_marker"
        g.append("no registered wall marker in view: place the robot so its camera faces one of the wall markers "
                 f"0-5 squarely (within {MAX_VIEW_DEG:.0f} deg) at {GOOD_RANGE_M[0]:.2f}-{GOOD_RANGE_M[1]:.2f} m "
                 "camera-to-marker distance (robot centre ~0.12 m further back)")
    elif fp.base is None or not fp.motion_allowed:
        stage = "fix_rejected"
        if best is not None:
            r, v = best.get("range_m") or 0.0, best.get("view_angle_deg") or 0.0
            if r > GOOD_RANGE_M[1]:
                g.append(f"marker {best.get('marker_id')} is {r:.2f} m away: a single-marker fix there has std "
                         f"{(best.get('pos_std_m') or 0) * 100:.0f} cm (limit 15 cm for motion). Move the robot "
                         f"closer, to {GOOD_RANGE_M[0]:.2f}-{GOOD_RANGE_M[1]:.2f} m")
            elif r < GOOD_RANGE_M[0]:
                g.append(f"marker {best.get('marker_id')} is only {r:.2f} m away: the tag is at the edge of the "
                         "vertical field of view. Move the robot back a little")
            if v > MAX_VIEW_DEG:
                g.append(f"viewing angle {v:.0f} deg: face the marker squarely (single oblique tags can flip to a "
                         "mirror solution)")
            if best.get("reason"):
                g.append(f"estimator: {best.get('reason')}")
        if fp.reason:
            g.append(f"fusion: {fp.reason}")
    elif not metric:
        stage = "fix_only"
        g.append("valid pose from the marker fix, but the SLAM<->map registration has no scale "
                 f"({al.get('mode')}, spread {al.get('spread_m') or 0:.2f} m): the pose is lost as soon as the robot "
                 "moves out of this marker's fix band. For the scale: CARRY the robot (no motor command, keep the "
                 "camera pointed at the walls) to 2 more marker spots, each >= 0.3 m from the others, and let it "
                 "stand ~3 s at each")
    else:
        stage = "metric"
    ready = gate_ok and fp.motion_allowed
    if ready and stage == "fix_only":
        g.append("motion allowed ONLY toward / within this marker's fix band (each step must end with the marker in "
                 "view; otherwise the run stops)")
    return {"stage": stage, "ready_for_motion": bool(ready), "metric_registration": bool(metric),
            "fused_status": fp.status, "pos_std_m": fp.pos_std_m, "registration": {
                "mode": al.get("mode"), "scale_status": al.get("scale_status"), "spread_m": al.get("spread_m"),
                "n": al.get("n"), "rms_m": al.get("rms_m"), "reason": al.get("reason")},
            "fix": fix, "detection_age_s": None if det_t is None else round(now - float(det_t), 1), "guidance": g}


__all__ = ["readiness", "GOOD_RANGE_M", "MAX_VIEW_DEG"]

"""Offline before/after evaluation on the SAME recording (`python -m localization evaluate <recording>`).

Runs a recording through the orientation pipeline twice:
- profile "legacy":   original behaviour (keyframe every low-inlier frame, no re-observation, loop closure
                      reported only, panorama blends every overlap, no feature de-duplication)
- profile "improved": rest keyframe guard, keyframe re-observation, loop-closure correction (+ panorama
                      re-render), cross-turn duplicate check, feature de-duplication, translation gating
and reports, per profile:
- stationary yaw drift (image still -> true yaw constant)
- rotation: raw / corrected total yaw, per-step yaw (robot scans), comparison with a reference total if given
  (operator / sonar periodicity / visual revisit) and with the synthetic ground truth when present
- keyframes, re-observations, loop detection / correction
- panorama alignment error (same-turn / cross-turn), duplicates not blended
- motion classes (stationary / rotating_in_place / translation_suspected / moving_unestimated)

The reference total is an EXTERNAL value (not measured by this pipeline) and is labelled with its source.
"""

from __future__ import annotations

import json
import math
import statistics
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from localization.calibration.model import CameraModel
from localization.mapping.panorama import CylindricalPanorama, loop_scaled_camera
from localization.orientation.diagnostics import MotionStats, StationaryDriftMonitor, classify_motion
from localization.orientation.features import FeatureExtractor
from localization.orientation.rotation import RotationEstimator, RotationParams
from localization.orientation.stepwise import StepwiseParams, StepwiseRotationEstimator

PROFILES = ("legacy", "improved")


def _wall(iso: str) -> float:
    return datetime.fromisoformat(iso.replace("Z", "+00:00")).timestamp()


def _rotation_start(rec_name: str, scans_dir: Path | None) -> float | None:
    """Robot scans: the yaw reference is the last still view before ROTATING (same rule as LIVE)."""
    if scans_dir is None or not scans_dir.is_dir():
        return None
    for d in sorted(scans_dir.iterdir()):
        f = d / "scan_result.json"
        if not f.is_file():
            continue
        try:
            r = json.loads(f.read_text(encoding="utf-8"))
        except Exception:
            continue
        if r.get("recording") == rec_name:
            t = next((e["t"] for e in r.get("events", []) if e.get("to") == "ROTATING"), None)
            return _wall(t) if t else None
    return None


def load_recording(rec_dir: Path) -> tuple[dict, list[dict]]:
    meta = json.loads((rec_dir / "meta.json").read_text(encoding="utf-8"))
    rows = [json.loads(x) for x in (rec_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines() if x.strip()]
    return meta, rows


def evaluate_recording(rec_dir: Path, profile: str = "improved", estimator: str = "auto",
                       camera: CameraModel | None = None, scans_dir: Path | None = None,
                       reference_total_deg: float | None = None, reference_source: str | None = None,
                       nfeatures: int = 1000, max_frames: int | None = None,
                       panorama_out: Path | None = None) -> dict:
    if profile not in PROFILES:
        raise ValueError(f"profile must be one of {PROFILES}")
    rec_dir = Path(rec_dir)
    meta, rows = load_recording(rec_dir)
    if max_frames:
        rows = rows[:max_frames]
    w, h = meta.get("frame_width", 320), meta.get("frame_height", 240)
    if camera is None:
        cm = meta.get("camera_model")
        camera = CameraModel.from_dict(cm) if (cm and meta.get("source_kind") == "synthetic") else \
            CameraModel.assumed(w, h, 60.0)
    camera = camera.scaled_to(w, h)
    kind = estimator if estimator != "auto" else ("stepwise" if "rotscan" in rec_dir.name else "generic")
    legacy = profile == "legacy"
    ex = FeatureExtractor(nfeatures=nfeatures)
    if kind == "stepwise":
        est = StepwiseRotationEstimator(camera, extractor=ex, params=StepwiseParams.legacy() if legacy else None)
    else:
        est = RotationEstimator(camera, extractor=ex, params=RotationParams.legacy() if legacy else RotationParams())
    pano = CylindricalPanorama(camera, check_duplicates=not legacy, keep_entries=not legacy,
                               dedupe_features=not legacy)
    drift, motion = StationaryDriftMonitor(), MotionStats()
    t_rot = _rotation_start(rec_dir.name, scans_dir) if kind == "stepwise" else None

    per_frame, gt_pairs = [], []
    pano_last, rerendered, skipped_translation = None, False, 0
    gt0 = None
    t0 = time.perf_counter()
    for r in rows:
        img = cv2.imdecode(np.fromfile(str(rec_dir / r["file"]), np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            continue
        still, _ = drift.is_still(img)
        res = est.process(img, r["seq"], r.get("gt_yaw_rad"))
        if t_rot is not None and r["recv_wall_s"] < t_rot:
            if res.motion == "still":  # re-anchor 0 deg on the latest still view before the robot turns
                est.reset()
                pano.reset()
                res = est.process(img, r["seq"], r.get("gt_yaw_rad"))
            continue
        drift.update(still, r["recv_wall_s"], res.yaw_rad, res.rel_yaw_rad)
        mc = classify_motion(still, res)
        motion.add(mc)
        y = res.yaw_rad
        if y is not None and res.tracking_status not in ("lost", "degraded"):
            if pano_last is None or res.keyframe_created or abs(y - pano_last) >= math.radians(3.0):
                if mc == "translation_suspected" and not legacy:
                    skipped_translation += 1
                else:
                    feats, bear = est.last_feats, est.last_bearings
                    strong = bear[np.argsort(-feats.responses)[:40]] if len(feats) else None
                    pano.add(img, y, bearings=strong, kf_id=res.keyframe_id, rel_rad=res.ref_rel_rad, seq=r["seq"])
                    pano_last = y
        if not legacy and est.loop_correction and not rerendered and kind == "generic":
            pano.rerender(lambda e: est.yaw_for_ref(e["kf_id"], e["rel"]) if e.get("kf_id") is not None else None,
                          "loop_closure_correction")
            rerendered = True
        if r.get("gt_yaw_rad") is not None and y is not None:
            if gt0 is None and res.keyframe_created and res.keyframe_id == 0:
                gt0 = r["gt_yaw_rad"]
            if gt0 is not None:
                gt_pairs.append((res.yaw_raw_rad if res.yaw_raw_rad is not None else y, y, r["gt_yaw_rad"] - gt0))
        per_frame.append({"seq": r["seq"], "t": r["recv_wall_s"], "status": res.tracking_status,
                          "yaw": y, "raw": res.yaw_raw_rad if res.yaw_raw_rad is not None else y,
                          "still": still, "motion": mc})
    elapsed = time.perf_counter() - t0
    pano_before = pano.alignment_summary()
    if not legacy and est.loop_correction:
        scale = est.loop_correction.get("scale_measured_over_true")
        if kind == "stepwise" and scale and not camera.is_metric:
            pano = pano.with_camera(loop_scaled_camera(camera, scale))
        pano.rerender(lambda e: est.yaw_for_ref(e["kf_id"], e["rel"]) if e.get("kf_id") is not None else None,
                      "loop_closure_correction (final)")
    pano_after = pano.alignment_summary()
    if panorama_out is not None:
        Path(panorama_out).parent.mkdir(parents=True, exist_ok=True)
        Path(panorama_out).write_bytes(cv2.imencode(".jpg", pano.render(draw_features=False))[1].tobytes())

    tracked = [f for f in per_frame if f["yaw"] is not None and f["status"] != "lost"]
    last = tracked[-1] if tracked else None
    deg = (lambda v: None if v is None else math.degrees(v))
    out = {
        "recording": rec_dir.name,
        "source_kind": meta.get("source_kind"),
        "profile": profile,
        "estimator": kind,
        "intrinsics": {"source": camera.source, "hfov_deg": math.degrees(camera.hfov_rad)},
        "frames_evaluated": len(per_frame),
        "rotation_start_reference": "last still view before ROTATING" if t_rot else "first frame",
        "tracked_fraction": len(tracked) / len(per_frame) if per_frame else None,
        "processing_ms_per_frame": elapsed / max(1, len(rows)) * 1e3,
        "stationary": drift.summary(),
        "final_yaw_raw_deg": deg(last["raw"]) if last else None,
        "final_yaw_corrected_deg": deg(last["yaw"]) if last else None,
        "max_abs_yaw_raw_deg": max((abs(math.degrees(f["raw"])) for f in tracked if f["raw"] is not None), default=None),
        "keyframes": est.stats(),
        "loop_closure": est.loop_closure,
        "panorama": {"frames": pano.frames_added, "coverage_percent": pano.coverage_percent,
                     "features_drawn": len(pano.features),
                     "alignment_before_correction": pano_before, "alignment_final": pano_after,
                     "skipped_translation_suspected": skipped_translation},
        "motion": motion.summary(),
    }
    if kind == "stepwise":
        out["steps"] = est.step_summary()
    if reference_total_deg:
        raw_tot = out["max_abs_yaw_raw_deg"]
        cor_tot = abs(out["final_yaw_corrected_deg"]) if out["final_yaw_corrected_deg"] is not None else None
        out["reference"] = {
            "total_deg": reference_total_deg,
            "source": reference_source or "external",
            "raw_over_reference": raw_tot / reference_total_deg if raw_tot else None,
            "raw_error_deg": raw_tot - reference_total_deg if raw_tot else None,
            "corrected_error_deg": (cor_tot - reference_total_deg) if cor_tot is not None else None,
        }
    if gt_pairs:
        er = np.degrees([raw - g for raw, _, g in gt_pairs])
        ec = np.degrees([c - g for _, c, g in gt_pairs])
        out["synthetic_ground_truth"] = {
            "note": "simulation data - not a MechDog measurement",
            "raw_rms_deg": float(np.sqrt(np.mean(er ** 2))), "raw_final_deg": float(er[-1]),
            "corrected_rms_deg": float(np.sqrt(np.mean(ec ** 2))), "corrected_final_deg": float(ec[-1]),
        }
    return out


def evaluate_range_map(scan_result: dict) -> dict:
    """Ultrasonic map before/after on a SAVED scan: legacy = every valid sample with a bearing is drawn (the
    dashboard kept the last turn per 2 deg bin); improved = observation model + fusion."""
    import copy

    from localization.mapping.range_map import BEAM_HALF_DEG, enrich_range_map

    rm = copy.deepcopy(scan_result.get("range_map") or {})
    if not rm.get("points"):
        return {}
    cmds = scan_result.get("commanded_rotations") or []
    step_mm = (cmds[0].get("params") or {}).get("step_mm") if cmds else None

    def B(p):
        return p.get("bearing_step_deg", p.get("bearing_deg"))

    drawn = [p for p in rm["points"] if p.get("valid") and B(p) is not None]
    bins = {}
    for p in drawn:
        bins[round(((B(p) % 360) + 360) % 360 / 2) * 2] = p
    # self-consistency: pairs of samples within the beam half-width, one turn (or more) apart
    pairs = agree = 0
    for i, a in enumerate(drawn):
        for b in drawn[i + 1:]:
            if abs(B(b) - B(a)) < 180.0:
                continue  # neighbours of the same turn
            db = abs(((B(a) - B(b) + 180.0) % 360.0) - 180.0)
            if db <= BEAM_HALF_DEG:
                pairs += 1
                sd = math.hypot(0.02 + 0.02 * a["distance_m"], 0.02 + 0.02 * b["distance_m"])
                agree += abs(a["distance_m"] - b["distance_m"]) <= 3 * sd
    enrich_range_map(rm, step_mm=step_mm, scan_mode=scan_result.get("mode"))
    q = rm["quality"]
    return {
        "bearing_mode": rm.get("bearing_mode"), "bearing_source": q["bearing_source"],
        "true_total_deg": rm.get("true_total_deg"), "true_total_source": rm.get("true_total_source"),
        "samples": q["samples"], "usable": q["usable"], "invalid_reasons": q["invalid_reasons"],
        "legacy_points_drawn": len(drawn), "legacy_bins_after_overwrite": len(bins),
        "legacy_overwritten_samples": len(drawn) - len(bins),
        "improved_obstacles": q["obstacles"], "improved_fused_duplicates": q["fused_duplicates"],
        "improved_conflicts": q["conflicts"],
        "cross_turn_pairs": pairs, "cross_turn_pairs_distance_consistent": agree,
        "median_bearing_sigma_deg": q["median_bearing_sigma_deg"],
        "median_distance_sigma_m": q["median_distance_sigma_m"],
        "robot_position_sigma_m": q["robot_position_sigma_m"],
    }


def compare(rec_dir: Path, **kw) -> dict:
    return {p: evaluate_recording(rec_dir, profile=p, **kw) for p in PROFILES}


def _g(d: dict, path: str):
    for k in path.split("."):
        if not isinstance(d, dict):
            return None
        d = d.get(k)
    return d


ROWS = [
    ("tracked fraction", "tracked_fraction", "{:.2f}"),
    ("stationary |drift| [deg/min]", "stationary.abs_drift_deg_per_min", "{:.3f}"),
    ("stationary signed drift [deg/min]", "stationary.signed_drift_deg_per_min", "{:+.3f}"),
    ("stationary median std [deg]", "stationary.median_std_deg", "{:.3f}"),
    ("stationary max range [deg]", "stationary.max_range_deg", "{:.3f}"),
    ("still time [s]", "stationary.still_time_s", "{:.0f}"),
    ("final yaw raw [deg]", "final_yaw_raw_deg", "{:.1f}"),
    ("final yaw corrected [deg]", "final_yaw_corrected_deg", "{:.1f}"),
    ("reference total [deg]", "reference.total_deg", "{:.1f}"),
    ("raw / reference", "reference.raw_over_reference", "{:.2f}"),
    ("corrected error vs reference [deg]", "reference.corrected_error_deg", "{:+.1f}"),
    ("synthetic GT rms raw [deg]", "synthetic_ground_truth.raw_rms_deg", "{:.3f}"),
    ("synthetic GT rms corrected [deg]", "synthetic_ground_truth.corrected_rms_deg", "{:.3f}"),
    ("synthetic GT final corrected [deg]", "synthetic_ground_truth.corrected_final_deg", "{:+.3f}"),
    ("keyframes created", "keyframes.keyframes_created", "{}"),
    ("re-observations", "keyframes.reobservations", "{}"),
    ("re-observed keyframes", "keyframes.reobserved_keyframes", "{}"),
    ("re-obs rejected (yaw disagree)", "keyframes.reobserve_rejected_yaw_disagree", "{}"),
    ("loop closure detected", "keyframes.loop_closure_detected", "{}"),
    ("loop closure error [deg]", "loop_closure.closure_error_deg", "{:+.2f}"),
    ("loop correction applied", "keyframes.loop_correction.applied", "{}"),
    ("pano same-turn align median [deg]", "panorama.alignment_final.same_turn.median_abs_error_deg", "{:.2f}"),
    ("pano same-turn align p90 [deg]", "panorama.alignment_final.same_turn.p90_abs_error_deg", "{:.2f}"),
    ("pano cross-turn insertions", "panorama.alignment_final.cross_turn.insertions", "{}"),
    ("pano cross-turn consistent", "panorama.alignment_final.cross_turn.consistent", "{}"),
    ("pano cross-turn conflicting", "panorama.alignment_final.cross_turn.conflicting", "{}"),
    ("pano cross-turn unverified", "panorama.alignment_final.cross_turn.unverified", "{}"),
    ("pano duplicates not blended", "panorama.alignment_final.cross_turn.not_blended", "{}"),
    ("pano cross-turn align median [deg]", "panorama.alignment_final.cross_turn.median_abs_error_deg", "{:.2f}"),
    ("yaw scale check (cross-turn)", "panorama.alignment_final.yaw_scale_check.verdict", "{}"),
    ("pano features drawn", "panorama.features_drawn", "{}"),
    ("median deg/step (robot)", "steps.median_deg_per_step", "{:.2f}"),
    ("motion: stationary", "motion.counts.stationary", "{}"),
    ("motion: rotating_in_place", "motion.counts.rotating_in_place", "{}"),
    ("motion: translation_suspected", "motion.counts.translation_suspected", "{}"),
    ("motion: moving_unestimated", "motion.counts.moving_unestimated", "{}"),
    ("processing [ms/frame]", "processing_ms_per_frame", "{:.1f}"),
]


def format_table(results: dict) -> str:
    names = list(results)
    lines = ["| metric | " + " | ".join(names) + " |", "|---|" + "---|" * len(names)]
    for label, path, f in ROWS:
        vals = []
        for n in names:
            v = _g(results[n], path)
            vals.append("N/A" if v is None else (f.format(v) if not isinstance(v, bool) else str(v)))
        if all(v == "N/A" for v in vals):
            continue
        lines.append(f"| {label} | " + " | ".join(vals) + " |")
    return "\n".join(lines)


def median_or_none(xs):
    return statistics.median(xs) if xs else None

"""MechDog SLAM experiment: recording types A/B/C, camera-model variants, batch runs and a comparison table.

Recording types (stored as `experiment.json` inside the recording directory, written by the operator/CLI):
    A  static or in-place rotation (robot standing / turning on the spot)
    B  robot body held steady and moved BY HAND with translation (no robot command)
    C  real MechDog walking (operator-driven with the existing remote; this software sends no command)

Nothing here commands the robot or changes camera settings.

Metrics per run (all read from the engine's own outputs, see session.py):
    init_frame, tracked_fraction, lost_events, map_resets, relocalizations, final keyframes / map points,
    verdict (OK / SUSPECT / PARTIAL / FAILED from session._outcome), baseline_ratio,
    input_fps (recording timestamps), engine_fps (1000 / median engine ms), wall_fps (frames / wall time),
    trajectory structure: principal extents of the keyframe centres (is the reconstructed motion a translation?)
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from localization.common import read_json, utc_iso, wall_time, write_json

EXPERIMENT_FILE = "experiment.json"
TYPES = {
    "A": "static or in-place rotation",
    "B": "body supported, moved by hand with translation",
    "C": "MechDog walking (operator-driven)",
}


def write_label(rec_dir: Path, exp_type: str, note: str = "", motion: str = "", labelled_by: str = "operator") -> dict:
    exp_type = exp_type.upper()
    if exp_type not in TYPES:
        raise ValueError(f"type must be one of {sorted(TYPES)}")
    d = {"type": exp_type, "description": TYPES[exp_type], "note": note, "expected_motion": motion,
         "labelled_by": labelled_by, "labelled_utc": utc_iso(wall_time())}
    write_json(Path(rec_dir) / EXPERIMENT_FILE, d)
    return d


def read_label(rec_dir: Path) -> dict | None:
    f = Path(rec_dir) / EXPERIMENT_FILE
    return read_json(f) if f.is_file() else None


@dataclass
class Variant:
    """One SLAM configuration to compare."""
    name: str
    hfov_deg: float | None = None  # assumed camera (mutually exclusive with calibration_file)
    calibration_file: str | None = None
    overrides: dict = field(default_factory=dict)
    map_opts: dict = field(default_factory=dict)  # map_in / map_out / mapping (see RunOptions)

    @property
    def camera(self) -> str:
        return f"assumed HFOV {self.hfov_deg:g}" if self.hfov_deg else (
            f"calibrated ({Path(self.calibration_file).name})" if self.calibration_file else "settings default")


def trajectory_structure(map_snapshot: dict | None) -> dict | None:
    """Principal extents (PCA) of the final keyframe centres, in map units (scale-free ratios are what matter).
    translation along one axis -> e1 >> e2; in-place rotation -> all extents tiny relative to point depth."""
    if not map_snapshot or len(map_snapshot.get("keyframes") or []) < 3:
        return None
    C = np.array([[k["pose_wc"][3], k["pose_wc"][7], k["pose_wc"][11]] for k in map_snapshot["keyframes"]])
    Cc = C - C.mean(axis=0)
    sv = np.linalg.svd(Cc, compute_uv=False)
    ext = sv / np.sqrt(len(C))
    path = float(np.linalg.norm(np.diff(C[np.argsort([k["ts"] for k in map_snapshot["keyframes"]])], axis=0), axis=1).sum())
    X = np.array(map_snapshot["landmarks"]["xyz"], float).reshape(-1, 3) if map_snapshot["landmarks"]["count"] else None
    depth = float(np.median(np.linalg.norm(X - C.mean(axis=0), axis=1))) if X is not None and len(X) else None
    return {"extent_std": [float(e) for e in ext], "linearity": float(ext[0] / (ext.sum() or 1)),
            "keyframe_path_length": path, "path_over_depth": path / depth if depth else None}


def run_metrics(summary: dict, map_snapshot: dict | None, wall_s: float) -> dict:
    ev = summary.get("events") or {}
    oc = summary.get("outcome") or {}
    fm = summary.get("final_map") or {}
    sc = summary.get("state_counts") or {}
    n = summary.get("frames_sent") or 0
    src = summary.get("source") or {}
    eng_ms = summary.get("engine_ms_median")
    return {
        "run_id": summary.get("run_id"),
        "status": summary.get("status"),
        "verdict": oc.get("label"),
        "verdict_reason": oc.get("reason"),
        "frames": n,
        "init_frame": summary.get("first_init_seq"),
        "tracked_fraction": (sc.get("Tracking", 0) / n) if n else None,
        "tracking_after_init": oc.get("tracking_ratio_after_init"),
        "lost_events": ev.get("tracking_lost", 0),
        "map_resets": summary.get("map_resets"),
        "relocalizations": summary.get("relocalizations"),
        "loop_closures": summary.get("loop_closures"),
        "keyframes": fm.get("keyframes"),
        "map_points": fm.get("landmarks"),
        "baseline_ratio": oc.get("baseline_ratio"),
        "input_fps": src.get("nominal_fps"),
        "engine_fps": (1000.0 / eng_ms) if eng_ms else None,
        "wall_fps": n / wall_s if wall_s > 0 else None,
        "camera": (summary.get("intrinsics") or {}).get("source"),
        "fx": (summary.get("intrinsics") or {}).get("fx"),
        "structure": trajectory_structure(map_snapshot),
    }


def run_one(settings, engine_address: str, source: str, v: Variant, speed: float = 0.0,
            max_frames: int | None = None) -> dict:
    from localization.slam.session import RunOptions, SlamRun

    run = SlamRun(settings, engine_address, RunOptions(
        source=source, speed=speed, max_frames=max_frames, hfov_deg=v.hfov_deg, calibration_file=v.calibration_file,
        config_overrides=dict(v.overrides) or None, annotated_every=0, label=v.name, snapshot_every=5, **v.map_opts))
    t0 = time.monotonic()
    run.start()
    run.join()
    wall = time.monotonic() - t0
    summary = run.summary or run.status_dict()
    snap = run.map_snapshot if (run.map_snapshot or {}).get("final") else None
    m = run_metrics(summary, snap, wall)
    m.update(source=source, variant=v.name, camera_variant=v.camera, overrides=v.overrides, error=summary.get("error"))
    return m


def fmt(v, nd=2):
    if v is None:
        return "-"
    if isinstance(v, float):
        return f"{v:.{nd}f}"
    return str(v)


def table(rows: list[dict]) -> str:
    cols = [("source", "source"), ("variant", "variant"), ("verdict", "verdict"), ("init_frame", "init@"),
            ("tracked_fraction", "tracked"), ("lost_events", "lost"), ("map_resets", "resets"),
            ("keyframes", "KF"), ("map_points", "MP"), ("baseline_ratio", "baseline"),
            ("input_fps", "in fps"), ("engine_fps", "eng fps")]
    out = ["| " + " | ".join(h for _, h in cols) + " |", "|" + "---|" * len(cols)]
    for r in rows:
        cells = []
        for k, _ in cols:
            v = r.get(k)
            if k == "source":
                v = str(v).split(":", 1)[-1].replace("mechdog-01_", "")
            cells.append(fmt(v, 3 if k == "baseline_ratio" else (0 if k.endswith("fps") and False else 2)))
        out.append("| " + " | ".join(cells) + " |")
    return "\n".join(out)


def save_batch(out_dir: Path, rows: list[dict], diagnostics: dict, meta: dict) -> Path:
    out_dir.mkdir(parents=True, exist_ok=True)
    write_json(out_dir / "batch.json", {"meta": meta, "runs": rows, "diagnostics": diagnostics})
    (out_dir / "table.md").write_text(table(rows) + "\n", encoding="utf-8")
    return out_dir


def as_json(o) -> str:
    return json.dumps(o, indent=2, default=str)

"""Own Map Validity, kept separate from the engine's tracking state.

stella_vslam reports "Tracking" also after a degenerate initialisation: measured on the walking recording C, frames
1-40 were completely still (0.0 px displacement vs frame 1, 0.003-0.007 deg rotation-free parallax) and the engine
still reported an initialised map (README §17.2). Therefore a tracked frame counts as VALID only when the map it is
tracked against has a real 3D structure:

    VALID        engine Tracking AND the latest map snapshot of the same map epoch (taken at or before this frame)
                 has >= MIN_KEYFRAMES keyframes, >= MIN_LANDMARKS points and a keyframe baseline >= 5 % of the
                 median point depth (session.map_geometry; same threshold as the SUSPECT rule)
                 -- or the map was loaded from a map file whose build run passed the same test (sidecar JSON)
    UNVALIDATED  engine Tracking, but the map has not (yet) shown that structure (e.g. initialised while still)
    NOT_TRACKING engine Initializing / Lost

The decision is causal (only snapshots up to the frame are used), i.e. what a live system could know at that time.
Metrics reported separately:
    initialisation success  = the run reached a VALID frame;   frames to first valid
    tracking retention      = VALID frames / frames after the first VALID frame
    engine tracked fraction = engine "Tracking" frames / all frames (for comparison only)
"""

from __future__ import annotations

import bisect
import json
from pathlib import Path

from localization.common import read_json, utc_iso, wall_time, write_json

BASELINE_MIN = 0.05
MIN_KEYFRAMES = 3
MIN_LANDMARKS = 50


def geometry_valid(geometry: dict | None, n_kf: int | None, n_lm: int | None = None) -> tuple[bool, str]:
    if not geometry or geometry.get("baseline_ratio") is None:
        return False, "no map geometry yet"
    if (n_kf or 0) < MIN_KEYFRAMES:
        return False, f"{n_kf} keyframes < {MIN_KEYFRAMES}"
    if n_lm is not None and n_lm < MIN_LANDMARKS:
        return False, f"{n_lm} map points < {MIN_LANDMARKS}"
    if geometry["baseline_ratio"] < BASELINE_MIN:
        return False, f"keyframe baseline {geometry['baseline_ratio']:.1%} of scene depth < {BASELINE_MIN:.0%} (no parallax)"
    return True, f"keyframe baseline {geometry['baseline_ratio']:.1%} of scene depth"


def frame_validity(state: str | None, geometry: dict | None, n_kf: int | None, loaded_valid: bool | None = None,
                   n_lm: int | None = None) -> tuple[str, str]:
    if state != "Tracking":
        return "not_tracking", f"engine state {state}"
    if loaded_valid:
        return "valid", "tracking against a loaded map that was validated when it was built"
    ok, why = geometry_valid(geometry, n_kf, n_lm)
    return ("valid" if ok else "unvalidated"), why


def load_history(run_dir: Path) -> list[dict] | None:
    f = Path(run_dir) / "map_history.jsonl"
    if not f.is_file():
        return None
    return [json.loads(x) for x in f.read_text(encoding="utf-8").splitlines() if x.strip()]


def per_frame(frames: list[dict], history: list[dict] | None, loaded_valid: bool | None = None) -> list[str] | None:
    """Causal per-frame validity. None when the run has no map history (runs before README §18)."""
    if history is None:
        return None
    by_epoch: dict[int, list] = {}
    for h in history:
        by_epoch.setdefault(int(h.get("epoch", 0)), []).append(h)
    for v in by_epoch.values():
        v.sort(key=lambda h: h["seq"])
    out = []
    for f in frames:
        ep = int((f.get("counters") or {}).get("map_resets", 0))
        hs = by_epoch.get(ep, [])
        i = bisect.bisect_right([h["seq"] for h in hs], f["seq"]) - 1
        h = hs[i] if i >= 0 else None
        st, _ = frame_validity(f.get("state"), (h or {}).get("geometry"), (h or {}).get("n_kf"),
                               loaded_valid=loaded_valid if ep == 0 else None, n_lm=(h or {}).get("n_lm"))
        out.append(st)
    return out


def metrics(frames: list[dict], validity: list[str] | None, start_seq: int | None = None) -> dict:
    """start_seq: only frames from here on (e.g. after the motion onset) count."""
    idx = [i for i, f in enumerate(frames) if start_seq is None or f["seq"] >= start_seq]
    n = len(idx)
    eng = [i for i in idx if frames[i].get("state") == "Tracking"]
    first_eng = eng[0] if eng else None
    res = {"frames": n, "engine_tracked_fraction": len(eng) / n if n else None,
           "engine_first_tracking_seq": frames[first_eng]["seq"] if first_eng is not None else None}
    if validity is None:
        res.update(validity_available=False)
        return res
    val = [i for i in idx if validity[i] == "valid"]
    unval = [i for i in idx if validity[i] == "unvalidated"]
    first = val[0] if val else None
    after = [i for i in idx if first is not None and i >= first]
    res.update(validity_available=True,
               valid_init=first is not None,
               first_valid_seq=frames[first]["seq"] if first is not None else None,
               frames_to_valid=(frames[first]["seq"] - frames[idx[0]]["seq"]) if first is not None and idx else None,
               valid_fraction=len(val) / n if n else None,
               unvalidated_tracking_frames=len(unval),
               retention_after_valid_init=(sum(1 for i in after if validity[i] == "valid") / len(after)) if after else None,
               engine_retention_after_first_tracking=(sum(1 for i in idx if first_eng is not None and i >= first_eng and frames[i].get("state") == "Tracking")
                                                      / sum(1 for i in idx if first_eng is not None and i >= first_eng)) if first_eng is not None else None)
    return res


# ---------------------------------------------------------------------------------------------- map file sidecar
def write_map_sidecar(map_path: Path, run_summary: dict) -> None:
    g = run_summary.get("map_geometry")
    fm = run_summary.get("final_map") or {}
    ok, why = geometry_valid(g, fm.get("keyframes"), fm.get("landmarks"))
    write_json(Path(str(map_path) + ".json"), {
        "map_file": Path(map_path).name, "built_by_run": run_summary.get("run_id"),
        "source": (run_summary.get("source") or {}).get("spec"), "start_frame": run_summary.get("start_frame"),
        "frames_sent": run_summary.get("frames_sent"), "verdict": (run_summary.get("outcome") or {}).get("label"),
        "final_map": fm, "map_geometry": g, "valid": bool(ok and (run_summary.get("outcome") or {}).get("label") in ("OK", "PARTIAL")),
        "validity_reason": why, "intrinsics": run_summary.get("intrinsics"), "written_utc": utc_iso(wall_time()),
        "scale_note": "monocular: arbitrary units"})


def read_map_sidecar(map_path: Path) -> dict | None:
    f = Path(str(map_path) + ".json")
    return read_json(f) if f.is_file() else None

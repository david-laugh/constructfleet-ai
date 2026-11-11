"""Where does a run fail? Split every saved run into tracking episodes and classify the failures.

    python -m localization.slam.stages <recording> [<recording> ...] [--out <dir>]

Episode = frames in Tracking from an `initialized` or `relocalized` event until the first non-Tracking frame.
Stages (per run):
    A  initialisation failure : the camera is moving (image flow >= 2 px) but the engine is still Initializing
                                (frames counted; runs that never initialise)
    B  early tracking failure  : an episode that started with `initialized` ends within EARLY_FRAMES frames
                                (the first map was built but could not carry tracking)
    C  maintenance failure     : an episode lasting longer than EARLY_FRAMES ends in Lost / map reset
    D  relocalisation          : after Lost: relocalised (Lost -> Tracking), reset (-> Initializing) or stayed Lost
"Map small: cause or effect?"  For each episode the map size at its start (from the `initialized` event) and the
tracked map points / image metrics just before it ends are recorded:
    * cause    -> episodes that start with a small map end early although the images before the end are fine
    * effect   -> the tracked points collapse together with an image disturbance (flow, matches, rotation) regardless
                  of the starting map size
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from localization.common import read_json, write_json
from localization.config import Settings
from localization.slam import analysis as an

EARLY_FRAMES = 15  # ~2 s at 7 fps
MOVING_FLOW_PX = 2.0


def episodes(run: dict) -> list[dict]:
    fr = run["frames"]
    ev = {}
    for e in run["events"]:
        ev.setdefault(int(e.get("seq", 0)), []).append(e)
    out, cur = [], None
    for f in fr:
        s = f["seq"]
        kinds = [e.get("kind") for e in ev.get(s, [])]
        st = f.get("state")
        if st == "Tracking" and cur is None:
            start_kind = "initialized" if "initialized" in kinds else "relocalized" if "relocalized" in kinds else "tracking"
            init_ev = next((e for e in ev.get(s, []) if e.get("kind") == "initialized"), {})
            cur = {"start_seq": s, "start_kind": start_kind, "kf_start": init_ev.get("num_keyframes", f.get("num_keyframes")),
                   "lm_start": init_ev.get("num_landmarks", f.get("num_landmarks")), "frames": []}
        if cur is not None:
            if st == "Tracking":
                cur["frames"].append(f)
            else:
                cur["end_seq"] = s
                cur["end_state"] = st  # Lost or Initializing (map reset)
                out.append(cur)
                cur = None
    if cur is not None:
        cur["end_seq"] = None
        cur["end_state"] = "end_of_input"
        out.append(cur)
    # what happened after each loss
    for i, e in enumerate(out):
        e["length"] = len(e["frames"])
        last = e["frames"][-1] if e["frames"] else {}
        e["kf_end"] = last.get("num_keyframes")
        e["lm_end"] = last.get("num_landmarks")
        tl = [f.get("num_tracked_landmarks") for f in e["frames"]]
        e["tracked_lm_median"] = float(np.median(tl)) if tl else None
        e["tracked_lm_last3"] = tl[-3:]
        e["tracked_lm_first5_median"] = float(np.median(tl[:5])) if tl else None
        if e["end_state"] == "Lost":
            nxt = out[i + 1] if i + 1 < len(out) else None
            # the frames between the loss and the next episode decide D
            after = [f for f in fr if f["seq"] >= e["end_seq"] and (nxt is None or f["seq"] < nxt["start_seq"])]
            if nxt is not None and nxt["start_kind"] == "relocalized":
                e["after_loss"] = "relocalized"
            elif any(f.get("state") == "Initializing" for f in after):
                e["after_loss"] = "map_reset"
            else:
                e["after_loss"] = "stayed_lost"
            e["lost_frames"] = sum(1 for f in after if f.get("state") == "Lost")
        for f in e["frames"]:
            f.pop("pose_wc", None)
        e.pop("frames")
    return out


def classify_run(run: dict, image_rows: list[dict] | None) -> dict:
    img = {r["seq"]: r for r in image_rows or []}
    eps = episodes(run)
    fr = run["frames"]
    first_init = next((e["start_seq"] for e in eps if e["start_kind"] == "initialized"), None)
    init_frames = [f for f in fr if f.get("state") == "Initializing"]
    moving_init = [f for f in init_frames if (img.get(f["seq"], {}).get("flow_px") or 0) >= MOVING_FLOW_PX]
    stage = {"A_never_initialised": first_init is None,
             "A_frames_initializing": len(init_frames), "A_frames_initializing_while_moving": len(moving_init),
             "A_first_init_seq": first_init}
    ended = [e for e in eps if e["end_state"] != "end_of_input"]
    stage["B_early_failures"] = sum(1 for e in ended if e["start_kind"] == "initialized" and e["length"] <= EARLY_FRAMES)
    stage["C_maintenance_failures"] = sum(1 for e in ended if e["length"] > EARLY_FRAMES)
    stage["C_failures_after_relocalisation"] = sum(1 for e in ended if e["start_kind"] == "relocalized" and e["length"] <= EARLY_FRAMES)
    losses = [e for e in eps if e["end_state"] == "Lost"]
    stage["D_losses"] = len(losses)
    stage["D_relocalised"] = sum(1 for e in losses if e.get("after_loss") == "relocalized")
    stage["D_reset_after_loss"] = sum(1 for e in losses if e.get("after_loss") == "map_reset")
    stage["D_stayed_lost"] = sum(1 for e in losses if e.get("after_loss") == "stayed_lost")
    stage["direct_resets"] = sum(1 for e in ended if e["end_state"] == "Initializing")
    # image context just before each failure (last 5 tracked frames) vs inside long episodes
    for e in eps:
        if e["end_seq"] is None:
            continue
        win = [img[s] for s in range(e["end_seq"] - 5, e["end_seq"]) if s in img]
        e["image_before_end"] = an._stats(win) if win else None
    tracked_frames = [f["seq"] for f in fr if f.get("state") == "Tracking"]
    return {"run_id": run["run_id"], "label": run["run"].get("label"), "overrides": run["run"].get("config_overrides"),
            "verdict": (run["run"].get("outcome") or {}).get("label"),
            "tracked_fraction": len(tracked_frames) / len(fr) if fr else None, "stages": stage, "episodes": eps}


def map_size_cause_or_effect(classified: list[dict]) -> dict:
    """Pool episodes that started with `initialized` over runs: early-failing vs surviving."""
    eps = [e for c in classified for e in c["episodes"] if e["start_kind"] == "initialized"]
    early = [e for e in eps if e["end_state"] != "end_of_input" and e["length"] <= EARLY_FRAMES]
    surv = [e for e in eps if e["length"] > 30]

    def med(lst, k):
        v = [e[k] for e in lst if e.get(k) is not None]
        return float(np.median(v)) if v else None

    def img_med(lst, k):
        v = [e["image_before_end"][k] for e in lst if e.get("image_before_end") and e["image_before_end"].get(k) is not None]
        return float(np.median(v)) if v else None

    return {"episodes_initialised": len(eps), "early_failures": len(early), "surviving_gt30": len(surv),
            "init_map_landmarks_median": {"early": med(early, "lm_start"), "surviving": med(surv, "lm_start")},
            "tracked_lm_first5_median": {"early": med(early, "tracked_lm_first5_median"), "surviving": med(surv, "tracked_lm_first5_median")},
            "image_before_early_end": {k: img_med(early, k) for k in ("flow_px_med", "matches_prev_med", "sharpness_med", "rot_deg_p90", "roll_abs_p90")}}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("recordings", nargs="+")
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    s = Settings.from_env()
    from localization.spatial.api import per_frame_cached

    res = {"early_frames": EARLY_FRAMES, "moving_flow_px": MOVING_FLOW_PX, "recordings": {}}
    for rec in a.recordings:
        dirs = []
        for d in sorted((Path(s.outputs_dir) / "slam").iterdir()):
            f = d / "run.json"
            if not f.is_file():
                continue
            r = json.loads(f.read_text(encoding="utf-8"))
            if ((r.get("source") or {}).get("spec") == f"recording:{rec}" and r.get("status") == "finished"
                    and (r.get("intrinsics") or {}).get("source") == "calibrated" and not r.get("map_reuse")):
                dirs.append(d)
        rows = None
        groups: dict[str, list] = {}
        for d in dirs:
            run = an.load_run(d)
            if rows is None:
                pf = per_frame_cached(s, d, run)
                rows = pf["rows"] if pf else []
            from localization.slam.settings_compare import _setting

            key = _setting(d) or "other"
            groups.setdefault(key, []).append(classify_run(run, rows))
        out = {}
        for key, cl in groups.items():
            tot = {k: sum(c["stages"][k] for c in cl if isinstance(c["stages"][k], (int, bool))) for k in cl[0]["stages"]
                   if k not in ("A_first_init_seq",)}
            out[key] = {"runs": len(cl), "totals": tot,
                        "first_init_seq": [c["stages"]["A_first_init_seq"] for c in cl],
                        "tracked_fraction": [round(c["tracked_fraction"], 3) for c in cl],
                        "map_size": map_size_cause_or_effect(cl), "per_run": cl}
        res["recordings"][rec] = out
    dst = Path(a.out) if a.out else Path(s.outputs_dir) / "slam_experiments" / "stage4_failure_stages"
    write_json(dst / "stages.json", res)
    for rec, groups in res["recordings"].items():
        for k, g in groups.items():
            print(rec, k, "runs", g["runs"], json.dumps(g["totals"]), "init@", g["first_init_seq"], "tracked", g["tracked_fraction"])
            print("   map size:", json.dumps(g["map_size"]))
    print("saved", dst / "stages.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

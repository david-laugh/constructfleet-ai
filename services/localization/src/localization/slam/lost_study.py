"""Why does stella_vslam lose tracking on MechDog?  Post-hoc instrumentation of a saved run (no robot command).

    python -m localization.slam.lost_study <run_dir> [--motion <room_map log.jsonl>] [--recording <name>] [--out <dir>]

Joins the engine's per-frame report (frames.jsonl / events.jsonl) with
  * the robot motion log written by the exploration scripts (data/outputs/room_map/*/log.jsonl): every `turn` / `walk`
    record carries the command, the gyro yaw after the motion and `run_ms`  -> each frame is labelled turn / walk / still
    (LIVE runs keep no images, so this is the only motion reference for them);
  * the recording's images, when the run was a replay of a recording (analysis.per_frame: sharpness, ORB keypoints,
    matches to the previous frame and the inter-frame image rotation).

What is MEASURED here and what is not:
  * frame wall time = engine ts + offset; the offset is the median of (event wall_utc - frame ts) over the run's events
    (both clocks are on the PC). Motion segment start = log time - run_ms; the log line is written after the robot
    answered, so segment boundaries carry ~0.1-0.3 s uncertainty (reported as `boundary_uncertainty_s`).
  * the camera rotation during a turn is NOT measured per frame for LIVE runs. `est_rot_at_loss_deg` = (gyro yaw change
    of the whole turn / run_ms) x time into the turn, i.e. it assumes a constant turn rate.
  * stella_vslam rules quoted here are from the pinned upstream source (tracking_module.cc @ e445b54):
      - tracking fails when fewer than 20 map points are tracked (`num_tracked_lms_thr`, hard-coded);
      - a loss within `Tracking.init_retry_threshold_time` (default 5 s) of the initialisation frame resets the map.
"""

from __future__ import annotations

import argparse
import json
import math
from datetime import datetime
from pathlib import Path

import numpy as np

from localization.common import write_json
from localization.slam import analysis as an

NUM_TRACKED_LMS_THR = 20  # stella_vslam tracking_module.cc (hard-coded)
INIT_RETRY_THRESHOLD_S = 5.0  # stella_vslam default Tracking.init_retry_threshold_time
BOUNDARY_UNCERTAINTY_S = 0.3


def _wall(iso: str) -> float:
    return datetime.fromisoformat(iso.replace("Z", "+00:00")).timestamp()


def hfov_deg(intr: dict | None) -> float | None:
    if not intr or not intr.get("fx") or not intr.get("width"):
        return None
    return math.degrees(2 * math.atan(intr["width"] / 2 / intr["fx"]))


def view_overlap(rot_deg: float, hfov: float) -> float:
    """Fraction of the horizontal field of view still shared after a pure yaw of `rot_deg` (pinhole, flat scene)."""
    return max(0.0, 1.0 - abs(rot_deg) / hfov)


def wall_offset(run: dict) -> float | None:
    """wall = ts + offset (both PC clocks). Median over events whose seq exists in frames."""
    ts = {f["seq"]: f["ts"] for f in run["frames"]}
    d = [_wall(e["wall_utc"]) - ts[e["seq"]] for e in run["events"] if e.get("wall_utc") and e.get("seq") in ts]
    return float(np.median(d)) if d else None


def load_motion(paths: list[Path]) -> list[dict]:
    """turn / walk segments from exploration logs (room_map/*/log.jsonl).
    `result.yaw_deg` of a turn / walk record is the gyro yaw change measured by the robot DURING that motion
    (dgbridge integrates the gyro from the motion start), not an absolute heading."""
    segs = []
    for p in paths:
        for line in Path(p).read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            r = json.loads(line)
            res = r.get("result") or {}
            if r.get("kind") in ("turn", "walk") and res.get("run_ms"):
                # room_map logs: epoch `t`; robot_bridge/slam_walk_scale.jsonl: naive local `wall` (1 s resolution,
                # written by this PC -> PC local time zone)
                end = float(r["t"]) if "t" in r else datetime.fromisoformat(r["wall"]).timestamp()
                start = end - res["run_ms"] / 1000.0
                segs.append({"kind": r["kind"], "start": start, "end": end, "cmd_deg": r.get("cmd_deg"),
                             "gyro_dyaw_deg": res.get("yaw_deg"), "status": res.get("status"), "reason": res.get("reason"),
                             "run_ms": res["run_ms"], "log": str(p)})
    return sorted(segs, key=lambda s: s["start"])


def label_frames(frames: list[dict], offset: float, segs: list[dict]) -> list[dict]:
    out, j = [], 0
    for f in frames:
        w = f["ts"] + offset
        cur = next((s for s in segs if s["start"] <= w <= s["end"]), None)
        prev_end = max((s["end"] for s in segs if s["end"] < w), default=None)
        out.append({"seq": f["seq"], "wall": w, "motion": cur["kind"] if cur else "still",
                    "t_into_motion": (w - cur["start"]) if cur else None, "seg": cur,
                    "t_since_motion": (w - prev_end) if (not cur and prev_end is not None) else None})
    return out


def loss_events(run: dict, labels: list[dict] | None) -> list[dict]:
    """Every tracking loss / map reset with what preceded it."""
    fr = run["frames"]
    by_seq = {f["seq"]: i for i, f in enumerate(fr)}
    lab = {l["seq"]: l for l in labels} if labels else {}
    inits = [e for e in run["events"] if e.get("kind") == "initialized"]
    out = []
    for e in run["events"]:
        if e.get("kind") not in ("tracking_lost", "map_reset"):
            continue
        s = int(e["seq"])
        i = by_seq.get(s)
        if i is None:
            continue
        pre = fr[max(0, i - 8):i + 1]
        init = max((x for x in inits if x["seq"] <= s), key=lambda x: x["seq"], default=None)
        t_since_init = fr[i]["ts"] - fr[by_seq[init["seq"]]]["ts"] if init and init["seq"] in by_seq else None
        # stable tracked-landmark level after the initialisation and before the event (frames that are not moving)
        base = [f["num_tracked_landmarks"] for f in fr[by_seq.get(init["seq"], i) if init else 0:i]
                if f.get("state") == "Tracking" and (not lab or lab.get(f["seq"], {}).get("motion") == "still")]
        ev = {"kind": e["kind"], "seq": s, "wall_utc": e.get("wall_utc"), "ts": fr[i]["ts"],
              "tracked_lm_before": [f["num_tracked_landmarks"] for f in pre],
              "keypoints_before": [f["num_keypoints"] for f in pre],
              "keyframes_at_event": pre[-2]["num_keyframes"] if len(pre) > 1 else None,
              "landmarks_at_event": pre[-2]["num_landmarks"] if len(pre) > 1 else None,
              "still_tracked_lm_median": float(np.median(base)) if base else None,
              "t_since_init_s": t_since_init,
              "reset_rule_applies": (t_since_init is not None and t_since_init < INIT_RETRY_THRESHOLD_S),
              "engine_threshold_tracked_lm": NUM_TRACKED_LMS_THR}
        if lab:
            # the loss is decided on the frame before the state changes; look at the frame that failed
            l = lab.get(s) or {}
            seg = l.get("seg")
            ev.update(motion=l.get("motion"), t_into_motion_s=l.get("t_into_motion"), t_since_motion_s=l.get("t_since_motion"),
                      boundary_uncertainty_s=BOUNDARY_UNCERTAINTY_S)
            if seg:
                rate = (abs(seg["gyro_dyaw_deg"]) / (seg["run_ms"] / 1000.0)) if seg.get("gyro_dyaw_deg") is not None else None
                ev.update(segment={k: seg[k] for k in ("kind", "cmd_deg", "gyro_dyaw_deg", "run_ms", "status")},
                          gyro_rate_deg_s=rate,
                          est_rot_at_loss_deg=(rate * l["t_into_motion"]) if rate is not None else None)
        out.append(ev)
    return out


def motion_split(frames: list[dict], labels: list[dict], after_seq: int = 0) -> dict:
    lab = {l["seq"]: l for l in labels}
    out = {}
    for kind in ("still", "turn", "walk"):
        sel = [f for f in frames if f["seq"] > after_seq and lab.get(f["seq"], {}).get("motion") == kind]
        if not sel:
            continue
        tr = [f for f in sel if f.get("state") == "Tracking"]
        out[kind] = {"frames": len(sel), "tracked_fraction": len(tr) / len(sel),
                     "keypoints_median": float(np.median([f["num_keypoints"] for f in sel])),
                     "tracked_lm_median_when_tracking": float(np.median([f["num_tracked_landmarks"] for f in tr])) if tr else None}
    return out


def _rel_deg(A: list, B: list) -> float:
    a = np.array(A, float).reshape(4, 4)[:3, :3]
    b = np.array(B, float).reshape(4, 4)[:3, :3]
    R = a.T @ b
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


def turns_vs_gyro(frames: list[dict], labels: list[dict]) -> list[dict]:
    """Turns that were tracked from before to after: SLAM rotation angle vs gyro yaw change (both measured).
    The SLAM angle is the full 3D rotation between the last tracked frame before and the first one after the turn
    (pitch/roll from the gait are included, so it is >= the yaw part)."""
    out = []
    segs = []
    for l in labels:
        s = l.get("seg")
        if s and (not segs or segs[-1] is not s):
            segs.append(s)
    lab = {l["seq"]: l for l in labels}
    for s in segs:
        before = [f for f in frames if lab[f["seq"]]["wall"] < s["start"] and f.get("pose_wc")]
        after = [f for f in frames if lab[f["seq"]]["wall"] > s["end"] + 0.5 and f.get("pose_wc")]
        inside = [f for f in frames if s["start"] <= lab[f["seq"]]["wall"] <= s["end"]]
        lost_inside = any(f.get("state") != "Tracking" for f in inside)
        row = {"kind": s["kind"], "cmd_deg": s["cmd_deg"], "gyro_dyaw_deg": s["gyro_dyaw_deg"], "frames_inside": len(inside),
               "lost_inside": lost_inside, "min_tracked_lm_inside": min((f["num_tracked_landmarks"] for f in inside), default=None),
               "min_keypoints_inside": min((f["num_keypoints"] for f in inside), default=None)}
        if before and after and not lost_inside:
            b = before[-1]
            # settled frames 0.5-2.5 s after the turn (the body still sways right after the gait stops)
            settled = [f for f in after if lab[f["seq"]]["wall"] <= s["end"] + 2.5
                       and (f.get("counters") or {}).get("map_resets") == (b.get("counters") or {}).get("map_resets")]
            if settled:
                row["slam_rot_deg"] = float(np.median([_rel_deg(b["pose_wc"], a["pose_wc"]) for a in settled]))
                if s["gyro_dyaw_deg"] is not None:
                    row["abs_diff_deg"] = abs(row["slam_rot_deg"] - abs(s["gyro_dyaw_deg"]))
        out.append(row)
    return out


def frame_timing(frames: list[dict]) -> dict:
    ts = np.array([f["ts"] for f in frames], float)
    if len(ts) < 3:
        return {}
    dt = np.diff(ts) * 1000
    med = float(np.median(dt))
    return {"frames": len(ts), "duration_s": float(ts[-1] - ts[0]), "fps": (len(ts) - 1) / float(ts[-1] - ts[0]),
            "dt_ms_median": med, "dt_ms_p95": float(np.percentile(dt, 95)), "dt_ms_max": float(dt.max()),
            "gaps_over_2x_median": int((dt > 2 * med).sum()), "gaps_over_300ms": int((dt > 300).sum())}


def image_rotation_bins(rows: list[dict], edges=(0, 1, 2, 3, 5, 8, 1e9)) -> list[dict]:
    """Recordings only: tracked fraction and image quality per bin of |inter-frame image rotation| (deg/frame)."""
    out = []
    for lo, hi in zip(edges, edges[1:]):
        sel = [r for r in rows if r.get("rot_deg") is not None and lo <= abs(r["rot_deg"]) < hi and r.get("state")]
        if not sel:
            continue
        out.append({"rot_deg_per_frame": f"{lo:g}-{hi:g}" if hi < 1e9 else f">={lo:g}", "frames": len(sel),
                    "tracked_fraction": sum(r["state"] == "Tracking" for r in sel) / len(sel),
                    "sharpness_median": float(np.median([r["sharpness"] for r in sel])),
                    "orb_keypoints_median": float(np.median([r["orb_keypoints"] for r in sel])),
                    "matches_prev_median": float(np.median([r["matches_prev"] for r in sel if r["matches_prev"] is not None] or [0]))})
    unmatched = [r for r in rows if r.get("seq", 0) > 1 and r.get("rot_deg") is None and r.get("state")]
    if unmatched:
        out.append({"rot_deg_per_frame": "unmeasurable (<12 matches)", "frames": len(unmatched),
                    "tracked_fraction": sum(r["state"] == "Tracking" for r in unmatched) / len(unmatched),
                    "sharpness_median": float(np.median([r["sharpness"] for r in unmatched])),
                    "orb_keypoints_median": float(np.median([r["orb_keypoints"] for r in unmatched])),
                    "matches_prev_median": float(np.median([r["matches_prev"] or 0 for r in unmatched]))})
    return out


def study(run_dir: Path, motion_logs: list[Path] | None = None, recording_dir: Path | None = None) -> dict:
    run = an.load_run(run_dir)
    fr = run["frames"]
    info = run["run"]
    intr = info.get("intrinsics") or {}
    out = {"run_id": run["run_id"], "source": (info.get("source") or {}).get("spec"),
           "state_counts": info.get("state_counts"), "map_resets": info.get("map_resets"),
           "relocalizations": info.get("relocalizations"), "final_map": info.get("final_map"),
           "outcome": info.get("outcome"), "hfov_deg": hfov_deg(intr), "camera": intr.get("source"),
           "timing": frame_timing(fr), "live_dropped_frames": info.get("live_dropped_frames"),
           "engine_rules": {"num_tracked_lms_thr": NUM_TRACKED_LMS_THR, "init_retry_threshold_time_s": INIT_RETRY_THRESHOLD_S,
                            "source": "stella_vslam tracking_module.cc @ e445b54 (upstream, not modified)"}}
    labels = None
    if motion_logs:
        off = wall_offset(run)
        segs = load_motion(motion_logs)
        if off is not None and segs:
            t0, t1 = fr[0]["ts"] + off, fr[-1]["ts"] + off
            segs = [s for s in segs if s["end"] >= t0 - 5 and s["start"] <= t1 + 5]
            labels = label_frames(fr, off, segs)
            out["motion"] = {"segments_in_run": len(segs), "logs": [str(p) for p in motion_logs],
                             "split_after_first_init": motion_split(fr, labels, after_seq=(info.get("first_init_seq") or 0) - 1),
                             "turns_vs_gyro": turns_vs_gyro(fr, labels)}
    out["loss_events"] = loss_events(run, labels)
    if recording_dir is not None:
        K, dist = _camera(intr)
        rows = an.per_frame(run, recording_dir, K, dist)
        out["image_rotation_bins"] = image_rotation_bins(rows)
        out["failure_windows"] = an.failure_windows(rows, run["events"])
        out["state_split"] = an.state_split(rows, start_seq=info.get("first_init_seq") or 1)
        out["_rows"] = rows
    return out


def _camera(intr: dict):
    K = np.array([[intr["fx"], 0, intr["cx"]], [0, intr["fy"], intr["cy"]], [0, 0, 1]], float)
    dist = np.array([intr.get(k, 0.0) or 0.0 for k in ("k1", "k2", "p1", "p2", "k3")], float)
    return K, dist


def markdown(s: dict) -> str:
    L = [f"# lost_study - {s['run_id']}", "",
         f"- source: {s['source']}, camera {s['camera']}, HFOV {s['hfov_deg']:.1f} deg" if s.get("hfov_deg") else f"- source: {s['source']}",
         f"- states: {s['state_counts']}, map resets {s['map_resets']}, relocalisations {s['relocalizations']}",
         f"- timing: {json.dumps(s['timing'])}", ""]
    if s.get("motion"):
        L += ["## motion split (after first init)", "", "| motion | frames | tracked | keypoints med | tracked lm med |", "|---|---|---|---|---|"]
        for k, v in s["motion"]["split_after_first_init"].items():
            L.append(f"| {k} | {v['frames']} | {v['tracked_fraction']:.2f} | {v['keypoints_median']:.0f} | {v['tracked_lm_median_when_tracking']} |")
        L += ["", "## turns vs gyro", "", "| kind | cmd | gyro dyaw | lost inside | min tracked lm | min kp | slam rot | diff |", "|---|---|---|---|---|---|---|---|"]
        for t in s["motion"]["turns_vs_gyro"]:
            L.append(f"| {t['kind']} | {t['cmd_deg']} | {_f(t['gyro_dyaw_deg'])} | {t['lost_inside']} | {t['min_tracked_lm_inside']} | "
                     f"{t['min_keypoints_inside']} | {_f(t.get('slam_rot_deg'))} | {_f(t.get('abs_diff_deg'))} |")
    L += ["", "## loss events", ""]
    for e in s["loss_events"]:
        L.append(f"- {e['kind']} seq {e['seq']} ({e.get('wall_utc')}): motion={e.get('motion')} t_into={_f(e.get('t_into_motion_s'))} s, "
                 f"est rot {_f(e.get('est_rot_at_loss_deg'))} deg, since init {_f(e['t_since_init_s'])} s "
                 f"(reset rule {'applies' if e['reset_rule_applies'] else 'no'}), still tracked lm {e['still_tracked_lm_median']}, "
                 f"tracked lm before {e['tracked_lm_before']}, kp before {e['keypoints_before']}, kf {e['keyframes_at_event']}")
    if s.get("image_rotation_bins"):
        L += ["", "## image rotation bins (recording)", "", "| deg/frame | frames | tracked | sharpness | ORB kp | matches |", "|---|---|---|---|---|---|"]
        for b in s["image_rotation_bins"]:
            L.append(f"| {b['rot_deg_per_frame']} | {b['frames']} | {b['tracked_fraction']:.2f} | {b['sharpness_median']:.0f} | "
                     f"{b['orb_keypoints_median']:.0f} | {b['matches_prev_median']:.0f} |")
    return "\n".join(L) + "\n"


def _f(v, nd=2):
    return "-" if v is None else (f"{v:.{nd}f}" if isinstance(v, float) else str(v))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m localization.slam.lost_study")
    ap.add_argument("run_dir")
    ap.add_argument("--motion", action="append", default=[], help="exploration log.jsonl (repeatable)")
    ap.add_argument("--recording", help="recording directory (replays only)")
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    s = study(Path(a.run_dir), [Path(p) for p in a.motion], Path(a.recording) if a.recording else None)
    rows = s.pop("_rows", None)
    out = Path(a.out) if a.out else Path(a.run_dir) / "lost_study"
    out.mkdir(parents=True, exist_ok=True)
    write_json(out / "lost_study.json", s)
    if rows is not None:
        write_json(out / "per_frame.json", rows)
    (out / "table.md").write_text(markdown(s), encoding="utf-8")
    print(markdown(s))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

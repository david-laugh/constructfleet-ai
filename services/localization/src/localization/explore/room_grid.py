"""2D occupancy grid of a real room from an attended mapping run (robot ultrasonic + gyro + walk distances).

Input: data/outputs/room_map/<run>/log.jsonl written by the mapping session (stationary samples, turns, walks).
Pose (dead reckoning, NOT SLAM):
  * heading = robot gyro yaw (bias-calibrated, relative to the bridge start)          -> measured
  * walk distance = stationary ultrasonic before/after when both readings are valid and plausible -> measured;
    otherwise run_ms x WALK_SPEED_CM_S (8.7-9.1 cm/s measured on 2026-11-11)          -> estimated
Ranges = calibrated ultrasonic (cm -> m). Only the ultrasonic is written into the grid; the 3D SLAM points are not.

    python -m localization.explore.room_grid data/outputs/room_map/<run>
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

from .config import ExploreConfig
from .map import ExplorationMap, Pose2D, RawRange

WALK_SPEED_CM_S = 8.9
SONAR_VERIFIED_MAX_M = 0.762


def load(run_dir: Path) -> list[dict]:
    return [json.loads(l) for l in (run_dir / "log.jsonl").read_text(encoding="utf-8").splitlines() if l.strip()]


def build(events: list[dict], cfg: ExploreConfig | None = None) -> tuple[ExplorationMap, list[dict], dict]:
    cfg = cfg or ExploreConfig()
    m = ExplorationMap(cfg)
    x = y = 0.0
    trail: list[dict] = []
    stats = {"samples": 0, "ranges_used": 0, "walks": 0, "walk_measured": 0, "walk_estimated": 0, "beyond_verified": 0}
    last_sample: dict | None = None
    pending_walk: dict | None = None
    for ev in events:
        k = ev.get("kind")
        if k == "walk":
            pending_walk = ev
            continue
        if k != "sample" or ev.get("yaw_deg") is None:
            continue
        h = math.radians(ev["yaw_deg"])
        if pending_walk is not None:
            r = pending_walk["result"]
            d_cm, src = None, None
            if last_sample and last_sample.get("sonar_valid") and ev.get("sonar_valid"):
                dd = last_sample["sonar_cm"] - ev["sonar_cm"]
                if 0.0 <= dd <= 40.0 and abs((ev["yaw_deg"] - last_sample["yaw_deg"])) < 10:
                    d_cm, src = dd, "sonar"
            if d_cm is None and r.get("status") != "rejected":
                d_cm, src = (r.get("run_ms") or 0) / 1000.0 * WALK_SPEED_CM_S, "time"
            if d_cm:
                hw = math.radians((ev["yaw_deg"] + last_sample["yaw_deg"]) / 2) if last_sample else h
                x += math.cos(hw) * d_cm / 100.0
                y += math.sin(hw) * d_cm / 100.0
                stats["walks"] += 1
                stats["walk_measured" if src == "sonar" else "walk_estimated"] += 1
            pending_walk = None
        p = Pose2D(t=ev["t"], x=x, y=y, h=h, pos_sigma=0.02 * stats["walk_estimated"], h_sigma=math.radians(3))
        m.add_footprint(p)
        rng = ev["sonar_cm"] / 100.0 if ev.get("sonar_valid") and ev.get("sonar_cm") is not None else None
        if rng is not None and rng > SONAR_VERIFIED_MAX_M:
            stats["beyond_verified"] += 1
        if m.add_range(RawRange(t=ev["t"] + 1e-3, range_m=rng, valid=rng is not None and not ev.get("multi_echo"),
                                reason=None if rng is not None else "invalid"), p):
            stats["ranges_used"] += 1
        stats["samples"] += 1
        trail.append({"x": x, "y": y, "h_deg": ev["yaw_deg"], "sonar_cm": ev.get("sonar_cm"), "label": ev.get("label")})
        last_sample = ev
    return m, trail, stats


def render(m: ExplorationMap, trail: list[dict], out_png: Path, px: int = 6) -> None:
    import cv2

    c = m.classes()
    n = c.shape[0]
    img = np.full((n, n, 3), 128, np.uint8)
    img[c == 1] = (235, 235, 235)
    img[c == 2] = (30, 30, 30)
    img = cv2.resize(img[::-1], (n * px, n * px), interpolation=cv2.INTER_NEAREST)  # y up
    r, hs = m.cfg.resolution_m, m.cfg.half_size_m

    def to_px(xm, ym):
        return int((xm + hs) / r * px), int((n - (ym + hs) / r) * px)

    pts = [to_px(t["x"], t["y"]) for t in trail]
    for a, b in zip(pts, pts[1:]):
        cv2.line(img, a, b, (0, 140, 255), 2)
    if trail:
        t = trail[-1]
        p = to_px(t["x"], t["y"])
        e = to_px(t["x"] + 0.15 * math.cos(math.radians(t["h_deg"])), t["y"] + 0.15 * math.sin(math.radians(t["h_deg"])))
        cv2.circle(img, to_px(0, 0), 5, (0, 160, 0), -1)
        cv2.arrowedLine(img, p, e, (0, 0, 220), 2, tipLength=0.4)
    for i in range(0, int(2 * hs) + 1):  # 1 m grid lines
        v = int(i / r * px)
        cv2.line(img, (v, 0), (v, n * px), (170, 170, 200), 1)
        cv2.line(img, (0, v), (n * px, v), (170, 170, 200), 1)
    cv2.imwrite(str(out_png), img)


def main(argv=None) -> int:
    run_dir = Path((argv or sys.argv[1:])[0])
    m, trail, stats = build(load(run_dir))
    c = m.classes()
    stats.update({"cells_free": int((c == 1).sum()), "cells_occupied": int((c == 2).sum()),
                  "resolution_m": m.cfg.resolution_m, "pose_source": "dead_reckoning(gyro yaw + ultrasonic/time walks)",
                  "units": "m (ultrasonic calibrated 10-76.2 cm; longer ranges unverified)"})
    render(m, trail, run_dir / "room_grid.png")
    (run_dir / "room_grid.json").write_text(json.dumps({"stats": stats, "trail": trail, "grid": c.tolist()}),
                                            encoding="utf-8")
    print(json.dumps(stats, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())

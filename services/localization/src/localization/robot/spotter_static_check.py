"""T8: static spotter accuracy check (no robot motion). 2026-11-30.

The worker is placed BY HAND at a known pose (tape measure). The spotter measures it once; the result is compared
with the tape values and appended to a CSV. The worker distance to the entrance is taken from the tape
(--true-s-cm) so that only the spotter's error is measured, not the worker's own localization.

    python -m localization.robot.spotter_static_check --true-lateral-cm 0 --true-s-cm 45 --label centre
    python -m localization.robot.spotter_static_check --true-lateral-cm 6 --true-s-cm 45 --label right6
    python -m localization.robot.spotter_static_check --summary

Sign: lateral + = worker body centre to the RIGHT of the hopper axis, seen from behind (facing the hopper).
Suggested set: centre, +-3, +-6, +-10 cm, heading +-10 deg, crouched (-15 mm), partly inside the legs.
The worker must be OUT of the line between the spotter and the legs while the axis is being built the first time
(or place it at the staging distance, 45 cm, where it does not hide the legs for an on-axis spotter).
"""
from __future__ import annotations

import argparse
import csv
import json
import time

import numpy as np

from localization.robot.bridge import DATA_DIR

OUT = DATA_DIR / "outputs" / "hopper_run" / "spotter_static"
FIELDS = ["time", "label", "true_lateral_cm", "true_s_cm", "posture", "heading_deg", "e_cm", "err_cm", "conf",
          "n_ok", "width_px", "d_axis_cm", "body_w_est_m", "axis_src", "frames_fps", "photo"]


def summary() -> int:
    p = OUT / "results.csv"
    if not p.exists():
        print("no results yet")
        return 1
    rows = list(csv.DictReader(p.open(encoding="utf-8")))
    errs = [abs(float(r["err_cm"])) for r in rows if r["err_cm"] not in ("", "None")]
    print(f"{len(rows)} placements, {len(errs)} measured")
    for r in rows:
        print(f"  {r['label']:>10}  true {r['true_lateral_cm']:>5} cm  spotter {r['e_cm']:>6} cm  err {r['err_cm']:>6}  "
              f"conf {r['conf']}  ({r['posture']}, heading {r['heading_deg']})")
    if errs:
        print(f"|err| median {np.median(errs):.1f} cm, max {max(errs):.1f} cm, within 2 cm: "
              f"{sum(e <= 2.0 for e in errs)}/{len(errs)}  (target: all within 2 cm — not claimed until measured)")
        ws = [float(r["body_w_est_m"]) for r in rows if r["body_w_est_m"] not in ("", "None")]
        if ws:
            print(f"body_w_m estimate (for depth cross-check): median {np.median(ws):.3f} m")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="spotter_static_check")
    ap.add_argument("--spotter", default="mechdog-02")
    ap.add_argument("--worker", default="mechdog-01")
    ap.add_argument("--true-lateral-cm", type=float)
    ap.add_argument("--true-s-cm", type=float, help="worker body centre -> entrance line, along the axis (tape)")
    ap.add_argument("--label", default="")
    ap.add_argument("--posture", default="stand", choices=("stand", "crouch"))
    ap.add_argument("--heading-deg", type=float, default=0.0, help="placed heading (+ right), for the record")
    ap.add_argument("--frames", type=int, default=4)
    ap.add_argument("--calib-rounds", type=int, default=6, help="axis building rounds (sightings accumulate)")
    ap.add_argument("--summary", action="store_true")
    a = ap.parse_args(argv)
    if a.summary:
        return summary()
    if a.true_lateral_cm is None or a.true_s_cm is None:
        ap.error("--true-lateral-cm and --true-s-cm are required (tape values)")

    from localization.robot.hopper_local import HopperGeometry
    from localization.robot.hopper_spotter import Spotter
    OUT.mkdir(parents=True, exist_ok=True)
    g = HopperGeometry.from_json(DATA_DIR / "outputs" / "hopper_run" / "geometry.json")
    run = OUT / time.strftime("%Y%m%dT%H%M%S")
    run.mkdir()
    sp = Spotter(a.spotter, a.worker, out_dir=run)
    ok, inst = sp.check_identity()
    if not ok:
        print(f"refused: spotter camera {a.spotter} not found ({inst})")
        return 2
    sp.start_stream()
    try:
        c = {}
        for _ in range(a.calib_rounds):
            c = sp.calibrate(g.wall_marker_offset_m, g.wall_to_entrance_m, g.leg_gap_m, frames=4)
            if c.get("ok"):
                break
        print("axis", json.dumps(c, ensure_ascii=False, default=str))
        if not c.get("ok"):
            print("axis not found — move the spotter so both legs (8, 9) are in view, worker not in between")
            return 3
        o = sp.observe(a.true_s_cm / 100, frames=a.frames)
        m = o.extra or {}
        fx = float(sp.K[0, 0])
        d = m.get("d_axis_cm")
        body_w = (m["width_px"] * (d / 100) / fx) if (o.valid and d and m.get("width_px")) else None
        st = sp.stream.stats() if getattr(sp, "stream", None) else {}
        row = {"time": time.strftime("%Y%m%dT%H%M%S"), "label": a.label, "true_lateral_cm": a.true_lateral_cm,
               "true_s_cm": a.true_s_cm, "posture": a.posture, "heading_deg": a.heading_deg,
               "e_cm": round(o.lateral_m * 100, 1) if o.valid else None,
               "err_cm": round(o.lateral_m * 100 - a.true_lateral_cm, 1) if o.valid else None,
               "conf": o.confidence, "n_ok": o.n_frames, "width_px": m.get("width_px"), "d_axis_cm": d,
               "body_w_est_m": None if body_w is None else round(body_w, 3), "axis_src": sp.axis.get("src"),
               "frames_fps": st.get("fps"), "photo": str(run.name)}
        print(json.dumps(row, ensure_ascii=False))
        if not o.valid:
            print("spotter could not measure:", o.reason)
        p = OUT / "results.csv"
        new = not p.exists()
        with p.open("a", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=FIELDS)
            if new:
                w.writeheader()
            w.writerow(row)
        return 0 if o.valid else 4
    finally:
        sp.stop_stream()


if __name__ == "__main__":
    raise SystemExit(main())

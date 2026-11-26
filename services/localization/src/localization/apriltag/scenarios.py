"""SIMULATION: Tests A-F of the AprilTag work order (virtual robot path, virtual SLAM error, virtual markers).

Each scenario builds a SessionData (truth path, distorted reference = "SLAM", marker fixes from a geometric
visibility model, front-sonar ranges to the field walls), then
    * replays it through TagLocalizer            -> Robot Pose Correction result
    * runs MapReestimator on the same session    -> SLAM Map (occupancy) Correction result
and records both separately. Pass criteria are fixed in CRITERIA before running. Everything is SYNTHETIC.

The reference is the CAMERA point (track = camera, lever 0.12 m) like the live SLAM feed.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from localization.apriltag.fusion import FusionConfig, TagLocalizer
from localization.apriltag.geometry import se2_compose, wrap
from localization.apriltag.layout import MarkerLayout
from localization.apriltag.pose import TagFix
from localization.apriltag.reestimate import MapReestimator, RangeObs, SessionData
from localization.apriltag.synth import synthetic_layout
from localization.nav.frames import Sim2

LEVER = (0.12, 0.0)
SONAR = (0.10, 0.0, 0.0)

# Pose-correction errors are measured on the poses the localizer OFFERS for motion (motion_allowed); poses it
# declares "lost" are excluded from the error but counted (motion_allowed_fraction). overconfident_fraction = share of
# offered poses whose error exceeds 3 x the reported std (should stay near 0).
CRITERIA = {
    "A": "position offset 10 cm: fused mean error < 3 cm; map wall error after < 3 cm and < before",
    "B": "frame rotated 8 deg: fused mean error < 3 cm; map wall error after < 3 cm and < before",
    "C": "SLAM scale 0.8 (50 cm walked = 40 cm): scale estimated within 5 % of 1.25 m/unit; map trajectory "
         "error after < 3 cm and < before",
    "D": "accumulating drift (3 deg/m heading, 0.9 scale): fused max error < 10 cm while the uncorrected error "
         "grows > 15 cm; map trajectory error after < before",
    "E": "markers hidden 40 s: std grows, motion stopped (motion_allowed False) during the gap; error < 5 cm "
         "within 10 s after markers return",
    "F": "marker 3 registered 25 cm off + 5 % gross outlier fixes: fused max error < 8 cm once the registration "
         "is bootstrapped (after the first 5 fixes), no marker-3 / outlier fix applied; map correction rejects them",
}


def lawnmower(width=1.2, height=1.8, v=0.085, dt=0.2, margin=0.25, lanes=3, turn_rate=math.radians(11.0)):
    """Truth path (t, x, y, yaw) of base_link: up/down lanes with in-place turns (like the follower's motions)."""
    xs = np.linspace(margin, width - margin, lanes)
    pts = []
    t, yaw = 0.0, math.pi / 2
    x, y = xs[0], margin
    pts.append((t, x, y, yaw))

    def turn_to(target):
        nonlocal t, yaw
        while abs(wrap(target - yaw)) > 1e-3:
            step = max(-turn_rate * dt, min(turn_rate * dt, wrap(target - yaw)))
            yaw = wrap(yaw + step)
            t += dt
            pts.append((t, x, y, yaw))

    def go_to(tx, ty):
        nonlocal t, x, y
        d = math.hypot(tx - x, ty - y)
        n = max(1, int(d / (v * dt)))
        x0, y0 = x, y
        for k in range(1, n + 1):
            x, y = x0 + (tx - x0) * k / n, y0 + (ty - y0) * k / n
            t += dt
            pts.append((t, x, y, yaw))

    up = True
    for i, lx in enumerate(xs):
        if i > 0:
            turn_to(0.0)
            go_to(lx, y)
        turn_to(math.pi / 2 if up else -math.pi / 2)
        go_to(lx, height - margin if up else margin)
        up = not up
    turn_to(math.pi)
    return pts


def cam_point(p):
    return se2_compose(p, (LEVER[0], LEVER[1], 0.0))


def visible_markers(p, layout: MarkerLayout, hfov=math.radians(32.4), max_range=1.5, max_view=math.radians(60)):
    c = cam_point(p)
    out = []
    for m in layout.usable_markers().values():
        mx, my = m.measured["x_m"], m.measured["y_m"]
        dx, dy = mx - c[0], my - c[1]
        r = math.hypot(dx, dy)
        bearing = wrap(math.atan2(dy, dx) - c[2])
        view = abs(wrap(math.atan2(-dy, -dx) - m.facing))  # facing = normal into the field
        if r <= max_range and abs(bearing) <= hfov / 2 * 0.85 and view <= max_view:
            out.append((m.id, r))
    return out


def sonar_range(p, W, H, max_r=1.0):
    s = se2_compose(p, SONAR)
    c, sn = math.cos(s[2]), math.sin(s[2])
    best = math.inf
    for t in ((0 - s[0]) / c if abs(c) > 1e-9 else math.inf, (W - s[0]) / c if abs(c) > 1e-9 else math.inf,
              (0 - s[1]) / sn if abs(sn) > 1e-9 else math.inf, (H - s[1]) / sn if abs(sn) > 1e-9 else math.inf):
        if 0 < t < best:
            best = t
    return best if best <= max_r else None


@dataclass
class Scenario:
    name: str
    ref_sim: Sim2 = field(default_factory=lambda: Sim2(scale=1.0, scale_status="metric"))  # ref -> map truth
    heading_drift_per_m: float = 0.0
    scale_drift: float = 1.0           # reference length / true length (accumulating model)
    hide: tuple | None = None          # (t0, t1) no fixes
    bad_marker: tuple | None = None    # (id, dx, dy) registered offset
    outlier_rate: float = 0.0
    known_scale: float | None = 1.0
    fix_every: int = 5                 # one fix per this many samples when a marker is visible
    seed: int = 0


def build_session(sc: Scenario, layout: MarkerLayout | None = None) -> SessionData:
    lay = layout or synthetic_layout()
    W, H = lay.site.width_m, lay.site.height_m
    rng = np.random.default_rng(sc.seed)
    truth = lawnmower(W, H)
    inv = sc.ref_sim
    # reference = camera point in the ref frame
    refs = []
    acc = None
    for k, p in enumerate(truth):
        c = cam_point(p[1:])
        if sc.heading_drift_per_m or sc.scale_drift != 1.0:
            if acc is None:
                acc = [c[0], c[1], c[2], 0.0]  # accumulated ref pose + distance
                prev = c
            else:
                dx, dy = c[0] - prev[0], c[1] - prev[1]
                d = math.hypot(dx, dy)
                dyaw = wrap(c[2] - prev[2])
                acc[3] += d
                drift = sc.heading_drift_per_m * acc[3]
                # increment expressed in the true heading frame, re-applied in the drifted frame, scaled
                hd = math.atan2(dy, dx) if d > 1e-9 else 0.0
                acc[0] += sc.scale_drift * d * math.cos(hd + drift)
                acc[1] += sc.scale_drift * d * math.sin(hd + drift)
                acc[2] = wrap(acc[2] + dyaw)
                prev = c
            c = (acc[0], acc[1], wrap(acc[2] + sc.heading_drift_per_m * acc[3]))
        # map -> ref via the inverse registration
        x, y = inv.inverse_xy(c[0], c[1])
        refs.append((p[0], x, y, wrap(c[2] - inv.theta), "sim-epoch-0"))
    fixes, ranges = [], []
    for k, p in enumerate(truth):
        t = p[0]
        if k % 5 == 0:
            r = sonar_range(p[1:], W, H)
            if r is not None:
                ranges.append(RangeObs(t, r + float(rng.normal(0, 0.01)), SONAR))
        if k % sc.fix_every or (sc.hide and sc.hide[0] <= t <= sc.hide[1]):
            continue
        vis = visible_markers(p[1:], lay)
        if not vis:
            continue
        mid, rng_m = min(vis, key=lambda v: v[1])
        std = 0.005 + 0.02 * rng_m
        ystd = math.radians(1.0 + 1.5 * rng_m)
        x = p[1] + float(rng.normal(0, std))
        y = p[2] + float(rng.normal(0, std))
        yaw = wrap(p[3] + float(rng.normal(0, ystd)))
        if sc.bad_marker and mid == sc.bad_marker[0]:
            x += sc.bad_marker[1]
            y += sc.bad_marker[2]
        if sc.outlier_rate and rng.random() < sc.outlier_rate:
            x += float(rng.choice([-1, 1]) * rng.uniform(0.3, 0.6))
            y += float(rng.choice([-1, 1]) * rng.uniform(0.3, 0.6))
        base = (x, y, yaw)
        fixes.append(TagFix("sim-01", t, k, f"sim-01-frame-{k:06d}", base, cam_point(base), std, ystd, [mid],
                            "single", 0.3, timestamp_basis="simulated", source="apriltag_simulated"))
    return SessionData("sim-01", refs, fixes, ranges, "camera", LEVER, sc.known_scale,
                       Sim2(scale=1.0, scale_status="metric").to_dict(), [(p[0], p[1], p[2], p[3]) for p in truth],
                       {"scenario": sc.name, "synthetic": True})


def replay_fusion(d: SessionData, cfg: FusionConfig | None = None) -> dict:
    cfg = cfg or FusionConfig(known_scale=d.known_scale, lever_xy=d.lever_xy)
    loc = TagLocalizer(d.robot_id, cfg, clock=lambda: now[0])
    now = [0.0]
    ev = sorted([(r[0], 0, r) for r in d.refs] + [(f.stamp, 1, f) for f in d.fixes], key=lambda e: (e[0], e[1]))
    truth = {round(t[0], 4): t for t in d.truth}
    base0 = Sim2.from_dict(d.initial_sim) if d.initial_sim else None
    rows, results = [], {}
    for t, kind, obj in ev:
        now[0] = t
        if kind == 0:
            loc.on_ref(t, obj[1:4], obj[4])
            tr = truth.get(round(t, 4))
            if tr is None:
                continue
            p = loc.pose(t)
            un = None
            if base0 is not None:
                x, y = base0.apply_xy(obj[1], obj[2])
                c = (x, y, base0.apply_yaw(obj[3]))
                un = loc._to_base(c)
            rows.append({"t": t, "status": p.status, "allowed": p.motion_allowed, "std": p.pos_std_m,
                         "err": None if p.base is None else math.hypot(p.base[0] - tr[1], p.base[1] - tr[2]),
                         "un_err": None if un is None else math.hypot(un[0] - tr[1], un[1] - tr[2])})
        else:
            r = loc.on_fix(obj)
            results[r["result"]] = results.get(r["result"], 0) + 1
    first = next((r["t"] for r in rows if r["err"] is not None), None)
    fix_ts = sorted(f.stamp for f in d.fixes)
    errs = [r["err"] for r in rows if r["err"] is not None]
    ok_rows = [r for r in rows if r["err"] is not None and r["allowed"]]
    errs_ok = [r["err"] for r in ok_rows]
    over = [r for r in ok_rows if r["std"] and r["err"] > 3 * r["std"]]
    un = [r["un_err"] for r in rows if r["un_err"] is not None]
    statuses = {}
    for r in rows:
        statuses[r["status"]] = statuses.get(r["status"], 0) + 1
    return {"rows": rows, "fix_results": results, "first_localized_t": first,
            "fused_err_mean_cm": round(float(np.mean(errs_ok)) * 100, 2) if errs_ok else None,
            "fused_err_max_cm": round(float(np.max(errs_ok)) * 100, 2) if errs_ok else None,
            "all_samples_err_max_cm": round(float(np.max(errs)) * 100, 2) if errs else None,
            "motion_allowed_fraction": round(len(ok_rows) / max(1, len(rows)), 3),
            "overconfident_fraction": round(len(over) / max(1, len(ok_rows)), 4),
            "uncorrected_err_mean_cm": round(float(np.mean(un)) * 100, 2) if un else None,
            "uncorrected_err_max_cm": round(float(np.max(un)) * 100, 2) if un else None,
            "status_counts": statuses, "suspect_markers": sorted(loc.suspect),
            "t_fix5": fix_ts[4] if len(fix_ts) > 4 else None,
            "alignment": loc.align.to_dict() if loc.align else None,
            "events": [e["kind"] for e in loc.events]}


SCENARIOS = {
    "A": Scenario("A", Sim2(tx=0.10, ty=0.0, scale=1.0, scale_status="metric")),
    "B": Scenario("B", Sim2(theta=math.radians(8.0), scale=1.0, scale_status="metric")),
    "C": Scenario("C", Sim2(scale=1.25, scale_status="metric"), known_scale=1.0),
    "D": Scenario("D", heading_drift_per_m=math.radians(3.0), scale_drift=0.9),
    "E": Scenario("E", heading_drift_per_m=math.radians(3.0), scale_drift=0.95, hide=(40.0, 80.0)),
    "F": Scenario("F", Sim2(tx=0.05, ty=-0.03, scale=1.0, scale_status="metric"), bad_marker=(3, 0.25, 0.0),
                  outlier_rate=0.05, seed=3),
}


def run(name: str, layout: MarkerLayout | None = None) -> dict:
    sc = SCENARIOS[name]
    d = build_session(sc, layout)
    fus = replay_fusion(d)
    lay = layout or synthetic_layout()
    rr = MapReestimator(lay.site.width_m, lay.site.height_m).run(d)
    out = {"scenario": name, "criterion": CRITERIA[name], "synthetic": True, "fixes": len(d.fixes),
           "ranges": len(d.ranges), "duration_s": round(d.refs[-1][0], 1),
           "pose_correction": {k: v for k, v in fus.items() if k != "rows"},
           "map_correction": {"ok": rr.ok, "reason": rr.reason, "metrics": rr.metrics,
                              "fixes_rejected": len(rr.fixes_rejected), "fixes_used": len(rr.fixes_used),
                              "alignment_mode": (rr.alignment or {}).get("mode")}}
    out["verdict"] = judge(name, fus, rr)
    out["_rows"] = fus["rows"]
    out["_reestimate"] = rr
    out["_session"] = d
    return out


def judge(name: str, fus: dict, rr) -> dict:
    m = rr.metrics
    pose_ok = map_ok = False
    note = ""
    if name in ("A", "B"):
        pose_ok = (fus["fused_err_mean_cm"] or 99) < 3.0
        map_ok = rr.ok and (m.get("after_wall_err_mean_cm") or 99) < 3.0 and \
            m["after_wall_err_mean_cm"] < (m.get("before_wall_err_mean_cm") or 0)
    elif name == "C":
        s = m.get("scale_m_per_unit")
        a = fus.get("alignment") or {}
        live_s = (a.get("sim") or {}).get("scale")
        pose_ok = live_s is not None and abs(live_s / 1.25 - 1) < 0.05
        map_ok = rr.ok and s is not None and abs(s / 1.25 - 1) < 0.05 and \
            (m.get("after_traj_err_mean_cm") or 99) < 3.0 and m["after_traj_err_mean_cm"] < m["before_traj_err_mean_cm"]
        note = f"live scale {live_s}, map scale {s}"
    elif name == "D":
        pose_ok = (fus["fused_err_max_cm"] or 99) < 10.0 and (fus["uncorrected_err_max_cm"] or 0) > 15.0
        map_ok = rr.ok and m.get("after_traj_err_mean_cm", 99) < m.get("before_traj_err_mean_cm", 0)
    elif name == "E":
        rows = fus["rows"]
        gap = [r for r in rows if 40.0 <= r["t"] <= 80.0]
        stopped = any(not r["allowed"] for r in gap)
        grew = len(gap) > 2 and (gap[-1]["std"] or 0) > (gap[0]["std"] or 0)
        after = [r for r in rows if 80.0 < r["t"] <= 90.0 and r["err"] is not None]
        late = [r for r in rows if 90.0 <= r["t"] <= 100.0 and r["err"] is not None]
        rec = bool(late) and max(r["err"] for r in late) < 0.05
        pose_ok = stopped and grew and rec
        map_ok = rr.ok and m.get("after_traj_err_mean_cm", 99) < m.get("before_traj_err_mean_cm", 0)
        note = f"stopped during gap {stopped}, std grew {grew}, recovered {rec} ({len(after)} samples 80-90 s)"
    elif name == "F":
        t5 = fus.get("t_fix5") or 0.0
        rows = [r for r in fus["rows"] if r["err"] is not None and r["t"] > t5 and r["allowed"]]
        pose_ok = bool(rows) and max(r["err"] for r in rows) < 0.08
        map_ok = rr.ok and len(rr.fixes_rejected) > 0 and m.get("after_wall_err_mean_cm", 99) < 3.0
        note = f"suspect markers {fus['suspect_markers']}, map rejected {len(rr.fixes_rejected)} fixes"
    return {"pose_correction_pass": bool(pose_ok), "map_correction_pass": bool(map_ok), "note": note}


__all__ = ["CRITERIA", "SCENARIOS", "Scenario", "build_session", "replay_fusion", "run", "judge", "lawnmower"]

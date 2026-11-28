"""Marker-fix gate for the marker-only mode (11-28, report 11-27 H-2 / H-3 / H-4).

11-27 run 6: one marker (4) seen at about 1 m gave a STEADY wrong pose (+59 cm in x, +25 deg in yaw) while the robot
stood still, and the fusion took it because the prior was already "lost" (std 24 cm). Between fixes the robot pose
is gyro / time dead reckoning, so the gate checks each fix against that pose:

    H-2  heading: a fix whose yaw differs from the dead-reckoned (gyro) yaw by more than yaw_gate_deg is rejected,
         whatever the prior's uncertainty (the gyro heading over one or two steps is good to a few degrees)
    H-3  jump:    a fix farther than jump_m from the dead-reckoned position is taken only when the frame saw >= 2
         markers, or confirm_n consecutive still fixes agree (agree_m / agree_deg)
    H-4  still:   only fixes from frames taken after the robot stopped (the caller passes those; LivePipeline drops
         frames while a motion runs and for settle_s after it)

No prior (start of the run): the jump rule applies to every fix. Pure functions: no robot, no camera.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from localization.apriltag.geometry import ang_diff


@dataclass
class GateConfig:
    yaw_gate_deg: float = 15.0
    jump_m: float = 0.30
    agree_m: float = 0.05
    agree_deg: float = 5.0
    confirm_n: int = 2
    heading_only: bool = False    # 11-28 operator: marker heights differ; take any fix whose heading agrees (H-2
                                  # only). No jump / confirmation rule; no prior -> the newest fix is taken


@dataclass
class GateResult:
    pose: tuple | None            # (x, y, yaw) accepted base pose, None = keep dead reckoning
    verdict: str                  # near | multi_marker | confirmed | rejected | no_fix
    reason: str
    used: list = field(default_factory=list)       # stamps of the fixes behind the pose
    rejected_yaw: int = 0
    rejected_jump: int = 0
    markers: list = field(default_factory=list)

    def to_dict(self) -> dict:
        return {"pose": None if self.pose is None else [round(self.pose[0], 4), round(self.pose[1], 4),
                                                        round(self.pose[2], 5)],
                "verdict": self.verdict, "reason": self.reason, "n_used": len(self.used),
                "rejected_yaw": self.rejected_yaw, "rejected_jump": self.rejected_jump, "markers": self.markers}


def _mean(fixes) -> tuple:
    x = sum(f.base[0] for f in fixes) / len(fixes)
    y = sum(f.base[1] for f in fixes) / len(fixes)
    yaw = math.atan2(sum(math.sin(f.base[2]) for f in fixes), sum(math.cos(f.base[2]) for f in fixes))
    return x, y, yaw


def _agree(a, b, cfg: GateConfig) -> bool:
    return (math.hypot(a.base[0] - b.base[0], a.base[1] - b.base[1]) <= cfg.agree_m
            and math.degrees(ang_diff(a.base[2], b.base[2])) <= cfg.agree_deg)


def gate_fixes(prior: tuple | None, fixes: list, cfg: GateConfig | None = None) -> GateResult:
    """prior = dead-reckoned (x, y, yaw) or None; fixes = TagFix-like objects (base, marker_ids, stamp), oldest first,
    all from still frames after the last motion."""
    cfg = cfg or GateConfig()
    if not fixes:
        return GateResult(None, "no_fix", "no still marker fix")
    cand, n_yaw = list(fixes), 0
    if prior is not None:
        keep = [f for f in cand if math.degrees(ang_diff(f.base[2], prior[2])) <= cfg.yaw_gate_deg]
        n_yaw = len(cand) - len(keep)
        cand = keep
        if not cand:
            worst = max(math.degrees(ang_diff(f.base[2], prior[2])) for f in fixes)
            return GateResult(None, "rejected", f"heading: all {len(fixes)} fix(es) differ from the gyro heading by "
                                                f"> {cfg.yaw_gate_deg:.0f} deg (up to {worst:.0f} deg)",
                              rejected_yaw=n_yaw, markers=sorted({m for f in fixes for m in f.marker_ids}))
        if cfg.heading_only:
            last = cand[-3:]
            return GateResult(_mean(last), "heading_ok", f"{len(last)} newest fix(es) within {cfg.yaw_gate_deg:.0f} "
                                                         "deg of the gyro heading", [f.stamp for f in last], n_yaw, 0,
                              sorted({m for f in last for m in f.marker_ids}))
        near = [f for f in cand if math.hypot(f.base[0] - prior[0], f.base[1] - prior[1]) <= cfg.jump_m]
        if near:
            return GateResult(_mean(near), "near", f"{len(near)} fix(es) within {cfg.jump_m * 100:.0f} cm of dead "
                                                   "reckoning", [f.stamp for f in near], n_yaw,
                              len(cand) - len(near), sorted({m for f in near for m in f.marker_ids}))
    if prior is None and cfg.heading_only:
        f = cand[-1]
        return GateResult(f.base, "first_fix", "no prior: newest fix taken (heading-only mode)", [f.stamp], 0, 0,
                          sorted(f.marker_ids))
    multi = [f for f in cand if len(set(f.marker_ids)) >= 2]
    if multi:
        return GateResult(_mean(multi), "multi_marker", f"{len(multi)} fix(es) with >= 2 markers",
                          [f.stamp for f in multi], n_yaw, 0, sorted({m for f in multi for m in f.marker_ids}))
    # consecutive agreeing run (the newest one that is long enough)
    best: list = []
    run: list = []
    for f in cand:
        run = run + [f] if run and _agree(run[-1], f, cfg) and all(_agree(g, f, cfg) for g in run) else [f]
        if len(run) >= cfg.confirm_n:
            best = list(run)
    if best:
        return GateResult(_mean(best), "confirmed", f"{len(best)} consecutive still fixes agree within "
                                                    f"{cfg.agree_m * 100:.0f} cm / {cfg.agree_deg:.0f} deg",
                          [f.stamp for f in best], n_yaw, 0, sorted({m for f in best for m in f.marker_ids}))
    what = "jump" if prior is not None else "no prior"
    return GateResult(None, "rejected", f"{what}: {len(cand)} single-marker fix(es) without {cfg.confirm_n} "
                                        "consecutive agreeing ones", rejected_yaw=n_yaw,
                      rejected_jump=len(cand) if prior is not None else 0,
                      markers=sorted({m for f in cand for m in f.marker_ids}))


__all__ = ["GateConfig", "GateResult", "gate_fixes"]

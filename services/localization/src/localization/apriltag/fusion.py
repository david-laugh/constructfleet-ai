"""SLAM / odometry + AprilTag fusion per robot = ROBOT POSE CORRECTION (A).

    pose_map(t) = local  (+)  align( ref(t) )

    ref     drifting relative estimate: SLAM camera point (stella_vslam, arbitrary units, frame key = map file +
            reset epoch) or odometry (metres, nominal scale). Fed continuously (on_ref).
    align   AlignmentEstimator result (alignment.py): ref frame -> map (rotation, translation, scale only when the
            fixes are spread out enough). Refit after every accepted fix.
    local   small SE2 correction in the map frame for what the global registration does not explain (drift that
            grows along the path). Set from each accepted fix: immediately when the robot stands still, in capped
            steps while it moves (no big jumps under a running A* plan).

No EKF / factor graph: the existing pipeline has no sensor fusion to reuse, and the experiments do not yet show
that one is needed. Uncertainty is a simple, documented model: fix std + k_dist x distance + k_rot x rotation +
k_time x time since the last fix.

Fix gating: a fix far from the prediction (> max(jump_gate, 3 sigma)) is NOT applied. It is kept as pending; a
relocalisation is accepted only after confirm_n mutually consistent fixes that include >= confirm_markers distinct
marker ids (a single wrongly registered marker therefore cannot drag the pose) - or when the prediction itself is
already too uncertain to trust. Markers whose fixes keep disagreeing with the fused pose are marked suspect and
ignored until the operator re-measures them (marker health).

Safety: motion_allowed = False when the pose std exceeds stop_std_m / stop_yaw_std_deg, when the SLAM frame was reset
without a new fix, or when nothing has localized the robot yet. PathFollower then has no valid pose and stops.

Robot isolation: one TagLocalizer per robot id; FleetLocalization never mixes observations between robots.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import asdict, dataclass, field

from localization.apriltag.alignment import AlignConfig, AlignmentEstimator, AlignResult, Correspondence
from localization.apriltag.geometry import ang_diff, se2_compose, se2_inv, wrap
from localization.apriltag.pose import TagFix


@dataclass
class FusionConfig:
    track: str = "camera"           # the ref point = camera point (SLAM) | base (odometry)
    lever_xy: tuple = (0.12, 0.0)   # camera position in base_link (x, y) [m] (= rig mount)
    known_scale: float | None = None  # [m per ref unit] when another source knows it (twin sonar, odometry = 1)
    fix_fresh_s: float = 1.0
    ref_stale_s: float = 2.0        # no reference sample for this long (SLAM lost / stopped) -> lost unless a newer fix
    sync_tol_s: float = 0.15        # ref sample needed within this of the fix time (unless the robot stands still)
    still_m: float = 0.01           # ref motion (map metres) below this between the bracketing samples = still
    still_rad: float = math.radians(1.5)
    jump_gate_m: float = 0.15
    jump_gate_deg: float = 15.0
    confirm_n: int = 3
    confirm_markers: int = 2
    confirm_window_s: float = 15.0
    confirm_tol_m: float = 0.05
    confirm_tol_deg: float = 5.0
    max_step_m: float = 0.05        # per fix while moving
    max_step_deg: float = 5.0
    replan_m: float = 0.10          # a correction this large (or a relocalisation) asks the follower to re-check
    k_dist: float = 0.10            # std growth per metre travelled since the last fix
    k_rot: float = 0.02             # ... per radian turned [m/rad]
    k_time: float = 0.002           # ... per second [m/s]
    k_yaw_rot: float = 0.05         # heading std growth per radian turned
    k_yaw_time: float = math.radians(0.2)
    warn_std_m: float = 0.08
    stop_std_m: float = 0.15
    stop_yaw_std_deg: float = 15.0
    warn_no_fix_s: float = 60.0
    health_window: int = 8
    health_bad_m: float = 0.12
    health_min_bad: int = 3
    min_consensus: int = 4          # a registration with this many inliers may veto a new fix
    align: AlignConfig = field(default_factory=lambda: AlignConfig(window_s=25.0))


@dataclass
class FusedPose:
    robot_id: str
    stamp: float | None
    base: tuple | None           # (x, y, yaw) corrected base_link pose in map
    pos_std_m: float | None
    yaw_std_rad: float | None
    status: str                  # unlocalized | tag_fix | tracking | uncertain | lost
    motion_allowed: bool
    reason: str | None
    slam_base: tuple | None      # ref pose through the registration only (no local correction)
    last_fix: dict | None
    last_fix_age_s: float | None
    last_marker_ids: list
    correction_m: float | None   # |corrected - registration-only|
    alignment: dict | None
    warnings: list = field(default_factory=list)

    def to_dict(self) -> dict:
        d = asdict(self)
        for k in ("base", "slam_base"):
            if d[k] is not None:
                d[k] = [round(d[k][0], 4), round(d[k][1], 4), round(d[k][2], 5)]
        return d


class TagLocalizer:
    def __init__(self, robot_id: str, cfg: FusionConfig | None = None, clock=None):
        import time

        self.rid = robot_id
        self.cfg = cfg or FusionConfig()
        self.clock = clock or time.time
        self.aligner = AlignmentEstimator(self.cfg.align)
        self.ref = deque(maxlen=4000)          # (t, x, y, yaw, key)
        self.key: str | None = None
        self.corrs: list[Correspondence] = []
        self.align: AlignResult | None = None
        self.local = (0.0, 0.0, 0.0)
        self.last_fix: TagFix | None = None
        self.last_fix_t: float | None = None
        self.fix_base: tuple | None = None     # fused base pose right after the last accepted fix
        self.fix_ref: tuple | None = None      # ref sample at the last accepted fix (for travelled distance)
        self.fix_std = (math.inf, math.inf)
        self.pending: list[tuple[TagFix, tuple]] = []
        self.health: dict[int, deque] = {}
        self.suspect: set[int] = set()
        self.events: list[dict] = []
        self.counts = {"fix_in": 0, "accepted": 0, "pending": 0, "rejected": 0, "relocalized": 0, "no_sync": 0}
        self.reset_reason: str | None = None

    # ------------------------------------------------------------------ helpers
    def _ev(self, kind: str, **kw) -> dict:
        e = {"t": self.clock(), "robot_id": self.rid, "kind": kind, **kw}
        self.events.append(e)
        self.events = self.events[-200:]
        return e

    def _to_base(self, p):
        """ref-point pose in map -> base pose (subtract the camera lever arm along the heading)."""
        if self.cfg.track != "camera":
            return p
        lx, ly = self.cfg.lever_xy
        c, s = math.cos(p[2]), math.sin(p[2])
        return p[0] - (c * lx - s * ly), p[1] - (s * lx + c * ly), p[2]

    def _to_point(self, base):
        if self.cfg.track != "camera":
            return base
        lx, ly = self.cfg.lever_xy
        c, s = math.cos(base[2]), math.sin(base[2])
        return base[0] + c * lx - s * ly, base[1] + s * lx + c * ly, base[2]

    def _registered(self, r) -> tuple | None:
        """ref sample -> map point through the registration (None when positions are not expressible)."""
        a = self.align
        if a is None or a.sim is None:
            return None
        if not a.has_position:
            return None
        x, y = a.sim.apply_xy(r[0], r[1])
        return x, y, a.sim.apply_yaw(r[2])

    def _ref_at(self, t: float):
        """(ref pose at t, still?) by interpolation, or (None, reason)."""
        pts = [p for p in self.ref if p[4] == self.key]
        if not pts:
            return None, "no reference pose"
        before = [p for p in pts if p[0] <= t]
        after = [p for p in pts if p[0] >= t]
        a = before[-1] if before else None
        b = after[0] if after else None
        if a is None or b is None:
            near = a or b
            if abs(near[0] - t) <= self.cfg.sync_tol_s:
                return (near[1], near[2], near[3]), None
            return None, f"no reference pose within {self.cfg.sync_tol_s:.2f} s of the fix"
        if b[0] - a[0] > 2 * self.cfg.sync_tol_s:
            # a gap around the fix: usable only if the robot did not move across it
            if self._moved(a, b) is False:
                return (a[1], a[2], a[3]), None
            return None, f"reference gap {b[0] - a[0]:.2f} s around the fix while moving"
        f = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
        yaw = wrap(a[3] + f * wrap(b[3] - a[3]))
        return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), yaw), None

    def _scale(self) -> float:
        a = self.align
        if a is not None and a.sim is not None and a.sim.has_scale:
            return a.sim.scale
        return self.cfg.known_scale or 1.0

    def _moved(self, a, b) -> bool:
        d = math.hypot(b[1] - a[1], b[2] - a[2]) * self._scale()
        return d > self.cfg.still_m or ang_diff(a[3], b[3]) > self.cfg.still_rad

    def _still_now(self) -> bool:
        pts = [p for p in self.ref if p[4] == self.key]
        if len(pts) < 2:
            return True
        recent = [p for p in pts if p[0] >= pts[-1][0] - 1.0]
        return not self._moved(recent[0], recent[-1])

    # ------------------------------------------------------------------ inputs
    def on_ref(self, t: float, pose, key: str = "ref") -> None:
        """Relative pose (ref frame) at time t; key = frame identity (a new key = a new, unrelated frame)."""
        if key != self.key:
            if self.key is not None:
                self._ev("ref_frame_reset", old=self.key, new=key)
                self.reset_reason = f"reference frame changed ({self.key} -> {key}): new marker fix needed"
            self.key = key
            self.corrs, self.align, self.local, self.pending = [], None, (0.0, 0.0, 0.0), []
            self.fix_ref = None
            if self.fix_base is not None:
                self.fix_base = None  # the old fix cannot be propagated in the new frame: a new fix is needed
        self.ref.append((float(t), float(pose[0]), float(pose[1]), float(pose[2]), key))

    def note_motion(self, dist_m: float, rot_rad: float, why: str = "motion command") -> bool:
        """A commanded motion the reference may not have seen. Without a live metric registration (SLAM lost / no
        scale) the prediction would otherwise claim the robot stood still with the OLD fix std, and the next fixes
        would be averaged against that (12-01 T1: the fused pose lagged up to 10 cm behind the marker fixes after
        two forward steps). The fix std grows by the commanded motion bound -> the pose is 'lost' / 'uncertain'
        until a new fix, which then replaces the stale prediction. Returns True when applied."""
        pts = [p for p in self.ref if p[4] == self.key]
        ref_live = bool(pts) and self.clock() - pts[-1][0] <= self.cfg.ref_stale_s
        if self.fix_base is None or (ref_live and self.align is not None and self.align.has_position):
            return False
        ps, ys = self.fix_std
        self.fix_std = (ps + abs(dist_m), ys + abs(rot_rad))
        self.moved_since_fix = True
        self._ev("motion_without_reference", why=why, dist_m=round(dist_m, 3), rot_deg=round(math.degrees(rot_rad), 1),
                 std_m=round(self.fix_std[0], 3))
        return True

    def predicted(self, t: float | None = None):
        """(base pose, (pos_std, yaw_std)) predicted at t (default: the latest ref sample)."""
        if t is None:
            pts = [p for p in self.ref if p[4] == self.key]
            r = (pts[-1][1], pts[-1][2], pts[-1][3]) if pts else None
            t = pts[-1][0] if pts else self.clock()
        else:
            r, _ = self._ref_at(t)
        if r is not None:
            reg = self._registered(r)
            if reg is not None:
                return self._to_base(se2_compose(self.local, reg)), self._std(t, r)
        if self.fix_base is not None and (r is None or self.fix_ref is None or not self._moved(
                (0, *self.fix_ref), (0, *r))):
            return self.fix_base, self._std(t, r)  # standing still since the fix (or no ref stream)
        return None, (math.inf, math.inf)

    def _std(self, t, r) -> tuple[float, float]:
        if self.last_fix_t is None:
            return math.inf, math.inf
        ps, ys = self.fix_std
        dt = max(0.0, t - self.last_fix_t)
        dist = rot = 0.0
        if r is not None and self.fix_ref is not None:
            dist = math.hypot(r[0] - self.fix_ref[0], r[1] - self.fix_ref[1]) * self._scale()
            rot = ang_diff(r[2], self.fix_ref[2])
        return (ps + self.cfg.k_dist * dist + self.cfg.k_rot * rot + self.cfg.k_time * dt,
                ys + self.cfg.k_yaw_rot * rot + self.cfg.k_yaw_time * dt)

    def on_fix(self, fix: TagFix) -> dict:
        """Feed one marker fix. Returns {"result": accepted | pending | rejected | relocalized, ...}."""
        self.counts["fix_in"] += 1
        if fix.robot_id != self.rid:
            self.counts["rejected"] += 1
            return {"result": "rejected", "reason": f"fix for {fix.robot_id} fed to {self.rid}"}
        ids = [i for i in fix.marker_ids if i not in self.suspect]
        if not ids:
            self.counts["rejected"] += 1
            return {"result": "rejected", "reason": f"only suspect markers {fix.marker_ids}"}
        r, why = self._ref_at(fix.stamp) if self.ref else (None, "no reference stream")
        if r is None and self.ref and self.key is not None:
            self.counts["no_sync"] += 1
        pred, pstd = self.predicted(fix.stamp) if (r is not None or not self.ref) else (None, (math.inf,) * 2)
        meas = fix.base
        if pred is not None and math.isfinite(pstd[0]):
            d = math.hypot(meas[0] - pred[0], meas[1] - pred[1])
            dyaw = ang_diff(meas[2], pred[2])
            gate = max(self.cfg.jump_gate_m, 3 * math.hypot(pstd[0], fix.pos_std_m))
            gate_yaw = max(math.radians(self.cfg.jump_gate_deg), 3 * math.hypot(pstd[1], fix.yaw_std_rad))
            self._health(fix, d)
            weak_prior = pstd[0] > self.cfg.stop_std_m or math.degrees(pstd[1]) > self.cfg.stop_yaw_std_deg
            if (d > gate or dyaw > gate_yaw) and not weak_prior:
                return self._pending(fix, r, d, dyaw)
        if self.pending and pred is None:
            self.pending = []
        if not self._accept(fix, r, pred, pstd=pstd):
            return {"result": "rejected", "reason": "outlier of the robust SLAM->map registration (consensus of "
                                                    "the previous fixes)", "markers": fix.marker_ids}
        res = "accepted"
        return {"result": res, "sync": why, "error_m": None if pred is None else
                round(math.hypot(meas[0] - pred[0], meas[1] - pred[1]), 4),
                "alignment": self.align.mode if self.align else None}

    def _pending(self, fix: TagFix, r, d, dyaw) -> dict:
        now = fix.stamp
        self.pending = [(f, rr) for f, rr in self.pending if now - f.stamp <= self.cfg.confirm_window_s]
        self.pending.append((fix, r))
        # consistent = same implied correction (fix vs registered ref), robust to motion between the fixes
        def implied(f, rr):
            reg = self._registered(rr) if rr is not None else None
            if reg is None:
                return f.base
            return se2_compose(self._to_point(f.base), se2_inv(reg))

        last = implied(fix, r)
        group = [(f, rr) for f, rr in self.pending
                 if math.hypot(implied(f, rr)[0] - last[0], implied(f, rr)[1] - last[1]) <= self.cfg.confirm_tol_m
                 and math.degrees(ang_diff(implied(f, rr)[2], last[2])) <= self.cfg.confirm_tol_deg]
        markers = {m for f, _ in group for m in f.marker_ids}
        self.counts["pending"] += 1
        if len(group) >= self.cfg.confirm_n and len(markers) >= self.cfg.confirm_markers:
            self.pending = []
            self.counts["relocalized"] += 1
            # the old registration is contradicted by several markers: rebuild it from the confirming fixes
            self.corrs = [Correspondence(f.stamp, rr, self._to_point(f.base), f.pos_std_m, f.yaw_std_rad,
                                         list(f.marker_ids), self.key or "ref")
                          for f, rr in group if rr is not None and f is not fix]
            self.align = None
            self._accept(fix, r, None, relocalize=True)
            self._ev("relocalized", error_m=round(d, 3), error_deg=round(math.degrees(dyaw), 1),
                     markers=sorted(markers), replan=True)
            return {"result": "relocalized", "error_m": round(d, 4), "markers": sorted(markers)}
        self._ev("fix_pending", error_m=round(d, 3), error_deg=round(math.degrees(dyaw), 1),
                 markers=fix.marker_ids, confirm=f"{len(group)}/{self.cfg.confirm_n}",
                 distinct_markers=len(markers))
        return {"result": "pending", "error_m": round(d, 4), "error_deg": round(math.degrees(dyaw), 2),
                "confirm": f"{len(group)}/{self.cfg.confirm_n} fixes, {len(markers)}/{self.cfg.confirm_markers} "
                           "markers"}

    def _health(self, fix: TagFix, d: float) -> None:
        if len(fix.marker_ids) != 1:
            return  # joint fixes cannot blame one marker
        m = fix.marker_ids[0]
        h = self.health.setdefault(m, deque(maxlen=self.cfg.health_window))
        h.append(d)
        bad = sum(1 for v in h if v > self.cfg.health_bad_m)
        if bad >= self.cfg.health_min_bad and bad > len(h) / 2 and m not in self.suspect:
            others_ok = any(len(v) and sorted(v)[len(v) // 2] <= self.cfg.health_bad_m
                            for k, v in self.health.items() if k != m)
            if others_ok:
                self.suspect.add(m)
                self._ev("marker_suspect", marker=m, median_error_m=round(sorted(h)[len(h) // 2], 3),
                         action="ignored until re-measured (layout) - check its position / facing / size")

    def _accept(self, fix: TagFix, r, pred, relocalize: bool = False, pstd=None) -> bool:
        """Apply a fix. The pose update is a variance-weighted blend of prediction and fix (scalar Kalman gain per
        position / heading); the registration uses the raw fix. False = rejected by the registration consensus."""
        meas, ps, ys = fix.base, fix.pos_std_m, fix.yaw_std_rad
        fused = meas
        if pred is not None and pstd is not None and math.isfinite(pstd[0]) and math.isfinite(pstd[1])                 and not relocalize:
            kp = pstd[0] ** 2 / (pstd[0] ** 2 + ps ** 2)
            ky = pstd[1] ** 2 / (pstd[1] ** 2 + ys ** 2)
            fused = (pred[0] + kp * (meas[0] - pred[0]), pred[1] + kp * (meas[1] - pred[1]),
                     wrap(pred[2] + ky * wrap(meas[2] - pred[2])))
            ps = 1.0 / math.sqrt(1.0 / pstd[0] ** 2 + 1.0 / ps ** 2)
            ys = 1.0 / math.sqrt(1.0 / pstd[1] ** 2 + 1.0 / ys ** 2)
        if r is not None:
            reg_old = self._registered(r)
            out_old = se2_compose(self.local, reg_old) if reg_old is not None else None  # output before the fix
            self.corrs.append(Correspondence(fix.stamp, r, self._to_point(meas), fix.pos_std_m, fix.yaw_std_rad,
                                             list(fix.marker_ids), self.key or "ref"))
            prev = self.align
            self.align = self.aligner.fit(self.corrs, self.cfg.known_scale, prev)
            self._registration_health()
            used = self.align.used
            idx = next((k for k, c in enumerate(used) if c is self.corrs[-1]), None)
            if (idx is not None and idx in self.align.outliers and len(self.align.inliers) >= self.cfg.min_consensus
                    and not relocalize):
                self.counts["rejected"] += 1
                self._ev("fix_rejected", why="registration outlier", markers=fix.marker_ids)
                return False
            reg = self._registered(r)
            if reg is not None:
                desired = self._to_point(fused)
                # capped steps only smooth a TRUSTED prediction; a weak one (std > warn) is replaced at once.
                # The cap limits the change of the OUTPUT pose (registration refit + local together).
                weak = pstd is None or not math.isfinite(pstd[0]) or pstd[0] > self.cfg.warn_std_m
                still = self._still_now() or pred is None or relocalize or weak or out_old is None
                out_new = desired if still else self._step(out_old, desired)
                self.local = se2_compose(out_new, se2_inv(reg))
                change = None if out_old is None else math.hypot(out_new[0] - out_old[0], out_new[1] - out_old[1])
                if change is not None and change >= self.cfg.replan_m and not relocalize:
                    self._ev("large_correction", change_m=round(change, 3), replan=True)
        self.counts["accepted"] += 1
        self.last_fix, self.last_fix_t = fix, fix.stamp
        self.fix_ref = r
        self.fix_base = fused
        self.fix_std = (ps, ys)
        self.reset_reason = None
        self.moved_since_fix = False
        return True

    def _registration_health(self) -> None:
        """Markers whose single-marker correspondences are mostly registration outliers -> suspect."""
        a = self.align
        if a is None or len(a.inliers) < self.cfg.min_consensus:
            return
        tally: dict[int, list] = {}
        for i, c in enumerate(a.used):
            if len(c.marker_ids) == 1:
                tally.setdefault(c.marker_ids[0], [0, 0])[1 if i in a.outliers else 0] += 1
        for m, (good, bad) in tally.items():
            others = any(g > 0 for k, (g, _) in tally.items() if k != m)
            if bad >= self.cfg.health_min_bad and bad > good and others and m not in self.suspect:
                self.suspect.add(m)
                self._ev("marker_suspect", marker=m, outliers=bad, inliers=good,
                         action="ignored until re-measured (layout) - check its position / facing / size")

    def _step(self, cur, target):
        dx, dy = target[0] - cur[0], target[1] - cur[1]
        d = math.hypot(dx, dy)
        k = min(1.0, self.cfg.max_step_m / d) if d > 0 else 1.0
        dyaw = wrap(target[2] - cur[2])
        lim = math.radians(self.cfg.max_step_deg)
        return cur[0] + k * dx, cur[1] + k * dy, wrap(cur[2] + max(-lim, min(lim, dyaw)))

    # ------------------------------------------------------------------ output
    def pose(self, now: float | None = None) -> FusedPose:
        now = self.clock() if now is None else now
        warns = []
        pts = [p for p in self.ref if p[4] == self.key]
        r = (pts[-1][1], pts[-1][2], pts[-1][3]) if pts else None
        ref_t = pts[-1][0] if pts else None
        stale = None
        if self.last_fix_t is not None and (ref_t is None or self.last_fix_t > ref_t + self.cfg.sync_tol_s):
            # the newest information is a marker fix (no SLAM sample since): the fix pose, std growing with time
            stamp, base = self.last_fix_t, self.fix_base
            ps, ys = self._std(now, None)
        elif pts:
            stamp = ref_t
            base, (ps, ys) = self.predicted(None)
            if now - ref_t > self.cfg.ref_stale_s:
                stale = f"reference (SLAM) silent for {now - ref_t:.1f} s and no newer marker fix"
        else:
            stamp, base, ps, ys = None, None, math.inf, math.inf
        reg = self._registered(r) if r is not None else None
        slam_base = self._to_base(reg) if reg is not None else None
        age = None if self.last_fix_t is None else now - self.last_fix_t
        if age is not None and age > self.cfg.warn_no_fix_s:
            warns.append(f"no marker fix for {age:.0f} s")
        if self.suspect:
            warns.append(f"suspect markers ignored: {sorted(self.suspect)}")
        if self.align is not None and self.align.mode == "rotation_only":
            warns.append("registration has no scale yet: position between fixes not available")
        if base is None:
            status, reason = ("lost", self.reset_reason) if self.reset_reason else (
                ("unlocalized", "no marker fix yet") if self.last_fix is None else
                ("lost", "moved since the last fix and the reference has no metric registration"))
            return FusedPose(self.rid, stamp, None, None, None, status, False, reason, slam_base,
                             self.last_fix.to_dict() if self.last_fix else None, age,
                             list(self.last_fix.marker_ids) if self.last_fix else [], None,
                             self.align.to_dict() if self.align else None, warns)
        if stale:
            status, reason = "lost", stale
        elif age is not None and age <= self.cfg.fix_fresh_s and not getattr(self, "moved_since_fix", False):
            status, reason = "tag_fix", None
        elif ps <= self.cfg.warn_std_m:
            status, reason = "tracking", None
        elif ps <= self.cfg.stop_std_m and math.degrees(ys) <= self.cfg.stop_yaw_std_deg:
            status, reason = "uncertain", f"position std {ps * 100:.1f} cm > warn {self.cfg.warn_std_m * 100:.0f} cm"
        else:
            status, reason = "lost", (f"position std {ps * 100:.1f} cm / heading std {math.degrees(ys):.1f} deg "
                                      "beyond the safety limit: autonomous motion stopped")
        allowed = status in ("tag_fix", "tracking", "uncertain")
        corr = None if slam_base is None else math.hypot(base[0] - slam_base[0], base[1] - slam_base[1])
        return FusedPose(self.rid, stamp, base, ps, ys, status, allowed, reason, slam_base,
                         self.last_fix.to_dict() if self.last_fix else None, age,
                         list(self.last_fix.marker_ids) if self.last_fix else [], corr,
                         self.align.to_dict() if self.align else None, warns)

    def status(self) -> dict:
        p = self.pose()
        return {**p.to_dict(), "counts": dict(self.counts), "suspect_markers": sorted(self.suspect),
                "pending": len(self.pending), "correspondences": len(self.corrs),
                "events": self.events[-20:]}


class FleetLocalization:
    """One TagLocalizer per robot. Observations are routed by robot_id only; nothing is shared but the layout."""

    def __init__(self, cfg_for=None, clock=None):
        self.cfg_for = cfg_for or (lambda rid: FusionConfig())
        self.clock = clock
        self.robots: dict[str, TagLocalizer] = {}

    def get(self, robot_id: str) -> TagLocalizer:
        if robot_id not in self.robots:
            self.robots[robot_id] = TagLocalizer(robot_id, self.cfg_for(robot_id), self.clock)
        return self.robots[robot_id]

    def on_ref(self, robot_id: str, t: float, pose, key: str = "ref") -> None:
        self.get(robot_id).on_ref(t, pose, key)

    def on_fix(self, fix: TagFix) -> dict:
        return self.get(fix.robot_id).on_fix(fix)

    def poses(self) -> dict:
        return {rid: loc.pose().to_dict() for rid, loc in self.robots.items()}


__all__ = ["FusionConfig", "FusedPose", "TagLocalizer", "FleetLocalization"]

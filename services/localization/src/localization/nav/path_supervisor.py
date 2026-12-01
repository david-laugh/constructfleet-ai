"""Path supervisor for hybrid navigation: MAPPO drives, an A* reference path on the SHARED map guides and recovers.

Robot- / mission-independent: it only sees an AgentView-like object (pose, loc status, goal, teammates, time) and a
reference polyline in the world frame. It never sends a motion command; it returns a mode + the measurements, and
the controller (controllers.HybridNavigationController) turns that into ONE decision per robot.

Measurements (all against the reference polyline, by projection onto its segments, not nearest waypoint):
    cross-track error   shortest distance to the polyline
    path progress s     arc length of the projection (going back along the path is visible as s decreasing)
    remaining           reference length - s (goal progress along the path)
    movement            pose change in the stall window
    detour ratio        travelled / reference length (only judged after detour_min_travel_m)
Stagnation causes (a normal wait is NOT a policy failure):
    arrived | pose_lost | no_path | safety_wait (last decision vetoed by the safety layer) |
    yield (a teammate within yield_radius_m) | policy_stall (none of the above)
Modes: NORMAL -> GUIDED -> RECOVERY -> SAFETY_STOP, with hysteresis (exit threshold below the entry threshold and a
minimum hold time), see `PathSupervisor.update`.
"""

from __future__ import annotations

import json
import math
from collections import deque
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path

MODES = ("NORMAL", "GUIDED", "RECOVERY", "SAFETY_STOP")
CAUSES = ("arrived", "pose_lost", "no_path", "safety_wait", "yield", "policy_stall")
DEFAULT_CONFIG = Path(__file__).resolve().parents[3] / "config" / "navigation" / "hybrid.v1.json"


@dataclass
class HybridConfig:
    guided_xte_m: float = 0.10
    guided_exit_xte_m: float = 0.06
    recovery_xte_m: float = 0.20
    stall_window_s: float = 6.0
    astar_on_policy_stop: bool = True      # MAPPO says STOP before the goal (no safety reason) -> take the A* step now
    astar_on_stop_clear_m: float = 0.8     # ... only when no other (not arrived) robot is closer than this
    stall_progress_m: float = 0.05
    min_mode_hold_s: float = 2.0
    guided_max_s: float = 10.0
    recovery_max_s: float = 12.0
    recovery_rejoin_progress_m: float = 0.10
    max_recoveries: int = 3
    detour_ratio_guided: float = 1.8
    detour_min_travel_m: float = 0.30
    pose_lost_stop_s: float = 4.0
    yield_radius_m: float = 0.40
    guided_lookahead_m: float = 0.25
    guided_min_gain_m: float = 0.005
    replan_on_map_version: bool = True
    yield_deadlock_s: float = 4.0        # both robots waiting on each other this long -> arbitration
    yield_retreat_search_m: float = 0.70  # the lower-priority robot looks for a side spot this far
    yield_retreat_clear_m: float = 0.40   # ... at least this far from the other robot's reference path
    yield_release_m: float = 0.55         # resume when the other robot is this far away (or arrived)
    yield_wait_max_s: float = 25.0
    pre_action_safety: bool = True       # nav/motion_safety.PreActionSafety before every action
    passage_leases: bool = True          # nav/passage.PassageManager: one robot at a time in a single-lane passage
    passage_keepout_m: float = 0.30      # a non-holder keeps its body centre this far from a held passage
    bump_min_move_m: float = 0.02        # a forward step that moved less than this = contact ahead
    bump_block_s: float = 8.0            # no forward for this long after a contact

    @classmethod
    def load(cls, path: str | Path | None = None) -> "HybridConfig":
        p = Path(path) if path else DEFAULT_CONFIG
        if not p.is_file():
            return cls()
        d = json.loads(p.read_text(encoding="utf-8"))
        names = {f.name for f in fields(cls)}
        extra = set(d) - names - {"schema", "note"}
        if extra:
            raise ValueError(f"{p}: unknown keys {sorted(extra)}")
        return cls(**{k: v for k, v in d.items() if k in names})

    def to_dict(self) -> dict:
        return asdict(self)


# ------------------------------------------------------------------------------------------------- reference path
@dataclass
class ReferencePath:
    """A* reference in the world frame. `version` = shared map version it was planned on."""
    robot_id: str
    goal: tuple
    waypoints: list
    version: int | None
    planned_t: float
    valid: bool = True
    reason: str | None = None
    cum: list = field(default_factory=list)

    def __post_init__(self):
        self.cum = [0.0]
        for a, b in zip(self.waypoints, self.waypoints[1:]):
            self.cum.append(self.cum[-1] + math.dist(a, b))

    @property
    def length_m(self) -> float:
        return self.cum[-1] if self.cum else 0.0

    def project(self, xy) -> tuple[float, float]:
        """-> (cross-track error, arc length s of the projection)."""
        if not self.valid or not self.waypoints:
            return math.inf, 0.0
        if len(self.waypoints) == 1:
            return math.dist(self.waypoints[0], xy), 0.0
        best = (math.inf, 0.0)
        px, py = xy
        for i, (a, b) in enumerate(zip(self.waypoints, self.waypoints[1:])):
            ax, ay = a
            dx, dy = b[0] - ax, b[1] - ay
            L2 = dx * dx + dy * dy
            t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
            qx, qy = ax + t * dx, ay + t * dy
            d = math.hypot(px - qx, py - qy)
            if d < best[0] - 1e-9:
                best = (d, self.cum[i] + t * math.sqrt(L2))
        return best

    def point_at(self, s: float) -> tuple[float, float]:
        s = max(0.0, min(self.length_m, s))
        for i in range(len(self.waypoints) - 1):
            if self.cum[i + 1] >= s:
                a, b = self.waypoints[i], self.waypoints[i + 1]
                seg = self.cum[i + 1] - self.cum[i]
                t = 0.0 if seg < 1e-9 else (s - self.cum[i]) / seg
                return a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
        return tuple(self.waypoints[-1])

    def cost(self, xy, w_xte: float = 1.0) -> float:
        """Remaining reference length from the projection + weighted cross-track error (smaller = better)."""
        e, s = self.project(xy)
        return (self.length_m - s) + w_xte * e


# ------------------------------------------------------------------------------------------------- supervisor
@dataclass
class RobotSupervision:
    mode: str = "NORMAL"
    since_t: float = 0.0
    hist: deque = field(default_factory=lambda: deque(maxlen=400))   # (t, x, y, s, remaining)
    travelled_m: float = 0.0
    last_xy: tuple | None = None
    recoveries: int = 0
    recovery_start_s: float | None = None
    pose_lost_since: float | None = None
    last_veto: str | None = None
    terminal: str | None = None
    max_xte_m: float = 0.0
    transitions: list = field(default_factory=list)
    stall_counts: dict = field(default_factory=lambda: {c: 0 for c in CAUSES})
    mode_time_s: dict = field(default_factory=lambda: {m: 0.0 for m in MODES})
    last_t: float | None = None
    stalled_cause: str | None = None
    blocked_by_mate: str | None = None


class PathSupervisor:
    def __init__(self, cfg: HybridConfig | None = None):
        self.cfg = cfg or HybridConfig()
        self.r: dict[str, RobotSupervision] = {}

    def state(self, rid: str) -> RobotSupervision:
        return self.r.setdefault(rid, RobotSupervision())

    def note_veto(self, rid: str, reason: str | None) -> None:
        self.state(rid).last_veto = reason

    def _go(self, st: RobotSupervision, mode: str, t: float, why: str) -> None:
        if st.mode != mode:
            st.transitions.append({"t": round(t, 2), "from": st.mode, "to": mode, "why": why})
            st.mode, st.since_t = mode, t
            if mode == "RECOVERY":
                st.recoveries += 1
                st.recovery_start_s = None

    def _window(self, st, t):
        w = [h for h in st.hist if h[0] >= t - self.cfg.stall_window_s]
        return w if len(w) >= 2 and (w[-1][0] - w[0][0]) >= 0.8 * self.cfg.stall_window_s else None

    def cause(self, v, st, ref) -> str:
        if v.arrived:
            return "arrived"
        if v.pose is None or v.loc_status not in ("localized", "degraded"):
            return "pose_lost"
        if ref is None or not ref.valid:
            return "no_path"
        if st.blocked_by_mate:                    # the pre-action check refused motions because of a teammate
            return "yield"
        for tm in (v.teammates or {}).values():   # a teammate in the way first: vetoes there are mutual blocking
            p = tm.get("pose")
            if p is not None and not tm.get("arrived") and math.dist(p[:2], v.pose[:2]) < self.cfg.yield_radius_m:
                return "yield"
        if st.last_veto:
            return "safety_wait"
        return "policy_stall"

    def update(self, v, ref: ReferencePath | None) -> dict:
        """One decision step for robot v.robot_id. Returns {"mode", "xte", "s", "remaining", "stall", ...}."""
        c = self.cfg
        rid, t = v.robot_id, float(v.t)
        st = self.state(rid)
        if st.last_t is not None:
            st.mode_time_s[st.mode] += max(0.0, t - st.last_t)
        st.last_t = t
        out = {"mode": st.mode}
        if st.terminal:
            out.update(mode="SAFETY_STOP", why=st.terminal)
            return out
        if v.arrived:
            out["why"] = "arrived"
            return out
        # pose
        if v.pose is None or v.loc_status not in ("localized", "degraded"):
            st.pose_lost_since = st.pose_lost_since if st.pose_lost_since is not None else t
            if t - st.pose_lost_since >= c.pose_lost_stop_s:
                self._go(st, "SAFETY_STOP", t, "pose lost")
            out.update(mode="SAFETY_STOP", why=f"pose {v.loc_status}")   # never move without a pose
            return out
        if st.pose_lost_since is not None:
            st.pose_lost_since = None
            if st.mode == "SAFETY_STOP":
                self._go(st, "NORMAL", t, "pose back")
        xy = tuple(v.pose[:2])
        if st.last_xy is not None:
            st.travelled_m += math.dist(st.last_xy, xy)
        st.last_xy = xy
        if ref is None or not ref.valid:
            self._go(st, "SAFETY_STOP", t, f"no reference path ({None if ref is None else ref.reason})")
            out.update(mode="SAFETY_STOP", why="no_path")
            st.terminal = None   # a new map / goal may give a path again (controller re-plans)
            return out
        e, s = ref.project(xy)
        rem = ref.length_m - s
        st.max_xte_m = max(st.max_xte_m, e)
        st.hist.append((t, xy[0], xy[1], s, rem))
        w = self._window(st, t)
        moved = progress = None
        stalled = False
        if w:
            moved = math.dist(w[0][1:3], w[-1][1:3])
            progress = w[0][4] - w[-1][4]
            stalled = progress < c.stall_progress_m
        cause = self.cause(v, st, ref) if stalled else None
        if stalled and cause != st.stalled_cause:
            st.stall_counts[cause] += 1
        st.stalled_cause = cause
        detour = st.travelled_m / max(ref.length_m, 1e-6) if st.travelled_m >= c.detour_min_travel_m else None
        held = (t - st.since_t) >= c.min_mode_hold_s
        # a stall the policy can fix: its own (policy_stall) or the same action vetoed again and again by the safety
        # layer (safety_wait). Waiting for a teammate (yield), pose loss and no path are not escalated here.
        policy_stall = stalled and cause in ("policy_stall", "safety_wait")
        # ---- transitions
        if st.mode == "NORMAL":
            if e >= c.recovery_xte_m:
                self._go(st, "RECOVERY", t, f"xte {e:.2f} m")
            elif e >= c.guided_xte_m or policy_stall or (detour is not None and detour > c.detour_ratio_guided
                                                         and progress is not None and progress < c.stall_progress_m):
                self._go(st, "GUIDED", t, "xte" if e >= c.guided_xte_m else ("stall" if policy_stall else "detour"))
        elif st.mode == "GUIDED":
            if e >= c.recovery_xte_m:
                self._go(st, "RECOVERY", t, f"xte {e:.2f} m")
            elif held and (t - st.since_t) >= c.guided_max_s and policy_stall:
                self._go(st, "RECOVERY", t, "stall persists in GUIDED")
            elif held and e <= c.guided_exit_xte_m and progress is not None and progress >= c.stall_progress_m:
                self._go(st, "NORMAL", t, "progress resumed")
        elif st.mode == "RECOVERY":
            if st.recoveries > c.max_recoveries:
                st.terminal = "recovery limit"
                self._go(st, "SAFETY_STOP", t, "recovery limit")
            else:
                if st.recovery_start_s is None:
                    st.recovery_start_s = s
                gained = s - st.recovery_start_s
                if held and e <= c.guided_exit_xte_m and gained >= c.recovery_rejoin_progress_m:
                    self._go(st, "NORMAL", t, "rejoined reference")
                elif (t - st.since_t) >= c.recovery_max_s:
                    if st.recoveries >= c.max_recoveries:
                        st.terminal = "recovery failed"
                        self._go(st, "SAFETY_STOP", t, "recovery failed")
                    else:
                        self._go(st, "GUIDED", t, "recovery time up")
        elif st.mode == "SAFETY_STOP" and not st.terminal:
            self._go(st, "NORMAL", t, "path available again")
        st.last_veto = None
        out.update(mode=st.mode, xte=round(e, 3), s=round(s, 3), remaining=round(rem, 3),
                   moved=None if moved is None else round(moved, 3), progress=None if progress is None else round(progress, 3),
                   stall=cause, detour=None if detour is None else round(detour, 2))
        return out

    def summary(self, rid: str) -> dict:
        st = self.state(rid)
        return {"mode": st.mode, "terminal": st.terminal, "recoveries": st.recoveries,
                "guided_entries": sum(1 for x in st.transitions if x["to"] == "GUIDED"),
                "safety_stops": sum(1 for x in st.transitions if x["to"] == "SAFETY_STOP"),
                "max_xte_m": round(st.max_xte_m, 3), "stall_counts": dict(st.stall_counts),
                "mode_time_s": {k: round(v, 1) for k, v in st.mode_time_s.items()},
                "transitions": st.transitions[-20:]}


__all__ = ["MODES", "CAUSES", "HybridConfig", "ReferencePath", "PathSupervisor"]

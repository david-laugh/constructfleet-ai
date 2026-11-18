"""Shared World Model (Part B): fuse the robots' local observations into one shared map + robot state table.

NOT a learned model: a data structure + update rules. Inputs arrive ONLY as messages (local-observation.v1,
robot-pose.v1, navigation-status.v1, nav requests, site-blueprint.v1); it never reads a robot's internal map.

Layers (all on the NavGrid of the current blueprint, map frame):
    static     blueprint obstacles / objects / keep-out (NavGrid). Observations never clear them; an observation of
               free floor on a static obstacle is counted as `static_contradictions` (blueprint may be outdated).
    state      observed floor: UNKNOWN / FREE / OCCUPIED (dynamic obstacle) / CONFLICT (robots disagree)
    provenance per cell: time + robot of the last occupied / free claim, observation id, confidence, first seen
Planning view  NavGrid copy whose `observed` layer = OCCUPIED | CONFLICT (inflated like any obstacle) + unknown mask
               (A* treats unknown as passable with a penalty). Same function for the central model and the robots.

Fusion rules (FusionPolicy, all thresholds are test-visible settings):
    message      reject: unknown schema, other map_id / map_version, frame != map, other grid definition,
                 duplicate observation_id, older than max_obs_age_s, from the future, observer not localized,
                 confidence < min_confidence (recorded in history, map unchanged)
    cell, any    an observation OLDER than the cell's newest claim never overwrites it
    -> OCCUPIED  immediately (conservative) unless a DIFFERENT robot saw it free within conflict_window_s -> CONFLICT
    -> FREE      unknown -> free immediately; occupied / conflict -> free only after `clear_confirmations` newer free
                 observations (a single "it's gone" does not clear an obstacle). A different robot's free claim within
                 conflict_window_s of an occupied claim -> CONFLICT
    CONFLICT     blocks planning (never treated as free), listed with both claims, needs re-observation; a newer
                 occupied claim resolves it to OCCUPIED, `clear_confirmations` newer free claims to FREE
    expiry       dynamic obstacle not re-seen for dynamic_stale_after_s -> needs_reobservation (still blocking);
                 after dynamic_expire_after_s -> UNKNOWN (never directly FREE). Free not re-seen for
                 free_expire_after_s -> UNKNOWN. CONFLICT does not expire.
    version      shared_map_version += 1 whenever the state layer changes
"""

from __future__ import annotations

import copy
import itertools
import time
from collections import deque
from dataclasses import asdict, dataclass, field
from datetime import datetime
from typing import Callable

import numpy as np

from localization.common import utc_iso

from . import messages as M
from .astar import AStarConfig, plan_on_grid
from .blueprint import Blueprint
from .grid import NavGrid, PlanResult, _decode, _encode
from .mapf import RobotNavState
from .observation import CONFLICT, FREE, OCCUPIED, SCHEMA, STATE_NAMES, UNKNOWN, cells_from_message, clusters

WORLD_SCHEMA = "shared-world.v1"
EVENT_SCHEMA = "shared-world-event.v1"
USABLE_LOC = ("localized", "degraded")

Publisher = Callable[[str, dict, int, bool], None]


def parse_iso(s: str) -> float:
    return datetime.fromisoformat(s.replace("Z", "+00:00")).timestamp()


@dataclass
class FusionPolicy:
    max_obs_age_s: float = 5.0
    max_future_s: float = 1.0
    conflict_window_s: float = 2.0
    clear_confirmations: int = 2
    dynamic_stale_after_s: float = 15.0
    dynamic_expire_after_s: float = 60.0
    free_expire_after_s: float = 30.0
    min_confidence: float = 0.5
    require_localized_observer: bool = True
    pose_stale_after_s: float = 2.0
    history_limit: int = 500
    max_conflicts_listed: int = 200


@dataclass
class RobotState:
    robot_id: str
    pose: dict | None = None  # {x_m, y_m, heading_rad} in the map frame
    localization_status: str = "unknown"
    pose_source: str | None = None
    pose_stamp: float | None = None
    last_seen: float | None = None  # receive time of the last message from / about this robot
    map_consistent: bool | None = None
    map_issue: str | None = None
    current_goal: dict | None = None
    navigation_status: str | None = None
    nav_reason: str | None = None
    last_observation_id: str | None = None
    last_observation_time: float | None = None
    observations_accepted: int = 0
    observations_rejected: int = 0
    last_rejection: str | None = None

    def to_dict(self, now: float, stale_s: float) -> dict:
        d = asdict(self)
        d["pose_stale"] = self.pose_stamp is None or now - self.pose_stamp > stale_s
        d["last_seen"] = utc_iso(self.last_seen)
        d["pose_timestamp"] = utc_iso(d.pop("pose_stamp"))
        d["last_observation_time"] = utc_iso(self.last_observation_time)
        return d


class SharedWorldModel:
    def __init__(self, policy: FusionPolicy | None = None, clock=time.time, publisher: Publisher | None = None,
                 grid_cfg=None, astar: AStarConfig | None = None):
        self.policy = policy or FusionPolicy()
        self.clock = clock
        self.publisher = publisher
        self.grid_cfg = grid_cfg
        self.astar = astar or AStarConfig()
        self.base: NavGrid | None = None
        self.robots: dict[str, RobotState] = {}
        self.history: deque = deque(maxlen=self.policy.history_limit)
        self.seen_ids: set[str] = set()
        self.shared_map_version = 0
        self.static_contradictions = 0
        self.counters = {"accepted": 0, "rejected": 0, "duplicates": 0, "cells_applied": 0, "cells_older_ignored": 0,
                         "conflicts_detected": 0, "obstacles_cleared": 0, "expired_occupied": 0, "expired_free": 0}
        self._robot_idx: dict[str, int] = {}
        self._evt = itertools.count(1)

    # ------------------------------------------------------------------ map
    def set_blueprint(self, bp: Blueprint) -> dict:
        """Same frame (map id + size): keep observations, take the new version. Other frame: start over."""
        keep = self.base is not None and self.base.bp.frame_signature() == bp.frame_signature()
        if keep:
            self.base.apply_blueprint(bp)
        else:
            self.base = NavGrid(bp, self.grid_cfg) if self.grid_cfg else NavGrid(bp)
            shp = (self.base.ny, self.base.nx)
            self.state = np.full(shp, UNKNOWN, np.uint8)
            self.t_occ = np.full(shp, -np.inf)
            self.t_free = np.full(shp, -np.inf)
            self.t_state = np.full(shp, -np.inf)
            self.first_seen = np.full(shp, np.nan)
            self.src_occ = np.full(shp, -1, np.int16)
            self.src_free = np.full(shp, -1, np.int16)
            self.free_confirm = np.zeros(shp, np.int16)
            self.oid_occ = np.full(shp, None, object)  # observation id of the newest occupied / free claim
            self.oid_free = np.full(shp, None, object)
            self.conf = np.zeros(shp, np.float32)
            self.claims: dict[tuple[int, int], list[dict]] = {}
            self.conflict_since: dict[tuple[int, int], float] = {}
        self._bump()
        return {"kept_observations": keep, "map_id": bp.map_id, "map_version": bp.map_version}

    def handle_blueprint_message(self, msg: dict) -> dict:
        from .blueprint import parse_blueprint

        return self.set_blueprint(parse_blueprint(msg))

    def _ridx(self, rid: str) -> int:
        return self._robot_idx.setdefault(rid, len(self._robot_idx))

    def _rid(self, idx: int) -> str | None:
        for k, v in self._robot_idx.items():
            if v == idx:
                return k
        return None

    def robot(self, rid: str) -> RobotState:
        return self.robots.setdefault(rid, RobotState(rid))

    def _bump(self):
        self.shared_map_version += 1

    # ------------------------------------------------------------------ observations
    def _check(self, msg: dict, now: float) -> tuple[str | None, str | None, float | None]:
        p = self.policy
        if msg.get("schema_version") != SCHEMA:
            return "BAD_SCHEMA", f"schema_version {msg.get('schema_version')!r}", None
        if self.base is None:
            return "NO_MAP", "no blueprint loaded", None
        bp = self.base.bp
        if msg.get("map_id") != bp.map_id or msg.get("map_version") != bp.map_version:
            return ("MAP_MISMATCH", f"observation for {msg.get('map_id')} v{msg.get('map_version')}, shared map is "
                                    f"{bp.map_id} v{bp.map_version}", None)
        if msg.get("frame_id") != "map":
            return "FRAME_MISMATCH", f"frame_id {msg.get('frame_id')!r} (cells must be in the map frame)", None
        if (msg.get("resolution_m") != self.base.cfg.resolution_m
                or list(msg.get("grid_size") or []) != [self.base.ny, self.base.nx]):
            return ("GRID_MISMATCH", f"grid {msg.get('grid_size')} @ {msg.get('resolution_m')} m, shared grid "
                                     f"{[self.base.ny, self.base.nx]} @ {self.base.cfg.resolution_m} m", None)
        oid = msg.get("observation_id")
        if not oid:
            return "BAD_SCHEMA", "observation_id missing", None
        if oid in self.seen_ids:
            return "DUPLICATE", f"{oid} already applied", None
        try:
            t = parse_iso(msg["timestamp"])
        except (KeyError, TypeError, ValueError):
            return "BAD_SCHEMA", "timestamp missing / not ISO 8601", None
        if now - t > p.max_obs_age_s:
            return "STALE", f"observation is {now - t:.1f} s old (> {p.max_obs_age_s} s)", t
        if t - now > p.max_future_s:
            return "FUTURE", f"timestamp {t - now:.1f} s in the future (clock skew?)", t
        op = msg.get("observer_pose") or {}
        if p.require_localized_observer and (op.get("localization_status") not in USABLE_LOC
                                             or op.get("x_m") is None):
            return ("UNLOCALIZED_OBSERVER", f"observer pose is {op.get('localization_status')}: cells cannot be "
                                            "trusted in the map frame", t)
        if float(msg.get("confidence", 0.0)) < p.min_confidence:
            return "LOW_CONFIDENCE", f"confidence {msg.get('confidence')} < {p.min_confidence}", t
        return None, None, t

    def handle_observation(self, msg: dict) -> dict:
        now = self.clock()
        rid = msg.get("robot_id", "unknown")
        rs = self.robot(rid)
        rs.last_seen = now
        code, reason, t = self._check(msg, now)
        oid = msg.get("observation_id")
        rec = {"observation_id": oid, "robot_id": rid, "timestamp": msg.get("timestamp"), "received": utc_iso(now),
               "source": msg.get("source"), "confidence": msg.get("confidence"),
               "observer_pose": msg.get("observer_pose"),
               "n_free": len((msg.get("cells") or {}).get("free", [])),
               "n_occupied": len((msg.get("cells") or {}).get("occupied", []))}
        if code is not None:
            if code == "DUPLICATE":
                self.counters["duplicates"] += 1
            self.counters["rejected"] += 1
            rs.observations_rejected += 1
            rs.last_rejection = f"{code}: {reason}"
            self.history.append({**rec, "accepted": False, "error_code": code, "reason": reason})
            res = {"accepted": False, "error_code": code, "reason": reason, "observation_id": oid,
                   "shared_map_version": self.shared_map_version}
            self._event("observation_rejected", rid, res)
            return res
        self.seen_ids.add(oid)
        ri = self._ridx(rid)
        conf = float(msg.get("confidence", 1.0))
        before = self.state.copy()
        stats = {"applied": 0, "older_ignored": 0, "new_conflicts": 0, "cleared": 0, "static_confirmed": 0,
                 "static_contradicted": 0, "pending_clear": 0}
        for cell, st in cells_from_message(msg).items():
            if not (0 <= cell[0] < self.base.ny and 0 <= cell[1] < self.base.nx):
                continue
            self._apply_cell(cell, st, t, ri, rid, oid, conf, stats)
        changed = int((before != self.state).sum())
        self.counters["accepted"] += 1
        self.counters["cells_applied"] += stats["applied"]
        self.counters["cells_older_ignored"] += stats["older_ignored"]
        self.counters["conflicts_detected"] += stats["new_conflicts"]
        self.counters["obstacles_cleared"] += stats["cleared"]
        rs.observations_accepted += 1
        rs.last_observation_id, rs.last_observation_time = oid, t
        if changed:
            self._bump()
        self.history.append({**rec, "accepted": True, "cells_changed": changed, **stats,
                             "shared_map_version": self.shared_map_version})
        res = {"accepted": True, "error_code": None, "reason": None, "observation_id": oid, "cells_changed": changed,
               **stats, "shared_map_version": self.shared_map_version}
        self._event("observation_applied", rid, res)
        if stats["new_conflicts"]:
            self._event("conflict_detected", rid, {"observation_id": oid, "cells": stats["new_conflicts"],
                                                    "shared_map_version": self.shared_map_version})
        if changed:
            self.publish_world()
        return res

    def _claim(self, cell, rid, oid, st, t):
        lst = self.claims.setdefault(cell, [])
        lst.append({"robot_id": rid, "observation_id": oid, "state": STATE_NAMES[st], "timestamp": utc_iso(t)})
        del lst[:-6]

    def _apply_cell(self, cell, st, t, ri, rid, oid, conf, stats):
        p = self.policy
        if self.base.static[cell]:
            stats["static_confirmed" if st == OCCUPIED else "static_contradicted"] += 1
            if st == FREE:
                self.static_contradictions += 1
            return
        cur = int(self.state[cell])
        if st == OCCUPIED:
            contra = (self.src_free[cell] >= 0 and self.src_free[cell] != ri
                      and abs(t - self.t_free[cell]) <= p.conflict_window_s)
            if cur == FREE and contra:
                return self._to_conflict(cell, t, rid, oid, st, conf, stats)
            if t < self.t_state[cell] and not (cur == CONFLICT):
                stats["older_ignored"] += 1
                return
            if cur == CONFLICT and t <= self.conflict_since.get(cell, -np.inf):
                stats["older_ignored"] += 1
                return
            if t >= self.t_occ[cell]:
                self.t_occ[cell], self.src_occ[cell], self.oid_occ[cell] = t, ri, oid
            if cur != OCCUPIED:
                self.first_seen[cell] = t
            self.conflict_since.pop(cell, None)
            self.state[cell] = OCCUPIED
            self.t_state[cell] = max(self.t_state[cell], t)
            self.free_confirm[cell] = 0
            self.conf[cell] = conf
            self._claim(cell, rid, oid, st, t)
            stats["applied"] += 1
            return
        # st == FREE
        if cur in (UNKNOWN, FREE):
            if t < self.t_state[cell]:
                stats["older_ignored"] += 1
                return
            self.state[cell] = FREE
            self.t_state[cell] = t
            if t >= self.t_free[cell]:
                self.t_free[cell], self.src_free[cell], self.oid_free[cell] = t, ri, oid
            self.conf[cell] = conf
            stats["applied"] += 1
            return
        if cur == OCCUPIED:
            contra = (self.src_occ[cell] >= 0 and self.src_occ[cell] != ri
                      and abs(t - self.t_occ[cell]) <= p.conflict_window_s)
            if contra:
                return self._to_conflict(cell, t, rid, oid, st, conf, stats)
            if t <= self.t_occ[cell]:
                stats["older_ignored"] += 1
                return
        else:  # CONFLICT
            if t <= self.conflict_since.get(cell, -np.inf):
                stats["older_ignored"] += 1
                return
        # a newer free claim on an occupied / conflicting cell: count, clear only after enough confirmations
        if t >= self.t_free[cell]:
            self.t_free[cell], self.src_free[cell], self.oid_free[cell] = t, ri, oid
        self.free_confirm[cell] += 1
        self._claim(cell, rid, oid, st, t)
        if self.free_confirm[cell] >= p.clear_confirmations:
            self.state[cell] = FREE
            self.t_state[cell] = t
            self.free_confirm[cell] = 0
            self.conflict_since.pop(cell, None)
            self.conf[cell] = conf
            stats["cleared"] += 1
            stats["applied"] += 1
        else:
            stats["pending_clear"] += 1

    def _to_conflict(self, cell, t, rid, oid, st, conf, stats):
        # keep BOTH sides: the earlier opposing claim first, then the new one
        if st == OCCUPIED and self.src_free[cell] >= 0:
            self._claim(cell, self._rid(int(self.src_free[cell])), self.oid_free[cell], FREE, float(self.t_free[cell]))
        elif st == FREE and self.src_occ[cell] >= 0:
            self._claim(cell, self._rid(int(self.src_occ[cell])), self.oid_occ[cell], OCCUPIED, float(self.t_occ[cell]))
        self.state[cell] = CONFLICT
        self.t_state[cell] = max(self.t_state[cell], t)
        self.conflict_since[cell] = max(self.t_occ[cell], self.t_free[cell], t)
        if st == OCCUPIED:
            self.t_occ[cell], self.src_occ[cell], self.oid_occ[cell] = max(self.t_occ[cell], t), self._ridx(rid), oid
        else:
            self.t_free[cell], self.src_free[cell], self.oid_free[cell] = max(self.t_free[cell], t), self._ridx(rid), oid
        self.free_confirm[cell] = 0
        self.conf[cell] = min(float(self.conf[cell]) or conf, conf)
        self._claim(cell, rid, oid, st, t)
        stats["new_conflicts"] += 1
        stats["applied"] += 1

    # ------------------------------------------------------------------ expiry
    def expire(self, now: float | None = None) -> dict:
        now = self.clock() if now is None else now
        p = self.policy
        occ_old = (self.state == OCCUPIED) & (now - self.t_occ > p.dynamic_expire_after_s)
        free_old = (self.state == FREE) & (now - self.t_free > p.free_expire_after_s)
        self.state[occ_old | free_old] = UNKNOWN
        self.t_state[occ_old | free_old] = now  # an older claim arriving later must not resurrect it
        self.first_seen[occ_old] = np.nan
        n_o, n_f = int(occ_old.sum()), int(free_old.sum())
        self.counters["expired_occupied"] += n_o
        self.counters["expired_free"] += n_f
        if n_o or n_f:
            self._bump()
            self._event("expired", None, {"occupied_to_unknown": n_o, "free_to_unknown": n_f,
                                          "shared_map_version": self.shared_map_version})
            self.publish_world()
        return {"occupied_to_unknown": n_o, "free_to_unknown": n_f}

    def needs_reobservation(self, now: float | None = None) -> np.ndarray:
        now = self.clock() if now is None else now
        return ((self.state == CONFLICT)
                | ((self.state == OCCUPIED) & (now - self.t_occ > self.policy.dynamic_stale_after_s)))

    # ------------------------------------------------------------------ robots
    def handle_pose(self, msg: dict) -> dict:
        now = self.clock()
        rs = self.robot(msg.get("robot_id", "unknown"))
        rs.last_seen = now
        issue = None
        if self.base is None:
            issue = "no shared map"
        elif msg.get("map_id") != self.base.bp.map_id:
            issue = f"pose for map {msg.get('map_id')}, shared map {self.base.bp.map_id}"
        elif msg.get("map_version") is not None and msg.get("map_version") != self.base.bp.map_version:
            issue = f"pose for map_version {msg.get('map_version')}, shared map v{self.base.bp.map_version}"
        elif msg.get("x_m") is not None and not (0 <= msg["x_m"] <= self.base.bp.width_m
                                                and 0 <= msg["y_m"] <= self.base.bp.height_m):
            issue = "pose outside the map"
        rs.map_consistent, rs.map_issue = issue is None, issue
        rs.localization_status = msg.get("localization_status") or msg.get("tracking_status") or "unknown"
        rs.pose_source = msg.get("source")
        try:
            rs.pose_stamp = parse_iso(msg["timestamp"])
        except (KeyError, TypeError, ValueError):
            rs.pose_stamp = None
        rs.pose = None if (issue or msg.get("x_m") is None) else {
            "x_m": msg["x_m"], "y_m": msg["y_m"], "heading_rad": msg.get("heading_rad")}
        return {"robot_id": rs.robot_id, "map_consistent": rs.map_consistent, "issue": issue}

    def handle_nav_status(self, msg: dict) -> None:
        rs = self.robot(msg.get("robot_id", "unknown"))
        rs.last_seen = self.clock()
        rs.navigation_status, rs.nav_reason = msg.get("status"), msg.get("reason")
        if msg.get("goal_pose"):
            rs.current_goal = msg["goal_pose"]

    def handle_nav_request(self, robot_id: str, msg: dict) -> None:
        self.robot(robot_id).current_goal = msg.get("goal")

    # ------------------------------------------------------------------ outputs
    def dynamic_obstacles(self, now: float) -> list[dict]:
        cells = [tuple(c) for c in np.argwhere(self.state == OCCUPIED)]
        out = []
        for i, o in enumerate(clusters(self.base, cells)):
            m = o["label"] == o["k"]
            srcs = sorted({self._rid(int(v)) for v in np.unique(self.src_occ[m]) if v >= 0})
            last = float(self.t_occ[m].max())
            out.append({"obstacle_id": f"obs-cluster-{i + 1}", "cells": o["cells"], "centroid_m": o["centroid_m"],
                        "bbox_m": o["bbox_m"], "sources": srcs, "first_seen": utc_iso(float(np.nanmin(self.first_seen[m]))),
                        "last_seen": utc_iso(last), "confidence": round(float(self.conf[m].mean()), 3),
                        "needs_reobservation": bool(now - last > self.policy.dynamic_stale_after_s)})
        return out

    def conflicts(self) -> list[dict]:
        out = []
        for c in sorted(self.conflict_since)[: self.policy.max_conflicts_listed]:
            x, y = self.base.cell_to_world(*c)
            out.append({"cell": [int(c[0]), int(c[1])], "x_m": round(x, 3), "y_m": round(y, 3),
                        "detected_at": utc_iso(self.conflict_since[c]),
                        "claims": [dict(x) for x in self.claims.get(c, [])],
                        "status": "needs_reobservation"})
        return out

    def counts(self) -> dict:
        return {STATE_NAMES[k]: int(((self.state == k) & ~self.base.static).sum()) for k in STATE_NAMES}

    def world_message(self) -> dict:
        now = self.clock()
        b = self.base
        return {
            "schema_version": WORLD_SCHEMA, "message_id": M.message_id("world"), "timestamp": utc_iso(now),
            "map_id": b.bp.map_id, "map_version": b.bp.map_version, "frame_id": "map",
            "shared_map_version": self.shared_map_version, "resolution_m": b.cfg.resolution_m,
            "grid_size": [b.ny, b.nx], "origin_m": [0.0, 0.0], "row_order": "bottom_to_top",
            "state_names": {str(k): v for k, v in STATE_NAMES.items()},
            "state_zlib_b64": _encode(self.state),
            "static_layer": "blueprint (dogistics/nav/map); not repeated here",
            "counts": self.counts(),
            "dynamic_obstacles": self.dynamic_obstacles(now),
            "conflicts": self.conflicts(),
            "needs_reobservation_cells": int(self.needs_reobservation(now).sum()),
            "static_contradictions": self.static_contradictions,
            "robots": [r.to_dict(now, self.policy.pose_stale_after_s) for r in sorted(self.robots.values(),
                                                                                  key=lambda r: r.robot_id)],
            "policy": asdict(self.policy),
        }

    def publish_world(self) -> dict | None:
        if self.base is None or self.publisher is None:  # nobody listens: skip building the snapshot (simulation speed)
            return None
        m = self.world_message()
        self._publish(M.T_WORLD, m, 1, True)
        return m

    def _event(self, kind: str, rid: str | None, detail: dict) -> None:
        m = {"schema_version": EVENT_SCHEMA, "message_id": f"wev-{next(self._evt)}", "timestamp": utc_iso(self.clock()),
             "event": kind, "robot_id": rid, "map_id": self.base.bp.map_id if self.base else None,
             "map_version": self.base.bp.map_version if self.base else None,
             "shared_map_version": self.shared_map_version, "detail": detail}
        self._publish(M.T_WORLD_EVENTS, m, 1, False)

    def _publish(self, topic, payload, qos, retain):
        if self.publisher:
            self.publisher(topic, payload, qos, retain)

    # ------------------------------------------------------------------ planning
    def planning_view(self) -> tuple[NavGrid, np.ndarray]:
        return planning_view(self.base, self.state)

    def plan(self, start_xy, goal_xy, start_yaw=None) -> PlanResult:
        g, unk = self.planning_view()
        res = plan_on_grid(g, start_xy, goal_xy, self.astar, unknown_mask=unk, start_yaw=start_yaw)
        if res.map_version is not None:
            res.map_version["shared_map_version"] = self.shared_map_version
        return res

    def mapf_snapshot(self) -> dict:
        """Everything a future MAPF planner (prioritized / cooperative A* / CBS) needs, at one map version."""
        g, unk = self.planning_view()
        robots = []
        for r in sorted(self.robots.values(), key=lambda r: r.robot_id):
            p = r.pose or {}
            goal = r.current_goal or None
            robots.append(RobotNavState(r.robot_id, r.localization_status if r.map_consistent else "map_mismatch",
                                        p.get("x_m"), p.get("y_m"), p.get("heading_rad"),
                                        goal=None if not goal else (goal.get("x_m"), goal.get("y_m"),
                                                                    goal.get("heading_rad")),
                                        nav_status=r.navigation_status or "idle"))
        return {"grid": g, "unknown": unk, "robots": robots, "t": self.clock(),
                "map_version": {**g.version(), "shared_map_version": self.shared_map_version},
                "robot_radius_m": g.cfg.lethal_radius_m, "note": "no time reservations yet (ReservationTable unused)"}


def planning_view(base: NavGrid, state: np.ndarray) -> tuple[NavGrid, np.ndarray]:
    """Shared state layer -> (NavGrid with observed obstacles inflated, unknown mask). Robots and the central model
    use this same function, so they plan on the same interpretation of the shared map."""
    g = copy.deepcopy(base)
    g.set_observed_obstacles((state == OCCUPIED) | (state == CONFLICT))
    unk = (state == UNKNOWN) & ~base.static & ~base.keepout
    return g, unk


def state_from_world_message(msg: dict, base: NavGrid) -> np.ndarray:
    """Decode a shared-world.v1 snapshot; raises ValueError if it does not belong to `base`'s map / grid."""
    if msg.get("schema_version") != WORLD_SCHEMA:
        raise ValueError("not a shared-world.v1 message")
    if msg.get("map_id") != base.bp.map_id or msg.get("map_version") != base.bp.map_version:
        raise ValueError(f"shared map {msg.get('map_id')} v{msg.get('map_version')} != local "
                         f"{base.bp.map_id} v{base.bp.map_version}")
    if list(msg.get("grid_size") or []) != [base.ny, base.nx] or msg.get("resolution_m") != base.cfg.resolution_m:
        raise ValueError("shared map grid definition differs")
    return _decode(msg["state_zlib_b64"], (base.ny, base.nx))


class WorldModelNode:
    """Transport glue (LoopbackBroker client or PahoTransport): messages in, snapshots / events out."""

    def __init__(self, world: SharedWorldModel, transport):
        import json

        self._json = json
        self.w = world
        self.t = transport
        self.errors: list[str] = []
        world.publisher = self._publish
        transport.on_message = self._on_message
        for topic in (M.T_BLUEPRINT, M.SUB_OBSERVATION, M.SUB_POSE, M.SUB_NAV_STATUS, M.SUB_NAV_REQUEST):
            transport.subscribe(topic, 1)

    def _publish(self, topic, payload, qos, retain):
        self.t.publish(topic, self._json.dumps(payload, ensure_ascii=False, allow_nan=False), qos=qos, retain=retain)

    def _on_message(self, topic: str, payload: bytes):
        try:
            msg = self._json.loads(payload)
        except ValueError:
            self.errors.append(f"{topic}: not JSON")
            return
        try:
            if topic == M.T_BLUEPRINT:
                self.w.handle_blueprint_message(msg)
                self.w.publish_world()
            elif topic.endswith("/nav/observation"):
                self.w.handle_observation(msg)
            elif topic.endswith("/pose"):
                self.w.handle_pose(msg)
            elif topic.endswith("/nav/status"):
                self.w.handle_nav_status(msg)
            elif topic.endswith("/nav/request"):
                rid = M.robot_from_topic(topic)
                if rid:
                    self.w.handle_nav_request(rid, msg)
        except Exception as e:  # a bad message must never kill the node
            self.errors.append(f"{topic}: {type(e).__name__}: {e}")


__all__ = ["SharedWorldModel", "FusionPolicy", "RobotState", "WorldModelNode", "planning_view",
           "state_from_world_message"]

"""Narrow-passage leases for multi-robot navigation (one robot at a time in a single-lane passage).

Why not nav/mapf.ReservationTable directly: it reserves (cell, time-step) pairs of TIMED paths that all robots
execute in lock-step. Real macro-actions have variable durations, vetoes and pauses, so the time index drifts; a
passage lease (region-level, granted / expired / released by events) is what the robots can actually honour.

    passages   connected traversable cells whose free run along x OR y is shorter than passage_width_m
               (blueprint static + keep-out + shared OCCUPIED / CONFLICT; recomputed per map version)
    request    a robot whose A* reference enters a passage within request_ahead_m asks for it
    grant      free passage -> the requester (ties: shorter remaining reference first, then robot id)
    hold       the non-holder may not end any motion with its body in the passage (action mask)
    release    holder left the passage and its reference no longer enters it / arrived / lease older than
               lease_max_s without the holder making progress (reported by the holder itself, fresh pose)
    lost       a holder whose pose went stale is NOT released: its last pose is uncertain, so it may still be in
               the passage. The lease is held ("holder_lost_hold") until the holder reports a fresh pose again.
               A passage that a stale robot could reach (last pose + v_max x age) is not granted either.
    deadlock   two robots each blocked inside the other's passage is resolved by the yield arbitration
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from .observation import CONFLICT, OCCUPIED


@dataclass
class PassageConfig:
    passage_width_m: float = 0.60       # ~2 x body length (0.237 m) + margin: narrower = single lane
    request_ahead_m: float = 0.60
    lease_max_s: float = 40.0
    holder_lost_s: float = 6.0
    min_cells: int = 2
    v_max_mps: float = 0.091 * 1.2      # reachable region of a robot whose pose is stale (RobotSpec forward x 1.2)
    stale_sigma_m: float = 0.15


@dataclass
class Lease:
    passage: int
    holder: str
    t: float
    progress_t: float
    last_rem: float
    lost_hold: bool = False


class PassageManager:
    def __init__(self, cfg: PassageConfig | None = None):
        self.cfg = cfg or PassageConfig()
        self.key = None
        self.labels = None
        self.leases: dict[int, Lease] = {}
        self.events: list[dict] = []

    # ------------------------------------------------------------------ map -> passages
    def update_map(self, base, known, version) -> None:
        key = (id(base), version)
        if key == self.key:
            return
        self.key = key
        blocked = base.static | base.keepout | (known == OCCUPIED) | (known == CONFLICT)
        free = ~blocked
        r = base.cfg.resolution_m
        lim = max(1, int(round(self.cfg.passage_width_m / r)))
        ny, nx = free.shape
        run_x = np.zeros_like(free, int)
        run_y = np.zeros_like(free, int)
        for iy in range(ny):
            ix = 0
            while ix < nx:
                if not free[iy, ix]:
                    ix += 1
                    continue
                j = ix
                while j < nx and free[iy, j]:
                    j += 1
                run_x[iy, ix:j] = j - ix
                ix = j
        for ix in range(nx):
            iy = 0
            while iy < ny:
                if not free[iy, ix]:
                    iy += 1
                    continue
                j = iy
                while j < ny and free[j, ix]:
                    j += 1
                run_y[iy:j, ix] = j - iy
                iy = j
        narrow = free & ((run_x < lim) | (run_y < lim))
        # cells touching the field edge on a side are not "between two obstacles" for that direction: a run that
        # reaches the border is only narrow if the field itself is narrower than the limit (then nothing changes)
        lab = np.full(free.shape, -1, int)
        n = 0
        for iy in range(ny):
            for ix in range(nx):
                if narrow[iy, ix] and lab[iy, ix] < 0:
                    q = deque([(iy, ix)])
                    lab[iy, ix] = n
                    cells = 1
                    while q:
                        a, b = q.popleft()
                        for da, db in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                            y2, x2 = a + da, b + db
                            if 0 <= y2 < ny and 0 <= x2 < nx and narrow[y2, x2] and lab[y2, x2] < 0:
                                lab[y2, x2] = n
                                q.append((y2, x2))
                                cells += 1
                    if cells < self.cfg.min_cells:
                        lab[lab == n] = -1
                    else:
                        n += 1
        self.labels = lab
        self.base = base
        # leases on passages that no longer exist are dropped
        self.leases = {k: v for k, v in self.leases.items() if k < n}

    def passage_at(self, xy) -> int:
        c = self.base.world_to_cell(*xy)
        return -1 if c is None or self.labels is None else int(self.labels[c])

    def passages_on(self, ref, s_from: float, ahead: float) -> list[int]:
        out = []
        s = s_from
        while s <= min(ref.length_m, s_from + ahead):
            p = self.passage_at(ref.point_at(s))
            if p >= 0 and p not in out:
                out.append(p)
            s += 0.05
        return out

    # ------------------------------------------------------------------ leases
    def step(self, rid, v, ref, remaining: float, teammates: dict, t: float) -> set:
        """Update leases for robot rid; returns the passage ids this robot must NOT enter now."""
        if self.labels is None or v.pose is None:
            return set()
        here = self.passage_at(v.pose[:2])
        e, s = ref.project(v.pose[:2]) if ref is not None and ref.valid else (0.0, 0.0)
        wanted = self.passages_on(ref, s, self.cfg.request_ahead_m) if ref is not None and ref.valid else []
        if here >= 0 and here not in wanted:
            wanted = [here] + wanted
        # release own leases no longer needed
        for pid, ls in list(self.leases.items()):
            if ls.holder == rid and (v.arrived or (pid not in wanted)):
                self._release(pid, "passed" if not v.arrived else "arrived", t)
        # expire other holders' leases (lost / no progress)
        for pid, ls in list(self.leases.items()):
            if ls.holder == rid:
                if remaining < ls.last_rem - 0.03:
                    ls.last_rem, ls.progress_t = remaining, t
                elif t - ls.progress_t > self.cfg.lease_max_s:
                    self._release(pid, "holder made no progress", t)
                continue
            tm = teammates.get(ls.holder) or {}
            if tm.get("arrived") and (tm.get("age_s") or 0.0) <= self.cfg.holder_lost_s:
                self._release(pid, "holder arrived", t)
            elif (tm.get("age_s") or 0.0) > self.cfg.holder_lost_s and not ls.lost_hold:
                ls.lost_hold = True             # never released for a lost holder: it may still be inside
                self.events.append({"t": round(t, 2), "event": "holder_lost_hold", "passage": pid,
                                    "robot": ls.holder, "age_s": round(float(tm.get("age_s") or 0.0), 1)})
            elif ls.lost_hold and (tm.get("age_s") or 0.0) <= self.cfg.holder_lost_s:
                ls.lost_hold = False
        blocked = set()
        for pid in wanted:
            ls = self.leases.get(pid)
            if ls is None:
                # do not take a passage another robot is standing in
                if any(tm.get("pose") is not None and not tm.get("arrived") and self.passage_at(tm["pose"][:2]) == pid
                       for oid, tm in teammates.items()) or self._stale_reach(pid, teammates):
                    blocked.add(pid)
                    continue
                self.leases[pid] = Lease(pid, rid, t, t, remaining)
                self.events.append({"t": round(t, 2), "event": "grant", "passage": pid, "robot": rid})
            elif ls.holder != rid:
                blocked.add(pid)
        return blocked

    def _stale_reach(self, pid, teammates) -> bool:
        """A robot with a stale pose may be anywhere within sigma + v_max x age of its last pose."""
        ys, xs = np.nonzero(self.labels == pid)
        if not len(ys):
            return False
        pts = np.array([self.base.cell_to_world(int(a), int(b)) for a, b in zip(ys, xs)])
        for tm in teammates.values():
            age = float(tm.get("age_s") or 0.0)
            if tm.get("pose") is None or age <= self.cfg.holder_lost_s:
                continue
            r = self.cfg.stale_sigma_m + self.cfg.v_max_mps * min(age, 60.0)
            if np.min(np.hypot(pts[:, 0] - tm["pose"][0], pts[:, 1] - tm["pose"][1])) <= r:
                return True
        return False

    def _release(self, pid, why, t):
        ls = self.leases.pop(pid, None)
        if ls is not None:
            self.events.append({"t": round(t, 2), "event": "release", "passage": pid, "robot": ls.holder, "why": why})

    def holder(self, pid):
        ls = self.leases.get(pid)
        return None if ls is None else ls.holder


__all__ = ["PassageConfig", "PassageManager"]

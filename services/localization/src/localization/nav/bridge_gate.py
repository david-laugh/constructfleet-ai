"""Bridge-side gate for remote AI action proposals (ConstructFleet AI distributed release).

The Central AI Server computes (SLAM, world model, MAPPO + A*) and sends `action_proposal` envelopes
(contracts/schemas/bridge-ai-envelope.v1). It NEVER commands a robot. The site Bridge keeps the FSM state, the control
leases and the physical command path; a proposal becomes ONE robot command only if every check below passes:

    envelope    schema_version / source ai-server / kind action_proposal / known robot / known action
    identity    request_id not seen before (duplicate), sequence strictly increasing per robot (out of order)
    freshness   receive time + ttl_ms not passed AND valid_until (sender clock + allowed skew) not passed
    map         map_id / map_version equal to the Bridge's current ones
    mission     fsm_state of the proposal == the Bridge's current FSM state; the robot's lease owner is "nav"
    link        AI link alive (last AI heartbeat younger than ai_timeout_s)
    pose        the Bridge's latest world pose of that robot is valid, fresh and not SLAM-lost; the proposal was
                computed from a pose that is not older than max_pose_lag_s and not farther than max_pose_jump_m
STOP is always allowed (it is never a motion). A SCAN turn (payload scan=true, TURN_* only, used by the mission
"scan" mode to localize / map from a standstill) skips the pose checks - rotating in place is how the robot gets a
pose - but every other check (identity, freshness, map, FSM state, lease, AI link) still applies. The firmware keeps its own sonar stop, 1.5 s heartbeat watchdog and
1 s command TTL independently of this gate; the gate's job is that no stale / mismatched remote decision moves a
robot. Every decision is recorded (reason) for the run log.
"""

from __future__ import annotations

import math
import time
from collections import OrderedDict
from dataclasses import dataclass, field
from datetime import datetime

ACTIONS = ("STOP", "FORWARD_10CM", "FORWARD_20CM", "BACKWARD_10CM", "TURN_LEFT_15DEG", "TURN_LEFT_30DEG",
           "TURN_RIGHT_15DEG", "TURN_RIGHT_30DEG")


def _ts(s) -> float | None:
    if not s:
        return None
    return datetime.fromisoformat(str(s).replace("Z", "+00:00")).timestamp()


@dataclass
class GateConfig:
    ai_timeout_s: float = 2.0          # no AI heartbeat for this long -> AI considered down
    max_ttl_ms: int = 2000             # a proposal may not ask for a longer validity than this
    clock_skew_s: float = 0.25         # allowed difference between AI and Bridge clocks (NTP synced hosts)
    pose_max_age_s: float = 2.0        # Bridge's own latest pose of the robot
    max_pose_lag_s: float = 1.5        # proposal computed from a pose at most this much older than the latest
    max_pose_jump_m: float = 0.15      # ... and at most this far from it
    max_pose_std_m: float = 0.15       # same limit as MotionPoseGate
    seen_ids: int = 4096


@dataclass
class RobotCtx:
    lease_owner: str | None = "nav"
    pose: tuple | None = None          # (x, y, yaw) latest world pose known to the Bridge
    pose_t: float | None = None
    pose_std: float | None = None
    pose_valid: bool = False
    slam_state: str | None = None
    last_seq: int = -1


@dataclass
class ActionGate:
    map_id: str
    map_version: int
    cfg: GateConfig = field(default_factory=GateConfig)
    clock: object = time.time
    fsm_state: str | None = None
    robots: dict = field(default_factory=dict)
    ai_last: float | None = None
    log: list = field(default_factory=list)

    def __post_init__(self):
        self._seen: OrderedDict = OrderedDict()

    # ------------------------------------------------------------------ bridge state updates
    def ai_heartbeat(self, t: float | None = None) -> None:
        self.ai_last = self.clock() if t is None else t

    def set_pose(self, rid, pose, t, std, valid, slam_state=None) -> None:
        r = self.robots.setdefault(rid, RobotCtx())
        r.pose, r.pose_t, r.pose_std, r.pose_valid, r.slam_state = pose, t, std, valid, slam_state

    # ------------------------------------------------------------------ decision
    def check(self, env: dict) -> tuple[bool, str]:
        ok, why = self._check(env)
        self.log.append({"t": self.clock(), "request_id": env.get("request_id"), "robot_id": env.get("robot_id"),
                         "action": (env.get("payload") or {}).get("action"), "accepted": ok, "reason": why})
        return ok, why

    def _check(self, e: dict) -> tuple[bool, str]:
        now = self.clock()
        if e.get("schema_version") != "bridge-ai-envelope.v1":
            return False, "schema_version"
        if e.get("source") != "ai-server" or e.get("kind") != "action_proposal":
            return False, "not an AI action proposal"
        rid = e.get("robot_id")
        r = self.robots.get(rid)
        if r is None:
            return False, f"unknown robot {rid}"
        p = e.get("payload") or {}
        act = p.get("action")
        if act not in ACTIONS:
            return False, f"unknown action {act}"
        rq = e.get("request_id")
        if not rq or rq in self._seen:
            return False, "duplicate request_id"
        self._seen[rq] = now
        while len(self._seen) > self.cfg.seen_ids:
            self._seen.popitem(last=False)
        seq = int(e.get("sequence", -1))
        if seq <= r.last_seq:
            return False, f"out of order (sequence {seq} <= {r.last_seq})"
        r.last_seq = seq
        if act == "STOP":
            return True, "STOP is always allowed"
        ttl = e.get("ttl_ms")
        if ttl is None or ttl > self.cfg.max_ttl_ms:
            return False, f"ttl_ms {ttl} missing or > {self.cfg.max_ttl_ms}"
        rx = e.get("_received_at", now)
        if now > rx + ttl / 1000.0:
            return False, f"stale: received {now - rx:.2f} s ago, ttl {ttl} ms"
        vu = _ts(e.get("valid_until"))
        if vu is not None and now > vu + self.cfg.clock_skew_s:
            return False, f"stale: valid_until passed by {now - vu:.2f} s"
        if e.get("map_id") != self.map_id or e.get("map_version") != self.map_version:
            return False, (f"map mismatch: proposal {e.get('map_id')} v{e.get('map_version')}, bridge "
                           f"{self.map_id} v{self.map_version}")
        if e.get("fsm_state") != self.fsm_state:
            return False, f"FSM state mismatch: proposal {e.get('fsm_state')}, bridge {self.fsm_state}"
        if r.lease_owner != "nav":
            return False, f"control lease held by {r.lease_owner!r}"
        if self.ai_last is None or now - self.ai_last > self.cfg.ai_timeout_s:
            return False, "AI link timeout"
        if p.get("scan") is True:
            if not act.startswith("TURN_"):
                return False, "scan proposals may only turn in place"
            return True, "accepted (scan turn: no pose required)"
        if not r.pose_valid or r.pose is None or r.pose_t is None:
            return False, "no valid world pose at the bridge"
        if now - r.pose_t > self.cfg.pose_max_age_s:
            return False, f"pose stale ({now - r.pose_t:.1f} s)"
        if r.pose_std is None or r.pose_std > self.cfg.max_pose_std_m:
            return False, f"pose uncertain (std {r.pose_std})"
        if (r.slam_state or "").lower() == "lost" and (r.pose_std or 1) > 0.08:
            return False, "SLAM tracking lost"
        ps = _ts(p.get("pose_stamp"))
        if ps is None or r.pose_t - ps > self.cfg.max_pose_lag_s:
            return False, "proposal computed from an old pose"
        b = p.get("based_on_pose") or {}
        if math.dist((b.get("x_m", 1e9), b.get("y_m", 1e9)), r.pose[:2]) > self.cfg.max_pose_jump_m:
            return False, "proposal computed from a different pose (robot moved / re-localised)"
        return True, "accepted"


__all__ = ["ActionGate", "GateConfig", "RobotCtx", "ACTIONS"]

"""Per-robot localization state: SLAM / VO results in, map-frame pose + honest status out.

What this module does NOT do: it does not estimate anything by itself and it never makes up a position.
    * no slam->map alignment          -> UNLOCALIZED, x/y = None
    * alignment without metric scale  -> UNLOCALIZED, x/y = None (heading is reported: rotation is known)
    * SLAM Lost / map reset           -> LOST (a map reset also invalidates the alignment: new SLAM frame)
    * no fresh observation            -> STALE (last pose kept for display, tracking_status 'degraded'),
                                         then LOST after lost_after_s
    * camera reported disconnected    -> LOST / UNLOCALIZED with reason camera_disconnected
    * alignment made for another map  -> MAP_MISMATCH, x/y = None
    * operator initial pose only      -> ASSUMED_INITIAL (source operator_initial): never reported as localized

Timestamps: `stamp` is the time the estimate refers to [s since epoch]. MechDog's ESP32 camera gives no capture time,
so live SLAM poses carry the PC RECEIVE time of the frame (timestamp_basis 'pc_receive'); replayed / simulated data
say so in timestamp_basis / source as well.

Pose sources (RobotPose.source): visual_slam (stella_vslam tracking), dead_reckoning (commanded motion / gyro,
never ground truth), operator_initial (typed in by a person), simulated (test / sim data), external_reference.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from enum import Enum

from localization.spatial.frames import Extrinsics

from .frames import FRAME_MAP, FRAME_SLAM, Pose2D, Sim2, base_pose_in_slam, wrap


class LocStatus(str, Enum):
    UNLOCALIZED = "unlocalized"
    ASSUMED_INITIAL = "assumed_initial"
    LOCALIZED = "localized"
    DEGRADED = "degraded"
    STALE = "stale"
    LOST = "lost"
    MAP_MISMATCH = "map_mismatch"


# localization_status -> contract tracking_status (robot-pose.v1 enum)
TRACKING_STATUS = {
    LocStatus.UNLOCALIZED: "initializing",
    LocStatus.ASSUMED_INITIAL: "initializing",
    LocStatus.LOCALIZED: "tracking",
    LocStatus.DEGRADED: "degraded",
    LocStatus.STALE: "degraded",
    LocStatus.LOST: "lost",
    LocStatus.MAP_MISMATCH: "lost",
}
# statuses whose x / y may be published
POSITION_OK = (LocStatus.LOCALIZED, LocStatus.DEGRADED, LocStatus.STALE, LocStatus.ASSUMED_INITIAL)


@dataclass
class LocConfig:
    max_obs_age_s: float = 1.0  # observations older than this on arrival are rejected (stale input)
    stale_after_s: float = 1.0  # no accepted observation for this long -> STALE
    lost_after_s: float = 5.0  # ... and for this long -> LOST
    field_margin_m: float = 0.15  # a pose this far outside the field is implausible -> DEGRADED
    allow_operator_initial_pose: bool = False  # test / bring-up only; must be enabled explicitly
    extrinsics: Extrinsics = field(default_factory=Extrinsics)
    # Tracking margin. stella_vslam declares a frame lost below 20 tracked map points (hard-coded). In the saved
    # MechDog runs the losses were preceded by 23-50 tracked points while turning (lost_study, 2026-11-17), so a
    # tracked frame below this is reported DEGRADED ("about to be lost"). Heuristic, not a calibrated bound.
    min_tracked_landmarks: int = 40
    # After a relocalisation, the pose is DEGRADED until this many consecutive tracked frames agree (a single-frame
    # false relocalisation must not be published as LOCALIZED).
    reloc_confirm_frames: int = 3
    reloc_max_jump_m: float = 0.10  # consecutive confirmation frames may not jump more than this ...
    reloc_max_jump_rad: float = math.radians(10.0)  # ... or turn more than this
    # SLAM lost while the robot reports odometry (gyro yaw + commanded motion): keep the dead-reckoned pose as
    # DEGRADED for at most this long after the last SLAM fix, then LOST. 0 disables it.
    dead_reckoning_max_s: float = 10.0


@dataclass
class SlamObservation:
    """One SLAM / VO result, in the existing stella_vslam frame format (slam/session.py frames.jsonl)."""

    robot_id: str
    stamp: float  # [s since epoch] time of the frame the pose refers to
    tracking_state: str  # engine state: Tracking | Lost | Initializing | ...
    pose_slam: Pose2D | None  # robot_base pose in the slam plane (None when not tracked)
    slam_epoch: int = 0  # map reset counter: a new epoch is a new SLAM frame
    frame_id: str | None = None
    timestamp_basis: str = "pc_receive"  # capture | pc_receive | replay | simulated
    source: str = "visual_slam"  # visual_slam | simulated
    map_valid: bool | None = None  # slam/validity.py verdict when known
    # Identity of the SLAM map: the prior map file loaded into the engine (e.g. "site-a.msg#<sha256[:12]>"), or None
    # for a map built from scratch in this session (such a frame cannot be re-used after a restart).
    slam_map_id: str | None = None
    num_tracked_landmarks: int | None = None

    @property
    def frame_key(self) -> str:
        """SLAM frame identity: map file + reset counter. A different key = a different SLAM coordinate frame."""
        return f"{self.slam_map_id or 'session'}#{self.slam_epoch}"

    @classmethod
    def from_engine_frame(cls, robot_id: str, rec: dict, stamp: float, extrinsics: Extrinsics | None = None,
                          timestamp_basis: str = "pc_receive", source: str = "visual_slam",
                          slam_map_id: str | None = None) -> "SlamObservation":
        """`rec` = a frames.jsonl record / live engine frame message: {seq, ts, state, pose_wc[16], counters}."""
        pw = rec.get("pose_wc")
        st = rec.get("state", "Unknown")
        epoch = rec.get("epoch")
        if epoch is None:
            epoch = int((rec.get("counters") or {}).get("map_resets", 0))
        n = rec.get("num_tracked_landmarks")
        return cls(robot_id=robot_id, stamp=stamp, tracking_state=st,
                   pose_slam=base_pose_in_slam(pw, extrinsics) if (pw and st == "Tracking") else None,
                   slam_epoch=int(epoch), frame_id=f"{robot_id}-frame-{int(rec.get('seq', 0)):06d}",
                   timestamp_basis=timestamp_basis, source=source, map_valid=rec.get("map_valid"),
                   slam_map_id=slam_map_id if slam_map_id is not None else rec.get("slam_map_id"),
                   num_tracked_landmarks=None if n is None else int(n))


@dataclass
class MapPoseObservation:
    """A pose that is already in the map frame (external localizer, marker fix, simulator)."""

    robot_id: str
    stamp: float
    pose: Pose2D
    map_id: str
    map_version: int
    source: str = "external_reference"
    position_std_m: float | None = None
    heading_std_rad: float | None = None
    timestamp_basis: str = "capture"


@dataclass
class Alignment:
    sim: Sim2
    map_id: str
    frame_signature: str
    slam_epoch: int
    created: float
    slam_map_id: str | None = None

    @property
    def frame_key(self) -> str:
        return f"{self.slam_map_id or 'session'}#{self.slam_epoch}"

    def to_dict(self) -> dict:
        return {"sim2": self.sim.to_dict(), "map_id": self.map_id, "frame_signature": self.frame_signature,
                "slam_epoch": self.slam_epoch, "slam_map_id": self.slam_map_id, "created": self.created}


@dataclass
class PoseEstimate:
    robot_id: str
    status: LocStatus
    stamp: float | None
    x: float | None
    y: float | None
    yaw: float | None
    source: str | None
    confidence: float
    reason: str | None
    map_id: str | None
    map_version: int | None
    scale_status: str
    alignment: str  # none | operator_anchor | fitted | external
    timestamp_basis: str | None
    position_std_m: float | None = None
    heading_std_rad: float | None = None
    frame_id: str | None = None
    age_s: float | None = None

    @property
    def tracking_status(self) -> str:
        return TRACKING_STATUS[self.status]

    @property
    def has_position(self) -> bool:
        return self.x is not None and self.y is not None

    def to_dict(self) -> dict:
        return {"robot_id": self.robot_id, "localization_status": self.status.value,
                "tracking_status": self.tracking_status, "stamp": self.stamp, "x_m": self.x, "y_m": self.y,
                "heading_rad": self.yaw, "source": self.source, "confidence": round(self.confidence, 3),
                "reason": self.reason, "map_id": self.map_id, "map_version": self.map_version,
                "scale_status": self.scale_status, "alignment": self.alignment,
                "timestamp_basis": self.timestamp_basis, "position_std_m": self.position_std_m,
                "heading_std_rad": self.heading_std_rad, "frame_id": self.frame_id,
                "age_s": None if self.age_s is None else round(self.age_s, 3)}


@dataclass
class _Robot:
    robot_id: str
    alignment: Alignment | None = None
    pending_anchor: dict | None = None  # operator pose waiting for the next tracked SLAM frame
    assumed: MapPoseObservation | None = None  # operator initial pose (no SLAM confirmation yet)
    last_slam: SlamObservation | None = None
    last_fix: tuple | None = None  # (stamp, Pose2D map, source, frame_id, basis, pos_std, head_std)
    status: LocStatus = LocStatus.UNLOCALIZED
    reason: str | None = "no initial pose / slam->map alignment"
    last_accept: float | None = None  # wall time of the last accepted observation
    camera_connected: bool | None = None
    rejected: dict = field(default_factory=dict)
    had_fix: bool = False
    fix_scale: str = "unscaled"  # scale_status of last_fix (map-frame inputs are metric by definition)
    fix_alignment: str = "none"  # how last_fix reached the map frame
    dr_since: float | None = None  # stamp of the SLAM fix dead reckoning started from
    lost_since: float | None = None  # stamp of the first not-tracked frame after a fix
    confirm: list = field(default_factory=list)  # map poses of the frames since the relocalisation
    relocalizations: int = 0
    last_reloc_latency_s: float | None = None


class LocalizationManager:
    """Thread-safe store of every robot's localization state against the CURRENT map (blueprint)."""

    def __init__(self, cfg: LocConfig | None = None, clock=time.time):
        self.cfg = cfg or LocConfig()
        self.clock = clock
        self._lock = threading.RLock()
        self._robots: dict[str, _Robot] = {}
        self.map_id: str | None = None
        self.map_version: int | None = None
        self.frame_signature: str | None = None
        self.field_size: tuple[float, float] | None = None

    # ------------------------------------------------------------------ map
    def set_map(self, map_id: str, map_version: int, frame_signature: str, width_m: float, height_m: float) -> dict:
        """New / updated blueprint. Alignments survive a version bump with the same frame (obstacles moved); a frame
        change (other map id, other field size) makes every alignment a MAP_MISMATCH until re-anchored."""
        with self._lock:
            changed = self.frame_signature is not None and frame_signature != self.frame_signature
            self.map_id, self.map_version, self.frame_signature = map_id, map_version, frame_signature
            self.field_size = (width_m, height_m)
            invalid = []
            for r in self._robots.values():
                if r.alignment and r.alignment.frame_signature != frame_signature:
                    invalid.append(r.robot_id)
            return {"frame_changed": changed, "alignments_invalidated": invalid}

    def robot(self, robot_id: str) -> _Robot:
        with self._lock:
            return self._robots.setdefault(robot_id, _Robot(robot_id))

    def robots(self) -> list[str]:
        with self._lock:
            return sorted(self._robots)

    # ------------------------------------------------------------------ alignment
    def set_initial_pose(self, robot_id: str, pose: Pose2D, scale_m_per_unit: float | None = None,
                         scale_status: str = "unscaled", scale_source: str | None = None,
                         note: str = "operator") -> dict:
        """TEST / BRING-UP ONLY: the operator states that the robot stands at `pose` (map frame) now.
        * Until a tracked SLAM frame arrives the pose is ASSUMED_INITIAL (source operator_initial).
        * The next tracked SLAM frame (robot must not have moved) anchors slam->map (method operator_anchor).
        * Without a scale the anchor only fixes the heading: positions stay None (UNLOCALIZED)."""
        if not self.cfg.allow_operator_initial_pose:
            raise PermissionError("operator initial pose is disabled (LocConfig.allow_operator_initial_pose)")
        if pose.frame != FRAME_MAP:
            raise ValueError("initial pose must be in the map frame")
        self._require_map()
        now = self.clock()
        with self._lock:
            r = self.robot(robot_id)
            r.assumed = MapPoseObservation(robot_id, now, pose, self.map_id, self.map_version,
                                           source="operator_initial", timestamp_basis="operator_entry")
            r.pending_anchor = {"pose": pose, "scale": scale_m_per_unit, "scale_status": scale_status,
                                "scale_source": scale_source, "note": note, "t": now}
            r.alignment = None
            r.last_fix = None
            r.had_fix = False
            r.last_accept = now
            self._set(r, LocStatus.ASSUMED_INITIAL, "operator initial pose, not yet confirmed by SLAM")
            # anchor right away if a fresh tracked frame is already there (robot standing still)
            if r.last_slam and r.last_slam.pose_slam and now - r.last_slam.stamp <= self.cfg.max_obs_age_s:
                self._anchor(r, r.last_slam)
            return {"robot_id": robot_id, "status": r.status.value, "anchored": r.alignment is not None}

    def set_alignment(self, robot_id: str, sim: Sim2, slam_epoch: int, slam_map_id: str | None = None) -> None:
        """Alignment from elsewhere (fit of correspondences, marker fix ...)."""
        self._require_map()
        with self._lock:
            r = self.robot(robot_id)
            r.alignment = Alignment(sim, self.map_id, self.frame_signature, slam_epoch, self.clock(), slam_map_id)
            r.pending_anchor = None

    def export_alignment(self, robot_id: str) -> dict:
        """Persistable slam->map alignment. Only an alignment made on a PRIOR map file (slam_map_id set) can be
        reused after a restart: a map built from scratch has a new, unrelated frame every session."""
        with self._lock:
            a = self.robot(robot_id).alignment
            if a is None:
                raise ValueError("no alignment")
            if a.slam_map_id is None:
                raise ValueError("alignment belongs to a session map (not a prior map file): not reusable")
            return {"format": "dogistics-slam-map-alignment.v1", "robot_id": robot_id, **a.to_dict()}

    def import_alignment(self, robot_id: str, d: dict) -> dict:
        """Re-use a saved alignment. Refused unless it was made for the current map frame (frame_signature) and a
        prior SLAM map; it becomes effective only for observations from that SLAM map file (slam_map_id) at the
        reset count it was made at (a reset discards the loaded map)."""
        self._require_map()
        if d.get("format") != "dogistics-slam-map-alignment.v1":
            raise ValueError("unknown alignment format")
        if not d.get("slam_map_id"):
            raise ValueError("alignment has no slam_map_id (session map): not reusable")
        if d.get("frame_signature") != self.frame_signature:
            raise ValueError("alignment was made for another map frame")
        with self._lock:
            r = self.robot(robot_id)
            r.alignment = Alignment(Sim2.from_dict(d["sim2"]), self.map_id, self.frame_signature,
                                    int(d.get("slam_epoch", 0)), float(d.get("created", self.clock())), d["slam_map_id"])
            r.pending_anchor = None
            return {"robot_id": robot_id, "slam_map_id": d["slam_map_id"], "method": r.alignment.sim.method}

    def _anchor(self, r: _Robot, obs: SlamObservation) -> None:
        pa = r.pending_anchor
        sim = Sim2.from_anchor(obs.pose_slam, pa["pose"], pa["scale"], pa["scale_status"], pa["scale_source"])
        r.alignment = Alignment(sim, self.map_id, self.frame_signature, obs.slam_epoch, self.clock(), obs.slam_map_id)
        r.pending_anchor = None

    def _require_map(self):
        if self.map_id is None:
            raise RuntimeError("no blueprint loaded: the map frame is undefined")

    # ------------------------------------------------------------------ inputs
    def report_camera(self, robot_id: str, connected: bool) -> None:
        with self._lock:
            r = self.robot(robot_id)
            r.camera_connected = connected
            if not connected:
                self._set(r, LocStatus.LOST if r.had_fix else LocStatus.UNLOCALIZED, "camera_disconnected")

    def update(self, obs: SlamObservation | MapPoseObservation) -> dict:
        """Feed one observation. Returns {"accepted": bool, "status": ..., "reason": ...}."""
        now = self.clock()
        with self._lock:
            r = self.robot(obs.robot_id)
            age = now - obs.stamp
            if age > self.cfg.max_obs_age_s:
                return self._reject(r, "stale_observation", f"observation is {age:.2f} s old")
            last_t = (r.last_slam.stamp if isinstance(obs, SlamObservation) and r.last_slam
                      else r.last_fix[0] if r.last_fix else None)
            if last_t is not None and obs.stamp < last_t:
                return self._reject(r, "out_of_order", "older than the previous observation")
            if isinstance(obs, MapPoseObservation):
                return self._update_map_pose(r, obs)
            return self._update_slam(r, obs)

    def _update_map_pose(self, r: _Robot, obs: MapPoseObservation) -> dict:
        if self.map_id is None:
            return self._reject(r, "no_map", "no blueprint loaded")
        if obs.map_id != self.map_id or obs.map_version != self.map_version:
            self._set(r, LocStatus.MAP_MISMATCH,
                      f"pose for {obs.map_id} v{obs.map_version}, current map {self.map_id} v{self.map_version}")
            return self._reject(r, "map_version_mismatch", r.reason)
        r.last_fix = (obs.stamp, obs.pose, obs.source, None, obs.timestamp_basis, obs.position_std_m,
                      obs.heading_std_rad)
        r.fix_scale, r.fix_alignment = "metric", "external"
        r.last_accept = self.clock()
        r.had_fix = True
        if self._plausible(obs.pose):
            self._set(r, LocStatus.LOCALIZED, None)
        else:
            self._set(r, LocStatus.DEGRADED, "pose outside the field")
        return {"accepted": True, "status": r.status.value, "reason": r.reason}

    def _update_slam(self, r: _Robot, obs: SlamObservation) -> dict:
        r.last_slam = obs
        r.last_accept = self.clock()
        if obs.pose_slam is not None and obs.pose_slam.frame != FRAME_SLAM:
            return self._reject(r, "wrong_frame", "SlamObservation.pose_slam must be in the slam frame")
        tracked = obs.tracking_state == "Tracking" and obs.pose_slam is not None
        if r.alignment and obs.frame_key != r.alignment.frame_key:
            same_map = (obs.slam_map_id or None) == (r.alignment.slam_map_id or None)
            r.alignment = None  # another SLAM frame: the old alignment is meaningless
            r.confirm, r.dr_since = [], None
            self._set(r, LocStatus.LOST if r.had_fix else LocStatus.UNLOCALIZED,
                      "slam map reset: slam->map alignment invalidated, re-anchoring needed" if same_map else
                      f"observation from another SLAM map ({obs.slam_map_id or 'session map'}): alignment invalidated")
            return {"accepted": True, "status": r.status.value, "reason": r.reason}
        if not tracked:
            if r.status == LocStatus.ASSUMED_INITIAL:
                return {"accepted": True, "status": r.status.value, "reason": "waiting for SLAM tracking"}
            r.confirm = []
            if r.had_fix and r.lost_since is None:
                r.lost_since = obs.stamp
            dr = (self.cfg.dead_reckoning_max_s > 0 and r.dr_since is not None and r.last_fix is not None
                  and r.last_fix[2] == "dead_reckoning")
            if dr and obs.stamp - r.dr_since <= self.cfg.dead_reckoning_max_s:
                self._set(r, LocStatus.DEGRADED, f"slam {obs.tracking_state.lower()}: dead reckoning for "
                                                 f"{obs.stamp - r.dr_since:.1f} s since the last SLAM fix")
            else:
                self._set(r, LocStatus.LOST if r.had_fix else LocStatus.UNLOCALIZED,
                          f"slam {obs.tracking_state.lower()}" + (": dead reckoning limit exceeded" if dr else ""))
            return {"accepted": True, "status": r.status.value, "reason": r.reason}
        if r.pending_anchor is not None:
            self._anchor(r, obs)
        a = r.alignment
        if a is None:
            self._set(r, LocStatus.UNLOCALIZED, "slam tracking but no slam->map alignment (initial pose unknown)")
            return {"accepted": True, "status": r.status.value, "reason": r.reason}
        if a.frame_signature != self.frame_signature:
            self._set(r, LocStatus.MAP_MISMATCH, "alignment was made for another map frame")
            return {"accepted": True, "status": r.status.value, "reason": r.reason}
        yaw = a.sim.apply_yaw(obs.pose_slam.yaw)
        if not a.sim.has_scale:
            r.last_fix = (obs.stamp, Pose2D(math.nan, math.nan, yaw), obs.source, obs.frame_id,
                          obs.timestamp_basis, None, None)
            r.assumed = None
            self._set(r, LocStatus.UNLOCALIZED,
                      "slam scale unknown (monocular): heading only, position not expressible in metres")
            return {"accepted": True, "status": r.status.value, "reason": r.reason}
        p = a.sim.apply(obs.pose_slam)
        std = a.sim.rms_residual_m
        # relocalisation after a loss: confirm over several consistent frames before reporting LOCALIZED
        if r.lost_since is not None:
            r.relocalizations += 1
            r.last_reloc_latency_s = obs.stamp - r.lost_since
            r.lost_since = None
            r.confirm = [p]
        elif r.confirm:
            q = r.confirm[-1]
            jump = math.hypot(p.x - q.x, p.y - q.y)
            turn = abs(wrap(p.yaw - q.yaw))
            r.confirm = r.confirm + [p] if (jump <= self.cfg.reloc_max_jump_m and turn <= self.cfg.reloc_max_jump_rad) else [p]
        r.last_fix = (obs.stamp, p, obs.source, obs.frame_id, obs.timestamp_basis, std, None)
        r.fix_scale, r.fix_alignment = a.sim.scale_status, a.sim.method
        r.assumed = None
        r.had_fix = True
        r.dr_since = None
        n = obs.num_tracked_landmarks
        if r.confirm and len(r.confirm) < self.cfg.reloc_confirm_frames:
            self._set(r, LocStatus.DEGRADED, f"relocalised, confirming ({len(r.confirm)}/{self.cfg.reloc_confirm_frames} "
                                             "consistent frames)")
            return {"accepted": True, "status": r.status.value, "reason": r.reason}
        r.confirm = []
        if not self._plausible(p):
            self._set(r, LocStatus.DEGRADED, "pose outside the field (alignment or scale wrong?)")
        elif obs.map_valid is False:
            self._set(r, LocStatus.DEGRADED, "slam map not validated (slam/validity.py)")
        elif n is not None and n < self.cfg.min_tracked_landmarks:
            self._set(r, LocStatus.DEGRADED, f"slam tracking margin low ({n} tracked map points < "
                                             f"{self.cfg.min_tracked_landmarks}; engine loses track below 20)")
        else:
            self._set(r, LocStatus.LOCALIZED, None)
        return {"accepted": True, "status": r.status.value, "reason": r.reason}

    def update_odometry(self, robot_id: str, dx_m: float, dy_m: float, dyaw_rad: float, stamp: float,
                        std_growth_m: float | None = None) -> dict:
        """Dead reckoning step (robot_base motion since the last fix, e.g. from a commanded move + gyro). Only
        propagates an existing map pose; the result is DEGRADED with source dead_reckoning, never LOCALIZED."""
        with self._lock:
            r = self.robot(robot_id)
            if not r.last_fix or math.isnan(r.last_fix[1].x):
                return self._reject(r, "no_fix", "dead reckoning needs a previous map pose")
            t0, p, src0, _, _, pstd, hstd = r.last_fix
            if stamp < t0:
                return self._reject(r, "out_of_order", "odometry older than the last fix")
            if src0 != "dead_reckoning":
                r.dr_since = t0  # the SLAM / map fix the dead reckoning starts from
            elif r.dr_since is not None and self.cfg.dead_reckoning_max_s > 0 and stamp - r.dr_since > self.cfg.dead_reckoning_max_s:
                return self._reject(r, "dead_reckoning_limit", f"{stamp - r.dr_since:.1f} s since the last fix")
            c, s = math.cos(p.yaw), math.sin(p.yaw)
            q = Pose2D(p.x + c * dx_m - s * dy_m, p.y + s * dx_m + c * dy_m, wrap(p.yaw + dyaw_rad))
            nstd = None if std_growth_m is None else (pstd or 0.0) + std_growth_m
            r.last_fix = (stamp, q, "dead_reckoning", None, "estimate_time", nstd, hstd)
            r.last_accept = self.clock()
            self._set(r, LocStatus.DEGRADED, "dead reckoning since the last SLAM fix" if self._plausible(q)
                      else "dead reckoning pose outside the field")
            return {"accepted": True, "status": r.status.value, "reason": r.reason}

    def _plausible(self, p: Pose2D) -> bool:
        if not self.field_size:
            return True
        w, h, m = *self.field_size, self.cfg.field_margin_m
        return -m <= p.x <= w + m and -m <= p.y <= h + m

    @staticmethod
    def _set(r: _Robot, st: LocStatus, reason: str | None) -> None:
        r.status, r.reason = st, reason

    def _reject(self, r: _Robot, key: str, detail: str | None) -> dict:
        r.rejected[key] = r.rejected.get(key, 0) + 1
        return {"accepted": False, "status": r.status.value, "reason": f"{key}: {detail}"}

    # ------------------------------------------------------------------ outputs
    def get(self, robot_id: str) -> PoseEstimate:
        now = self.clock()
        with self._lock:
            r = self.robot(robot_id)
            st, reason = r.status, r.reason
            a = r.alignment
            if a and self.frame_signature and a.frame_signature != self.frame_signature:
                st, reason = LocStatus.MAP_MISMATCH, "alignment was made for another map frame"
            idle = None if r.last_accept is None else now - r.last_accept
            if st in (LocStatus.LOCALIZED, LocStatus.DEGRADED) and idle is not None:
                if idle > self.cfg.lost_after_s:
                    st, reason = LocStatus.LOST, f"no observation for {idle:.1f} s"
                elif idle > self.cfg.stale_after_s:
                    st, reason = LocStatus.STALE, f"no observation for {idle:.1f} s"
            scale = a.sim.scale_status if (a and a.sim.has_scale) else "unscaled"
            align = a.sim.method if a else ("pending_operator_anchor" if r.pending_anchor else "none")
            if r.last_fix and r.fix_alignment == "external":
                scale, align = r.fix_scale, "external"  # pose came in already in the map frame
            if st == LocStatus.ASSUMED_INITIAL and r.assumed:
                o = r.assumed
                return PoseEstimate(robot_id, st, o.stamp, o.pose.x, o.pose.y, o.pose.yaw, "operator_initial", 0.0,
                                    reason, self.map_id, self.map_version, scale, align, o.timestamp_basis,
                                    age_s=now - o.stamp)
            x = y = yaw = None
            stamp = src = basis = fid = None
            pstd = hstd = None
            if r.last_fix:
                stamp, p, src, fid, basis, pstd, hstd = r.last_fix
                yaw = p.yaw
                if st in POSITION_OK and not math.isnan(p.x):
                    x, y = p.x, p.y
            if st in (LocStatus.LOST, LocStatus.MAP_MISMATCH):
                x = y = yaw = None  # contract: unknown -> null (the last fix stays in `status()` for debugging)
            age = None if stamp is None else now - stamp
            return PoseEstimate(robot_id, st, stamp, x, y, yaw, src, self._confidence(st, scale, src, age), reason,
                                self.map_id, self.map_version, scale, align, basis, pstd, hstd, fid, age)

    @staticmethod
    def _confidence(st: LocStatus, scale: str, src: str | None, age: float | None) -> float:
        """HEURISTIC 0..1 for ranking / display, NOT a probability (no calibrated error model yet)."""
        base = {LocStatus.LOCALIZED: 0.8, LocStatus.DEGRADED: 0.4, LocStatus.STALE: 0.3}.get(st, 0.0)
        if base == 0.0:
            return 0.0
        base *= {"metric": 1.0, "estimated": 0.7}.get(scale, 0.5)
        if src == "simulated":
            base *= 0.5  # simulated input: confidence only exercises the pipeline
        if src == "dead_reckoning":
            base *= 0.6
        if age is not None and age > 0:
            base *= math.exp(-age / 3.0)
        return max(0.0, min(1.0, base))

    def status(self, robot_id: str) -> dict:
        e = self.get(robot_id)
        r = self.robot(robot_id)
        with self._lock:
            return {**e.to_dict(), "camera_connected": r.camera_connected, "rejected": dict(r.rejected),
                    "alignment_detail": r.alignment.to_dict() if r.alignment else None,
                    "pending_anchor": r.pending_anchor is not None,
                    "last_slam_state": r.last_slam.tracking_state if r.last_slam else None,
                    "last_slam_epoch": r.last_slam.slam_epoch if r.last_slam else None,
                    "last_slam_frame_key": r.last_slam.frame_key if r.last_slam else None,
                    "last_tracked_landmarks": r.last_slam.num_tracked_landmarks if r.last_slam else None,
                    "lost_since": r.lost_since, "relocalizations": r.relocalizations,
                    "last_reloc_latency_s": r.last_reloc_latency_s,
                    "reloc_confirming": len(r.confirm) if r.confirm else 0,
                    "dead_reckoning_since": r.dr_since}

"""Part B navigation foundation: one object that the MQTT node, the HTTP API, the CLI and tests share.

Public interface (names follow the 2026-11-17 Part B task; transport-independent):

    load_blueprint(src)            -> Blueprint            normalise (blueprint_compat: Part B or dashboard form)
                                                           + parse + validate (does not touch the current map)
    build_occupancy_map(bp=None)   -> NavGrid              build / update the planning grid, set the map frame
    get_robot_pose(robot_id)       -> PoseEstimate         current map pose + honest status
    update_robot_pose(obs)         -> dict                 SLAM/VO (SlamObservation) or map-frame pose input
    get_localization_status(id)    -> dict                 status, reason, confidence, alignment, rejections
    publish_robot_pose(robot_id)   -> dict                 RobotPose message (published if a publisher is set)
    update_obstacles(list, source) -> dict                 dynamic obstacles (Part C) -> grid update
    check_navigation(id, request)  -> dict                 Part D nav request -> reachability verdict (no motion)
"""

from __future__ import annotations

import json
import threading
import time
from pathlib import Path
from typing import Callable

from localization.common import utc_iso
from localization.spatial.frames import Extrinsics

from . import messages as M
from .blueprint import Blueprint, BlueprintError, Shape, parse_blueprint
from .blueprint_compat import normalize_blueprint
from .frames import FRAME_MAP, Pose2D
from .grid import DynamicObstacle, GridConfig, NavGrid, parse_blueprint_shape
from .localization import LocalizationManager, LocConfig, LocStatus, MapPoseObservation, PoseEstimate, SlamObservation

Publisher = Callable[[str, dict, int, bool], None]  # (topic, payload, qos, retain)

OBSTACLE_CLASSES = {"doll": 0.08}  # object_class -> ASSUMED footprint radius [m] (Part C classes, 11-15 draft)


class NavigationFoundation:
    def __init__(self, grid_cfg: GridConfig | None = None, loc_cfg: LocConfig | None = None, clock=time.time,
                 publisher: Publisher | None = None, obstacle_ttl_s: float = 10.0):
        self.grid_cfg = grid_cfg or GridConfig()
        self.loc = LocalizationManager(loc_cfg, clock)
        self.clock = clock
        self.publisher = publisher
        self.obstacle_ttl_s = obstacle_ttl_s
        self.blueprint: Blueprint | None = None
        self.grid: NavGrid | None = None
        self._lock = threading.RLock()
        self.counters = {"blueprints_accepted": 0, "blueprints_rejected": 0, "detections_used": 0,
                         "detections_ignored": 0, "poses_published": 0, "nav_requests": 0}

    # ------------------------------------------------------------------ blueprint / map
    @staticmethod
    def load_blueprint(src: dict | str | Path) -> Blueprint:
        """Accepts the Part B form (contracts site-blueprint.v1) and the team dashboard's message / saved map
        document (nav/blueprint_compat.py converts them; anything unclear is rejected, never guessed)."""
        if isinstance(src, (str, Path)) and not str(src).lstrip().startswith("{"):
            src = json.loads(Path(src).read_text(encoding="utf-8"))
        elif isinstance(src, str):
            src = json.loads(src)
        n = normalize_blueprint(src)
        bp = parse_blueprint(n.blueprint)
        bp.input_format = n.input_format
        bp.warnings[:0] = n.warnings
        return bp

    def check_version(self, bp: Blueprint) -> str | None:
        """Reject a blueprint that would move the map backwards (e.g. an old retained message)."""
        cur = self.blueprint
        if cur is None or cur.map_id != bp.map_id:
            return None
        if bp.map_version < cur.map_version:
            return f"map_version {bp.map_version} is older than the current {cur.map_version}"
        if bp.map_version == cur.map_version and bp.content_hash() != cur.content_hash():
            return f"map_version {bp.map_version} reused with different content (bump the version)"
        return None

    def build_occupancy_map(self, bp: Blueprint | None = None) -> NavGrid:
        with self._lock:
            bp = bp or self.blueprint
            if bp is None:
                raise RuntimeError("no blueprint")
            err = self.check_version(bp)
            if err:
                raise BlueprintError([err])
            if self.grid is not None and self.grid.bp.frame_signature() == bp.frame_signature():
                self.grid.apply_blueprint(bp)
            else:
                self.grid = NavGrid(bp, self.grid_cfg)
            self.blueprint = bp
            self.loc.set_map(bp.map_id, bp.map_version, bp.frame_signature(), bp.width_m, bp.height_m)
            return self.grid

    def handle_blueprint(self, msg: dict) -> dict:
        """dogistics/site/blueprint handler: parse -> version check -> grid -> status (+ nav map) publish."""
        try:
            bp = self.load_blueprint(msg)
            same = (self.blueprint is not None and bp.map_id == self.blueprint.map_id
                    and bp.map_version == self.blueprint.map_version
                    and bp.content_hash() == self.blueprint.content_hash())
            if not same:
                self.build_occupancy_map(bp)
        except BlueprintError as e:
            self.counters["blueprints_rejected"] += 1
            d = msg if isinstance(msg, dict) else {}
            st = M.blueprint_status_message(False, d.get("blueprint_id"), d.get("map_id"),
                                            d.get("map_version", d.get("version")), e.errors,
                                            input_format=_format_or_none(d))
            self._publish(M.T_BLUEPRINT_STATUS, st, 1, True)
            return st
        self.counters["blueprints_accepted"] += 1
        st = M.blueprint_status_message(True, bp.blueprint_id, bp.map_id, bp.map_version, warnings=bp.warnings,
                                        grid={**self.grid.version(), "counts": self.grid.counts()},
                                        input_format=bp.input_format)
        self._publish(M.T_BLUEPRINT_STATUS, st, 1, True)
        self.publish_nav_map()
        return st

    def nav_map_message(self) -> dict | None:
        if self.grid is None:
            return None
        d = self.grid.to_dict(include_layers=False)
        d.update(schema_version="nav-map.v1", message_id=M.message_id("map"),
                 timestamp=utc_iso(self.clock()))
        return d

    def publish_nav_map(self) -> dict | None:
        m = self.nav_map_message()
        if m is not None:
            self._publish(M.T_NAV_MAP, m, 1, True)
        return m

    # ------------------------------------------------------------------ localization
    def get_robot_pose(self, robot_id: str) -> PoseEstimate:
        return self.loc.get(robot_id)

    def update_robot_pose(self, obs: SlamObservation | MapPoseObservation) -> dict:
        return self.loc.update(obs)

    def feed_slam_frame(self, robot_id: str, rec: dict, stamp: float | None = None,
                        extrinsics: Extrinsics | None = None, timestamp_basis: str = "pc_receive",
                        source: str = "visual_slam", slam_map_id: str | None = None) -> dict:
        """Existing stella_vslam frame record (frames.jsonl / live session) -> localization update.
        `slam_map_id`: prior map file the engine was started with (None = map built in this session)."""
        obs = SlamObservation.from_engine_frame(robot_id, rec, self.clock() if stamp is None else stamp,
                                                extrinsics or self.loc.cfg.extrinsics, timestamp_basis, source,
                                                slam_map_id=slam_map_id)
        return self.loc.update(obs)

    def get_localization_status(self, robot_id: str) -> dict:
        return self.loc.status(robot_id)

    def publish_robot_pose(self, robot_id: str) -> dict:
        msg = M.robot_pose_message(self.loc.get(robot_id))
        self._publish(M.T_POSE.format(robot_id=robot_id), msg, 0, False)
        self.counters["poses_published"] += 1
        return msg

    # ------------------------------------------------------------------ obstacles (Part C)
    def update_obstacles(self, obstacles: list[dict], source: str, ttl_s: float | None = None,
                         replace_source: bool = True) -> dict:
        """obstacles: [{"obstacle_id", "shape": canonical map-metre shape, "object_class"?, "stamp"?}]"""
        if self.grid is None:
            raise RuntimeError("no occupancy map: load a blueprint first")
        now = self.clock()
        ttl = self.obstacle_ttl_s if ttl_s is None else ttl_s
        dyn = [DynamicObstacle(o["obstacle_id"], parse_blueprint_shape(o["shape"]), source, o.get("stamp", now),
                               None if ttl is None or ttl <= 0 else o.get("stamp", now) + ttl, o.get("object_class"))
               for o in obstacles]
        with self._lock:
            self.grid.expire(now)
            out = self.grid.update_obstacles(dyn, source, replace_source)
        return out

    def handle_detection(self, msg: dict) -> bool:
        """object-detection.v1 -> dynamic obstacle when the class blocks motion and a map position exists in the
        CURRENT map. Detections without map_position cannot be placed (Part B/C still to agree who projects them)."""
        cls = msg.get("object_class")
        mp = msg.get("map_position")
        if cls not in OBSTACLE_CLASSES or not mp or self.grid is None or mp.get("map_id") != self.grid.bp.map_id:
            self.counters["detections_ignored"] += 1
            return False
        r = OBSTACLE_CLASSES[cls] + float(mp.get("position_std_m") or 0.0)
        rid = msg.get("robot_id", "unknown")
        res = self.update_obstacles([{"obstacle_id": msg.get("detection_id", "det"), "object_class": cls,
                                      "shape": {"type": "circle", "cx_m": mp["x_m"], "cy_m": mp["y_m"],
                                                "radius_m": r}}],
                                    source=f"detections:{rid}", replace_source=False)
        self.counters["detections_used"] += 1
        if res["cells_changed"]:
            self.publish_nav_map()
        return True

    # ------------------------------------------------------------------ navigation requests (Part D)
    def check_navigation(self, robot_id: str, req: dict) -> dict:
        """Answers 'can this robot go there?' with a plan on the current grid. Motion execution is NOT implemented:
        a feasible goal is answered `planned` with execution 'not_implemented'."""
        self.counters["nav_requests"] += 1
        rid_req = req.get("request_id")
        goal = req.get("goal") or {}
        g = self.grid

        def out(status, code=None, reason=None, plan=None, cur=None):
            m = M.nav_status_message(robot_id, status, g.bp.map_id if g else None, g.bp.map_version if g else None,
                                     request_id=rid_req, task_id=req.get("task_id"), current=cur, goal=goal or None,
                                     error_code=code, reason=reason, plan=plan)
            self._publish(M.T_NAV_STATUS.format(robot_id=robot_id), m, 1, False)
            return m

        if g is None:
            return out("rejected", "NO_MAP", "no blueprint loaded")
        try:
            gx, gy = float(goal["x_m"]), float(goal["y_m"])
        except (KeyError, TypeError, ValueError):
            return out("rejected", "BAD_REQUEST", "goal.x_m / goal.y_m missing")
        if goal.get("map_id") not in (None, g.bp.map_id):
            return out("rejected", "MAP_MISMATCH", f"goal for map {goal.get('map_id')}, current {g.bp.map_id}")
        cur = self.loc.get(robot_id)
        if cur.status == LocStatus.STALE:
            return out("failed", "POSE_STALE", cur.reason, cur=cur)
        if cur.status == LocStatus.MAP_MISMATCH:
            return out("failed", "MAP_MISMATCH", cur.reason, cur=cur)
        if cur.status not in (LocStatus.LOCALIZED, LocStatus.DEGRADED) or not cur.has_position:
            return out("failed", "UNLOCALIZED", f"robot pose is {cur.status.value}: {cur.reason}", cur=cur)
        res = self.grid.plan((cur.x, cur.y), (gx, gy))
        if not res.ok:
            return out("failed", res.error_code, res.reason, cur=cur)
        return out("planned", None, "path found; motion execution is not implemented yet (B-06)",
                   plan=res.to_dict(), cur=cur)

    # ------------------------------------------------------------------ misc
    def set_initial_pose(self, robot_id: str, x: float, y: float, yaw: float, **kw) -> dict:
        return self.loc.set_initial_pose(robot_id, Pose2D(x, y, yaw, FRAME_MAP), **kw)

    def tick(self, robot_ids: list[str] | None = None) -> list[dict]:
        """Periodic work: expire obstacles, publish every known robot's pose."""
        if self.grid is not None and self.grid.expire(self.clock()):
            self.publish_nav_map()
        return [self.publish_robot_pose(r) for r in (robot_ids or self.loc.robots())]

    def _publish(self, topic: str, payload: dict, qos: int, retain: bool) -> None:
        if self.publisher is not None:
            self.publisher(topic, payload, qos, retain)


def _format_or_none(msg: dict) -> str | None:
    from .blueprint_compat import detect_format

    try:
        return detect_format(msg)
    except BlueprintError:
        return None


__all__ = ["NavigationFoundation", "Shape", "OBSTACLE_CLASSES"]

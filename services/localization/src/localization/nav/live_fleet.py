"""Live multi-robot navigation node (2026-11-30): the sim-only Shared World Model chain, connected to real robots.

One process runs:
  * WorldModelNode(SharedWorldModel)  - fuses every robot's observations, publishes dogistics/nav/world (unchanged)
  * one LiveRobot per robot           - VirtualRobot's bus side (blueprint -> grid, world snapshot, replan check),
                                        with the three simulator seams replaced by real I/O:
      pose    : a PoseSource (real: open_loop.DeadReckoningPose = gyro dead reckoning + SLAM pose + AprilTag gate
                + sonar wall fix; test: SimPoseSource). A dead-reckoning-only pose older than `max_dr_motions`
                motions is treated as UNKNOWN -> the follower gets no pose -> no motion (never drive on a stale guess).
      sensor  : the front sonar (MotionResult.sonar_cm_after / telemetry) -> free/occupied grid cells
                -> local-observation.v1 (source "real_sonar") -> shared map. Only sent with a localized pose.
      motion  : nav/request -> A* on (shared map + own observations + other robots' bodies) -> PathFollower
                (MechDog MQTT commands, firmware sonar stop untouched) -> nav/status moving / arrived / failed.
                A new world snapshot that blocks the current path aborts the follower and replans (max_replans).
  * optional task handlers (dogistics/robots/<id>/task): the hopper controller runs as a task of the worker.

What this does NOT do: fuse two SLAM maps with each other (no cross-robot map alignment exists; each robot's SLAM is
aligned to the blueprint `map` frame by its own Sim2, and only map-frame grid cells are shared).

    python -m localization.nav.live_fleet --host 172.30.1.70 --port 1885 --robots mechdog-01,mechdog-02 \
        --confirm-motion [--slam mechdog-01=map.msg,align.json,127.0.0.1:7100] [--camera-relay http://127.0.0.1:8180]
"""
from __future__ import annotations

import argparse
import json
import math
import threading
import time
from dataclasses import dataclass, field

import numpy as np

from localization.nav import messages as M
from localization.nav.executor import FollowerConfig, PathFollower
from localization.nav.localization import MapPoseObservation, Pose2D
from localization.nav.multisim import VirtualRobot
from localization.nav.observation import FREE, OCCUPIED, SensorModel
from localization.nav.world_model import FusionPolicy, SharedWorldModel, WorldModelNode, planning_view

T_TASK = M.PREFIX + "/robots/{robot_id}/task"
T_TASK_STATUS = M.PREFIX + "/robots/{robot_id}/task/status"
GOOD_SOURCES = ("slam_localized", "apriltag_fused", "sim", "external_reference")


@dataclass
class SonarModel(SensorModel):
    """Front ultrasonic sensor (MechDog I2C 0x77). Cone and range are ASSUMED (datasheet-like), not measured here."""
    range_m: float = 1.2
    hfov_deg: float = 30.0
    min_range_m: float = 0.03
    confidence: float = 0.7
    kind: str = "ultrasonic"
    mount_x_m: float = 0.12     # ahead of the body centre (same as the camera estimate)

    def to_dict(self) -> dict:
        return {"kind": self.kind, "range_m": self.range_m, "hfov_rad": round(math.radians(self.hfov_deg), 5),
                "min_range_m": self.min_range_m, "model": "3-ray cone", "provenance": "real sonar, cone assumed"}


def sonar_cells(grid, pose: tuple[float, float, float], dist_m: float | None, sensor: SonarModel) -> dict:
    """Cells seen by one sonar reading: FREE along 3 rays up to the echo, OCCUPIED at the echo (if within range).
    No echo (None / beyond range) -> free up to range on the centre ray only (weak evidence)."""
    x, y, yaw = pose
    sx, sy = x + sensor.mount_x_m * math.cos(yaw), y + sensor.mount_x_m * math.sin(yaw)
    res = grid.cfg.resolution_m
    cells: dict[tuple[int, int], int] = {}
    hit = dist_m is not None and sensor.min_range_m <= dist_m < sensor.range_m
    rays = (-sensor.hfov_deg / 2, 0.0, sensor.hfov_deg / 2) if hit else (0.0,)
    reach = dist_m if hit else sensor.range_m
    for da in rays:
        a = yaw + math.radians(da)
        n = max(1, int(reach / (res / 2)))
        for k in range(n):
            d = k * res / 2
            if d >= reach - res:
                break
            c = grid.world_to_cell(sx + d * math.cos(a), sy + d * math.sin(a))
            if c is not None and cells.get(c) != OCCUPIED:
                cells[c] = FREE
        if hit:
            c = grid.world_to_cell(sx + reach * math.cos(a), sy + reach * math.sin(a))
            if c is not None:
                cells[c] = OCCUPIED
    return cells


class GuardedPose:
    """PoseSource wrapper: refuses a dead-reckoning-only pose after `max_dr_motions` motions without a real fix."""

    def __init__(self, inner, max_dr_motions: int = 3):
        self.inner, self.max_dr = inner, max_dr_motions
        self.dr_motions = 0
        self.refused = 0

    def source(self) -> str:
        return getattr(self.inner, "src", None) or getattr(self.inner, "source", "unknown")

    def note_motion(self) -> None:
        self.dr_motions = 0 if self.source() in GOOD_SOURCES else self.dr_motions + 1

    def trusted(self) -> bool:
        return self.source() in GOOD_SOURCES or self.dr_motions <= self.max_dr

    def latest(self, rid):
        return self.inner.latest(rid) if self.trusted() else None

    def invalidate(self, rid):
        self.inner.invalidate(rid)

    def request(self, rid, reason):
        if not self.trusted():
            self.refused += 1
            return None
        return self.inner.request(rid, reason)


class _Instrumented:
    """Actuator wrapper: after every motion -> pose + sonar observation on the bus."""

    def __init__(self, inner, after):
        self.inner, self.after = inner, after

    def _do(self, fn, *a):
        r = fn(*a)
        self.after(r)
        return r

    def move_forward(self, step, ms):
        return self._do(self.inner.move_forward, step, ms)

    def turn_left(self, deg):
        return self._do(self.inner.turn_left, deg)

    def turn_right(self, deg):
        return self._do(self.inner.turn_right, deg)

    def stop(self):
        return self.inner.stop()

    def get_status(self):
        return self.inner.get_status() if hasattr(self.inner, "get_status") else {}


class LiveRobot(VirtualRobot):
    """VirtualRobot's bus logic with real pose / sonar / motion."""

    def __init__(self, robot_id: str, transport, clock, actuator, poses, sonar_reader=None, astar=None,
                 follower_cfg: FollowerConfig | None = None, sensor: SonarModel | None = None,
                 robot_radius_m: float = 0.16, max_dr_motions: int = 3, max_replans: int = 3,
                 task_handlers: dict | None = None):
        super().__init__(robot_id, transport, clock, sensor or SonarModel(), astar, auto_replan=False)
        self.poses = GuardedPose(poses, max_dr_motions)
        self.actuator = _Instrumented(actuator, self._after_motion)
        self.sonar_reader = sonar_reader          # () -> sonar distance [m] | None (fresh telemetry), optional
        self.fcfg = follower_cfg or FollowerConfig()
        self.robot_radius_m = robot_radius_m
        self.max_replans = max_replans
        self.others: dict[str, dict] = {}
        self.task_handlers = task_handlers or {}
        self.job: threading.Thread | None = None
        self._abort = threading.Event()
        self._replan = threading.Event()
        self.history: list[dict] = []
        transport.subscribe(M.T_NAV_REQUEST.format(robot_id=robot_id), 1)
        transport.subscribe(T_TASK.format(robot_id=robot_id), 1)

    # ------------------------------------------------------------------ bus
    def _on_message(self, topic: str, payload: bytes):
        super()._on_message(topic, payload)
        try:
            if topic == M.T_WORLD:
                msg = json.loads(payload)
                self.others = {r["robot_id"]: r for r in msg.get("robots", []) if r.get("robot_id") != self.robot_id}
                if self.job is not None and self.job.is_alive() and self.base is not None:
                    ok, _ = self.path_still_valid()
                    if not ok:
                        self._replan.set()
            elif topic == M.T_NAV_REQUEST.format(robot_id=self.robot_id):
                self._start(self._nav_job, json.loads(payload))
            elif topic == T_TASK.format(robot_id=self.robot_id):
                self._start(self._task_job, json.loads(payload))
        except Exception as e:  # noqa: BLE001
            self.errors.append(f"{topic}: {type(e).__name__}: {e}")

    def _start(self, fn, msg):
        if self.job is not None and self.job.is_alive():
            self._abort.set()                     # a new request preempts the old one (it stops at its next step)
            self.job.join(timeout=30)
        self._abort.clear()
        self.job = threading.Thread(target=fn, args=(msg,), daemon=True, name=f"{self.robot_id}-job")
        self.job.start()

    # ------------------------------------------------------------------ pose / sensor
    def publish_pose(self) -> dict:
        s = self.poses.inner.latest(self.robot_id) or (self.poses.inner.request(self.robot_id, "publish")
                                                        if self.poses.trusted() else None)
        if s is not None and self.base is not None and self.poses.trusted():
            self.simulated_pose = (s.x_m, s.y_m, s.yaw_rad)   # name kept from VirtualRobot: the measured pose
            self.loc.update(MapPoseObservation(self.robot_id, self.clock(), Pose2D(s.x_m, s.y_m, s.yaw_rad),
                                               self.base.bp.map_id, self.base.bp.map_version,
                                               source=self.poses.source(), timestamp_basis="pc_receive"))
        msg = M.robot_pose_message(self.loc.get(self.robot_id))
        self._pub(M.T_POSE.format(robot_id=self.robot_id), msg, 0)
        if s is not None:
            # the sample was taken for publishing; the follower must request its own one stamped after the motion end
            self.poses.inner.invalidate(self.robot_id)
        return msg

    def _after_motion(self, r) -> None:
        self.poses.note_motion()
        self._observe(getattr(r, "sonar_cm_after", None))

    def observe_now(self) -> dict:
        """Stationary update (no motion): current pose (e.g. a fresh SLAM pose) + one sonar reading from telemetry."""
        return self._observe(None)

    def _observe(self, d_cm) -> dict:
        pose = self.publish_pose()
        if self.base is None or self.local is None:
            return pose
        if pose.get("localization_status") not in ("localized", "degraded") or self.simulated_pose is None:
            return pose                           # no observation from an unknown pose (world model rejects it too)
        if d_cm is None and self.sonar_reader is not None:
            d = self.sonar_reader()
        else:
            d = None if d_cm is None else d_cm / 100.0
        cells = sonar_cells(self.base, self.simulated_pose, d, self.sensor)
        if cells:
            self.local.apply(cells, self.clock())
            self.seq += 1
            from localization.nav.observation import observation_message
            msg = observation_message(self.robot_id, self.seq, self.clock(), self.base, pose, cells, self.sensor,
                                      source="real_sonar", timestamp_basis="pc_receive")
            self._pub(M.T_OBSERVATION.format(robot_id=self.robot_id), msg)
        return pose

    # ------------------------------------------------------------------ planning view with other robots
    def knowledge_state(self) -> np.ndarray:
        st = super().knowledge_state()
        now = time.time()
        for r in self.others.values():
            p = r.get("pose") or {}
            if r.get("pose_stale") or p.get("x_m") is None:
                continue
            ox, oy = float(p["x_m"]), float(p["y_m"])
            rad = self.robot_radius_m
            for iy in range(st.shape[0]):
                for ix in range(st.shape[1]):
                    cx, cy = self.base.cell_to_world(iy, ix)
                    if (cx - ox) ** 2 + (cy - oy) ** 2 <= rad * rad:
                        st[iy, ix] = OCCUPIED
        del now
        return st

    # ------------------------------------------------------------------ jobs
    def _status(self, status, request_id=None, reason=None, goal=None, plan=None, error_code=None, task_id=None):
        msg = M.nav_status_message(self.robot_id, status, self.base.bp.map_id if self.base else None,
                                   self.base.bp.map_version if self.base else None, request_id=request_id,
                                   current=self.loc.get(self.robot_id), goal=goal, error_code=error_code,
                                   reason=reason, plan=plan, task_id=task_id, execution="live")
        self.history.append({"t": self.clock(), "status": status, "reason": reason, "request_id": request_id})
        self._pub(M.T_NAV_STATUS.format(robot_id=self.robot_id), msg)

    def _nav_job(self, req: dict) -> None:
        rid_req = req.get("request_id")
        g = req.get("goal") or {}
        goal = (float(g["x_m"]), float(g["y_m"]))
        gmsg = {"map_id": self.base.bp.map_id if self.base else None, "x_m": goal[0], "y_m": goal[1]}
        if self.base is None:
            return self._status("rejected", rid_req, "no blueprint", gmsg, error_code="NO_MAP")
        self.current_goal = goal
        self.publish_pose()
        if not self.poses.trusted() or self.loc.get(self.robot_id).status.value not in ("localized", "degraded"):
            return self._status("failed", rid_req, "pose unknown: refusing to move", gmsg,
                                error_code="UNLOCALIZED", task_id=req.get("task_id"))
        self._status("moving", rid_req, "following", gmsg, task_id=req.get("task_id"))
        res = None
        for attempt in range(self.max_replans + 1):
            self._replan.clear()
            grid, _unk = planning_view(self.base, self.knowledge_state())
            fol = PathFollower(grid, self.actuator, self.poses, robot_id=self.robot_id, cfg=self.fcfg,
                               should_abort=lambda: self._abort.is_set() or self._replan.is_set())
            res = fol.follow(goal)
            if self._abort.is_set():
                return self._status("failed", rid_req, "preempted / stopped", gmsg, task_id=req.get("task_id"))
            if not self._replan.is_set():
                break
        st = res.status if res.status in M.NAV_STATUSES else "failed"
        self.last_result = res
        self._status(st, rid_req, res.reason, gmsg, task_id=req.get("task_id"),
                     error_code="NO_PATH" if st == "blocked" else None)
        if st != "arrived":
            try:
                self.actuator.stop()
            except Exception:  # noqa: BLE001
                pass

    def _task_job(self, task: dict) -> None:
        kind = task.get("kind")
        topic = T_TASK_STATUS.format(robot_id=self.robot_id)
        base = {"task_id": task.get("task_id"), "robot_id": self.robot_id, "kind": kind}
        h = self.task_handlers.get(kind)
        if h is None:
            self._pub(topic, {**base, "status": "rejected", "reason": f"no handler for task kind {kind!r}"})
            return
        self._pub(topic, {**base, "status": "accepted"})

        def progress(**kw):
            self._pub(topic, {**base, "status": "running", **kw})

        try:
            out = h(self, task, progress, self._abort) or {}
        except Exception as e:  # noqa: BLE001
            out = {"status": "failed", "reason": f"{type(e).__name__}: {e}"}
        self._pub(topic, {**base, **out})
        self.publish_pose()


# ---------------------------------------------------------------------------------------------- fleet
@dataclass
class LiveFleet:
    world: SharedWorldModel
    node: WorldModelNode
    robots: dict[str, LiveRobot] = field(default_factory=dict)

    @classmethod
    def build(cls, transport_factory, robot_parts: dict, clock=time.time, policy: FusionPolicy | None = None,
              **robot_kw) -> "LiveFleet":
        """robot_parts: {robot_id: {"actuator": ..., "poses": ..., "sonar_reader": ..., "task_handlers": ...}}"""
        world = SharedWorldModel(policy or FusionPolicy(), clock)
        node = WorldModelNode(world, transport_factory("dogistics-world"))
        lock = threading.RLock()                 # robots publish from their own job threads (loopback: same thread)
        inner = node.t.on_message

        def locked(topic, payload):
            with lock:
                inner(topic, payload)

        node.t.on_message = locked
        robots = {rid: LiveRobot(rid, transport_factory(f"dogistics-live-{rid}"), clock, **parts, **robot_kw)
                  for rid, parts in robot_parts.items()}
        return cls(world, node, robots)


def hopper_task_handler(host: str | None, extra_args: list[str] | None = None):
    """Task kind 'hopper': run the existing hopper controller (robot/hopper_run.py) on this robot's link.
    Exit codes -> status: 0 done (actuation unverified: no sensor), 5/7 alignment failed, 6 spotter unavailable,
    8 stopped/backed out (no observation inside)."""

    def handler(robot: LiveRobot, task: dict, progress, abort):
        from localization.robot import hopper_run
        argv = ["--robot-id", robot.robot_id] + (["--host", host] if host else [])
        if task.get("spotter_id"):
            argv += ["--spotter", task["spotter_id"]]
        argv += list(extra_args or [])
        progress(phase="HOPPER_TASK_START", argv=argv)
        link = getattr(robot.actuator.inner, "l", None)          # EstimatingRobot.l = the MechDogMqttLink
        code = hopper_run.main(argv, link=link)
        status = {0: "done", 6: "failed", 5: "failed", 7: "failed", 8: "failed"}.get(code, "failed")
        reason = {0: "hopper cycle commands completed", 5: "alignment timeout", 6: "spotter unavailable",
                  7: "alignment failed (RECOVERY_REQUIRED)", 8: "no observation during entry: stopped/backed out",
                  2: "camera not found"}.get(code, f"exit {code}")
        return {"status": status, "exit_code": code, "reason": reason, "actuation": "unverified"}

    return handler


def _real_parts(rid: str, host: str | None, bp: dict, slam: dict | None, tag: bool) -> dict:
    """Real robot: MechDogMqttLink + DeadReckoningPose (gyro DR + optional SLAM + sonar wall fix)."""
    from localization.nav.open_loop import DeadReckoningPose, EstimatingRobot, Live
    from localization.robot.mqtt_link import MechDogMqttLink

    start = next((it for it in bp.get("robot_starts", []) + bp.get("items", [])
                  if it.get("robot_id") == rid and (it.get("kind") in (None, "robot_start"))), None)
    if start is None and not slam:
        raise SystemExit(f"refused: {rid} has neither a SLAM map + alignment (relocalisation) nor a robot_start in "
                         "the map - the start pose is never invented")
    link = MechDogMqttLink(host=host, robot_id=rid)
    live = Live()
    nav = None
    if slam:
        from localization.nav.service import NavigationFoundation
        from localization.nav.slam_pose import SlamFeed
        import os
        os.environ["LOC_SLAM_ENGINE"] = slam["engine"]           # read at SlamFeed creation (one robot at a time)
        nav = NavigationFoundation()
        # demo decision (11-30): prior map, localisation only (map_in -> mapping off). The camera sends <= 2 fps
        # (firmware/esp32s3_camera), so every new frame goes to SLAM as it arrives (no sonar-triggered resend of the
        # same frame, no extra rate cap).
        feed = SlamFeed(nav, rid, slam["map"], slam.get("camera_url"), cam_x_m=0.12, max_fps=None, link=None)
        nav.loc.import_alignment(rid, json.loads(open(slam["align"], encoding="utf-8").read()))
        feed.start()
    init = None
    if nav is not None:
        # start from SLAM relocalisation in the map frame (prior map + Sim2). An UNALIGNED SLAM pose is only in the
        # robot's own frame: LocalizationManager does not turn it into a map pose, so it can never start motion here.
        probe = DeadReckoningPose(rid, (0.0, 0.0, 0.0), live, nav=nav)
        sp, why = probe.slam_pose(0.0, float(slam.get("wait_s", 60.0)))
        if sp is not None:
            init = (sp, "slam_relocalised")
        print(json.dumps({"robot": rid, "start": "slam" if sp else None, "why": None if sp else why}), flush=True)
    if init is None and start is not None:
        p = start.get("pose") or start
        x = float(p.get("x", p.get("x_m")))
        y = float(p.get("y", p.get("y_m")))
        yaw = math.radians(float(p.get("heading_deg", 0.0))) if "heading_deg" in p else float(p.get("heading_rad", 0.0))
        init = ((x, y, yaw), "robot_start")
    if init is None:
        raise SystemExit(f"refused: {rid}: SLAM did not relocalise ({why}) and the map has no robot_start "
                         "- not moving on an invented pose")
    pose = DeadReckoningPose(rid, init[0], live, nav=nav, link=link,
                             box=(float(bp["width_m"]), float(bp["height_m"])))
    pose.src = "slam_localized" if init[1] == "slam_relocalised" else "dead_reckoning"
    pose.init_source = init[1]
    del tag
    def sonar_m():
        t = link.tel or {}
        return None if t.get("sonar_cm") is None or t.get("sonar_valid", 1) == 0 else t["sonar_cm"] / 100.0

    return {"actuator": EstimatingRobot(link, pose, live), "poses": pose, "sonar_reader": sonar_m}


def main(argv=None) -> int:
    from localization.nav.mqtt_node import PahoTransport

    ap = argparse.ArgumentParser(prog="live-fleet")
    ap.add_argument("--host", required=True)
    ap.add_argument("--port", type=int, default=1885)
    ap.add_argument("--robots", required=True)
    ap.add_argument("--blueprint", required=True, help="the applied map JSON (same as dashboard site/blueprint)")
    ap.add_argument("--publish-blueprint", action="store_true", help="publish it retained (if the dashboard did not)")
    ap.add_argument("--slam", action="append", default=[], help="ROBOT=map,align,host:port[,camera_url]")
    ap.add_argument("--camera-relay", default=None, help="sets DG_CAMERA_RELAY for the hopper task")
    ap.add_argument("--confirm-motion", action="store_true")
    ap.add_argument("--tick-s", type=float, default=2.0, help="standing robots: pose + sonar observation period")
    a = ap.parse_args(argv)
    if not a.confirm_motion:
        print("refused: real motion needs --confirm-motion (user approval)")
        return 2
    import os
    if a.camera_relay:
        os.environ["DG_CAMERA_RELAY"] = a.camera_relay
    bp = json.loads(open(a.blueprint, encoding="utf-8").read())
    slam = {}
    for s in a.slam:
        rid, rest = s.split("=", 1)
        f = rest.split(",")
        slam[rid] = {"map": f[0], "align": f[1], "engine": f[2], "camera_url": f[3] if len(f) > 3 else None}
    rids = [r.strip() for r in a.robots.split(",") if r.strip()]
    parts = {}
    for rid in rids:
        parts[rid] = _real_parts(rid, a.host, bp, slam.get(rid), False)
        parts[rid]["task_handlers"] = {"hopper": hopper_task_handler(a.host)}
    fleet = LiveFleet.build(lambda cid: PahoTransport(a.host, a.port, client_id=cid), parts)
    ops = PahoTransport(a.host, a.port, client_id="dogistics-live-ops")
    if a.publish_blueprint:
        ops.publish(M.T_BLUEPRINT, json.dumps(bp, ensure_ascii=False), 1, True)
    print(json.dumps({"live_fleet": rids, "slam": list(slam), "broker": f"{a.host}:{a.port}"}), flush=True)
    try:
        while True:
            time.sleep(a.tick_s)
            for r in fleet.robots.values():
                if r.job is not None and r.job.is_alive():
                    continue                       # moving: the motion hook already publishes
                dr = r.poses.inner
                if getattr(dr, "nav", None) is not None:
                    sp, _why = dr.slam_pose(time.time() - a.tick_s, 0.0)
                    if sp is not None:              # standing robot, fresh SLAM map pose
                        dr.est, dr.src = sp, "slam_localized"
                        dr.invalidate(r.robot_id)
                r.observe_now()
    except KeyboardInterrupt:
        pass
    finally:
        for r in fleet.robots.values():
            r._abort.set()
            try:
                r.actuator.stop()
            except Exception:  # noqa: BLE001
                pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

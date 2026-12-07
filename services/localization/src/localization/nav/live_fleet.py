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
from pathlib import Path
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
from localization.nav.observation import FREE, OCCUPIED, UNKNOWN, SensorModel
from localization.nav.world_model import FusionPolicy, SharedWorldModel, WorldModelNode, planning_view

T_TASK = M.PREFIX + "/robots/{robot_id}/task"
T_TASK_STATUS = M.PREFIX + "/robots/{robot_id}/task/status"
GOOD_SOURCES = ("slam_localized", "apriltag_fused", "sim", "external_reference")


@dataclass
class SonarModel(SensorModel):
    """Front ultrasonic sensor (MechDog I2C 0x77). Cone and range are ASSUMED (datasheet-like), not measured here."""
    range_m: float = 1.2
    hfov_deg: float = 25.0      # full cone; = apriltag/live.py beam_half_deg 12.5 (ASSUMED, not measured)
    min_range_m: float = 0.03
    confidence: float = 0.6     # lowered: 3-ray cone is an approximation of the real beam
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


SONAR_CLEAR_M = 0.50   # 12-03: 1호기 초음파가 빈 곳을 52 cm 로 읽어 목적지(그 0.4 m 뒤)가 막힘 → 0.35 에서 넓힘


class GuardedPose:
    """PoseSource wrapper: refuses a dead-reckoning-only pose after `max_dr_motions` motions without a real fix."""

    def __init__(self, inner, max_dr_motions: int = 3):
        self.inner, self.max_dr = inner, max_dr_motions
        self.dr_motions = 0
        self.refused = 0

    def source(self) -> str:
        return getattr(self.inner, "src", None) or getattr(self.inner, "source", "unknown")

    def good(self) -> bool:
        s = self.source()
        return s in GOOD_SOURCES or s.startswith("apriltag")

    def note_motion(self) -> None:
        self.dr_motions = 0 if self.good() else self.dr_motions + 1

    def trusted(self) -> bool:
        return self.good() or self.dr_motions <= self.max_dr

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

    def __getattr__(self, name):
        # move_backward only when the inner actuator has it (hasattr(actuator, "move_backward") stays truthful)
        if name == "move_backward" and "inner" in self.__dict__ and hasattr(self.inner, "move_backward"):
            return lambda step, ms: self._do(self.inner.move_backward, step, ms)
        raise AttributeError(name)

    def turn_left(self, deg):
        return self._do(self.inner.turn_left, deg)

    def turn_right(self, deg):
        return self._do(self.inner.turn_right, deg)

    def stop(self):
        return self.inner.stop()

    def get_status(self):
        return self.inner.get_status() if hasattr(self.inner, "get_status") else {}


def _save_motion_log(rid: str, wp, out: dict) -> None:
    """12-03: 구간별 걸음 기록을 data/outputs/fleet_observe/motion_<rid>.jsonl 에 남김 (실물 이동 원인 분석)."""
    try:
        d = Path(__file__).resolve().parents[3] / "data" / "outputs" / "fleet_observe"
        d.mkdir(parents=True, exist_ok=True)
        with (d / f"motion_{rid}.jsonl").open("a", encoding="utf-8") as fh:
            fh.write(json.dumps({"t": time.time(), "robot": rid, "waypoint": [round(float(v), 3) for v in wp],
                                 **{k: v for k, v in out.items()}}, ensure_ascii=False, default=str) + "\n")
    except Exception:  # noqa: BLE001
        pass


class LiveRobot(VirtualRobot):
    """VirtualRobot's bus logic with real pose / sonar / motion."""

    def __init__(self, robot_id: str, transport, clock, actuator, poses, sonar_reader=None, astar=None,
                 follower_cfg: FollowerConfig | None = None, sensor: SonarModel | None = None,
                 robot_radius_m: float = 0.16, max_dr_motions: int = 3, max_replans: int = 3,
                 task_handlers: dict | None = None, gyro_reader=None, yaw_reader=None, fix_reader=None):
        super().__init__(robot_id, transport, clock, sensor or SonarModel(), astar, auto_replan=False)
        self.poses = GuardedPose(poses, max_dr_motions)
        self.actuator = _Instrumented(actuator, self._after_motion)
        self.sonar_reader = sonar_reader          # () -> sonar distance [m] | None (fresh telemetry), optional
        self.gyro_reader = gyro_reader            # () -> gyro z [deg/s] | None (12-03: 이동 전 자이로 바이어스 점검)
        self.fix_reader = fix_reader              # () -> 최근 정지 마커 판정 TagFix 목록 (12-03: 도착 확인은 마커로만)
        self.yaw_reader = yaw_reader              # () -> gyro 누적 방향 [deg] | None (12-03: 걷는 중 실제 방향 변화)
        self.gyro_sign = 1 if yaw_reader is not None else None   # +1 = 왼쪽 회전이 + (12-03 3호기 실측). 회전 전 첫 걸음부터 씀
        self.fcfg = follower_cfg or FollowerConfig()
        self.robot_radius_m = robot_radius_m
        self.max_replans = max_replans
        self.others: dict[str, dict] = {}
        self.task_handlers = task_handlers or {}
        self.job: threading.Thread | None = None
        self._abort = threading.Event()
        self._replan = threading.Event()
        self.history: list[dict] = []
        self.plan_only = False                    # observe mode: nav requests are planned, never executed
        self.nav_policy = None                    # None = A* PathFollower; else nav/live_policy.LivePolicy
        self.pose_source: str | None = None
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

        def guarded(m):
            try:
                fn(m)
            except Exception as e:  # noqa: BLE001  a crashed job must still answer (never a silent nav request)
                self.errors.append(f"job: {type(e).__name__}: {e}")
                try:
                    self.actuator.stop()
                except Exception:  # noqa: BLE001
                    pass
                if fn == self._nav_job:
                    g = m.get("goal") or {}
                    self._status("failed", m.get("request_id"), f"internal error: {type(e).__name__}: {e}",
                                 {"x_m": g.get("x_m"), "y_m": g.get("y_m")}, task_id=m.get("task_id"))
                raise
        self.job = threading.Thread(target=guarded, args=(msg,), daemon=True, name=f"{self.robot_id}-job")
        self.job.start()

    # ------------------------------------------------------------------ pose / sensor
    def publish_pose(self) -> dict:
        s = self.poses.inner.latest(self.robot_id) or (self.poses.inner.request(self.robot_id, "publish")
                                                        if self.poses.trusted() else None)
        if s is not None and not getattr(s, "valid", True):
            s = None                              # e.g. TagLocalizer 'uncertain' / 'lost': keep it out of the map
        if s is not None and self.base is not None and self.poses.trusted():
            self.simulated_pose = (s.x_m, s.y_m, s.yaw_rad)   # name kept from VirtualRobot: the measured pose
            self.pose_source = getattr(s, "source", None)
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
        from localization.nav.live_policy import report_age_s
        for r in self.others.values():
            p = r.get("pose") or {}
            if p.get("x_m") is None:
                continue
            ox, oy = float(p["x_m"]), float(p["y_m"])
            # 12-01 P0: a stale report is not dropped; the body radius grows with the distance the robot could have
            # walked since (measured forward speed x 1.2), capped at 1 m (beyond that the pre-action check stops)
            rad = self.robot_radius_m + min(1.0, 0.091 * 1.2 * report_age_s(r))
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
        if self.plan_only:
            if self.simulated_pose is None:
                return self._status("failed", rid_req, "observe-only: no world pose yet", gmsg,
                                    error_code="UNLOCALIZED", task_id=req.get("task_id"))
            reason = "observe-only: planned on the shared map, not executed"
            if self.nav_policy is not None:      # also show what the policy WOULD do next (not executed)
                nxt = self.nav_policy.step(self, goal, execute=False)
                reason += f"; {self.nav_policy.mode} next: {nxt.get('action') or nxt.get('status')} {nxt.get('meta') or ''}"
            self.plan_to(goal, request_id=rid_req, reason=reason)
            return
        if not self.poses.trusted() or self.loc.get(self.robot_id).status.value not in ("localized", "degraded"):
            return self._status("failed", rid_req, "pose unknown: refusing to move", gmsg,
                                error_code="UNLOCALIZED", task_id=req.get("task_id"))
        self._status("moving", rid_req, "following", gmsg, task_id=req.get("task_id"))
        motion = req.get("motion")
        if motion in ("straight", "backward"):
            # coordinator formation move (blade push / back-off / carry segment): line segment with path return
            from localization.nav.work_motion import straight_move
            out = straight_move(self, goal, backward=motion == "backward", should_abort=self._abort.is_set)
            self.last_result = out
            st = out["status"] if out["status"] in ("arrived", "blocked") else "failed"
            self._status(st, rid_req, f"work {motion}: {out['reason']} ({out['steps']} steps, max cross-track "
                                      f"{out.get('max_xte_m')} m)", gmsg, task_id=req.get("task_id"))
            if st != "arrived":
                try:
                    self.actuator.stop()
                except Exception:  # noqa: BLE001
                    pass
            return
        if getattr(self, "track", False):
            out = self._track_job(goal)
            self.last_result = out
            st = out["status"]
            self._status(st, rid_req, f"track: {out['reason']} ({out['segments']} segments, {out['steps']} steps, "
                                      f"replans {out['replans']}, max cross-track {out['max_xte_m']} m)", gmsg,
                         task_id=req.get("task_id"), error_code="NO_PATH" if st == "blocked" else None)
            if st != "arrived":
                try:
                    self.actuator.stop()
                except Exception:  # noqa: BLE001
                    pass
            return
        if self.nav_policy is not None:
            out = self.nav_policy.run(self, goal, should_abort=self._abort.is_set)
            self.last_result = out
            st = "arrived" if out["status"] == "arrived" else "failed"
            self._status(st, rid_req, f"{self.nav_policy.mode}: {out['reason']} ({len(out['steps'])} decisions)", gmsg,
                         task_id=req.get("task_id"))
            if st != "arrived":
                try:
                    self.actuator.stop()
                except Exception:  # noqa: BLE001
                    pass
            return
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

    def _track_job(self, goal, max_replans: int = 3) -> dict:
        """--nav-policy track (12-02): A* on the shared map (teammates as bodies) -> line-of-sight waypoints -> each
        segment driven by nav/work_motion.straight_move (pure-pursuit path return: a drift off the planned line is
        steered back onto it). After every segment the rest of the plan is re-checked against the newest shared map /
        teammate positions; a blocked rest is re-planned (max_replans). A start cell inside a teammate's clearance
        (formations stand 0.3 m apart) is planned once without teammate bodies, only to leave that spot."""
        from localization.nav.astar import plan_on_grid
        from localization.nav.work_motion import WorkMotionConfig, straight_move
        segs = steps = replans = 0
        max_xte = 0.0
        last_reason = ""
        rounds = 0
        carry = None          # 12-03: 구간 끝 자기 추정 - 다시 계획할 때도 출발 위치로 이어 씀 (30 cm 넘게 이어 쓰면 버림)
        while True:
            rounds += 1
            self.publish_pose()
            if carry is not None and float(carry.get("since_fix", 9.0)) <= WorkMotionConfig().dr_max_m:
                x, y, yaw = float(carry["x"]), float(carry["y"]), float(carry["yaw"])
            elif self.simulated_pose is None:
                return {"status": "failed", "reason": "pose unknown", "segments": segs, "steps": steps,
                        "replans": replans, "max_xte_m": round(max_xte, 3)}
            else:
                carry = None
                x, y, yaw = self.simulated_pose
            d = math.hypot(goal[0] - x, goal[1] - y)
            if d <= 0.08 or (rounds > max_replans + 2 and d <= 0.12):
                return {"status": "arrived", "reason": f"goal within {d:.2f} m {last_reason}".strip(), "segments": segs,
                        "steps": steps, "replans": replans, "max_xte_m": round(max_xte, 3)}
            if rounds > max_replans + 2:
                return {"status": "failed", "reason": f"{d:.2f} m from the goal after {rounds - 1} rounds", "segments": segs,
                        "steps": steps, "replans": replans, "max_xte_m": round(max_xte, 3)}
            g, unk = planning_view(self.base, self.knowledge_state())
            res = plan_on_grid(g, (x, y), goal, self.astar, unknown_mask=unk, start_yaw=yaw)
            if not res.ok and res.error_code in ("START_BLOCKED", "GOAL_BLOCKED", "START_OCCUPIED", "NO_PATH"):
                # without teammate bodies, and without the sonar OCCUPIED marks right around the start / goal: in a
                # formation the robots' own sonar marks the neighbours as obstacles in the shared map (12-02 run 7b:
                # every laborer START_BLOCKED). The static map (walls, obstacles, keep-out) still applies.
                st0 = VirtualRobot.knowledge_state(self).copy()
                for (cx, cy) in ((x, y), tuple(goal)):
                    for iy in range(st0.shape[0]):
                        for ix in range(st0.shape[1]):
                            if st0[iy, ix] == OCCUPIED:
                                wx, wy = self.base.cell_to_world(iy, ix)
                                if (wx - cx) ** 2 + (wy - cy) ** 2 <= SONAR_CLEAR_M ** 2:
                                    st0[iy, ix] = FREE
                g0, unk0 = planning_view(self.base, st0)
                res = plan_on_grid(g0, (x, y), goal, self.astar, unknown_mask=unk0, start_yaw=yaw)
                last_reason = (f"(planned without teammate bodies / sonar marks within {SONAR_CLEAR_M} m of start and goal: "
                               "formation spacing)")
            self.planned_path = res
            if not res.ok:
                return {"status": "blocked", "reason": f"{res.error_code}: {res.reason}", "segments": segs,
                        "steps": steps, "replans": replans, "max_xte_m": round(max_xte, 3)}
            wps = [tuple(map(float, w)) for w in res.waypoints][1:] or [tuple(goal)]
            gx_, gy_ = float(goal[0]), float(goal[1])
            L_ = math.hypot(gx_ - x, gy_ - y)
            if L_ > 1e-6 and all(abs((wx - x) * (gy_ - y) - (wy - y) * (gx_ - x)) / L_ <= 0.06 for wx, wy in wps[:-1]):
                wps = [(gx_, gy_)]   # 12-03 CUT03: 격자 칸 중심 때문에 꺾인 경로(6 cm 이내)는 직선 한 구간으로 (지그재그 회전 방지)
            for i, wp in enumerate(wps):
                if self._abort.is_set():
                    return {"status": "failed", "reason": "preempted / stopped", "segments": segs, "steps": steps,
                            "replans": replans, "max_xte_m": round(max_xte, 3)}
                last = i == len(wps) - 1
                out = straight_move(self, wp, should_abort=self._abort.is_set,
                                    cfg=WorkMotionConfig(tol_m=0.06 if last else 0.10), start_est=carry)
                _save_motion_log(self.robot_id, wp, out)
                if last and out.get("unverified"):
                    last_reason = "(UNVERIFIED: no marker fix at the stop - check the real position)"
                carry = out.get("est")
                segs += 1
                steps += out.get("steps", 0)
                max_xte = max(max_xte, out.get("max_xte_m") or 0.0)
                if out["status"] != "arrived":
                    if out.get("terminal"):               # 12-03: 방향 불안정·위치 확인 불가는 다시 계획해도 같음 → 멈춤
                        return {"status": "failed", "reason": f"segment {segs}: {out['reason']}", "segments": segs,
                                "steps": steps, "replans": replans, "max_xte_m": round(max_xte, 3)}
                    if replans >= max_replans:
                        return {"status": "failed" if out["status"] != "blocked" else "blocked",
                                "reason": f"segment {segs}: {out['reason']}", "segments": segs, "steps": steps,
                                "replans": replans, "max_xte_m": round(max_xte, 3)}
                    replans += 1
                    last_reason = f"(re-planned after: {out['reason'][:60]})"
                    break
                if not last:
                    ok, _n = self.path_still_valid()
                    if not ok and replans < max_replans:
                        replans += 1
                        last_reason = "(re-planned: rest of the path blocked by the newest shared map)"
                        break
            else:
                continue                                  # all segments done: loop re-checks the goal distance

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


# ---------------------------------------------------------------------------------------------- observe mode
class NoMotion:
    """Observe-only actuator: every motion is refused here, no command reaches the robot."""

    def _refuse(self, kind):
        from localization.robot.bridge import MotionResult
        return MotionResult(0, kind, "rejected", "observe_only", 0, None, None, None, {})

    def move_forward(self, step, ms):
        return self._refuse("forward")

    def turn_left(self, deg):
        return self._refuse("turn")

    def turn_right(self, deg):
        return self._refuse("turn")

    def stop(self):
        return True

    def get_status(self):
        return {}


class HopperObserver:
    """Hopper legs (tags 8/9, 30 mm) seen by one robot -> map frame through that robot's own fused pose.

    Camera ground point P = C + z * forward + x * right (camera x right, z forward from solvePnP), C = base + lever.
    Entrance centre = midpoint of the two legs; passage direction = perpendicular to the leg line, pointing away
    from the observing robot. Only frames where the robot's pose is valid (TagLocalizer motion_allowed) are used."""

    def __init__(self, rid: str, pipe, rig, leg_ids=(8, 9), leg_m: float = 0.030, every: int = 3):
        from localization.apriltag.detector import TagDetector
        self.rid, self.pipe, self.rig, self.leg_ids, self.leg_m, self.every = rid, pipe, rig, leg_ids, leg_m, every
        self.det = TagDetector(refine="subpix")
        self.samples: dict[int, list] = {k: [] for k in leg_ids}
        self.n = 0

    def on_input(self, f, wall: float) -> None:
        self.n += 1
        if self.n % self.every:
            return
        try:
            self._process(f.image_bytes)
        except Exception:  # noqa: BLE001  (a bad frame must not stop SLAM input)
            pass

    def _process(self, jpeg: bytes) -> None:
        import cv2
        from localization.robot.hopper_spotter import tag_pose
        p = self.pipe.loc.pose()
        if p.base is None or not p.motion_allowed:
            return
        img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        r = self.det.detect(img)
        cam = self.rig.for_image(img.shape[1], img.shape[0]).camera
        bx, by, yaw = p.base
        lx, ly = self.rig.mount.lever_xy
        fx, fy = math.cos(yaw), math.sin(yaw)
        rx, ry = math.sin(yaw), -math.cos(yaw)
        cx, cy = bx + lx * fx - ly * rx, by + lx * fy - ly * ry
        for d in r.detections + r.unregistered:
            if d.marker_id not in self.leg_ids:
                continue
            t = tag_pose(d.corners, self.leg_m, cam.K, cam.dist)
            if t is None:
                continue
            x, z, _ = t
            self.samples[d.marker_id] = (self.samples[d.marker_id] + [(cx + z * fx + x * rx, cy + z * fy + x * ry,
                                                                       time.time())])[-60:]

    def estimate(self) -> dict | None:
        legs = {}
        for k, v in self.samples.items():
            if len(v) >= 3:
                legs[k] = (float(np.median([a[0] for a in v])), float(np.median([a[1] for a in v])), len(v))
        if len(legs) < 2:
            return {"robot": self.rid, "legs": {k: [round(a, 3) for a in v[:2]] for k, v in legs.items()},
                    "entrance": None, "reason": "need both legs (8, 9)"}
        (x8, y8, n8), (x9, y9, n9) = legs[self.leg_ids[0]], legs[self.leg_ids[1]]
        mx, my = (x8 + x9) / 2, (y8 + y9) / 2
        ux, uy = -(y9 - y8), (x9 - x8)                       # perpendicular to the leg line
        p = self.pipe.loc.pose()
        if p.base is not None and (mx - p.base[0]) * ux + (my - p.base[1]) * uy < 0:
            ux, uy = -ux, -uy                                 # away from the observer
        return {"robot": self.rid, "legs": {k: [round(v[0], 3), round(v[1], 3)] for k, v in legs.items()},
                "entrance": [round(mx, 3), round(my, 3)], "heading_deg": round(math.degrees(math.atan2(uy, ux)), 1),
                "leg_gap_m": round(math.hypot(x9 - x8, y9 - y8), 3), "samples": [n8, n9]}


def _observer_parts(rid: str, host: str | None, slam: dict, layout, out_dir, port: int | None = None) -> dict:
    """One robot in observe mode: its OWN SLAM (prior map localisation or new map) + its OWN AprilTag registration
    (TagLocalizer: SLAM<->map Sim2 from wall markers, outliers rejected; direct tag fixes when SLAM is lost) ->
    map-frame pose (TagPoseSource) + front sonar (telemetry, read only). No motion command is ever sent."""
    import os
    from localization.apriltag.live import LivePipeline
    from localization.apriltag.nav_bridge import TagPoseSource
    from localization.apriltag.rig import load_rig
    from localization.nav.service import NavigationFoundation
    from localization.nav.slam_pose import SlamFeed
    from localization.robot.mqtt_link import MechDogMqttLink

    rig = load_rig(rid)
    pipe = LivePipeline(rid, layout, rig, log_path=out_dir / f"observe_{rid}_{time.strftime('%Y%m%dT%H%M%S')}.jsonl")
    link = MechDogMqttLink(host=host, port=port, robot_id=rid)   # port explicit: the session file may name another broker
    pipe.attach_link(link)
    os.environ["LOC_ROBOT_ID"] = rid                          # Settings are read when the SlamFeed is created
    if rig.calibration_file:
        os.environ["LOC_CALIBRATION_FILE"] = str(rig.calibration_file)
    os.environ["LOC_SLAM_ENGINE"] = slam["engine"]
    nav = NavigationFoundation()
    feed = SlamFeed(nav, rid, slam.get("map"), slam.get("camera_url"), slam["engine"], cam_x_m=rig.mount.lever_xy[0],
                    mapping=slam.get("map") is None, max_fps=float(os.environ.get("DG_OBSERVE_SLAM_FPS", "4")) or None, link=None)
    pipe.attach(feed.run, feed.map_id)
    pipe.stats["slam_scale"] = _prior_scale(pipe, slam, feed.map_id)
    hop = HopperObserver(rid, pipe, rig)
    feed.run.input_listeners.append(hop.on_input)
    feed.start()

    def sonar_m():
        t = link.tel or {}
        return None if t.get("sonar_cm") is None or t.get("sonar_valid", 1) == 0 else t["sonar_cm"] / 100.0

    def gyro_dps():
        t = link.tel or {}
        return t.get("gyro_z_dps")

    def yaw_deg():
        t = link.tel or {}
        return t.get("yaw_deg")

    return {"parts": {"actuator": NoMotion(), "poses": TagPoseSource(pipe.loc, wait_s=0.2), "sonar_reader": sonar_m,
                      "gyro_reader": gyro_dps, "yaw_reader": yaw_deg,
                      "fix_reader": lambda: list(pipe.recent[-12:])},
            "pipe": pipe, "feed": feed, "hopper": hop, "link": link}


class SimTelemetryPose:
    """SIMULATION ONLY (localization.sim_site.robots): the localiser stand-in. The virtual robot's telemetry carries
    sim_est = true pose + noise (what AprilTag/SLAM fusion would report) and sim_est_std. Same PoseSource contract as
    TagPoseSource (latest / request / invalidate), source "sim" (GOOD_SOURCES). A real robot's telemetry has no
    sim_est, so this source can never produce a pose for a real robot."""

    source = "sim"

    def __init__(self, link, rid: str, wait_s: float = 1.5):
        self.link, self.rid, self.wait_s = link, rid, wait_s
        self._floor = -math.inf
        self.last_reason: str | None = None

    def latest(self, robot_id):
        from localization.nav.pose_source import PoseSample
        if robot_id != self.rid:
            return None
        tel, rx = getattr(self.link, "tel", None), getattr(self.link, "tel_rx", None)
        if not tel or rx is None or not tel.get("sim") or not tel.get("sim_est"):
            self.last_reason = "no simulated telemetry"
            return None
        stamp = time.time() - (time.monotonic() - rx)
        if stamp <= self._floor:
            return None
        x, y, yaw = tel["sim_est"]
        std = (tel.get("sim_est_std") or [0.02, 0.03])
        return PoseSample(robot_id, float(x), float(y), float(yaw), stamp, "sim", True, float(std[0]), float(std[1]))

    def invalidate(self, robot_id):
        self._floor = time.time()

    def request(self, robot_id, reason):
        t_end = time.time() + self.wait_s
        while True:
            s = self.latest(robot_id)
            if s is not None:
                return s
            if time.time() >= t_end:
                return None
            time.sleep(0.05)


def _sim_parts(rid: str, host: str | None, port: int | None) -> dict:
    """--sim-robots: a virtual robot (sim_site.robots) seen through the SAME telemetry relay as a real one; the camera
    / SLAM / AprilTag pipeline is replaced by SimTelemetryPose. No motion command is sent from here."""
    from localization.robot.mqtt_link import MechDogMqttLink
    link = MechDogMqttLink(host=host, port=port, robot_id=rid)

    def sonar_m():
        t = link.tel or {}
        return None if t.get("sonar_cm") is None or t.get("sonar_valid", 1) == 0 else t["sonar_cm"] / 100.0

    return {"parts": {"actuator": NoMotion(), "poses": SimTelemetryPose(link, rid), "sonar_reader": sonar_m,
                      "task_handlers": {"hopper": sim_hopper_task_handler()}},
            "pipe": None, "feed": None, "hopper": None, "link": link, "sim": True}


def sim_hopper_task_handler():
    """--sim-robots 전용 호퍼 작업 (12-02 v2): 실물 hopper_run 은 카메라·마커(0, 8, 9)가 필요해 가상 로봇에서 못 돈다.
    대신 같은 절차의 '이동' 만 흉내: 출발점 → 공급기 자세까지 직선 전진 → (일어섬: 모의, 2 s) → 출발점까지 직선 후진.
    결과는 simulated=True, actuation="mock" — 실제 호퍼 작동(공 들어올림) 성공이 아님."""

    def handler(robot, task: dict, progress, abort):
        from localization.nav.work_motion import straight_move
        stand, staging = task.get("stand"), task.get("staging")
        if not stand or not staging:
            return {"status": "failed", "reason": "sim hopper: stand / staging pose missing", "simulated": True}
        progress(phase="HOPPER_ENTER", goal=stand)
        out = straight_move(robot, tuple(stand), should_abort=abort.is_set)
        if out["status"] != "arrived":
            return {"status": "failed", "reason": f"enter: {out['reason']}", "simulated": True, "actuation": "mock"}
        progress(phase="HOPPER_STAND_UP (mock)")
        time.sleep(2.0)
        progress(phase="HOPPER_BACK_OUT", goal=staging)
        out = straight_move(robot, tuple(staging), backward=True, should_abort=abort.is_set)
        if out["status"] != "arrived":
            return {"status": "failed", "reason": f"back out: {out['reason']}", "simulated": True, "actuation": "mock"}
        return {"status": "done", "reason": "sim: entered, stood up (mock), backed out", "exit_code": 0,
                "simulated": True, "actuation": "mock"}

    return handler


def _process_link(fleet, br, bus, state: dict, rids) -> None:
    """--process-link: the coordinator FSM (services/coordinator/sim/process_live.py on the Bridge, relayed by the
    gateway) drives this fleet. Real broker -> in-process world bus: nav/request of our robots, site/blueprint (the
    dashboard's applied map, normalised to the navigation form). In-process -> real broker: nav/status. The FSM
    state (process/state state_id) is kept for the proposals' fsm_state (Bridge gate rule)."""
    import queue
    from localization.nav.blueprint_compat import normalize_blueprint
    loop = br.client()
    up = br.client()
    inbox: queue.Queue = queue.Queue()

    def pump():                     # loopback delivery is synchronous: never run robot handlers on the MQTT thread
        while True:
            t, p, retain = inbox.get()
            try:
                loop.publish(t, p, 1, retain)
            except Exception as e:  # noqa: BLE001
                print(json.dumps({"process_link": "delivery failed", "topic": t, "why": str(e)[:200]}), flush=True)
    threading.Thread(target=pump, daemon=True, name="process-link").start()
    for rid in rids:
        up.subscribe(M.T_NAV_STATUS.format(robot_id=rid), 1)
        up.subscribe(T_TASK_STATUS.format(robot_id=rid), 1)   # 12-02: 호퍼 작업 결과도 공정 엔진으로 (전엔 빠져 P7-04 무응답)
    up.on_message = lambda topic, payload: bus.publish(topic, payload if isinstance(payload, (str, bytes))
                                                        else json.dumps(payload), 1, False)
    prev = bus.on_message

    def on_msg(topic, payload):
        if topic == "dogistics/process/state":
            try:
                d = json.loads(payload)
                state["fsm"] = d.get("state_id") or d.get("state")
                state["process"] = d
            except ValueError:
                pass
            return
        if topic == M.T_BLUEPRINT:
            try:
                d = json.loads(payload)
                bp = normalize_blueprint(d).blueprint
            except Exception as e:  # noqa: BLE001
                print(json.dumps({"process_link": "blueprint refused", "why": str(e)[:200]}), flush=True)
                return
            key = d.get("blueprint_id") or f"{bp.get('map_id')}@{bp.get('map_version')}"
            if key != state.get("blueprint"):
                state["blueprint"] = key
                inbox.put((M.T_BLUEPRINT, json.dumps(bp, ensure_ascii=False), True))
                print(json.dumps({"process_link": "blueprint applied", "id": key}), flush=True)
            return
        parts = topic.split("/")
        if len(parts) == 5 and parts[3] == "nav" and parts[4] == "request" and parts[2] in rids:
            inbox.put((topic, payload, False))
            return
        if len(parts) == 4 and parts[3] == "task" and parts[2] in rids:          # 공정 엔진의 작업 (호퍼)
            inbox.put((topic, payload, False))
            return
        if prev is not None:
            prev(topic, payload)

    bus.on_message = on_msg
    bus.subscribe("dogistics/process/state", 1)
    bus.subscribe(M.T_BLUEPRINT, 1)
    for rid in rids:
        bus.subscribe(M.T_NAV_REQUEST.format(robot_id=rid), 1)
        bus.subscribe(T_TASK.format(robot_id=rid), 1)


def _prior_scale(pipe, slam: dict, map_id) -> dict:
    """--slam ROBOT=map,ALIGN,...: the saved slam->map alignment of that PRIOR map (nav/slam_pose align) gives the
    metric scale of the SLAM frame. The marker fixes still set rotation / translation (AprilTag initialises the world
    pose); with the scale known, SLAM Tracking poses become world poses between fixes. 12-01: this argument used to be
    dropped in observe mode, so a SLAM pose could never become a position here."""
    if not slam.get("align"):
        return {"source": None, "why": "no alignment file: SLAM scale unknown (rotation-only registration until "
                                       "marker fixes are spread >= 0.30 m while SLAM tracks)"}
    d = json.loads(open(slam["align"], encoding="utf-8").read())
    sim = d.get("sim2") or {}
    if d.get("format") != "dogistics-slam-map-alignment.v1" or not sim.get("scale"):
        raise SystemExit(f"{slam['align']}: not a scaled dogistics slam-map alignment")
    if d.get("valid") is False:
        raise SystemExit(f"{slam['align']}: alignment failed its acceptance checks "
                         f"{ {k: v for k, v in (d.get('validation') or {}).get('checks', {}).items() if not v} } "
                         "-> not used as a valid registration")
    cal_sha = d.get("calibration_sha256_12")
    if cal_sha and pipe.rig.calibration_file:
        import hashlib
        from pathlib import Path as _P
        cp = _P(pipe.rig.calibration_file)
        cp = cp if cp.is_absolute() else _P(__file__).resolve().parents[3] / cp
        if cp.is_file() and hashlib.sha256(cp.read_bytes()).hexdigest()[:12] != cal_sha:
            raise SystemExit(f"{slam['align']}: made with another camera calibration -> scale not valid here")
    if not slam.get("map") or (d.get("slam_map_id") and map_id and d["slam_map_id"] != map_id):
        raise SystemExit(f"{slam['align']}: made for SLAM map {d.get('slam_map_id')}, this robot loads {map_id} -> "
                         "the scale is not valid for it")
    pipe.loc.cfg.known_scale = float(sim["scale"])
    return {"source": slam["align"], "scale_m_per_unit": float(sim["scale"]), "rms_m": sim.get("rms_residual_m"),
            "slam_map_id": d.get("slam_map_id")}


_CAMS = {"t": 0.0, "d": {}}


def _camera_status() -> dict:
    """Relay camera status, cached 5 s (fps / newest frame age per robot)."""
    if time.time() - _CAMS["t"] > 5.0:
        _CAMS["t"] = time.time()
        try:
            import requests
            _CAMS["d"] = requests.get(__import__("os").environ.get("DG_CAMERA_STATUS_URL", "http://127.0.0.1:8180/status"), timeout=1.5).json().get("cameras") or {}
        except Exception:  # noqa: BLE001
            _CAMS["d"] = {}
    return _CAMS["d"]


def _pose_basis(pipe) -> str | None:
    """What the current pose comes from: apriltag (fresh marker fix) | slam (SLAM tracking through a scaled
    registration) | dead_reckoning (odometry reference) | none."""
    if pipe is None:
        return None
    fp = pipe.loc.pose()
    if fp.base is None or not fp.motion_allowed:
        return "none"
    if fp.status == "tag_fix":
        return "apriltag"
    return "dead_reckoning" if getattr(pipe, "ref_source", "slam") == "odom" else "slam"


def robot_panel(fleet: "LiveFleet", extras: dict, rid: str) -> dict:
    """Dashboard robot panel: measured values only (None = not measured / not available)."""
    from localization.nav.loc_init import readiness
    r = fleet.robots[rid]
    e = extras.get(rid, {})
    link = e.get("link")
    tel = (getattr(link, "tel", None) or {}) if link is not None else {}
    rx = getattr(link, "tel_rx", None) if link is not None else None
    s = None
    try:
        s = r.poses.inner.latest(rid)
    except Exception:  # noqa: BLE001
        s = None
    cam = _camera_status().get(rid) or {}
    act = getattr(r.actuator, "inner", r.actuator)          # _Instrumented -> LeasedActuator
    lease = getattr(act, "lease", None)
    mode = None
    pol = getattr(r, "nav_policy", None)
    sup = getattr(getattr(pol, "ctl", None), "sup", None)
    if sup is not None:
        try:
            mode = sup.state(rid).mode
        except Exception:  # noqa: BLE001
            mode = None
    return {
        "pose_valid": None if s is None else bool(getattr(s, "valid", True)),
        "pose_source": None if s is None else s.source, "pose_std_m": None if s is None else s.position_std_m,
        "pose_age_s": None if s is None else round(time.time() - s.stamp, 2),
        "slam": e["feed"].last_state if e.get("feed") else None,
        "camera_fps": cam.get("fps"), "camera_frame_age_s": cam.get("newest_age_s"),
        "battery_mv": tel.get("battery_mv"),
        "telemetry_age_s": None if rx is None else round(time.monotonic() - rx, 2),
        "sonar_cm": tel.get("sonar_cm") if tel.get("sonar_valid", 1) else None,
        "estop": tel.get("estop"), "gait": tel.get("gait_state"),
        "control_owner": None if lease is None else lease.owner, "executable": lease is not None,
        "hybrid_mode": mode, "last_command": getattr(act, "last", None),
        "odometry": e["odo"].state() if e.get("odo") else None,
        "pose_basis": _pose_basis(e.get("pipe")),
        "slam_scale": (e["pipe"].stats.get("slam_scale") if e.get("pipe") else None),
        "localization": readiness(e.get("pipe"), s),
    }


def world_snapshot(fleet: "LiveFleet", extras: dict, layout=None) -> dict:
    """Integrated map for the view: the SharedWorldModel grid (single state), robots, hopper estimates, markers."""
    w = fleet.world
    g = w.base
    out = {"t": time.time(), "map": None, "cells": [], "robots": [], "hoppers": [], "markers": []}
    if g is not None:
        st = w.state
        out["map"] = {"id": g.bp.map_id, "w": g.bp.width_m, "h": g.bp.height_m, "res": g.cfg.resolution_m,
                      "nx": g.nx, "ny": g.ny, "version": getattr(w, "map_version", None)}
        src = getattr(w, "src_occ", None)
        for iy, ix in zip(*np.nonzero(st)):
            c = {"iy": int(iy), "ix": int(ix), "s": int(st[iy, ix])}
            if src is not None and int(src[iy, ix]) >= 0:
                c["by"] = w._rid(int(src[iy, ix])) if hasattr(w, "_rid") else None
            out["cells"].append(c)
    for rid, r in fleet.robots.items():
        rs = w.robots.get(rid)
        e = extras.get(rid, {})
        fp = e["pipe"].loc.pose() if e.get("pipe") else None
        out["robots"].append({
            "id": rid, "pose": None if r.simulated_pose is None else [round(v, 4) for v in r.simulated_pose],
            "world_status": None if rs is None else rs.localization_status,
            "obs_accepted": None if rs is None else rs.observations_accepted,
            "obs_rejected": None if rs is None else rs.observations_rejected,
            "last_rejection": None if rs is None else rs.last_rejection,
            "tag_status": None if fp is None else fp.status, "tag_reason": None if fp is None else fp.reason,
            "markers": None if fp is None else fp.last_marker_ids, "alignment": None if fp is None else fp.alignment,
            "slam": None if not e.get("feed") else e["feed"].last_state,
            "panel": robot_panel(fleet, extras, rid),
            "plan": None if not (r.planned_path and r.planned_path.ok) else [list(map(float, p)) for p in
                                                                            r.planned_path.waypoints]})
        if e.get("hopper"):
            out["hoppers"].append(e["hopper"].estimate())
    if layout is not None:
        for mid, m in layout.usable_markers().items():
            xy = getattr(m, "measured", None) or {}
            x = xy.get("x_m") if isinstance(xy, dict) else getattr(xy, "x_m", None)
            y = xy.get("y_m") if isinstance(xy, dict) else getattr(xy, "y_m", None)
            if x is not None:
                out["markers"].append({"id": mid, "x": x, "y": y})
    # operator / offline estimates (hopper from wall marker 0 + legs 8/9, target points, pose estimates):
    # data/outputs/fleet_observe/annotations.json, re-read on every request so it can be updated live
    ann = Path(__file__).resolve().parents[3] / "data" / "outputs" / "fleet_observe" / "annotations.json"
    try:
        a = json.loads(ann.read_text(encoding="utf-8"))
        out["hoppers"].extend(a.get("hoppers") or [])
        out["points"] = a.get("points") or []
    except (OSError, ValueError):
        out["points"] = []
    return out


VIEW_HTML = """<!doctype html><html><head><meta charset="utf-8"><title>Dogistics shared world</title>
<style>body{font:13px sans-serif;background:#111;color:#ddd;margin:12px}canvas{background:#222;border:1px solid #444}
td{padding:2px 8px}.k{color:#999}</style></head><body><h3>Shared World Model (one map, all robots)</h3>
<canvas id=c width=480 height=720></canvas><div id=info></div><script>
const C=document.getElementById('c'),X=C.getContext('2d');const COL=['#222','#3a5','#d33','#d90'];
const RC={'mechdog-01':'#4af','mechdog-02':'#f8c','mechdog-03':'#ff6','mechdog-04':'#6ff'};
async function tick(){const d=await (await fetch('world.json')).json();if(!d.map){setTimeout(tick,1000);return}
const m=d.map,s=Math.min(C.width/m.w,C.height/m.h);const tx=x=>x*s,ty=y=>C.height-y*s;
X.fillStyle='#181818';X.fillRect(0,0,C.width,C.height);
for(const c of d.cells){X.fillStyle=COL[c.s]||'#888';X.fillRect(tx(c.ix*m.res),ty((c.iy+1)*m.res),m.res*s,m.res*s)}
X.strokeStyle='#555';X.strokeRect(0,0,m.w*s,m.h*s);
for(const k of d.markers){X.fillStyle='#fff';X.fillRect(tx(k.x)-3,ty(k.y)-3,6,6);X.fillText('M'+k.id,tx(k.x)+4,ty(k.y)-4)}
for(const h of d.hoppers){if(!h||!h.legs)continue;X.fillStyle='#fa0';for(const [id,p] of Object.entries(h.legs)){X.beginPath();X.arc(tx(p[0]),ty(p[1]),4,0,7);X.fill()}
 if(h.entrance){const e=h.entrance,a=h.heading_deg*Math.PI/180;X.strokeStyle='#fa0';X.lineWidth=2;X.beginPath();X.moveTo(tx(e[0]),ty(e[1]));
 X.lineTo(tx(e[0]+0.25*Math.cos(a)),ty(e[1]+0.25*Math.sin(a)));X.stroke();X.lineWidth=1;X.fillText('hopper ('+(h.source||h.robot)+')',tx(e[0])+5,ty(e[1])+12)}
 if(h.legs&&h.legs['8']&&h.legs['9']){X.strokeStyle='#fa0';X.beginPath();X.moveTo(tx(h.legs['8'][0]),ty(h.legs['8'][1]));X.lineTo(tx(h.legs['9'][0]),ty(h.legs['9'][1]));X.stroke()}}
for(const q of (d.points||[])){X.strokeStyle=q.color||'#ccc';X.fillStyle=X.strokeStyle;X.setLineDash([2,2]);X.beginPath();X.arc(tx(q.x),ty(q.y),7,0,7);X.stroke();X.setLineDash([]);
 if(q.yaw!=null){X.beginPath();X.moveTo(tx(q.x),ty(q.y));X.lineTo(tx(q.x+0.12*Math.cos(q.yaw)),ty(q.y+0.12*Math.sin(q.yaw)));X.stroke()}X.fillText(q.label,tx(q.x)+9,ty(q.y)+4)}
for(const r of d.robots){if(r.plan){X.strokeStyle=RC[r.id]||'#fff';X.setLineDash([4,3]);X.beginPath();r.plan.forEach((p,i)=>i?X.lineTo(tx(p[0]),ty(p[1])):X.moveTo(tx(p[0]),ty(p[1])));X.stroke();X.setLineDash([])}
 if(!r.pose)continue;const[x,y,a]=r.pose;X.fillStyle=RC[r.id]||'#fff';X.beginPath();X.arc(tx(x),ty(y),7,0,7);X.fill();
 X.strokeStyle=X.fillStyle;X.beginPath();X.moveTo(tx(x),ty(y));X.lineTo(tx(x+0.15*Math.cos(a)),ty(y+0.15*Math.sin(a)));X.stroke();X.fillText(r.id,tx(x)+9,ty(y)-9)}
document.getElementById('info').innerHTML='<table>'+d.robots.map(r=>`<tr><td style="color:${RC[r.id]}">${r.id}</td><td>world ${r.world_status}</td><td>tag ${r.tag_status} ${r.markers||''}</td><td>slam ${r.slam}</td><td>obs ok ${r.obs_accepted} / rej ${r.obs_rejected}</td><td class=k>${r.last_rejection||''}</td></tr>`).join('')+
 '</table><div class=k>cells: green free, red occupied, orange conflict; white = measured wall markers; orange = hopper legs / entrance</div><pre>'+JSON.stringify(d.hoppers,null,1)+'</pre>';
setTimeout(tick,1000)}tick();</script></body></html>"""


def plan_check(fleet: "LiveFleet", path: str) -> dict:
    """Plan-only cross check: /plan?robot=mechdog-01&x=0.6&y=1.4 plans from the robot's world pose twice --
    (a) on the shared map (own + other robots' observations, other robots' bodies) = what navigation really uses,
    (b) on the robot's OWN observations only. Cells the robot never observed itself but the shared map knows
    (observed by another robot) are counted, and whether path (a) differs from (b). Nothing is executed."""
    from urllib.parse import parse_qs, urlparse

    from localization.nav.astar import plan_on_grid  # same planner as plan_to
    q = {k: v[0] for k, v in parse_qs(urlparse(path).query).items()}
    r = fleet.robots.get(q.get("robot", ""))
    if r is None or r.base is None:
        return {"error": "unknown robot or no blueprint", "robots": list(fleet.robots)}
    if r.simulated_pose is None:
        return {"robot": r.robot_id, "error": "no world pose yet (UNLOCALIZED)"}
    goal = (float(q["x"]), float(q["y"]))
    x, y, yaw = r.simulated_pose
    shared = r.knowledge_state()
    own = np.full_like(shared, UNKNOWN)
    own[r.local.state == OCCUPIED] = OCCUPIED
    own[r.local.state == FREE] = FREE
    fused = super(LiveRobot, r).knowledge_state()             # shared world model + own, WITHOUT robot bodies
    bodies = (shared == OCCUPIED) & (fused != OCCUPIED)        # other robots' footprints
    own_bodies = own.copy()
    own_bodies[bodies] = OCCUPIED
    out = {"robot": r.robot_id, "start": [round(x, 3), round(y, 3), round(yaw, 3)], "goal": list(goal),
           "shared_map_version": r.shared_map_version,
           "cells_known_only_from_others": int(((own == UNKNOWN) & (fused != UNKNOWN)).sum()),
           "sensed_occupied_only_from_others": int(((own != OCCUPIED) & (fused == OCCUPIED)).sum()),
           "other_robot_body_cells": int(bodies.sum()),
           "sensed_occupied_from_others_xy": [[round(v, 3) for v in r.base.cell_to_world(int(iy), int(ix))]
                                               for iy, ix in zip(*np.nonzero((own != OCCUPIED) & (fused == OCCUPIED)))]}
    for name, st in (("shared", shared), ("own_plus_robot_bodies", own_bodies), ("own_only", own)):
        g, unk = planning_view(r.base, st)
        res = plan_on_grid(g, (x, y), goal, r.astar, unknown_mask=unk, start_yaw=yaw)
        d = res.to_dict()
        cells = [tuple(c) for c in (res.cells or [])]
        out[name] = {"ok": res.ok, "error_code": res.error_code, "reason": res.reason,
                     "length_m": d.get("length_m"), "n_cells": len(cells),
                     "through_other_robot_cells": sum(1 for c in cells
                                                      if own[c[0], c[1]] == UNKNOWN and shared[c[0], c[1]] != UNKNOWN),
                     "waypoints": d.get("waypoints_m")}
    out["plans_differ"] = out["shared"]["waypoints"] != out["own_only"]["waypoints"]
    # the effect of OTHER robots' sensor observations alone (bodies held equal on both sides)
    out["changed_by_other_robots_observations"] = (out["shared"]["waypoints"] != out["own_plus_robot_bodies"]["waypoints"]
                                                   or out["shared"]["ok"] != out["own_plus_robot_bodies"]["ok"])
    return out


def attach_policy(fleet: "LiveFleet", mode: str, checkpoint: str | None) -> None:
    """--nav-policy: one LivePolicy (one controller instance, so the deadlock arbitration sees every robot)."""
    if mode in (None, "astar"):
        return
    if mode == "track":                     # A* plan + path-return segment tracking (no learned policy)
        for r in fleet.robots.values():
            r.track = True
        return
    if not checkpoint:
        raise SystemExit(f"--nav-policy {mode} needs --nav-checkpoint (no silent fallback to A*)")
    from localization.nav.live_policy import LivePolicy
    pol = LivePolicy(mode, checkpoint)
    for r in fleet.robots.values():
        r.nav_policy = pol


def serve_view(fleet: "LiveFleet", extras: dict, layout, port: int):
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path.startswith("/world.json"):
                b = json.dumps(world_snapshot(fleet, extras, layout), default=str).encode()
                ctype = "application/json"
            elif self.path.startswith("/plan"):
                b = json.dumps(plan_check(fleet, self.path), default=str).encode()
                ctype = "application/json"
            else:
                b, ctype = VIEW_HTML.encode(), "text/html; charset=utf-8"
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)

    import os
    # container: DG_VIEW_BIND=0.0.0.0 on the internal network only (no published port); host default stays local
    srv = ThreadingHTTPServer((os.environ.get("DG_VIEW_BIND", "127.0.0.1"), port), H)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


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
    ap.add_argument("--observe-only", action="store_true",
                    help="AprilTag/SLAM pose pipeline + one shared world model (in-process bus). Without --execute "
                         "NOTHING moves (nav requests are planned only). With --execute R1[,R2] --confirm-motion ONLY "
                         "the listed robots get a motor path (control lease), and only after a dashboard start "
                         "(operator confirm) with no preflight blocker")
    ap.add_argument("--layout", default=None, help="AprilTag marker layout (default markers/marker_layout.yaml)")
    ap.add_argument("--view-port", type=int, default=8099)
    ap.add_argument("--nav-policy", choices=("astar", "hybrid", "marl", "track"), default="astar",
                    help="astar = PathFollower (default, unchanged); hybrid = MAPPO + A* supervisor; marl = policy only")
    ap.add_argument("--nav-checkpoint", default=None, help="MAPPO checkpoint for hybrid / marl")
    ap.add_argument("--execute", default="", help="observe mode: robots whose motors may be commanded (needs "
                                                  "--confirm-motion); others stay observe-only")
    ap.add_argument("--remote-exec", default="", help="distributed release: robots whose commands are issued by the site "
                                                        "Bridge (proposals via --gateway, needs --confirm-motion)")
    ap.add_argument("--gateway", default="http://127.0.0.1:8180", help="AI gateway (remote/gateway.py) base URL")
    ap.add_argument("--exec-ref", choices=("odom", "slam"), default="slam",
                    help="reference between marker fixes for --execute robots: odom = gyro + measured steps (metres, "
                         "nav/odometry_ref.py); slam = the robot's SLAM (needs a scaled registration)")
    ap.add_argument("--mission-control", action="store_true",
                    help="listen to dogistics/mission/control (dashboard), publish preflight / state / runs")
    ap.add_argument("--worker", default="mechdog-01")
    ap.add_argument("--spotter", default="mechdog-02")
    ap.add_argument("--hopper-annotations", default=None, help="hopper world pose file (default fleet_observe/annotations.json)")
    ap.add_argument("--seconds", type=float, default=0.0, help="observe mode: stop after this many seconds (0 = run)")
    ap.add_argument("--sim-robots", default="", help="SIMULATION: robots that are virtual (localization.sim_site.robots"
                                                     "): pose from their simulated telemetry, no camera / SLAM. "
                                                     "'all' = every --robots entry")
    ap.add_argument("--process-link", action="store_true",
                    help="the coordinator FSM (process_live.py) drives the fleet: relay its nav/request + the applied "
                         "site/blueprint into the world bus, nav/status back; proposals carry the process state_id")
    a = ap.parse_args(argv)
    if a.observe_only:
        return observe_main(a)
    if a.execute:
        # the legacy path (DeadReckoningPose + PathFollower on the production world bus) has no per-robot execute
        # list: with --confirm-motion EVERY robot would follow nav requests. Refuse instead of ignoring --execute.
        print("refused: --execute is only supported with --observe-only (AprilTag/SLAM pose pipeline, per-robot "
              "control lease). Use: --observe-only --execute ROBOT --confirm-motion")
        return 2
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
    attach_policy(fleet, a.nav_policy, a.nav_checkpoint)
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


def _marker_hold(pipe, layout):
    """Markers anchoring the robot's pose while its SLAM<->map registration has no scale (else None)."""
    def fn():
        fp = pipe.loc.pose()
        al = fp.alignment or {}
        if al.get("mode") in ("se2", "sim2") and al.get("scale_status") not in (None, "unknown", "unscaled"):
            return None
        out = []
        for mid in fp.last_marker_ids or []:
            m = layout.usable_markers().get(mid)
            xy = getattr(m, "measured", None) or {}
            if xy.get("x_m") is not None:
                out.append((float(xy["x_m"]), float(xy["y_m"])))
        return out
    return fn


_BRIDGE_POSE: dict = {}   # rid -> (보낸 시각, 위치): Bridge 에 마지막으로 보낸 유효 위치


def _proposal_pose(rid, src, max_age_s: float = 1.0):
    """12-03: 명령의 based_on_pose 는 Bridge 가 받은 것과 같은 위치로. 위치 소스의 최신값(SLAM 등)과 Bridge 에 보낸
    값이 19 cm 달라 회전 3번이 'different pose' 로 거절됨. 1 s 안에 보낸 값이 없으면 원래대로 최신값."""
    sent = _BRIDGE_POSE.get(rid)
    if sent is not None and time.time() - sent[0] <= max_age_s:
        return sent[1]
    return src.latest(rid)


def _publish_poses(fleet, parts, robots, bus, map_id, hz: float = 5.0) -> None:
    """Distributed release: the measured (motion-gated) world pose of each Bridge-executed robot -> real broker
    dogistics/robots/<id>/pose at 5 Hz (relayed to the site Bridge, whose ActionGate needs a fresh pose)."""
    from localization.remote.protocol import iso

    last_ok: dict = {}

    def loop():  # noqa: C901
        while True:
            for rid in robots:
                try:
                    s = parts[rid]["poses"].latest(rid)
                except Exception:  # noqa: BLE001
                    s = None
                ok = s is not None and bool(getattr(s, "valid", False))
                if ok:
                    last_ok[rid] = time.time()
                elif s is None and time.time() - last_ok.get(rid, 0.0) < 1.0:
                    continue    # sample just consumed by a motion (invalidate): not a loss, the next one is fresh
                msg = {"schema_version": "robot-pose.v1", "robot_id": rid, "map_id": map_id or "unknown",
                       "timestamp": iso(s.stamp if s is not None else None),
                       "x_m": round(s.x_m, 4) if ok else None, "y_m": round(s.y_m, 4) if ok else None,
                       "heading_rad": round(s.yaw_rad, 5) if ok else None,
                       "uncertainty": {"position_std_m": None if s is None else s.position_std_m,
                                       "heading_std_rad": None if s is None else s.heading_std_rad},
                       "localization_status": "localized" if ok else "lost",
                       "tracking_status": "tracking" if ok else "lost",
                       "source": None if s is None else s.source}
                bus.publish(f"dogistics/robots/{rid}/pose", json.dumps(msg), 0, False)
                if ok:
                    _BRIDGE_POSE[rid] = (time.time(), s)
            time.sleep(1.0 / hz)
    threading.Thread(target=loop, daemon=True, name="pose-publisher").start()


def _log_map_changes(fleet: "LiveFleet", rh: dict, out_dir) -> None:
    """Every observation offered to the SharedWorldModel -> map_changes_<ts>.jsonl (always) + 'map_update' event of
    the running mission: map version, observing robot, time, observer world pose, changed cells (before -> after),
    accepted / rejected + reason. The world model itself is not modified."""
    w = fleet.world
    orig = w.handle_observation
    fh = (out_dir / f"map_changes_{time.strftime('%Y%m%dT%H%M%S')}.jsonl").open("a", encoding="utf-8")
    lock = threading.Lock()

    def wrapped(msg):
        before = None if w.base is None else w.state.copy()
        res = orig(msg)
        cells = []
        if before is not None and res.get("accepted") and res.get("cells_changed"):
            ys, xs = np.nonzero(before != w.state)
            cells = [[int(a), int(b), int(before[a, b]), int(w.state[a, b])] for a, b in zip(ys[:200], xs[:200])]
        rid = msg.get("robot_id")
        rs = w.robots.get(rid)
        row = {"t": time.time(), "robot_id": rid, "observation_id": msg.get("observation_id"),
               "observed_at": msg.get("timestamp"), "observer_pose": msg.get("observer_pose"),
               "source": msg.get("source"), "accepted": bool(res.get("accepted")), "error_code": res.get("error_code"),
               "reason": res.get("reason"), "shared_map_version": res.get("shared_map_version"),
               "cells_changed": res.get("cells_changed", 0), "cells": cells,
               "robot_localization": None if rs is None else rs.localization_status}
        with lock:
            fh.write(json.dumps(row, default=str) + "\n")
            fh.flush()
        rec = rh.get("rec")
        if rec is not None and (row["cells_changed"] or not row["accepted"]):
            rec.event("map_update", rid, **{k: v for k, v in row.items() if k not in ("t", "robot_id")})
        return res
    w.handle_observation = wrapped          # WorldModelNode calls self.w.handle_observation at dispatch time


def observe_main(a) -> int:
    """Observe mode: real cameras / SLAM / markers / sonar of every robot -> ONE SharedWorldModel. No motion."""
    import os
    from pathlib import Path
    from localization.apriltag.layout import MarkerLayout
    from localization.nav.mqtt_node import LoopbackBroker

    if a.camera_relay:
        os.environ["DG_CAMERA_RELAY"] = a.camera_relay
    layout_file = a.layout or str(Path(__file__).resolve().parents[3] / "markers" / "marker_layout.yaml")
    layout = MarkerLayout.load(layout_file)
    bp = json.loads(open(a.blueprint, encoding="utf-8").read())
    out_dir = Path(__file__).resolve().parents[3] / "data" / "outputs" / "fleet_observe"
    out_dir.mkdir(parents=True, exist_ok=True)
    rids = [r.strip() for r in a.robots.split(",") if r.strip()]
    slam = {}
    for s in a.slam:
        rid, rest = s.split("=", 1)
        f = rest.split(",")
        slam[rid] = {"map": None if f[0] in ("", "-") else f[0], "engine": f[2],
                     "align": None if f[1] in ("", "-") else f[1],
                     "camera_url": f[3] if len(f) > 3 else None}
    extras, parts = {}, {}
    sim_raw = (getattr(a, "sim_robots", "") or "").strip()
    sim = set(rids) if sim_raw == "all" else {r.strip() for r in sim_raw.split(",") if r.strip()}
    if sim - set(rids):
        raise SystemExit(f"--sim-robots not in --robots: {sorted(sim - set(rids))}")
    for rid in rids:
        if rid in sim:
            extras[rid] = _sim_parts(rid, a.host, a.port)
            parts[rid] = extras[rid]["parts"]
            continue
        if rid not in slam:
            raise SystemExit(f"observe mode needs --slam {rid}=map|-,-,engine,camera_url")
        extras[rid] = _observer_parts(rid, a.host, slam[rid], layout, out_dir, a.port)
        parts[rid] = extras[rid]["parts"]
    if sim:
        print(json.dumps({"SIMULATION": sorted(sim), "pose": "simulated telemetry (sim_est), no camera / SLAM"}),
              flush=True)
    # ---- same pose contract for observe and motion: TagLocalizer pose behind the motion pose gate
    from localization.nav.live_exec import ControlLease, LeasedActuator, MotionPoseGate
    rh: dict = {}                                              # {"rec": RunRecorder} of the running mission

    class _RecProxy:
        def event(self, *x, **k):
            r = rh.get("rec")
            return r.event(*x, **k) if r is not None else None
    execute = {r.strip() for r in (a.execute or "").split(",") if r.strip()}
    remote = {r.strip() for r in (getattr(a, "remote_exec", "") or "").split(",") if r.strip()}
    if remote & execute:
        raise SystemExit(f"a robot is either executed locally (--execute) or by the Bridge (--remote-exec): {remote & execute}")
    if remote and not a.confirm_motion:
        raise SystemExit("--remote-exec needs --confirm-motion (operator approval of real motion)")
    if execute and not a.confirm_motion:
        raise SystemExit("--execute needs --confirm-motion (operator approval of real motion)")
    unknown = execute - set(rids)
    if unknown:
        raise SystemExit(f"--execute robots not in --robots: {sorted(unknown)}")
    leases = {}
    for rid in rids:
        parts[rid]["poses"] = MotionPoseGate(parts[rid]["poses"], recorder=_RecProxy(), robot_id=rid)
        if rid in execute:                                     # the ONLY path from a decision to this robot's motors
            leases[rid] = ControlLease(rid, "nav", recorder=_RecProxy())
            odo = None
            if a.exec_ref == "odom" and extras[rid]["pipe"] is not None:
                from localization.nav.odometry_ref import OdometryRef
                odo = OdometryRef(extras[rid]["pipe"], extras[rid]["link"]).attach()
                extras[rid]["odo"] = odo
            parts[rid]["actuator"] = LeasedActuator(extras[rid]["link"], leases[rid], "nav", extras[rid]["pipe"],
                                                    _RecProxy(), odo=odo)
            if extras[rid]["pipe"] is not None:
                extras[rid]["pipe"].still_only = True          # marker fixes only from still frames while moving
    mission_ref: dict = {}
    proc_state: dict = {}                                      # --process-link: coordinator FSM state
    for rid in remote:                                         # commands go through the Bridge gate, never from here
        from localization.remote.actuator import RemoteActuator
        gate_pose = parts[rid]["poses"]
        odo = None
        if a.exec_ref == "odom" and extras[rid]["pipe"] is not None:   # gyro heading + commanded motion between fixes
            from localization.nav.odometry_ref import OdometryRef
            odo = OdometryRef(extras[rid]["pipe"], extras[rid]["link"]).attach()
            extras[rid]["odo"] = odo
        if a.process_link:
            fsm_fn = lambda: proc_state.get("fsm")             # noqa: E731  coordinator FSM (Bridge --fsm-source process)
        else:
            fsm_fn = lambda: (mission_ref.get("m").state.get("stage") if mission_ref.get("m") else None)  # noqa: E731
        parts[rid]["actuator"] = RemoteActuator(
            a.gateway, rid, pose_fn=lambda g=gate_pose, r=rid: _proposal_pose(r, g), fsm_fn=fsm_fn,
            pipe=extras[rid]["pipe"], odo=odo,
            pose_request_fn=lambda g=gate_pose, r=rid: g.request(r, "proposal"))
        if extras[rid]["pipe"] is not None:
            extras[rid]["pipe"].still_only = True
    br = LoopbackBroker()                                      # world bus in-process: no production topic touched
    fleet = LiveFleet.build(lambda cid: br.client(), parts)
    attach_policy(fleet, a.nav_policy, a.nav_checkpoint)
    for rid, r in fleet.robots.items():
        r.plan_only = rid not in execute and rid not in remote
        if r.nav_policy is not None:
            r.nav_policy.rec_holder = rh
            if extras[rid]["pipe"] is not None:
                r.nav_policy.marker_hold[rid] = _marker_hold(extras[rid]["pipe"], layout)
    print(json.dumps({"motion_enabled": sorted(execute), "via_bridge_gate": sorted(remote),
                      "observe_only": sorted(set(rids) - execute - remote),
                      "note": "listed robots move only after a dashboard start with operator confirm and no preflight "
                              "blocker (remote ones: as proposals through the site Bridge gate)" if execute or remote
                      else "no robot can be commanded by this process"}), flush=True)
    _log_map_changes(fleet, rh, out_dir)
    br.client().publish(M.T_BLUEPRINT, json.dumps(bp, ensure_ascii=False), 1, True)
    serve_view(fleet, extras, layout, a.view_port)
    mission = None
    ctl_bus = None
    if a.process_link or (sim and remote and not a.mission_control):
        from localization.nav.mqtt_node import PahoTransport
        ctl_bus = PahoTransport(a.host, a.port, client_id=f"dg-process-link-{os.getpid()}")
        if remote:
            _publish_poses(fleet, parts, sorted(remote), ctl_bus, bp.get("map_id"))
        if a.process_link:
            _process_link(fleet, br, ctl_bus, proc_state, rids)
    if a.mission_control:
        from localization.nav.mission_live import (T_MISSION_CONTROL, HopperMissionLive, hopper_from_annotations)
        from localization.nav.mqtt_node import PahoTransport
        if ctl_bus is not None:
            raise SystemExit("--mission-control and --process-link are two different mission owners: choose one")
        ctl_bus = PahoTransport(a.host, a.port, client_id=f"dg-mission-{os.getpid()}")
        hop = hopper_from_annotations(Path(a.hopper_annotations) if a.hopper_annotations else None)
        if hop is None:
            raise SystemExit("--mission-control needs a hopper world pose (annotations.json hoppers[0])")
        mission = HopperMissionLive(fleet, extras, hop, (bp["width_m"], bp["height_m"]), a.worker, a.spotter,
                                    execute | remote, leases, rh, a.host, publish=ctl_bus.publish, layout=layout,
                                    confirm_motion=bool(a.confirm_motion), blueprint=bp)
        mission_ref["m"] = mission
        if remote:
            _publish_poses(fleet, parts, sorted(remote), ctl_bus, bp.get("map_id"))

        def on_ctl(topic, payload):
            try:
                m = json.loads(payload)
            except ValueError:
                return
            cmd = m.get("cmd")
            if cmd == "preflight":
                mission.preflight(m.get("mode", "observe"), m.get("params") or None)
            elif cmd == "start":
                out = mission.start(m.get("mode", "observe"), operator_confirm=bool(m.get("confirm")),
                                    params=m.get("params") or None)
                ctl_bus.publish("dogistics/mission/start_result", json.dumps(out, default=str), 1, False)
            elif cmd in ("stop", "estop"):
                mission.stop(m.get("why", f"dashboard {cmd}"), estop=cmd == "estop")
            elif cmd == "confirm_actuation":
                mission.confirm_actuation(m.get("by", "operator"), m.get("evidence", ""))
        ctl_bus.on_message = on_ctl
        ctl_bus.subscribe(T_MISSION_CONTROL, 1)
        mission.preflight("observe")
    print(json.dumps({"observe": rids, "view": f"http://127.0.0.1:{a.view_port}/", "map": bp.get("map_id")}),
          flush=True)
    t_end = time.time() + a.seconds if a.seconds > 0 else float("inf")
    log = (out_dir / f"world_{time.strftime('%Y%m%dT%H%M%S')}.jsonl").open("w", encoding="utf-8")
    try:
        while time.time() < t_end:
            time.sleep(a.tick_s)
            for r in fleet.robots.values():
                r.observe_now()
            fleet.world.publish_world()
            snap = world_snapshot(fleet, extras, layout)
            if ctl_bus is not None:
                ctl_bus.publish("dogistics/mission/world", json.dumps(
                    {**snap, "mission": None if mission is None else mission.state,
                     "leases": {k: v.owner for k, v in leases.items()}}, default=str), 0, False)
                rec = rh.get("rec")
                if rec is not None:
                    for rr in snap["robots"]:
                        rec.track(rr["id"], pose=rr.get("pose"), world=rr.get("world_status"), tag=rr.get("tag_status"),
                                  slam=rr.get("slam"))
            log.write(json.dumps({"t": snap["t"], "robots": snap["robots"], "hoppers": snap["hoppers"],
                                  "cells": {"n": len(snap["cells"]),
                                            "occupied": sum(1 for c in snap["cells"] if c["s"] == OCCUPIED),
                                            "free": sum(1 for c in snap["cells"] if c["s"] == FREE)}},
                                 default=str) + "\n")
            log.flush()
    except KeyboardInterrupt:
        pass
    finally:
        log.close()
        for e in extras.values():
            for stop in (lambda: e["feed"] and e["feed"].stop(), lambda: e["pipe"] and e["pipe"].close(),
                         lambda: e["link"].close()):
                try:
                    stop()
                except Exception:  # noqa: BLE001
                    pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

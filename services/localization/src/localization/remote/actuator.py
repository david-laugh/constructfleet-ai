"""AI-side actuator for a robot whose commands are issued by the site Bridge (distributed release).

LivePolicy / mission_live call it exactly like a robot link (move_forward / move_backward / turn_left / turn_right /
stop). Each call becomes ONE action_proposal (MAPPO macro action) POSTed to the AI gateway, which forwards it to the
Bridge and returns the Bridge's command_result. Nothing here can reach a robot directly. A rejected / timed-out
proposal is returned as a refused MotionResult (status "rejected"), which LivePolicy already treats as a safety veto.
"""

from __future__ import annotations

import time
from types import SimpleNamespace

from localization.remote.protocol import iso, macro_of


class RemoteActuator:
    def __init__(self, gateway: str, robot_id: str, pose_fn, fsm_fn=lambda: None, pipe=None,
                 map_id: str | None = None, map_version: int | None = None, ttl_ms: int = 1000,
                 timeout_s: float = 12.0, post=None, odo=None, pose_request_fn=None):
        self.gateway, self.rid = gateway.rstrip("/"), robot_id
        self.pose_fn, self.fsm_fn, self.pipe = pose_fn, fsm_fn, pipe
        self.pose_request_fn = pose_request_fn
        self.map_id, self.map_version, self.ttl_ms, self.timeout_s = map_id, map_version, ttl_ms, timeout_s
        self.goal = None
        self.scan_mode = False                     # mission "scan": turns are flagged scan=true (Bridge gate rule)
        self.odo = odo                             # nav/odometry_ref.OdometryRef: commanded motion -> reference
        self.last: dict | None = None
        if post is None:
            import requests
            post = lambda url, body, timeout: requests.post(url, json=body, timeout=timeout).json()  # noqa: E731
        self.post = post

    def _propose(self, method: str, *args):
        act = macro_of(method, args)
        s = self.pose_fn()
        if s is None and act != "STOP" and self.pose_request_fn is not None:
            s = self.pose_request_fn()        # the last sample was consumed by the motion hook: wait for a fresh one
        body = {"robot_id": self.rid, "action": act, "controller": "hybrid", "fsm_state": self.fsm_fn(),
                "ttl_ms": self.ttl_ms,
                "based_on_pose": None if s is None else {"x_m": s.x_m, "y_m": s.y_m, "heading_rad": s.yaw_rad},
                "pose_stamp": iso(s.stamp) if s is not None else iso()}
        if self.goal is not None:
            body["goal"] = list(self.goal)[:3]
        if self.scan_mode and act and act.startswith("TURN_"):
            body["scan"] = True
        if self.map_id:
            body["map_id"], body["map_version"] = self.map_id, self.map_version or 0
        if self.pipe is not None and act != "STOP":
            self.pipe.set_moving(True)               # marker fixes only from still frames (H-4), as locally
        t0 = time.time()
        try:
            r = self.post(f"{self.gateway}/proposal", body, self.timeout_s)
        except Exception as e:  # noqa: BLE001
            r = {"status": "rejected", "reason": f"gateway unreachable: {e}"}
        finally:
            if self.pipe is not None and act != "STOP":
                self.pipe.set_moving(False)
        self.last = {"t": time.time(), "cmd": act, "status": r.get("status"), "reason": r.get("reason"),
                     "rtt_s": round(time.time() - t0, 3), "request_id": r.get("request_id")}
        sonar = r.get("sonar") or [None, None]
        res = SimpleNamespace(status=r.get("status") or "rejected", reason=r.get("reason"), yaw_deg=r.get("yaw_deg"))
        if self.odo is not None and res.status in ("completed", "stopped"):
            kind = {"move_forward": "FORWARD", "move_backward": "BACKWARD", "turn_left": "TURN_LEFT",
                    "turn_right": "TURN_RIGHT"}.get(method)
            if kind:
                self.odo.on_command(kind, args, res)
        # every MotionResult field (nav/executor.PathFollower logs run_ms / raw: 12-02 the A* follower thread died on
        # a missing run_ms, so a remote A* navigation never reported its nav/status)
        return SimpleNamespace(status=r.get("status") or "rejected", reason=r.get("reason"), yaw_deg=r.get("yaw_deg"),
                               sonar_cm_before=sonar[0], sonar_cm_after=sonar[1], kind=act, seq=None,
                               run_ms=r.get("run_ms"), raw=dict(r), ok=(r.get("status") == "completed"))

    def move_forward(self, step_mm, ms):
        return self._propose("move_forward", step_mm, ms)

    def move_backward(self, step_mm, ms):
        return self._propose("move_backward", step_mm, ms)

    def turn_left(self, deg):
        return self._propose("turn_left", deg)

    def turn_right(self, deg):
        return self._propose("turn_right", deg)

    def stop(self):
        return self._propose("stop")


__all__ = ["RemoteActuator"]

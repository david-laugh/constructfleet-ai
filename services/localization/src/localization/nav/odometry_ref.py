"""Dead-reckoning reference for the AprilTag fusion of an EXECUTING robot (12-01): gyro heading + measured step
lengths, in metres (known scale 1) -> TagLocalizer.on_ref(key "odom#n"). Marker fixes keep correcting it exactly as
they corrected the SLAM reference; between fixes the robot keeps a pose (the 11-28 marker-only runs worked this way).

Why not SLAM here: the 11-30 prior map has no alignment file (no scale) and SLAM is Lost in most of the field, so the
pose was lost as soon as the anchoring marker left the view (12-01 T1).

Motion model (marker-measured 12-01, mechdog-01):
    FORWARD 50 mm x 1100 ms   -> ~9-10 cm  (T1, two steps)      -> forward_mps 0.086
    BACKWARD                  -> RobotSpec 0.068 m/s (not re-measured)
    heading                   -> firmware gyro yaw (telemetry), CCW positive (turn_right reports negative yaw)
Uncertainty growth (FusionConfig, set by attach()): k_dist 0.25 per metre (walking drifts sideways 10-18 cm per
50 cm, 11-30 hopper runs), k_rot 0.05 m per rad (in-place turns slid ~2.3 cm per 30 deg, 12-01 rotation survey).
These make the pose 'lost' (std > 0.15 m) after roughly 0.4 m without a marker: the run stops, it never guesses on.
"""

from __future__ import annotations

import math
import threading
import time

FORWARD_MPS = 0.086
BACKWARD_MPS = 0.068
K_DIST = 0.25
K_ROT = 0.05


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


class OdometryRef:
    def __init__(self, pipe, link, clock=time.time, period_s: float = 0.2):
        self.pipe, self.link, self.clock, self.period_s = pipe, link, clock, period_s
        self.lock = threading.Lock()
        self.x = self.y = 0.0
        self.yaw0 = None
        self.yaw = 0.0
        self.key = f"odom#{int(clock())}"
        self.last_pub = 0.0
        self.commands = 0

    def attach(self) -> "OdometryRef":
        loc = self.pipe.loc
        loc.cfg.track = "base"             # the reference is the body pose (no camera lever)
        loc.cfg.known_scale = 1.0          # metres
        loc.cfg.k_dist, loc.cfg.k_rot = K_DIST, K_ROT
        self.pipe.ref_source = "odom"      # LivePipeline.on_slam no longer feeds SLAM poses as the reference
        self.link.tel_listeners.append(self.on_tel)
        return self

    def _gyro(self, d: dict):
        y = d.get("yaw_deg")
        return None if y is None else math.radians(float(y))

    def on_tel(self, _mono, d: dict) -> None:
        g = self._gyro(d)
        if g is None:
            return
        with self.lock:
            if self.yaw0 is None:
                self.yaw0 = g
            self.yaw = _wrap(g - self.yaw0)
            now = self.clock()
            if now - self.last_pub < self.period_s:
                return
            self.last_pub = now
            pose = (self.x, self.y, self.yaw)
        self.pipe.loc.on_ref(now, pose, self.key)

    def on_command(self, kind: str, args, result) -> None:
        """After a motion command finished: translate along the (gyro) heading by the measured step length."""
        if getattr(result, "status", "completed") not in ("completed", "stopped"):
            return
        d = 0.0
        if kind == "FORWARD":
            d = FORWARD_MPS * float(args[1]) / 1000.0
        elif kind == "BACKWARD":
            d = -BACKWARD_MPS * float(args[1]) / 1000.0
        t = self.clock()
        with self.lock:
            self.commands += 1
            if d:
                self.x += d * math.cos(self.yaw)
                self.y += d * math.sin(self.yaw)
            pose = (self.x, self.y, self.yaw)
            self.last_pub = t
        self.pipe.loc.on_ref(t, pose, self.key)
        log = getattr(self.pipe, "log", None)
        if log is not None:
            log.write({"type": "ref", "t": t, "x": pose[0], "y": pose[1], "yaw": pose[2], "key": self.key,
                       "cmd": kind, "args": list(args)})

    def state(self) -> dict:
        with self.lock:
            return {"key": self.key, "x": round(self.x, 4), "y": round(self.y, 4),
                    "yaw_deg": round(math.degrees(self.yaw), 1), "commands": self.commands}


__all__ = ["OdometryRef", "FORWARD_MPS", "BACKWARD_MPS", "K_DIST", "K_ROT"]

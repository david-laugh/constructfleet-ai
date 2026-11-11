"""Robot interface used by the exploration controller, and adapters that do NOT move a real robot.

Interface (one command at a time, blocking until the robot reports a final status, like both team interfaces):
    turn(angle_rad)      in-place turn, + = left / counter-clockwise (gyro-stopped on the robot)
    forward(distance_m)  short open-loop forward walk, distance > 0
    stop()
    read_range()         ultrasonic, median of N while standing still
    health()             link / e-stop / battery

Team interfaces found (read-only, not modified -- see services/localization/README.md §19):
    * robot-gateway v0.1 (USB serial, branch dogistics-mechdog-delivery/sungmin-lee): `move <m>`, `turn <rad>`,
      `stop`, `status` (contains `sonar`), firmware safety stop at 15 cm. No link-loss watchdog.
    * control-timing MQTT (branch feat/control-timing): RobotCommand v1 `move`/`turn`/`stop`/`emergency_stop`,
      heartbeat 1 s -> robot stops after 2 s without it, emergency-stop topic. No ultrasonic.
    Neither path offers move + turn + ultrasonic + link-loss stop together yet -> `RealRobotAdapter` is not
    implemented here; the required contract is written down instead.

Adapters here:
    MockRobotAdapter   records commands, never moves, scripted ranges (unit tests, dashboard dry run)
    DryRunCommandLog   turns controller commands into RobotCommand v1 dicts for review (nothing is sent)
    SimRobotAdapter    explore/sim.py, simulated world
"""

from __future__ import annotations

import time
import uuid
from dataclasses import asdict, dataclass, field


@dataclass
class RangeReading:
    t: float
    range_m: float | None
    valid: bool
    reason: str | None = None  # no_echo | dropout | stale | out_of_range
    samples: list = field(default_factory=list)

    def to_dict(self):
        return asdict(self)


@dataclass
class Health:
    link_ok: bool
    link_age_s: float | None
    estop: bool = False
    battery_v: float | None = None
    motion_state: str = "idle"

    def to_dict(self):
        return asdict(self)


@dataclass
class Outcome:
    status: str  # completed | failed | rejected | cancelled
    error: str | None = None  # safety_stop | timeout | robot_unreachable | collision (sim) | ...
    requested: float | None = None

    def to_dict(self):
        return asdict(self)


class MockRobotAdapter:
    """Nothing moves. Ranges come from a script (list) or a constant."""

    real = False
    name = "mock"

    def __init__(self, ranges=None, link_ok=True):
        self.commands: list[dict] = []
        self._ranges = list(ranges) if ranges is not None else None
        self.const = 1.0
        self.link_ok = link_ok
        self.estop = False
        self.t = 0.0

    def _rec(self, kind, value=None):
        self.t += 1.0
        self.commands.append({"t": self.t, "kind": kind, "value": value})

    def turn(self, angle_rad):
        self._rec("turn", angle_rad)
        return Outcome("completed", requested=angle_rad)

    def forward(self, distance_m):
        self._rec("forward", distance_m)
        return Outcome("completed", requested=distance_m)

    def stop(self):
        self._rec("stop")
        return Outcome("completed")

    def read_range(self):
        self.t += 0.1
        if self._ranges:
            v = self._ranges.pop(0)
        else:
            v = self.const
        if v is None:
            return RangeReading(self.t, None, False, "no_echo")
        return RangeReading(self.t, v, True)

    def health(self):
        return Health(self.link_ok, 0.1 if self.link_ok else None, self.estop)

    def now(self):
        return self.t


class DryRunCommandLog:
    """Wraps an adapter and records the RobotCommand v1 message each call WOULD send (contracts/schemas)."""

    def __init__(self, inner, robot_id="mechdog-01", ttl_ms=1500):
        self.inner = inner
        self.robot_id = robot_id
        self.ttl_ms = ttl_ms
        self.messages: list[dict] = []
        self.seq = int(time.time() * 1000)
        self.real = inner.real
        self.name = f"dryrun({inner.name})"

    def _msg(self, action, params):
        self.seq += 1
        m = {"schema_version": "robot-command.v1", "command_id": str(uuid.uuid4()), "robot_id": self.robot_id,
             "sequence": self.seq, "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime()) + ".000Z",
             "ttl_ms": self.ttl_ms, "action": action, "parameters": params}
        self.messages.append(m)

    def turn(self, a):
        self._msg("turn", {"angle_rad": a})
        return self.inner.turn(a)

    def forward(self, d):
        self._msg("move", {"distance_m": d})
        return self.inner.forward(d)

    def stop(self):
        self._msg("stop", {})
        return self.inner.stop()

    def read_range(self):
        return self.inner.read_range()

    def health(self):
        return self.inner.health()

    def now(self):
        return self.inner.now()

    def __getattr__(self, k):
        return getattr(self.inner, k)

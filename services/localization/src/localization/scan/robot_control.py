"""Robot rotation control interface (prepared, NOT active).

Architecture rule (blueprints/current/interfaces.md): only `robot-gateway` talks to the MechDog.
A future implementation will therefore publish a contract `RobotCommand` (action `turn`, `angle_rad`)
to robot-gateway and wait for `CommandResult` — it will not open the serial port (COM8) directly.

Today the rotation command path is not verified:
- MechDog control board protocol on COM8 (CH340) is unknown,
- robot-gateway has no implementation,
- in-place turn support / safety (P0-2) is not confirmed.
So the only controller is `UnavailableRotationController`, and the dashboard keeps the robot buttons
disabled. Scans are performed with EXTERNAL rotation (robot turned by the operator / replayed recording).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol


class RobotControlUnavailable(RuntimeError):
    pass


@dataclass
class RotationCommandRecord:
    """Commanded rotation, kept separate from the vision estimate (a command is not a measurement)."""

    robot_id: str
    command_id: str
    requested_yaw_change_rad: float
    timestamp: str
    execution_status: str  # accepted | executing | completed | failed | expired | rejected


class RotationController(Protocol):
    def capabilities(self) -> dict: ...

    def rotate_relative(self, yaw_change_rad: float) -> RotationCommandRecord: ...

    def stop(self) -> None: ...


class UnavailableRotationController:
    REASON = ("MechDog 회전 명령 경로가 검증되지 않음: COM8(CH340) 제어 보드 프로토콜 미확인, "
              "robot-gateway 미구현, 제자리 회전 안전성(P0-2) 미검증. 실제 회전 명령은 비활성화되어 있다.")

    def __init__(self, robot_id: str):
        self.robot_id = robot_id

    def capabilities(self) -> dict:
        return {
            "available": False,
            "controller": "unavailable",
            "reason": self.REASON,
            "planned_path": "coordinator/localization -> RobotCommand(turn) -> robot-gateway -> MechDog",
            "scan_mode": "external_rotation",
        }

    def rotate_relative(self, yaw_change_rad: float) -> RotationCommandRecord:
        raise RobotControlUnavailable(self.REASON)

    def stop(self) -> None:
        # Nothing was ever commanded, so there is nothing to stop.
        return None

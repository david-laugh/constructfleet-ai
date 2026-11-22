"""CSV schema, experiment table and the start-frame geometry of the motion calibration.

Start frame of every trial (the robot pose when the trial starts):
  origin  = midpoint of the two body markers F (front) and R (rear) at the start; F and R sit on the body centre
            line at the same distance from the body centre, so the midpoint is the body centre
  +u      = initial heading (along the floor tape through the start marks of F and R)
  +v      = left of the initial heading
  yaw     = counter-clockwise (left turn) positive, degrees - same sign as the firmware yaw_deg and as the map frame
The operator measures, after the robot has settled:
  front_du / rear_du = how far F / R moved along +u from its OWN start mark (negative = behind it)
  front_v  / rear_v  = perpendicular distance of F / R from the tape line (left positive)
External measurements (tape) and robot-reported values (IMU yaw, sonar, run_ms) are kept in separate columns; an
IMU value never fills an external column.
"""

from __future__ import annotations

import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path

SCHEMA_VERSION = "motioncal-v1"

# ------------------------------------------------------------------ firmware limits mirrored (read-only copy)
# firmware/mechdog/dogistics_bridge/dgbridge.py CFG (lines 48-81) and forward() (482-498); dgbridge 0.4.0
FW_EXPECTED = {"bridge": "0.4.0", "node": "0.2.2"}
FW_STEP_MM = (10, 80)          # step_min_mm / step_max_mm
FW_FORWARD_MS = (100, 3000)    # max_move_ms
FW_STOP_CM = 15.0              # stop_cm
FW_MARGIN_CM = 1.5             # margin_cm
FW_V_MAX_CM_S = 15.0           # v_max_cm_s: budget_ms = (cm - margin - stop) / v_max
FW_NEAR_CM = 30.0              # near_cm: near lock
SONAR_VERIFIED_CM = (10.0, 76.2)  # localization/robot/bridge.py SONAR_VERIFIED_CM (mechdog-01 calibration)

# ------------------------------------------------------------------ operator-side safety limits of this tool
MIN_BATTERY_MV = 7000          # 11-09 speeds were measured at 7.1-7.5 V
PRE_TRIAL_SONAR_EXTRA_CM = 3.0  # on top of the firmware budget so the planned time is never cut by `budget`
MAX_DRIFT_YAW_DEG = 5.0        # lateral / forward is a drift rate only while the body is nearly straight


def fw_budget_need_cm(duration_ms: int) -> float:
    """Clear distance the firmware needs to walk the full duration (dgbridge _budget_ms, lines 242-244)."""
    return FW_STOP_CM + FW_MARGIN_CM + FW_V_MAX_CM_S * duration_ms / 1000.0


@dataclass(frozen=True)
class Experiment:
    key: str
    command_type: str
    step_mm: int
    duration_ms: int
    target_distance_m: float
    trials: int
    purpose: str


def _forward_ms(distance_m: float) -> int:
    """Same duration Part B's FORWARD macro-action walks (RobotSpec.fwd_speed_mps, step 50), rounded to 10 ms."""
    from localization.explore.config import RobotSpec

    return int(round(distance_m / RobotSpec().fwd_speed_mps * 100.0)) * 10


EXPERIMENTS = {
    "M1": Experiment("M1", "FORWARD", 50, _forward_ms(0.10), 0.10, 10,
                     "forward 10 cm (Part B FORWARD_10CM): distance and lateral offset"),
    "M2": Experiment("M2", "FORWARD", 50, _forward_ms(0.20), 0.20, 10,
                     "forward 20 cm (Part B FORWARD_20CM): distance, lateral drift, yaw"),
}
for _e in EXPERIMENTS.values():  # never plan a command the firmware would refuse
    assert FW_STEP_MM[0] <= _e.step_mm <= FW_STEP_MM[1] and FW_FORWARD_MS[0] <= _e.duration_ms <= FW_FORWARD_MS[1]

# ------------------------------------------------------------------ CSV columns
COLUMNS = [
    # identity
    "data_kind",            # REAL | SAMPLE (SAMPLE rows are invented examples, never measurements)
    "schema", "session_id", "timestamp", "robot_id", "firmware_version", "battery_voltage", "surface_type",
    "heading_hold", "heading_hold_source", "experiment", "trial_id", "operator", "usb_cable",
    # command (as sent by localization.robot.mqtt_link.MechDogMqttLink.move_forward)
    "command_type", "command_payload", "step_mm", "duration_ms", "target_distance_m", "target_angle_deg",
    # robot-reported (firmware command_result / telemetry) - NOT external measurements
    "command_result", "result_reason", "run_ms", "plan_ms", "budget_ms", "execution_time_s", "pc_wall_s",
    "sonar_cm_pre", "sonar_cm_before", "sonar_cm_after", "imu_yaw_deg",
    # external measurement (operator, tape / protractor), metres and degrees in the start frame
    "marker_sep_m", "front_du_m", "front_v_m", "rear_du_m", "rear_v_m",
    "actual_forward_m", "actual_lateral_m", "actual_yaw_deg", "stopping_distance_m", "sonar_tape_cm",
    "measurement_status",   # PENDING (robot data only) | MEASURED | INVALID | INFO (M0 check)
    "notes",
]
EXTERNAL_INPUTS = ("front_du_m", "front_v_m", "rear_du_m", "rear_v_m")
REQUIRED_MOTION = ("timestamp", "robot_id", "firmware_version", "battery_voltage", "surface_type", "heading_hold",
                   "command_payload", "command_result", "run_ms", "sonar_cm_before", "imu_yaw_deg", "marker_sep_m",
                   *EXTERNAL_INPUTS, "actual_forward_m", "actual_lateral_m", "actual_yaw_deg")


def start_frame_motion(marker_sep_m: float, front_du_m: float, front_v_m: float, rear_du_m: float,
                       rear_v_m: float) -> tuple[float, float, float]:
    """Body-centre (forward, lateral, yaw_deg) in the start frame from the two marker readings (see module doc)."""
    if marker_sep_m <= 0:
        raise ValueError("marker_sep_m must be > 0")
    fwd = (front_du_m + rear_du_m) / 2.0
    lat = (front_v_m + rear_v_m) / 2.0
    yaw = math.degrees(math.atan2(front_v_m - rear_v_m, marker_sep_m + front_du_m - rear_du_m))
    return fwd, lat, yaw


# ------------------------------------------------------------------ files
def session_path(csv_path: Path) -> Path:
    return csv_path.with_suffix(".session.json")


def write_header(csv_path: Path) -> None:
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        csv.writer(f).writerow(COLUMNS)


def read_rows(csv_path: Path) -> list[dict]:
    with open(csv_path, newline="", encoding="utf-8") as f:
        r = csv.DictReader(f)
        if r.fieldnames != COLUMNS:
            raise ValueError(f"{csv_path}: columns differ from {SCHEMA_VERSION} (missing / extra: "
                             f"{sorted(set(COLUMNS) ^ set(r.fieldnames or []))})")
        return list(r)


def write_rows(csv_path: Path, rows: list[dict]) -> None:
    tmp = csv_path.with_suffix(".tmp")
    with open(tmp, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS)
        w.writeheader()
        for row in rows:
            w.writerow({k: _cell(row.get(k)) for k in COLUMNS})
    tmp.replace(csv_path)


def append_row(csv_path: Path, row: dict) -> None:
    rows = read_rows(csv_path)
    rows.append(row)
    write_rows(csv_path, rows)


def _cell(v) -> str:
    if v is None:
        return ""
    if isinstance(v, float):
        return f"{v:.4f}".rstrip("0").rstrip(".") if math.isfinite(v) else ""
    if isinstance(v, (dict, list)):
        return json.dumps(v, ensure_ascii=False, separators=(",", ":"))
    return str(v)


def fnum(v) -> float | None:
    """CSV cell -> float, '' -> None."""
    if v is None or str(v).strip() == "":
        return None
    return float(v)

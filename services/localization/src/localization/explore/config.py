"""Robot, sensor and safety parameters for frontier exploration, with the provenance of every value.

provenance:
    measured   measured on mechdog-01 by the team (source given)
    derived    computed from measured values (formula given)
    assumed    not measured; a conservative placeholder that must be verified before real autonomous motion
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field


def _p(value, provenance: str, source: str) -> dict:
    return {"value": value, "provenance": provenance, "source": source}


@dataclass
class RobotSpec:
    length_m: float = 0.237  # with camera
    width_m: float = 0.126
    centre_to_nose_m: float = 0.12  # body centre -> front (nose); camera sticks out further
    spin_radius_m: float = 0.145  # theoretical spin diameter 289 mm
    fwd_speed_mps: float = 0.091  # step 50
    back_speed_mps: float = 0.068  # step -50 (move(-50, 0)), P0-2 2026-11-09
    fwd_overshoot_frac: float = 0.09  # forward 5 cm -> 5.43 cm (+9 %), worst of 2/5/10/20 cm trials
    fwd_overshoot_abs_m: float = 0.01  # spread <= 1 cm
    fwd_lateral_drift_per_m: float = 0.20  # 4-7 cm left per 4 s at 9.1-15.6 cm/s -> ~0.1-0.2 m/m (worst kept)
    turn_rate_left_dps: float = 11.0
    turn_rate_right_dps: float = 10.1
    turn_err_deg: float = 1.0  # gyro-stopped turns within +-1 deg (gyro self-measured)
    right_turn_shift_m_per_rad: float = 0.23  # body centre shifts 13-15 cm per ~35 deg right turn
    stop_slip_deg: float = 5.0  # rotation after a stop, mostly +-2, max 5
    settle_s: float = 0.6  # stop -> settled 361-563 ms

    def provenance(self) -> dict:
        return {
            "length_m": _p(self.length_m, "measured", "P0-2 11-08 report: ~237 mm incl. camera"),
            "width_m": _p(self.width_m, "measured", "official 126 mm"),
            "centre_to_nose_m": _p(self.centre_to_nose_m, "assumed", "control-timing approach tool assumes 12 cm"),
            "spin_radius_m": _p(self.spin_radius_m, "derived", "P0-2: theoretical spin diameter 289 mm"),
            "fwd_speed_mps": _p(self.fwd_speed_mps, "measured", "calibration.json fwd50 9.1 cm/s"),
            "back_speed_mps": _p(self.back_speed_mps, "measured", "calibration.json back50 6.8 cm/s (docs/reports/member-01/2026-11-09-p0-2-speed-and-turn.md)"),
            "fwd_overshoot_frac": _p(self.fwd_overshoot_frac, "measured", "P0-3 trials 5 cm -> 5.43 cm"),
            "fwd_lateral_drift_per_m": _p(self.fwd_lateral_drift_per_m, "derived", "calibration.json lateral_cm_4s"),
            "turn_rate_left_dps": _p(self.turn_rate_left_dps, "measured", "calibration.json left30"),
            "turn_rate_right_dps": _p(self.turn_rate_right_dps, "measured", "calibration.json right30"),
            "turn_err_deg": _p(self.turn_err_deg, "measured", "P0-3 gyro turns (self-measured by the same gyro)"),
            "right_turn_shift_m_per_rad": _p(self.right_turn_shift_m_per_rad, "measured",
                                             "P0-2: 13-15 cm per ~35 deg right turn"),
            "stop_slip_deg": _p(self.stop_slip_deg, "measured", "P0-2: mostly +-2 deg, max 5 deg"),
            "settle_s": _p(self.settle_s, "measured", "P0-2 Step 10: 361-563 ms"),
        }


@dataclass
class SensorSpec:
    beam_half_deg: float = 12.5
    range_sigma_m: float = 0.02
    min_range_m: float = 0.03
    max_range_m: float = 2.0  # used for mapping; firmware treats > 5 m as invalid
    sensor_offset_m: float = 0.12  # sensor at the nose
    max_age_s: float = 0.5  # older readings are stale
    samples: int = 3  # median of N readings while standing still
    free_wedge_frac: float = 0.5  # free evidence only in the central part of the cone (grazing walls may not echo)
    free_full_within_m: float = 0.20  # the whole cone is free this close to the sensor (central wedge is too thin);
    # 0.35 produced false-free wall cells in simulation (walls parallel to the beam give no echo even up close)
    l_occ: float = 1.5  # occupied evidence outweighs one free reading (a confirmed wall must not be erased)
    l_free: float = -0.9  # one central-wedge reading marks a cell free (forward motion is re-checked by a fresh range)

    def provenance(self) -> dict:
        return {
            "beam_half_deg": _p(self.beam_half_deg, "assumed", "typical ultrasonic cone ~25 deg; not measured"),
            "range_sigma_m": _p(self.range_sigma_m, "assumed", "unit 'cm (estimated)', not checked with a ruler"),
            "max_range_m": _p(self.max_range_m, "assumed", "mapping cut-off, conservative"),
            "sensor_offset_m": _p(self.sensor_offset_m, "assumed", "sonar module at the head; position not measured"),
            "max_age_s": _p(self.max_age_s, "assumed", "gateway polls sonar every 100 ms"),
        }


@dataclass
class SafetySpec:
    safety_margin_m: float = 0.10  # free gap kept in front of the nose after a step
    max_step_m: float = 0.10
    min_step_m: float = 0.02
    max_turn_deg: float = 90.0
    inflation_margin_m: float = 0.03  # added to the spin radius when inflating obstacles
    max_pos_sigma_m: float = 0.10
    max_heading_sigma_deg: float = 10.0
    max_comm_age_s: float = 1.5
    firmware_safety_cm: float = 15.0  # gw_robot.py stops forward motion below 15 cm (independent last line)
    max_init_travel_m: float = 0.20  # SLAM initialisation micro-steps, total

    def provenance(self) -> dict:
        return {
            "safety_margin_m": _p(self.safety_margin_m, "assumed",
                                  "> recommended stop margin 5 cm (P0-2, derived) + sensor sigma"),
            "max_step_m": _p(self.max_step_m, "assumed", "short steps; P0-3 trials up to 20 cm"),
            "firmware_safety_cm": _p(self.firmware_safety_cm, "measured", "gw_robot.py SAFETY_CM (code constant)"),
            "max_comm_age_s": _p(self.max_comm_age_s, "assumed", "< MQTT heartbeat robot-side stop 2 s"),
        }

    def forward_allowance(self, range_m: float, robot: RobotSpec, sensor: SensorSpec) -> float:
        """Largest forward step that still leaves `safety_margin_m` between the nose and the echo, with the forward
        overshoot and the range uncertainty on the unsafe side. Sensor at the nose, so the range is nose -> echo."""
        usable = range_m - 2 * sensor.range_sigma_m - self.safety_margin_m - robot.fwd_overshoot_abs_m
        return max(0.0, min(self.max_step_m, usable / (1 + robot.fwd_overshoot_frac)))


@dataclass
class ExploreConfig:
    robot: RobotSpec = field(default_factory=RobotSpec)
    sensor: SensorSpec = field(default_factory=SensorSpec)
    safety: SafetySpec = field(default_factory=SafetySpec)
    resolution_m: float = 0.05
    half_size_m: float = 3.0
    scan_step_deg: float = 10.0  # rotation increment of a sweep: free wedges (+-6 deg) must overlap. 10 deg gyro turns measured 9.2-9.7
    scan_total_deg: float = 360.0
    frontier_min_cells: int = 3
    goal_tolerance_m: float = 0.15
    info_radius_m: float = 0.8
    w_info: float = 1.0
    w_dist: float = 2.0
    w_risk: float = 1.0
    min_loc_confidence: float = 0.5
    max_no_progress_steps: int = 6
    max_goal_attempts: int = 2
    max_iterations: int = 3000  # robot primitives (one sweep = 36)
    relocalize_timeout_ticks: int = 6
    max_blocked_ticks: int = 30  # consecutive gate refusals (other than operator ARM/START/pause) before giving up
    prefer_left_turns: bool = True  # right turns shift the body 13-15 cm per ~35 deg (measured)
    max_right_turn_deg: float = 15.0  # larger right turns are done as left turns (~6 cm shift at 15 deg)

    allow_lost_recovery_turn: bool = False  # when lost: turn in place (spin-safe cell) to look at mapped texture

    @property
    def pass_inflation_m(self) -> float:
        # driving straight only needs half the body width (plus margin) of observed-free space on each side
        return self.robot.width_m / 2 + self.safety.inflation_margin_m

    @property
    def inflation_m(self) -> float:
        # the robot turns in place everywhere it stops, so obstacles are inflated by the spin radius, not half-width
        return self.robot.spin_radius_m + self.safety.inflation_margin_m

    def to_dict(self) -> dict:
        d = asdict(self)
        d["provenance"] = {"robot": self.robot.provenance(), "sensor": self.sensor.provenance(),
                           "safety": self.safety.provenance()}
        d["inflation_m"] = self.inflation_m
        return d


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi

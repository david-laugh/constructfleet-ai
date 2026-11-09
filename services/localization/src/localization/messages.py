"""Internal localization messages (draft v0, NOT shared contracts).

Why not `RobotPose` (contracts/schemas/robot-pose.v1)? RobotPose is a pose in the SHARED map frame.
An in-place scan only yields yaw relative to the scan start direction; position is not measured and the
map alignment is unknown. Emitting RobotPose now would present an experiment-frame value as a map pose.
These v0 messages are written to scan result files only (not to MQTT). A contract proposal is in the
service README.

Timestamps: `receive_timestamp` = PC receive time (UTC). `capture_timestamp` is always null because the
ESP32 camera does not provide an exposure time.
"""

from __future__ import annotations

from localization.common import utc_iso

ORIENTATION_V = "localization.orientation-estimate.v0"
LANDMARK_V = "localization.landmark-observation.v0"
SCAN_V = "localization.scan-result.v0"
FRAME_V = "localization.camera-frame.v0"


def camera_frame(frame) -> dict:
    return {
        "schema_version": FRAME_V,
        "robot_id": frame.robot_id,
        "frame_id": frame.frame_id,
        "receive_timestamp": utc_iso(frame.recv_wall_s),
        "capture_timestamp": None,
        "board_timestamp_s": frame.board_timestamp_s,
        "frame_width": frame.width,
        "frame_height": frame.height,
        "image_source": frame.source_kind,
    }


def orientation_estimate(frame, res, intrinsics_source: str, latency_ms: float | None) -> dict:
    return {
        "schema_version": ORIENTATION_V,
        "robot_id": frame.robot_id,
        "frame_id": frame.frame_id,
        "timestamp": utc_iso(frame.recv_wall_s),  # receive time (capture time unavailable)
        "capture_timestamp": None,
        "image_source": frame.source_kind,
        "yaw_reference": "scan_start_direction",
        "estimated_yaw_rad": res.yaw_wrapped_rad,
        "cumulative_yaw_rad": res.yaw_rad,  # loop-closure corrected when a correction was applied
        "cumulative_yaw_raw_rad": res.yaw_raw_rad,  # dead reckoning, never corrected
        "reobserved_keyframe": res.reobserved,
        "relative_rotation_rad": res.rel_yaw_rad,
        "tracking_status": res.tracking_status,
        "confidence": res.confidence,
        "keypoints": res.n_keypoints,
        "matches": res.n_matches,
        "inliers": res.n_inliers,
        "inlier_ratio": res.inlier_ratio,
        "rotation_residual_px": res.residual_px,
        "off_axis_rotation_deg": res.off_axis_deg,
        "keyframe_id": res.keyframe_id,
        "relocalized": res.relocalized,
        "intrinsics_source": intrinsics_source,
        "processing_ms": res.timings_ms.get("total_ms"),
        "latency_ms": latency_ms,
        "ground_truth_yaw_rad": res.gt_yaw_rad,  # synthetic recordings only
    }


def landmark_observation(frame, obs) -> dict:
    return {
        "schema_version": LANDMARK_V,
        "robot_id": frame.robot_id,
        "landmark_id": f"aruco-{obs.marker_id}",
        "frame_id": frame.frame_id,
        "timestamp": utc_iso(frame.recv_wall_s),
        "bearing_rad": obs.bearing_rad,
        "camera_bearing_rad": obs.camera_bearing_rad,
        "distance_m": obs.distance_m,
        "horizontal_range_m": obs.horizontal_range_m,
        "distance_source": obs.distance_source,
        "distance_unavailable_reason": obs.distance_unavailable_reason,
        "reprojection_error_px": obs.reprojection_error_px,
        "marker_side_px": obs.side_px,
        "confidence": obs.confidence,
    }

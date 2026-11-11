"""Adapter: SLAM run status -> compact, explicitly labelled block for the existing localization dashboard.

The existing dashboard shows Dogistics' own rotation-only localization (yaw, panorama, ultrasonic map). SLAM
results are kept separate: different source label, different coordinate frame, non-metric scale. Nothing here is
converted into a RobotPose.
"""

from __future__ import annotations

SOURCE_LABEL = "Visual SLAM (stella_vslam, monocular) — 자체 회전 추정과 별개의 결과"
FRAME_NOTE = ("SLAM map frame: origin = first keyframe of the current map, axes = camera axes at initialisation "
              "(x right, y down, z forward). Not aligned with the scan frame or the shared map.")
SCALE_NOTE = "단안 SLAM: 지도 단위는 임의 스케일 (미터 아님)"


def dashboard_summary(status: dict | None, engine: dict) -> dict:
    base = {"source_label": SOURCE_LABEL, "frame_note": FRAME_NOTE, "scale_note": SCALE_NOTE,
            "metric_scale": False, "engine": engine, "viewer_url": "/slam/", "publishes_robot_pose": False}
    if not status or status.get("status") == "idle":
        return {**base, "run": None}
    pose = status.get("current_pose_wc")
    return {
        **base,
        "run": {
            "run_id": status.get("run_id"),
            "status": status.get("status"),
            "error": status.get("error"),
            "source": (status.get("source") or {}).get("spec"),
            "source_kind": (status.get("source") or {}).get("kind"),
            "intrinsics_source": (status.get("intrinsics") or {}).get("source"),
            "tracking_state": status.get("tracking_state"),
            "position_slam_units": [pose[3], pose[7], pose[11]] if pose else None,
            "num_keyframes": status.get("num_keyframes"),
            "num_landmarks": status.get("num_landmarks"),
            "relocalizations": status.get("relocalizations"),
            "loop_closures": status.get("loop_closures"),
            "map_resets": status.get("map_resets"),
            "input_fps": status.get("input_fps"),
            "processing_fps": status.get("processing_fps"),
            "outcome": status.get("outcome"),
        },
    }

"""AprilTag absolute localization for Part B (2026-11-26).

Wall-mounted tag36h11 markers at operator-measured map positions are seen by each robot's existing front camera.
The PC (never the robot firmware) detects them, computes the robot's absolute map pose, corrects the SLAM / dead
reckoning pose (Robot Pose Correction) and re-estimates the SLAM-derived map from logged poses and range
observations (SLAM Map Correction). See services/localization/markers/README.md and
docs/reports/member-04/2026-11-26-part-b-apriltag-map-localization.md.
"""
FAMILY = "tag36h11"

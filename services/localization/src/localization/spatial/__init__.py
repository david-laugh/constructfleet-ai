"""2D spatial map layers that share one coordinate system with the stella_vslam 3D map.

Two strictly separate layers (never mixed into one image):
  * Projected SLAM Points  - top-down projection of the engine's map points / trajectories (SLAM units unless a metric
                             scale is known). NOT an occupancy map.
  * Occupancy Grid         - built only from real range observations (ultrasonic) paired with a valid metric pose.
See frames.py for the coordinate systems and the assumptions about extrinsics.
"""

"""Part B MechDog motion calibration (M0-M2): trial runner, external-measurement CSV and analysis.

Nothing in this package moves a robot on import or in tests. Only `python -m localization.motioncal run ...
--confirm-motion` sends a motion command, and it still asks the operator to type `go` for every trial.
Procedure and limits: docs/reports/member-04/2026-11-22-part-b-motion-calibration-prep.md (README section 27).
"""

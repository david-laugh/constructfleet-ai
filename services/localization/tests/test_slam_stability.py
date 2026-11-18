"""SLAM tracking-loss instrumentation and the localization state handling built on it (2026-11-17, Part B).

* lost_study: motion-log join, loss events, engine reset rule, turn vs gyro, view overlap (synthetic + saved LIVE run)
* stability_eval metrics: still jitter, rotation per map epoch, settle periods (synthetic)
* LocalizationManager: relocalisation confirmation, tracking-margin warning, bounded dead reckoning while SLAM is
  lost, SLAM map identity (prior map file) and alignment save / restore.
Synthetic inputs only, except the replay of the saved 2026-11-11 LIVE run (skipped when the data folder is absent).
None of this moves a robot; passing says the analysis and the state machine behave as specified, not that a real
MechDog is localized.
"""

from __future__ import annotations

import json
import math
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import pytest

from localization.nav.frames import Pose2D
from localization.nav.localization import LocConfig, LocStatus
from localization.slam import lost_study as ls
from localization.slam import stability_eval as se

from test_nav_foundation import Clock, T_wc, frame, nav_with

SVC = Path(__file__).resolve().parents[1]
LIVE_1111 = SVC / "data" / "outputs" / "slam" / "slam-20261111T004434Z-live"
LOG_1111 = SVC / "data" / "outputs" / "room_map" / "run_20261111T094425" / "log.jsonl"
R = "mechdog-01"


def _iso(t: float) -> str:
    return datetime.fromtimestamp(t, timezone.utc).isoformat().replace("+00:00", "Z")


# ======================================================================================= lost_study (synthetic)
def _synthetic_run(tmp_path: Path, t0: float = 1_800_000_000.0):
    """10 fps. Init at seq 5 (still), turn starts at 1.0 s, tracked points collapse, lost at seq 14."""
    run = tmp_path / "run"
    run.mkdir()
    frames, events = [], []
    for s in range(1, 31):
        ts = (s - 1) * 0.1
        st = "Initializing" if s < 5 else ("Tracking" if s < 14 else "Lost")
        n = 0 if st != "Tracking" else (80 if s < 11 else [40, 25, 15][s - 11])
        frames.append({"type": "frame", "seq": s, "ts": ts, "state": st,
                       "pose_wc": T_wc(0, 0, math.radians(2 * max(0, s - 11))) if st == "Tracking" else None,
                       "num_keypoints": 800 if s < 11 else 400, "num_tracked_landmarks": n,
                       "num_keyframes": 2 if st == "Tracking" else 0, "num_landmarks": 100,
                       "counters": {"map_resets": 0}})
    events += [{"type": "event", "kind": "initialized", "seq": 5, "wall_utc": _iso(t0 + 0.4)},
               {"type": "event", "kind": "state_change", "seq": 14, "wall_utc": _iso(t0 + 1.3)},
               {"type": "event", "kind": "tracking_lost", "seq": 14, "wall_utc": _iso(t0 + 1.3)}]
    (run / "frames.jsonl").write_text("\n".join(json.dumps(f) for f in frames), encoding="utf-8")
    (run / "events.jsonl").write_text("\n".join(json.dumps(e) for e in events), encoding="utf-8")
    (run / "run.json").write_text(json.dumps({"intrinsics": {"fx": 551.0, "width": 320}, "first_init_seq": 5,
                                              "state_counts": {}}), encoding="utf-8")
    log = tmp_path / "log.jsonl"
    # turn command 1.0 s .. 5.0 s, gyro measured 40 deg during it (result.yaw_deg = change during the motion)
    log.write_text("\n".join(json.dumps(r) for r in [
        {"t": t0 - 1.0, "kind": "start", "robot": {"yaw_deg": 123.0}},
        {"t": t0 + 5.0, "kind": "turn", "cmd_deg": 45.0, "result": {"status": "completed", "yaw_deg": 40.0, "run_ms": 4000}},
    ]), encoding="utf-8")
    return run, log


def test_lost_study_joins_motion_and_explains_loss(tmp_path):
    run, log = _synthetic_run(tmp_path)
    s = ls.study(run, [log])
    assert s["hfov_deg"] == pytest.approx(32.4, abs=0.1)
    seg = ls.load_motion([log])[0]
    assert seg["gyro_dyaw_deg"] == 40.0 and seg["end"] - seg["start"] == pytest.approx(4.0)  # yaw_deg is a delta
    (ev,) = s["loss_events"]
    assert ev["kind"] == "tracking_lost" and ev["seq"] == 14 and ev["motion"] == "turn"
    assert ev["t_into_motion_s"] == pytest.approx(0.3, abs=1e-6)
    assert ev["est_rot_at_loss_deg"] == pytest.approx(3.0, abs=1e-6)  # 10 deg/s x 0.3 s
    assert ev["t_since_init_s"] == pytest.approx(0.9) and ev["reset_rule_applies"] is True
    assert ev["still_tracked_lm_median"] == 80 and ev["tracked_lm_before"][-2:] == [15, 0]
    sp = s["motion"]["split_after_first_init"]
    assert sp["still"]["tracked_fraction"] == 1.0 and sp["turn"]["tracked_fraction"] < 0.2


def test_view_overlap_and_turns_vs_gyro(tmp_path):
    assert ls.view_overlap(0, 32.4) == 1.0 and ls.view_overlap(16.2, 32.4) == pytest.approx(0.5)
    assert ls.view_overlap(45, 32.4) == 0.0  # a 45 deg step leaves nothing of the first view
    run, log = _synthetic_run(tmp_path)
    from localization.slam import analysis as an

    r = an.load_run(run)
    labels = ls.label_frames(r["frames"], ls.wall_offset(r), ls.load_motion([log]))
    (t,) = ls.turns_vs_gyro(r["frames"], labels)
    assert t["lost_inside"] is True and "slam_rot_deg" not in t  # a lost turn gives no SLAM rotation


@pytest.mark.skipif(not (LIVE_1111.is_dir() and LOG_1111.is_file()), reason="saved 2026-11-11 LIVE run not present")
def test_lost_study_real_1111_run_reproduces_findings():
    s = ls.study(LIVE_1111, [LOG_1111])
    ev = {e["seq"]: e for e in s["loss_events"]}
    # map reset 0.37 s after the first initialisation (engine rule: loss within 5 s of init -> reset)
    assert ev[40]["kind"] == "map_reset" and ev[40]["reset_rule_applies"] and ev[40]["motion"] == "turn"
    # the second map lost tracking 0.76 s into the third 45 deg turn, not while standing
    assert ev[108]["kind"] == "tracking_lost" and ev[108]["motion"] == "turn"
    assert 0.5 < ev[108]["t_into_motion_s"] < 1.0 and not ev[108]["reset_rule_applies"]
    assert s["state_counts"] == {"Initializing": 72, "Tracking": 35, "Lost": 994}
    assert all(t["lost_inside"] for t in s["motion"]["turns_vs_gyro"])


# ======================================================================================= stability_eval metrics
def test_still_jitter_and_epoch_rotation():
    rng = np.random.default_rng(0)
    frames = []
    for s in range(1, 101):
        yaw = math.radians(rng.normal(0, 0.05)) if s <= 50 else math.radians(30.0 * (s - 50) / 50)
        frames.append({"seq": s, "ts": s * 0.12, "pose_wc": T_wc(rng.normal(0, 0.001), 0, yaw),
                       "counters": {"map_resets": 0 if s <= 80 else 1}})
    j = se.still_jitter({"frames": frames[:50]})
    assert j["rot_jitter_deg_p95"] < 0.3 and j["pos_jitter_units_p95"] < 0.005
    eps = se.epoch_rotation({"frames": frames})
    assert [e["epoch"] for e in eps] == [0, 1]
    assert eps[0]["max_rot_deg"] == pytest.approx(18.0, abs=0.5)  # 0 .. 18 deg reached before the reset at seq 81
    assert eps[1]["max_rot_deg"] == pytest.approx(11.4, abs=0.5)  # new epoch: measured from its own first pose


def test_settle_periods():
    rot = [None, 0.1, 0.2, 0.1, 3.0, 4.0, 0.1, 0.1, 2.0, 0.1, 0.2, 0.3, 0.1]
    rows = [{"seq": i + 1, "rot_deg": r} for i, r in enumerate(rot)]
    assert se.settle_periods(rows) == [[2, 3, 4], [10, 11, 12, 13]]


# ======================================================================================= state handling
def _localized(clk, **cfg):
    nav = nav_with(clk, **cfg)
    nav.set_initial_pose(R, 0.6, 0.2, math.pi / 2, scale_m_per_unit=1.0, scale_status="estimated", scale_source="test")
    nav.feed_slam_frame(R, {**frame(1), "num_tracked_landmarks": 120}, stamp=clk.t)
    assert nav.get_robot_pose(R).status == LocStatus.LOCALIZED
    return nav


def test_relocalisation_needs_consistent_frames():
    clk = Clock()
    nav = _localized(clk)
    for k in (2, 3):
        clk.t += 0.12
        nav.feed_slam_frame(R, {**frame(k, state="Lost"), "num_tracked_landmarks": 0}, stamp=clk.t)
    e = nav.get_robot_pose(R)
    assert e.status == LocStatus.LOST and e.x is None
    clk.t += 0.12
    nav.feed_slam_frame(R, {**frame(4, 0.1, 0, 0), "num_tracked_landmarks": 120}, stamp=clk.t)
    e = nav.get_robot_pose(R)
    assert e.status == LocStatus.DEGRADED and "confirming (1/3" in e.reason and e.x is not None
    st = nav.get_localization_status(R)
    assert st["relocalizations"] == 1 and st["last_reloc_latency_s"] == pytest.approx(0.24)
    clk.t += 0.12
    nav.feed_slam_frame(R, {**frame(5, 0.6, 0, 0), "num_tracked_landmarks": 120}, stamp=clk.t)  # 0.5 m jump
    assert "confirming (1/3" in nav.get_robot_pose(R).reason  # inconsistent -> confirmation restarts
    for k in (6, 7):
        clk.t += 0.12
        nav.feed_slam_frame(R, {**frame(k, 0.62, 0, 0), "num_tracked_landmarks": 120}, stamp=clk.t)
    assert nav.get_robot_pose(R).status == LocStatus.LOCALIZED


def test_tracking_margin_warning():
    clk = Clock()
    nav = _localized(clk)
    clk.t += 0.12
    nav.feed_slam_frame(R, {**frame(2), "num_tracked_landmarks": 25}, stamp=clk.t)
    e = nav.get_robot_pose(R)
    assert e.status == LocStatus.DEGRADED and "margin low" in e.reason and e.x is not None
    clk.t += 0.12
    nav.feed_slam_frame(R, {**frame(3), "num_tracked_landmarks": 90}, stamp=clk.t)
    assert nav.get_robot_pose(R).status == LocStatus.LOCALIZED
    clk.t += 0.12
    nav.feed_slam_frame(R, frame(4), stamp=clk.t)  # count not reported -> no margin judgement
    assert nav.get_robot_pose(R).status == LocStatus.LOCALIZED


def test_dead_reckoning_hold_is_bounded():
    clk = Clock()
    nav = _localized(clk, dead_reckoning_max_s=3.0)
    clk.t += 0.12
    nav.loc.update_odometry(R, 0.0, 0.0, math.radians(30), clk.t)  # gyro: turned 30 deg in place
    nav.feed_slam_frame(R, frame(2, state="Lost"), stamp=clk.t)
    e = nav.get_robot_pose(R)
    assert e.status == LocStatus.DEGRADED and e.source == "dead_reckoning" and "dead reckoning" in e.reason
    assert e.yaw == pytest.approx(math.pi / 2 + math.radians(30)) and e.x == pytest.approx(0.6)
    clk.t += 3.5
    r = nav.loc.update_odometry(R, 0.0, 0.0, 0.1, clk.t)
    assert not r["accepted"] and "dead_reckoning_limit" in r["reason"]
    nav.feed_slam_frame(R, frame(3, state="Lost"), stamp=clk.t)
    e = nav.get_robot_pose(R)
    assert e.status == LocStatus.LOST and e.x is None and "limit exceeded" in e.reason


def test_dead_reckoning_hold_disabled_means_lost():
    clk = Clock()
    nav = _localized(clk, dead_reckoning_max_s=0.0)
    clk.t += 0.12
    nav.loc.update_odometry(R, 0.0, 0.0, 0.2, clk.t)
    nav.feed_slam_frame(R, frame(2, state="Lost"), stamp=clk.t)
    assert nav.get_robot_pose(R).status == LocStatus.LOST


def test_prior_map_alignment_survives_restart_but_not_other_maps():
    clk = Clock()
    nav = nav_with(clk)
    nav.set_initial_pose(R, 1.0, 1.0, 0.0, scale_m_per_unit=0.8, scale_status="estimated", scale_source="test")
    nav.feed_slam_frame(R, frame(1), stamp=clk.t, slam_map_id="site.msg#abc")
    saved = nav.loc.export_alignment(R)
    assert saved["slam_map_id"] == "site.msg#abc"

    # new process, operator pose DISABLED: the saved alignment alone localizes the robot on the same prior map
    clk2 = Clock(clk.t + 100)
    nav2 = nav_with(clk2, allow_op=False)
    nav2.loc.import_alignment(R, saved)
    nav2.feed_slam_frame(R, frame(1, 0.5, 0, 0), stamp=clk2.t, slam_map_id="site.msg#abc")
    e = nav2.get_robot_pose(R)
    assert e.status == LocStatus.LOCALIZED and (e.x, e.y) == pytest.approx((1.4, 1.0))
    # a different SLAM map (or a session map) must not use it
    clk2.t += 0.12
    nav2.feed_slam_frame(R, frame(2, 0.5, 0, 0), stamp=clk2.t, slam_map_id=None)
    e = nav2.get_robot_pose(R)
    assert e.status == LocStatus.LOST and e.x is None and "another SLAM map" in e.reason
    assert nav2.get_localization_status(R)["alignment_detail"] is None


def test_alignment_export_import_refusals():
    clk = Clock()
    nav = nav_with(clk)
    nav.set_initial_pose(R, 1.0, 1.0, 0.0, scale_m_per_unit=1.0, scale_status="estimated")
    nav.feed_slam_frame(R, frame(1), stamp=clk.t)  # session map
    with pytest.raises(ValueError, match="session map"):
        nav.loc.export_alignment(R)
    nav.feed_slam_frame(R, frame(1), stamp=clk.t + 0.1, slam_map_id="m#1")  # other frame key -> invalidated
    nav.set_initial_pose(R, 1.0, 1.0, 0.0, scale_m_per_unit=1.0, scale_status="estimated")
    nav.feed_slam_frame(R, frame(2), stamp=clk.t + 0.2, slam_map_id="m#1")
    d = nav.loc.export_alignment(R)
    bad = dict(d, frame_signature="other")
    with pytest.raises(ValueError, match="another map frame"):
        nav.loc.import_alignment(R, bad)
    with pytest.raises(ValueError, match="slam_map_id"):
        nav.loc.import_alignment(R, dict(d, slam_map_id=None))


def test_map_reset_on_prior_map_still_invalidates():
    clk = Clock()
    nav = nav_with(clk)
    nav.set_initial_pose(R, 1.0, 1.0, 0.0, scale_m_per_unit=1.0, scale_status="estimated")
    nav.feed_slam_frame(R, frame(1), stamp=clk.t, slam_map_id="m#1")
    clk.t += 0.12
    nav.feed_slam_frame(R, frame(2, resets=1), stamp=clk.t, slam_map_id="m#1")  # engine reset discards the loaded map
    e = nav.get_robot_pose(R)
    assert e.status == LocStatus.LOST and "map reset" in e.reason

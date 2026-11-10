"""Failure-stage classification, map-path validation and feature profiles (synthetic engine reports)."""

import pytest

from localization.slam import configs, stages
from localization.slam.session import _engine_map_path


def _f(seq, state, kf=5, lm=100, tracked=80, resets=0):
    return {"seq": seq, "ts": seq / 8, "state": state, "pose_wc": None, "num_keyframes": kf, "num_landmarks": lm,
            "num_tracked_landmarks": tracked, "counters": {"map_resets": resets}}


def _run(frames, events):
    return {"run_id": "t", "run": {"label": "x"}, "frames": frames, "events": events, "map": None}


def test_stages_early_maintenance_and_relocalisation():
    fr = [_f(i, "Initializing") for i in range(1, 11)]
    fr += [_f(i, "Tracking", lm=60) for i in range(11, 16)]  # 5 frames -> early failure
    fr += [_f(i, "Initializing", resets=1) for i in range(16, 21)]
    fr += [_f(i, "Tracking", lm=200, resets=1) for i in range(21, 61)]  # 40 frames -> maintenance failure
    fr += [_f(i, "Lost", resets=1) for i in range(61, 66)]
    fr += [_f(i, "Tracking", resets=1) for i in range(66, 80)]  # relocalised, runs to the end
    ev = [{"kind": "initialized", "seq": 11, "num_keyframes": 2, "num_landmarks": 60},
          {"kind": "map_reset", "seq": 16}, {"kind": "initialized", "seq": 21, "num_keyframes": 2, "num_landmarks": 200},
          {"kind": "tracking_lost", "seq": 61}, {"kind": "relocalized", "seq": 66}]
    img = [{"seq": i, "flow_px": 5.0 if i > 5 else 0.0} for i in range(1, 80)]
    c = stages.classify_run(_run(fr, ev), img)
    st = c["stages"]
    assert st["A_first_init_seq"] == 11 and st["A_frames_initializing"] == 15
    assert st["A_frames_initializing_while_moving"] == 10  # frames 6-10 and 16-20 move
    assert st["B_early_failures"] == 1 and st["C_maintenance_failures"] == 1
    assert st["D_losses"] == 1 and st["D_relocalised"] == 1 and st["direct_resets"] == 1
    eps = c["episodes"]
    assert [e["start_kind"] for e in eps] == ["initialized", "initialized", "relocalized"]
    assert eps[-1]["end_state"] == "end_of_input"


def test_engine_map_path_is_confined():
    assert _engine_map_path("B_full.msg") == "/maps/B_full.msg"
    assert _engine_map_path(None) is None
    for bad in ("../x.msg", "a/b.msg", "..\\x"):
        with pytest.raises(ValueError):
            _engine_map_path(bad)


def test_feature_profiles():
    assert configs.feature_profile({"Preprocessing": {"min_size": 120}, "Feature": {"ini_fast_threshold": 7, "min_fast_threshold": 3}}) == "qvga_v2"
    assert configs.feature_profile({"Preprocessing": {"min_size": 200}, "Feature": {"ini_fast_threshold": 12, "min_fast_threshold": 5}}) == "qvga_v1"
    assert configs.feature_profile({"Preprocessing": {"min_size": 800}, "Feature": {"ini_fast_threshold": 20, "min_fast_threshold": 7}}) is None

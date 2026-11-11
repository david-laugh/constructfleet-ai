"""Own Map Validity (separate from the engine state) and the walking-evaluation verdict logic."""

from localization.slam import validity as va
from localization.slam import walk_eval as we


def _f(seq, state, resets=0):
    return {"seq": seq, "state": state, "counters": {"map_resets": resets}}


def test_still_initialisation_is_not_valid_until_baseline_exists():
    frames = [_f(i, "Initializing") for i in range(1, 4)] + [_f(i, "Tracking") for i in range(4, 41)]
    hist = [{"seq": 10, "epoch": 0, "n_kf": 3, "n_lm": 120, "geometry": {"baseline_ratio": 0.004}},  # stacked keyframes
            {"seq": 25, "epoch": 0, "n_kf": 6, "n_lm": 300, "geometry": {"baseline_ratio": 0.20}}]
    v = va.per_frame(frames, hist)
    assert v[:3] == ["not_tracking"] * 3
    assert set(v[3:24]) == {"unvalidated"}  # engine tracks, map has no parallax yet (causal: before seq 25)
    assert set(v[24:]) == {"valid"}
    m = va.metrics(frames, v)
    assert m["valid_init"] and m["first_valid_seq"] == 25 and m["unvalidated_tracking_frames"] == 21
    assert m["engine_tracked_fraction"] > m["valid_fraction"]
    assert m["retention_after_valid_init"] == 1.0


def test_validity_is_per_map_epoch_and_loaded_maps_inherit():
    frames = [_f(1, "Tracking"), _f(2, "Initializing", 1), _f(3, "Tracking", 1)]
    hist = [{"seq": 1, "epoch": 0, "n_kf": 5, "n_lm": 200, "geometry": {"baseline_ratio": 0.3}}]
    assert va.per_frame(frames, hist) == ["valid", "not_tracking", "unvalidated"]  # the new epoch has no snapshot yet
    assert va.per_frame([_f(1, "Tracking")], [], loaded_valid=True) == ["valid"]
    assert va.per_frame([_f(1, "Tracking")], None) is None  # old runs without history: not evaluable


def test_map_sidecar_roundtrip(tmp_path):
    p = tmp_path / "m.msg"
    va.write_map_sidecar(p, {"run_id": "r", "final_map": {"keyframes": 10, "landmarks": 500},
                             "map_geometry": {"baseline_ratio": 0.3}, "outcome": {"label": "OK"}})
    s = va.read_map_sidecar(p)
    assert s["valid"] and s["built_by_run"] == "r"
    va.write_map_sidecar(p, {"run_id": "r", "final_map": {"keyframes": 10, "landmarks": 500},
                             "map_geometry": {"baseline_ratio": 0.01}, "outcome": {"label": "SUSPECT"}})
    assert not va.read_map_sidecar(p)["valid"]


def test_applicability_not_evaluable_without_scene_overlap():
    v = we.applicability({}, [], {"path": {"fraction_seeing_map": 0.0}})
    assert v["label"].startswith("not evaluable")
    summ = {"map_loc_only": {"runs": 3, "valid_fraction_median": 0.9,
                             "reuse": {"relocalised_runs": 3, "relocalisation_latency_frames": 2, "coverage_in_overlap": 0.95,
                                       "visual_failure_share_in_overlap": 0.05}},
            "map_loc_and_map": {"runs": 3, "valid_fraction_median": 0.9, "consistency_residual_median": 0.05},
            "v2_morefeat": {"valid_fraction_median": 0.5}}
    runs = [{"variant": "map_loc_only", "frames_slower_than_input": 0}]
    assert we.applicability(summ, runs, {"path": {"fraction_seeing_map": 0.8}})["label"] == "applicable"

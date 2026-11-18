"""Navigation mode CLI + evaluation harness (2026-11-18). Simulation only."""

from __future__ import annotations

import json

import pytest

from localization.nav.__main__ import main
from localization.nav.evaluate import SCENARIOS, evaluate, missions_for, table
from localization.nav.mission import EVAL_SEEDS


def test_evaluation_missions_are_unseen_and_identical_across_modes():
    a = missions_for("C_partial", 3)
    b = missions_for("C_partial", 3)
    assert [m.to_dict() for m in a] == [m.to_dict() for m in b]
    assert all(m.seed >= EVAL_SEEDS.start for m in a)
    assert missions_for("demo", 5)[0].mission_id == "site-demo"
    assert {m.mission_id for m in missions_for("B_crossing", 3)}.isdisjoint({m.mission_id for m in a})


def test_evaluate_astar_reports_aggregates_and_table(tmp_path):
    res = evaluate(["astar"], [], ["A_single"], 2, tmp_path, log=lambda m: None)
    agg = res["results"]["A_single"]["astar"]["aggregate"]
    assert agg["runs"] == 1 and 0 <= agg["success_rate"]["mean"] <= 1
    assert (tmp_path / "evaluation.json").is_file() and "| A_single | astar |" in table(res)
    assert res["conditions"]["A_single"]["env"] == SCENARIOS["A_single"][0]


def test_cli_simulate_astar_records_mode_and_rejects_bad_requests(tmp_path, capsys):
    out = tmp_path / "sim"
    assert main(["simulate", "--navigation-mode", "astar", "--mission", "demo", "--frame-every", "200",
                 "--out", str(out)]) == 0
    s = json.loads((out / "summary.json").read_text(encoding="utf-8"))
    assert list(s["modes"]) == ["astar"] and s["modes"]["astar"]["metrics"]["mode"] == "astar"
    assert "SIMULATION" in s["label"] and (out / "index.html").is_file()
    assert "navigation mode: astar" in capsys.readouterr().out
    assert main(["simulate", "--navigation-mode", "marl", "--out", str(tmp_path / "x")]) == 2
    assert "needs a checkpoint" in capsys.readouterr().err
    assert main(["simulate", "--navigation-mode", "rrt", "--out", str(tmp_path / "y")]) == 2
    with pytest.raises(SystemExit):
        main(["evaluate-nav", "--modes", "marl", "--episodes", "1"])


def test_cli_explicit_fallback_is_recorded(tmp_path):
    out = tmp_path / "fb"
    assert main(["simulate", "--navigation-mode", "marl", "--checkpoint", str(tmp_path / "none.pt"), "--fallback",
                 "astar", "--frame-every", "400", "--out", str(out)]) == 0
    s = json.loads((out / "summary.json").read_text(encoding="utf-8"))
    (key,) = s["modes"]
    assert key.startswith("marl:")  # requested mode stays visible in the record
    ctl = s["modes"][key]["controller"]
    assert ctl["mode"] == "astar" and ctl["fallback_from"].startswith("marl:")
    assert s["modes"][key]["metrics"]["fallback_from"].startswith("marl:")

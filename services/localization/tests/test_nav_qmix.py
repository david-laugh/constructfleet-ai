"""QMIX / CTDE (2026-11-19): learning loop, checkpoints, decentralised inference, mode integration.

These tests check the machinery runs and is reproducible; they say nothing about how good a trained policy is.
"""

from __future__ import annotations

import numpy as np
import pytest

torch = pytest.importorskip("torch")

from localization.nav.controllers import MARLNavigationController, make_controller  # noqa: E402
from localization.nav.episode import run_episode  # noqa: E402
from localization.nav.marl.env import EnvConfig, MultiRobotNavEnv  # noqa: E402
from localization.nav.marl.qmix import (CheckpointError, DecentralizedPolicy, QMixConfig, QMixer,  # noqa: E402
                                        QMIXLearner)
from localization.nav.marl.train import StageConfig, collect_episode, train  # noqa: E402
from localization.nav.mission import MissionConfig, demo_mission, generate_mission  # noqa: E402

SMALL = QMixConfig(hidden=(32, 16), mixer_embed=8, hyper_hidden=16, batch_size=16, min_buffer=16, buffer_size=2000,
                   update_every=2, target_update=20, eps_decay_steps=500, seed=0, threads=1)


def tiny_curriculum():
    return [StageConfig("s1", {"knowledge": "blueprint_full", "max_ticks": 40},
                        {"n_robots": 1, "sizes_m": (1.5,), "n_obstacles": (0, 1), "n_hidden": (0, 0)}, 3, 1.1,
                        eval_every=3, eval_episodes=1),
            StageConfig("s2", {"knowledge": "shared", "max_ticks": 40}, {"n_robots": 4, "n_hidden": (0, 1)}, 2, 1.1,
                        eval_every=2, eval_episodes=1, eps_restart=0.5)]


@pytest.fixture(scope="module")
def trained(tmp_path_factory):
    out = tmp_path_factory.mktemp("qmix")
    res = train(out, tiny_curriculum(), SMALL, seed=0, log=lambda m: None)
    return out, res


def test_mixer_is_monotonic_in_every_agent_q():
    mx = QMixer(10, 4, 8, 16)
    q = torch.randn(5, 4, requires_grad=True)
    mx(q, torch.randn(5, 10)).sum().backward()
    assert (q.grad >= 0).all()


def test_training_loop_runs_and_fills_semi_mdp_buffer():
    env = MultiRobotNavEnv(EnvConfig(knowledge="shared", max_ticks=60))
    lr = QMIXLearner(env.spec(), SMALL)
    m = collect_episode(env, lr, generate_mission(3), 3)
    n = len(lr.buffer)
    assert n > 0 and lr.steps >= n and m["ticks"] == 60
    gk = lr.buffer.gk[:n]
    assert np.all(gk <= SMALL.gamma + 1e-6) and np.all(gk > 0)  # gamma**k, k >= 1 ticks between decisions
    busy = ~lr.buffer.avail[:n].all(-1)  # rows where an agent was busy: exactly one action available
    assert np.all(lr.buffer.avail[:n][busy].sum(-1) == 1)
    assert lr.updates > 0


def test_checkpoint_roundtrip_resume_and_files(trained):
    out, res = trained
    assert [s["stage"] for s in res["stage_results"]] == ["s1", "s2"]
    assert not res["stage_results"][0]["passed"]  # threshold 1.1 cannot be met: reported, not hidden
    ck = out / "final.pt"
    assert ck.is_file() and (out / "final.json").is_file() and (out / "metrics.json").is_file()
    lr, meta = QMIXLearner.load(ck)
    obs = np.random.default_rng(0).normal(size=(4, lr.spec["obs_dim"])).astype(np.float32)
    pol = DecentralizedPolicy(ck)
    for i in range(4):
        a, q = pol.act(obs[i], i)
        assert a == int(lr.agent(torch.as_tensor(obs[i])[None], torch.tensor([i]))[0].argmax())
    part = train(out / "part", tiny_curriculum(), SMALL, seed=0, log=lambda m: None, stop_after_stage=0)
    assert [s["stage"] for s in part["stage_results"]] == ["s1"]  # stopped after stage 1
    res2 = train(out / "resumed", tiny_curriculum(), SMALL, seed=0, resume=out / "part" / "final.pt",
                 log=lambda m: None)
    assert [s["stage"] for s in res2["stage_results"]] == ["s1", "s2"] and res2["steps"] > part["steps"]


def test_decentralised_policy_needs_only_agent_net_and_own_observation(trained):
    out, _ = trained
    pol = DecentralizedPolicy(out / "final.pt")
    assert not any(isinstance(m, QMixer) for m in pol.net.modules())  # no mixer at execution
    env = MultiRobotNavEnv()
    obs, _ = env.reset(seed=0, options={"mission": demo_mission()})
    a1, _ = pol.act(obs["mechdog-01"], 0)
    other = dict(obs)
    other["mechdog-02"] = np.zeros_like(obs["mechdog-02"])
    a1b, _ = pol.act(other["mechdog-01"], 0)
    assert a1 == a1b  # agent 1's choice depends on its own observation only


def test_marl_mode_runs_four_robot_episode_and_is_reproducible(trained):
    out, _ = trained
    env = MultiRobotNavEnv(EnvConfig(max_ticks=80))
    c = make_controller("marl", checkpoint=str(out / "final.pt"), env_spec=env.spec())
    assert isinstance(c, MARLNavigationController)
    m = generate_mission(10_000_001)
    r1 = run_episode(env, c, m, seed=1)["metrics"]
    r2 = run_episode(env, make_controller("marl", checkpoint=str(out / "final.pt")), m, seed=1)["metrics"]
    assert r1["mode"] == "marl" and r1["robots"] == 4 and r1["decisions"] > 0
    drop = ("wall_s",)
    assert {k: v for k, v in r1.items() if k not in drop} == {k: v for k, v in r2.items() if k not in drop}


def test_checkpoint_spec_mismatch_is_an_error(trained):
    out, _ = trained
    other = MultiRobotNavEnv(EnvConfig(crop_cells=9))
    with pytest.raises(CheckpointError, match="does not match"):
        make_controller("marl", checkpoint=str(out / "final.pt"), env_spec=other.spec())
    ctl = make_controller("marl", checkpoint=str(out / "final.pt"))
    with pytest.raises(CheckpointError):
        ctl.reset(other)  # encoder of a different layout


def test_mission_config_used_by_curriculum_is_valid():
    m = generate_mission(7, MissionConfig(n_robots=1, sizes_m=(1.5,), n_obstacles=(0, 1), n_hidden=(0, 0)))
    assert len(m.starts) == 1 and m.blueprint["width_m"] == 1.5


# ============================================================================================ training config files
def test_training_config_template_roundtrip_and_strict_keys(tmp_path):
    import json

    from localization.nav.marl.train import load_training_config, training_config_template

    t = training_config_template()
    p = tmp_path / "train.json"
    p.write_text(json.dumps(t), encoding="utf-8")
    c = load_training_config(p)
    assert [s.max_episodes for s in c["curriculum"]] == [2000, 4000, 3000, 2000]
    assert [s.env["max_ticks"] for s in c["curriculum"]] == [400, 600, 600, 600]
    for bad, msg in ((lambda d: d["stages"][0]["env"].update(max_tick=5), "max_tick"),
                     (lambda d: d["qmix"].update(learning_rate=1), "learning_rate"),
                     (lambda d: d["stages"][1].update(pass_success=1.5), "pass_success"),
                     (lambda d: d.update(format="x"), "format")):
        d = json.loads(json.dumps(t))
        bad(d)
        p.write_text(json.dumps(d), encoding="utf-8")
        with pytest.raises(ValueError, match=msg):
            load_training_config(p)


def test_cli_train_from_config_file(tmp_path):
    import json

    from localization.nav.__main__ import main

    cfg = tmp_path / "my.json"
    assert main(["train-marl", "--write-config", str(cfg)]) == 0
    assert main(["train-marl", "--write-config", str(cfg)]) == 2  # no silent overwrite
    d = json.loads(cfg.read_text(encoding="utf-8"))
    d["qmix"].update(hidden=[16, 8], batch_size=8, min_buffer=8, buffer_size=500, threads=1)
    d["stages"] = d["stages"][:1]
    d["stages"][0].update(max_episodes=2, eval_every=2, eval_episodes=1, stop_on_pass=False)
    d["stages"][0]["env"]["max_ticks"] = 30
    cfg.write_text(json.dumps(d), encoding="utf-8")
    out = tmp_path / "run"
    assert main(["train-marl", "--config", str(cfg), "--seed", "3", "--out", str(out)]) == 0
    meta = json.loads((out / "final.json").read_text(encoding="utf-8"))
    assert meta["algorithm"] == "qmix" and meta["config"]["seed"] == 3 and meta["config"]["hidden"] == [16, 8]
    assert meta["train_state"]["total_episodes"] == 2 and meta["env_config"]["max_ticks"] == 30


def test_training_config_motion_block_reaches_every_stage(tmp_path):
    import json

    from localization.nav.marl.train import load_training_config, make_env, training_config_template

    t = training_config_template()
    assert t["motion"]["backward_speed_mps"] == pytest.approx(0.068) and "p0-2" in t["motion"]["_sources"][
        "backward_speed_mps"]
    t["motion"]["backward_speed_mps"] = 0.05  # a user experiment
    t["motion"]["noise"]["lateral_drift_per_m"] = 0.12
    p = tmp_path / "c.json"
    p.write_text(json.dumps(t), encoding="utf-8")
    c = load_training_config(p)
    for st in c["curriculum"]:
        m = make_env(st).cfg.motion
        assert m.backward_speed_mps == 0.05 and m.noise.lateral_drift_per_m == 0.12
    t["motion"]["backwards_speed"] = 1.0
    p.write_text(json.dumps(t), encoding="utf-8")
    with pytest.raises(ValueError, match="backwards_speed"):
        load_training_config(p)

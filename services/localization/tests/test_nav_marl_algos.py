"""QMIX / COMA / MAPPO on the common Dec-POMDP (2026-11-19 extension). Correctness of the algorithm pieces and the
shared interfaces; these tests say nothing about how well a policy performs."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

torch = pytest.importorskip("torch")

from localization.nav.controllers import make_controller  # noqa: E402
from localization.nav.marl.base import (ALGORITHMS, CheckpointError, DecentralizedPolicy, make_learner,  # noqa: E402
                                        semi_mdp_gae)
from localization.nav.marl.env import EnvConfig, MultiRobotNavEnv  # noqa: E402
from localization.nav.marl.train import StageConfig, collect_episode, train  # noqa: E402
from localization.nav.mission import generate_mission  # noqa: E402

SMALL = {"qmix": {"hidden": (32, 16), "mixer_embed": 8, "hyper_hidden": 16, "batch_size": 16, "min_buffer": 16,
                  "buffer_size": 2000},
         "coma": {"hidden": (32, 16), "critic_hidden": (32, 32), "episodes_per_update": 2, "critic_minibatch": 64},
         "mappo": {"hidden": (32, 16), "critic_hidden": (32, 32), "episodes_per_update": 2, "minibatch": 64}}


def spec():
    return MultiRobotNavEnv().spec()


def tiny():
    return [StageConfig("s1", {"knowledge": "shared", "max_ticks": 40}, {"n_robots": 4, "n_hidden": (0, 1)}, 4, 1.0,
                        eval_every=4, eval_episodes=1, max_env_steps=150)]


@pytest.fixture(scope="module")
def trained(tmp_path_factory):
    out = tmp_path_factory.mktemp("marl")
    res = {a: train(out / a, tiny(), SMALL[a], seed=0, algorithm=a, threads=1, log=lambda m: None) for a in ALGORITHMS}
    return out, res


def test_registry_and_unknown_algorithm():
    for a in ALGORITHMS:
        lr = make_learner(a, spec(), SMALL[a], seed=0, threads=1)
        assert lr.algorithm == a and lr.model_size()["decentralised_params"] > 0
    with pytest.raises(ValueError, match="unknown MARL algorithm"):
        make_learner("vdn", spec())


def test_all_algorithms_train_on_the_same_env_with_an_env_step_budget(trained):
    _, res = trained
    steps = {a: r["env_steps"] for a, r in res.items()}
    assert all(150 <= s < 150 + 40 for s in steps.values())  # stopped by max_env_steps (+ at most one episode)
    assert len(set(steps.values())) == 1  # same missions and the same episode length cap -> same env steps here
    assert all(r["updates"] > 0 for r in res.values())


def test_policy_actions_respect_masks():
    rng = np.random.default_rng(0)
    for a in ("coma", "mappo", "qmix"):
        lr = make_learner(a, spec(), SMALL[a], seed=1, threads=1)
        obs = rng.normal(size=(4, spec()["obs_dim"])).astype(np.float32)
        avail = np.zeros((4, 8), bool)
        avail[0, [0, 3]] = True
        avail[1, 5] = True  # busy agent: only its running action
        avail[2, :] = True
        avail[3, 0] = True
        for _ in range(50):
            act = lr.act(obs, avail, np.array([1, 0, 1, 0], bool), explore=True)
            assert all(avail[i, act[i]] for i in range(4))


def test_coma_critic_row_excludes_own_action_and_advantage_is_counterfactual():
    lr = make_learner("coma", spec(), SMALL["coma"], seed=0, threads=1)
    s = spec()
    B = 3
    state = torch.randn(B, s["state_dim"])
    obs = torch.randn(B, 4, s["obs_dim"])
    act = torch.tensor([[1, 2, 3, 4], [0, 0, 0, 0], [7, 6, 5, 4]])
    x = lr._critic_in(state, obs, act)
    act2 = act.clone()
    act2[:, 1] = (act2[:, 1] + 1) % 8  # change agent 1's action only
    x2 = lr._critic_in(state, obs, act2)
    assert torch.equal(x[:, 1], x2[:, 1])  # agent 1's critic row does not contain its own action
    assert not torch.equal(x[:, 0], x2[:, 0])  # ... but agent 0's row sees it (u_{-0})
    # counterfactual baseline: sum over agent i's AVAILABLE actions of pi * Q, others' actions fixed
    q_all = lr.critic(x).detach()
    avail = torch.zeros(B, 4, 8, dtype=torch.bool)
    avail[..., :4] = True
    logits = lr.actor(obs, torch.arange(4).expand(B, -1)).masked_fill(~avail, -1e9)
    pi = torch.softmax(logits, -1).detach() * avail
    base = (pi * q_all).sum(-1)
    manual = torch.stack([sum(pi[b, i, a] * q_all[b, i, a] for a in range(4)) for b in range(B)
                          for i in range(4)]).view(B, 4)
    assert torch.allclose(base, manual, atol=1e-5)
    assert torch.allclose(pi[..., 4:].sum(-1), torch.zeros(B, 4))  # unavailable actions never enter the baseline


def test_semi_mdp_gae_matches_hand_computation():
    rew = torch.tensor([1.0, 0.0, 2.0, 0.5])
    gk = torch.tensor([0.9, 0.81, 0.9, 0.9])
    done = torch.tensor([0.0, 0.0, 1.0, 0.0])
    ep_end = torch.tensor([False, False, True, True])  # episode 1: t0..t2 (terminal), episode 2: t3 (truncated)
    v = torch.tensor([0.5, 0.4, 0.3, 0.2])
    vn = torch.tensor([0.4, 0.3, 9.9, 0.7])  # vn[2] must be ignored (terminal), vn[3] bootstraps (truncated)
    lam = 0.95
    adv, ret = semi_mdp_gae(rew, gk, done, ep_end, v, vn, lam)
    d3 = 0.5 + 0.9 * 0.7 - 0.2
    d2 = 2.0 - 0.3
    d1 = 0.0 + 0.81 * 0.3 - 0.4
    d0 = 1.0 + 0.9 * 0.4 - 0.5
    a2 = d2
    a1 = d1 + 0.81 * lam * a2
    a0 = d0 + 0.9 * lam * a1
    assert torch.allclose(adv, torch.tensor([a0, a1, a2, d3]), atol=1e-6)
    assert torch.allclose(ret, adv + v)


def test_transitions_record_proposed_and_executed_actions():
    env = MultiRobotNavEnv(EnvConfig(max_ticks=60))
    lr = make_learner("mappo", env.spec(), {**SMALL["mappo"], "episodes_per_update": 99}, seed=0, threads=1)
    collect_episode(env, lr, generate_mission(5), 5)
    trs = lr.buffer.episodes[0]
    assert all({"act", "executed", "intervened", "decide"} <= set(t) for t in trs[:-1])
    for t in trs[:-1]:  # an intervened proposal was executed as STOP (index 0); others as proposed
        for i in range(4):
            if t["intervened"][i]:
                assert t["executed"][i] == 0
            elif t["decide"][i]:
                assert t["executed"][i] == t["act"][i]


def test_checkpoints_load_for_execution_and_algorithm_is_checked(trained):
    out, _ = trained
    for a in ALGORITHMS:
        ck = out / a / "final.pt"
        pol = DecentralizedPolicy(ck, spec(), a)
        assert pol.algorithm == a and json.loads((out / a / "final.json").read_text())["algorithm"] == a
        c = make_controller("marl", checkpoint=str(ck), env_spec=spec(), algorithm=a)
        assert c.algorithm == a
        other = [b for b in ALGORITHMS if b != a][0]
        with pytest.raises(CheckpointError, match="trained with"):
            make_controller("marl", checkpoint=str(ck), algorithm=other)
    with pytest.raises(ValueError, match="only applies"):
        make_controller("astar", algorithm="qmix")


def test_resume_each_algorithm(trained, tmp_path):
    out, res = trained
    from localization.nav.marl.base import load_learner

    for a in ALGORITHMS:
        lr, ck = load_learner(out / a / "final.pt", spec())
        assert lr.algorithm == a and lr.updates == res[a]["updates"]
        cur = tiny()
        cur[0].max_env_steps = 400
        cur[0].max_episodes = 20
        part = train(tmp_path / a, cur, SMALL[a], seed=0, algorithm=a, threads=1, log=lambda m: None,
                     stop_after_stage=0)
        assert part["env_steps"] >= 400


def test_evaluation_groups_by_algorithm_and_nosafety_uses_same_missions(trained):
    from localization.nav.evaluate import evaluate, missions_for

    out, _ = trained
    a = [m.to_dict() for m in missions_for("C_partial", 2)]
    b = [m.to_dict() for m in missions_for("C_partial_nosafety", 2)]
    assert a == b
    res = evaluate(["astar", "marl"], [str(out / x / "final.pt") for x in ALGORITHMS], ["A_single"], 1, None,
                   log=lambda m: None)
    assert set(res["results"]["A_single"]) == {"astar", "marl:qmix", "marl:coma", "marl:mappo"}


def test_cli_marl_algorithm_selection(trained, tmp_path, capsys):
    from localization.nav.__main__ import main

    out, _ = trained
    ck = str(out / "mappo" / "final.pt")
    assert main(["simulate", "--navigation-mode", "marl", "--marl-algorithm", "mappo", "--checkpoint", ck,
                 "--frame-every", "400", "--out", str(tmp_path / "s")]) == 0
    assert "algorithm mappo" in capsys.readouterr().out
    assert main(["simulate", "--navigation-mode", "marl", "--marl-algorithm", "coma", "--checkpoint", ck,
                 "--out", str(tmp_path / "t")]) == 2
    assert "trained with mappo" in capsys.readouterr().err
    assert main(["simulate", "--navigation-mode", "marl", "--marl-algorithm", "ppo", "--checkpoint", ck,
                 "--out", str(tmp_path / "u")]) == 2
    s = json.loads((tmp_path / "s" / "summary.json").read_text(encoding="utf-8"))
    (key,) = s["modes"]
    assert key.startswith("marl:mappo") and s["modes"][key]["controller"]["algorithm"] == "mappo"


def test_legacy_pilot_qmix_checkpoint_still_loads():
    p = Path(__file__).resolve().parents[1] / "data/outputs/nav/qmix/run_seed0/final.pt"
    if not p.is_file():
        pytest.skip("pilot checkpoint not present on this machine")
    pol = DecentralizedPolicy(p, spec(), "qmix")
    assert pol.algorithm == "qmix"

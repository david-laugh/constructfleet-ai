"""MAPPO (Yu et al., NeurIPS 2022 Datasets & Benchmarks: "The Surprising Effectiveness of PPO in Cooperative
Multi-Agent Games"), discrete macro-actions.

Decentralised actor   AgentNet(own observation, agent id) -> logits; Categorical over the AVAILABLE actions (shared
                      parameters across agents, as in the paper's default).
Centralised critic    V(s) on the GLOBAL state (training only). Team reward -> one value per decision step.
Advantages            GAE with the semi-MDP discount gk = gamma**k per transition (lambda configurable), normalised.
Loss                  PPO clipped surrogate (clip eps) on agents that actually decided + entropy bonus;
                      value loss (optionally clipped like the reference implementation) x vf_coef.
Updates               on-policy: `episodes_per_update` episodes per rollout, `ppo_epochs` passes over shuffled
                      mini-batches of transitions, then the rollout is discarded.
The actor head is a Categorical over the 8 macro-actions for this comparison. A continuous (Gaussian) head for real
turn angles / distances would replace only the actor's output layer and log-prob (see report, not done here).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import torch
import torch.nn.functional as F

from .base import AgentNet, InMemoryPolicy, RolloutBuffer, masked_logits, mlp, n_params, read_checkpoint, semi_mdp_gae
from .qmix import save_checkpoint


@dataclass
class MAPPOConfig:
    hidden: tuple = (256, 128)  # actor
    critic_hidden: tuple = (256, 256)
    lr: float = 3e-4
    critic_lr: float = 5e-4
    gamma: float = 0.99
    gae_lambda: float = 0.95
    clip_eps: float = 0.2
    value_clip: float | None = 0.2
    ppo_epochs: int = 5
    minibatch: int = 256
    episodes_per_update: int = 8
    entropy_coef: float = 0.01
    vf_coef: float = 1.0
    grad_clip: float = 10.0
    seed: int = 0
    threads: int = 4


class MAPPOLearner:
    algorithm = "mappo"

    def __init__(self, spec: dict, cfg: MAPPOConfig | None = None):
        self.cfg = cfg or MAPPOConfig()
        self.spec = dict(spec)
        torch.manual_seed(self.cfg.seed)
        torch.set_num_threads(self.cfg.threads)
        self.rng = np.random.default_rng(self.cfg.seed)
        n, D, S, A = spec["n_slots"], spec["obs_dim"], spec["state_dim"], spec["n_actions"]
        self.n, self.A = n, A
        self.actor = AgentNet(D, n, A, self.cfg.hidden)
        self.critic = mlp(S, self.cfg.critic_hidden, 1)
        self.a_opt = torch.optim.Adam(self.actor.parameters(), lr=self.cfg.lr)
        self.c_opt = torch.optim.Adam(self.critic.parameters(), lr=self.cfg.critic_lr)
        self.buffer = RolloutBuffer()
        self.slots = torch.arange(n)
        self.steps = 0
        self.updates = 0

    def model_size(self) -> dict:
        return {"decentralised_params": n_params(self.actor), "centralised_params": n_params(self.critic)}

    def set_exploration(self, eps: float) -> None:
        pass

    @torch.no_grad()
    def act(self, obs, avail, decide=None, explore: bool = True) -> np.ndarray:
        logits = masked_logits(self.actor(torch.as_tensor(obs, dtype=torch.float32), self.slots),
                               torch.as_tensor(avail))
        if explore:
            return torch.distributions.Categorical(logits=logits).sample().numpy()
        return logits.argmax(-1).numpy()

    def record(self, tr: dict) -> None:
        self.buffer.add(tr)

    def after_decision(self) -> None:
        self.steps += 1

    def end_episode(self) -> dict:
        self.buffer.end_episode()
        out = {"loss": None}
        if len(self.buffer.episodes) >= self.cfg.episodes_per_update:
            out = self.update()
            self.buffer.clear()
        return out

    def policy(self) -> InMemoryPolicy:
        return InMemoryPolicy(self.actor, self.spec, self.algorithm)

    def update(self) -> dict:
        c = self.cfg
        b = self.buffer.stacked()
        T = b["rew"].shape[0]
        slots = self.slots.expand(T, -1)
        with torch.no_grad():
            v = self.critic(b["state"]).squeeze(-1)
            vn = self.critic(b["nstate"]).squeeze(-1)
            adv, ret = semi_mdp_gae(b["rew"], b["gk"], b["done"], b["ep_end"], v, vn, c.gae_lambda)
            old_logp = F.log_softmax(masked_logits(self.actor(b["obs"], slots), b["avail"]), -1).gather(
                -1, b["act"].unsqueeze(-1)).squeeze(-1)
            adv_n = (adv - adv.mean()) / (adv.std() + 1e-8)
        dm = b["decide"].float()
        stats = {"pol": [], "val": [], "ent": [], "clipfrac": []}
        for _ in range(c.ppo_epochs):
            perm = torch.as_tensor(self.rng.permutation(T))
            for s0 in range(0, T, c.minibatch):
                idx = perm[s0:s0 + c.minibatch]
                m = dm[idx]
                if m.sum() == 0:
                    continue
                logits = masked_logits(self.actor(b["obs"][idx], slots[idx]), b["avail"][idx])
                logp_all = F.log_softmax(logits, -1)
                logp = logp_all.gather(-1, b["act"][idx].unsqueeze(-1)).squeeze(-1)
                ratio = torch.exp(logp - old_logp[idx])
                a = adv_n[idx].unsqueeze(-1)  # team advantage for every agent that decided
                surr = torch.min(ratio * a, torch.clamp(ratio, 1 - c.clip_eps, 1 + c.clip_eps) * a)
                p = logp_all.exp()
                ent = -(p * logp_all.masked_fill(~b["avail"][idx], 0.0)).sum(-1)
                pol_loss = -((surr + c.entropy_coef * ent) * m).sum() / m.sum()
                self.a_opt.zero_grad()
                pol_loss.backward()
                torch.nn.utils.clip_grad_norm_(self.actor.parameters(), c.grad_clip)
                self.a_opt.step()
                vpred = self.critic(b["state"][idx]).squeeze(-1)
                if c.value_clip is not None:
                    vclip = v[idx] + torch.clamp(vpred - v[idx], -c.value_clip, c.value_clip)
                    vloss = torch.max((vpred - ret[idx]) ** 2, (vclip - ret[idx]) ** 2).mean()
                else:
                    vloss = ((vpred - ret[idx]) ** 2).mean()
                self.c_opt.zero_grad()
                (c.vf_coef * vloss).backward()
                torch.nn.utils.clip_grad_norm_(self.critic.parameters(), c.grad_clip)
                self.c_opt.step()
                self.updates += 1
                stats["pol"].append(float(pol_loss.item()))
                stats["val"].append(float(vloss.item()))
                stats["ent"].append(float(((ent * m).sum() / m.sum()).item()))
                stats["clipfrac"].append(float((((ratio - 1).abs() > c.clip_eps).float() * m).sum() / m.sum()))
        mean = lambda k: None if not stats[k] else round(float(np.mean(stats[k])), 5)  # noqa: E731
        return {"loss": mean("val"), "actor_loss": mean("pol"), "entropy": mean("ent"), "clipfrac": mean("clipfrac"),
                "transitions": T}

    # ------------------------------------------------------------------ checkpoints
    def save(self, path, env_config: dict, train_state: dict, metrics: list | None = None):
        return save_checkpoint(self, path, env_config, train_state, metrics,
                               {"actor": self.actor.state_dict(), "critic": self.critic.state_dict(),
                                "actor_optim": self.a_opt.state_dict(), "critic_optim": self.c_opt.state_dict()})

    @classmethod
    def load(cls, path, expected_spec: dict | None = None):
        ck = read_checkpoint(path, expected_spec, "mappo")
        cfg = dict(ck["config"])
        cfg["hidden"], cfg["critic_hidden"] = tuple(cfg["hidden"]), tuple(cfg["critic_hidden"])
        lr = cls(ck["spec"], MAPPOConfig(**cfg))
        lr.actor.load_state_dict(ck["actor"])
        lr.critic.load_state_dict(ck["critic"])
        lr.a_opt.load_state_dict(ck["actor_optim"])
        lr.c_opt.load_state_dict(ck["critic_optim"])
        lr.steps, lr.updates = ck["steps"], ck["updates"]
        return lr, ck

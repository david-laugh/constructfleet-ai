"""COMA — Counterfactual Multi-Agent policy gradients (Foerster et al., AAAI 2018), discrete macro-actions.

Decentralised actor   AgentNet(own observation, agent id) -> logits; softmax over the AVAILABLE actions only.
Centralised critic    Q_i(s, o_i, u_{-i}, id_i) -> one value per action of agent i, with the other agents' ACTUAL
                      actions u_{-i} fixed (one-hot) and the global state s (training only). One forward pass gives
                      the Q of every counterfactual action of agent i.
Counterfactual advantage (paper eq. 4)
                      A_i(s, u) = Q(s, u) - sum_{u'_i} pi_i(u'_i | tau_i) Q(s, (u_{-i}, u'_i))
                      (pi_i is 0 on unavailable actions, so they never enter the baseline). The baseline marginalises
                      ONLY agent i's action; it is neither the team reward nor a state-value baseline.
Critic target         TD(lambda) returns of the taken joint action from a target critic (semi-MDP: discount gamma**k
                      per transition); truncated episodes bootstrap from the policy-expected target Q.
Updates               on-policy: collect `episodes_per_update` episodes, fit the critic (`critic_epochs` passes), then
                      one actor gradient step on agents that actually decided (busy / parked agents excluded).
"""

from __future__ import annotations

import copy
from dataclasses import dataclass

import numpy as np
import torch
import torch.nn.functional as F

from .base import AgentNet, InMemoryPolicy, RolloutBuffer, masked_logits, mlp, n_params, read_checkpoint
from .qmix import save_checkpoint


@dataclass
class COMAConfig:
    hidden: tuple = (256, 128)  # actor
    critic_hidden: tuple = (256, 256)
    actor_lr: float = 3e-4
    critic_lr: float = 5e-4
    gamma: float = 0.99
    td_lambda: float = 0.8
    episodes_per_update: int = 8
    critic_epochs: int = 2
    critic_minibatch: int = 512
    target_update: int = 20  # critic updates (passes) between target syncs
    entropy_coef: float = 0.0  # original COMA has none; kept configurable
    grad_clip: float = 10.0
    seed: int = 0
    threads: int = 4


class COMALearner:
    algorithm = "coma"

    def __init__(self, spec: dict, cfg: COMAConfig | None = None):
        self.cfg = cfg or COMAConfig()
        self.spec = dict(spec)
        torch.manual_seed(self.cfg.seed)
        torch.set_num_threads(self.cfg.threads)
        self.rng = np.random.default_rng(self.cfg.seed)
        n, D, S, A = spec["n_slots"], spec["obs_dim"], spec["state_dim"], spec["n_actions"]
        self.n, self.A, self.D, self.S = n, A, D, S
        self.actor = AgentNet(D, n, A, self.cfg.hidden)
        self.critic = mlp(S + D + (n - 1) * A + n, self.cfg.critic_hidden, A)
        self.t_critic = copy.deepcopy(self.critic)
        self.a_opt = torch.optim.Adam(self.actor.parameters(), lr=self.cfg.actor_lr)
        self.c_opt = torch.optim.Adam(self.critic.parameters(), lr=self.cfg.critic_lr)
        self.buffer = RolloutBuffer()
        self.slots = torch.arange(n)
        self.steps = 0
        self.updates = 0
        self._critic_passes = 0
        self._stats: list = []

    def model_size(self) -> dict:
        return {"decentralised_params": n_params(self.actor), "centralised_params": n_params(self.critic)}

    def set_exploration(self, eps: float) -> None:  # stochastic policy: nothing to restart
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

    # ------------------------------------------------------------------ critic inputs
    def _critic_in(self, state, obs, act):
        """state (B,S), obs (B,n,D), act (B,n) -> (B, n, S+D+(n-1)A+n): row i holds u_{-i} (agent i's own action
        removed), so the critic output over A gives Q for every action of agent i with the others fixed."""
        B = state.shape[0]
        oh = F.one_hot(act, self.A).float()  # (B, n, A)
        rows = []
        for i in range(self.n):
            others = torch.cat([oh[:, j] for j in range(self.n) if j != i], -1)
            rows.append(torch.cat([state, obs[:, i], others, F.one_hot(torch.full((B,), i), self.n).float()], -1))
        return torch.stack(rows, 1)

    def update(self) -> dict:
        c = self.cfg
        b = self.buffer.stacked()
        T = b["rew"].shape[0]
        with torch.no_grad():
            # next joint action: the next transition's action inside an episode; at a truncated end, the greedy
            # policy action on the next observation (terminal ends do not bootstrap)
            nact = torch.roll(b["act"], -1, 0)
            nlog = masked_logits(self.actor(b["nobs"], self.slots.expand(T, -1)), b["navail"])
            nact[b["ep_end"]] = nlog.argmax(-1)[b["ep_end"]]
            qn_all = self.t_critic(self._critic_in(b["nstate"], b["nobs"], nact))  # (T, n, A)
            qn = qn_all.gather(-1, nact.unsqueeze(-1)).squeeze(-1)  # (T, n)
            # TD(lambda) returns per agent (team reward), backwards within episodes
            G = torch.zeros(T, self.n)
            nxt = torch.zeros(self.n)
            for t in range(T - 1, -1, -1):
                nonterm = 1.0 - b["done"][t]
                if bool(b["ep_end"][t]):
                    boot = qn[t]
                else:
                    boot = (1 - c.td_lambda) * qn[t] + c.td_lambda * nxt
                G[t] = b["rew"][t] + b["gk"][t] * nonterm * boot
                nxt = G[t]

        x = self._critic_in(b["state"], b["obs"], b["act"])
        act_mask = b["active"].float()
        closs_v = []
        for _ in range(c.critic_epochs):
            perm = torch.as_tensor(self.rng.permutation(T))
            for s0 in range(0, T, c.critic_minibatch):
                idx = perm[s0:s0 + c.critic_minibatch]
                q = self.critic(x[idx]).gather(-1, b["act"][idx].unsqueeze(-1)).squeeze(-1)
                m = act_mask[idx]
                loss = ((q - G[idx]) ** 2 * m).sum() / m.sum().clamp(min=1)
                self.c_opt.zero_grad()
                loss.backward()
                torch.nn.utils.clip_grad_norm_(self.critic.parameters(), c.grad_clip)
                self.c_opt.step()
                closs_v.append(float(loss.item()))
            self._critic_passes += 1
            if self._critic_passes % c.target_update == 0:
                self.t_critic.load_state_dict(self.critic.state_dict())
        # actor: counterfactual advantage, agents that decided only
        with torch.no_grad():
            q_all = self.critic(x)  # (T, n, A)
        logits = masked_logits(self.actor(b["obs"], self.slots.expand(T, -1)), b["avail"])
        logp_all = F.log_softmax(logits, -1)
        pi = logp_all.exp() * b["avail"]
        baseline = (pi.detach() * q_all).sum(-1)
        q_taken = q_all.gather(-1, b["act"].unsqueeze(-1)).squeeze(-1)
        adv = q_taken - baseline
        logp = logp_all.gather(-1, b["act"].unsqueeze(-1)).squeeze(-1)
        dm = b["decide"].float()
        ent = -(pi * logp_all.masked_fill(~b["avail"], 0.0)).sum(-1)
        aloss = -((adv * logp + c.entropy_coef * ent) * dm).sum() / dm.sum().clamp(min=1)
        self.a_opt.zero_grad()
        aloss.backward()
        torch.nn.utils.clip_grad_norm_(self.actor.parameters(), c.grad_clip)
        self.a_opt.step()
        self.updates += 1
        return {"loss": round(float(np.mean(closs_v)), 5), "actor_loss": round(float(aloss.item()), 5),
                "adv_abs": round(float((adv.abs() * dm).sum() / dm.sum().clamp(min=1)), 4),
                "entropy": round(float((ent.detach() * dm).sum() / dm.sum().clamp(min=1)), 4), "transitions": T}

    # ------------------------------------------------------------------ checkpoints
    def save(self, path, env_config: dict, train_state: dict, metrics: list | None = None):
        return save_checkpoint(self, path, env_config, train_state, metrics,
                               {"actor": self.actor.state_dict(), "critic": self.critic.state_dict(),
                                "target_critic": self.t_critic.state_dict(), "actor_optim": self.a_opt.state_dict(),
                                "critic_optim": self.c_opt.state_dict()})

    @classmethod
    def load(cls, path, expected_spec: dict | None = None):
        ck = read_checkpoint(path, expected_spec, "coma")
        cfg = dict(ck["config"])
        cfg["hidden"], cfg["critic_hidden"] = tuple(cfg["hidden"]), tuple(cfg["critic_hidden"])
        lr = cls(ck["spec"], COMAConfig(**cfg))
        lr.actor.load_state_dict(ck["actor"])
        lr.critic.load_state_dict(ck["critic"])
        lr.t_critic.load_state_dict(ck["target_critic"])
        lr.a_opt.load_state_dict(ck["actor_optim"])
        lr.c_opt.load_state_dict(ck["critic_optim"])
        lr.steps, lr.updates = ck["steps"], ck["updates"]
        return lr, ck

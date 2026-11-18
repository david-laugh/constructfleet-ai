"""QMIX (Rashid et al. 2018) for the macro-action navigation Dec-POMDP. PyTorch, CPU is enough.

Centralised training:  agent Q-net (shared parameters + agent-id one-hot) for every slot, monotonic mixing network
                       (hypernetworks conditioned on the GLOBAL state, training only), off-policy replay, target
                       networks, double-Q TD loss, epsilon-greedy exploration.
Decentralised execution: only the agent Q-net; an agent's action = argmax over ITS available actions of
                       Q(own observation, own id). base.DecentralizedPolicy loads just that network.

Macro-actions (semi-MDP): transitions at decision ticks only; busy agents keep their running action (mask = that
action); rewards between decision ticks are discounted and summed, bootstrap with gamma**k. Inactive slots are
masked out of the mixer (Q = 0). No recurrent agent (GRU) in this version (see report: limitation).
"""

from __future__ import annotations

import copy
import json
import time
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

from .base import (FORMAT, AgentNet, CheckpointError, DecentralizedPolicy, InMemoryPolicy, n_params,  # noqa: F401
                   read_checkpoint)


@dataclass
class QMixConfig:
    hidden: tuple = (256, 128)
    mixer_embed: int = 32
    hyper_hidden: int = 64
    lr: float = 5e-4
    gamma: float = 0.99
    batch_size: int = 64
    buffer_size: int = 40_000
    min_buffer: int = 1_000
    update_every: int = 3  # decision steps per gradient update
    target_update: int = 400  # gradient updates between hard target syncs
    eps_start: float = 1.0
    eps_end: float = 0.05
    eps_decay_steps: int = 60_000  # decision steps
    grad_clip: float = 10.0
    double_q: bool = True
    seed: int = 0
    threads: int = 4


class QMixer(nn.Module):
    def __init__(self, state_dim: int, n_agents: int, embed: int = 32, hyper_hidden: int = 64):
        super().__init__()
        self.n, self.e = n_agents, embed
        self.w1 = nn.Sequential(nn.Linear(state_dim, hyper_hidden), nn.ReLU(), nn.Linear(hyper_hidden, embed * n_agents))
        self.b1 = nn.Linear(state_dim, embed)
        self.w2 = nn.Sequential(nn.Linear(state_dim, hyper_hidden), nn.ReLU(), nn.Linear(hyper_hidden, embed))
        self.v = nn.Sequential(nn.Linear(state_dim, embed), nn.ReLU(), nn.Linear(embed, 1))

    def forward(self, q: torch.Tensor, s: torch.Tensor) -> torch.Tensor:
        """q (B, n) chosen agent Qs, s (B, state_dim) -> Q_tot (B,). Monotonic in every q (abs weights)."""
        b = q.size(0)
        w1 = torch.abs(self.w1(s)).view(b, self.n, self.e)
        h = F.elu(torch.bmm(q.unsqueeze(1), w1).squeeze(1) + self.b1(s))
        w2 = torch.abs(self.w2(s)).view(b, self.e, 1)
        return torch.bmm(h.unsqueeze(1), w2).squeeze(-1).squeeze(-1) + self.v(s).squeeze(-1)


class ReplayBuffer:
    def __init__(self, cap: int, n: int, obs_dim: int, state_dim: int, n_actions: int):
        self.cap, self.i, self.full = cap, 0, False
        f16 = np.float16
        self.obs = np.zeros((cap, n, obs_dim), f16)
        self.nobs = np.zeros((cap, n, obs_dim), f16)
        self.state = np.zeros((cap, state_dim), f16)
        self.nstate = np.zeros((cap, state_dim), f16)
        self.act = np.zeros((cap, n), np.int64)
        self.avail = np.zeros((cap, n, n_actions), bool)
        self.navail = np.zeros((cap, n, n_actions), bool)
        self.active = np.zeros((cap, n), bool)
        self.rew = np.zeros(cap, np.float32)
        self.gk = np.zeros(cap, np.float32)
        self.done = np.zeros(cap, np.float32)

    def __len__(self):
        return self.cap if self.full else self.i

    def add(self, obs, state, act, avail, active, rew, gk, nobs, nstate, navail, done):
        j = self.i
        self.obs[j], self.state[j], self.act[j], self.avail[j], self.active[j] = obs, state, act, avail, active
        self.rew[j], self.gk[j], self.nobs[j], self.nstate[j], self.navail[j], self.done[j] = rew, gk, nobs, nstate, navail, done
        self.i = (self.i + 1) % self.cap
        self.full |= self.i == 0

    def sample(self, rng, b: int) -> dict:
        idx = rng.integers(0, len(self), b)
        t = lambda a, dt=torch.float32: torch.as_tensor(a[idx]).to(dt)  # noqa: E731
        return {"obs": t(self.obs), "state": t(self.state), "act": t(self.act, torch.long), "avail": t(self.avail, torch.bool),
                "active": t(self.active), "rew": t(self.rew), "gk": t(self.gk), "nobs": t(self.nobs),
                "nstate": t(self.nstate), "navail": t(self.navail, torch.bool), "done": t(self.done)}


class QMIXLearner:
    algorithm = "qmix"

    def __init__(self, spec: dict, cfg: QMixConfig | None = None):
        self.cfg = cfg or QMixConfig()
        self.spec = dict(spec)
        torch.manual_seed(self.cfg.seed)
        torch.set_num_threads(self.cfg.threads)
        self.rng = np.random.default_rng(self.cfg.seed)
        n, D, S, A = spec["n_slots"], spec["obs_dim"], spec["state_dim"], spec["n_actions"]
        self.n, self.A = n, A
        self.agent = AgentNet(D, n, A, self.cfg.hidden)
        self.mixer = QMixer(S, n, self.cfg.mixer_embed, self.cfg.hyper_hidden)
        self.t_agent, self.t_mixer = copy.deepcopy(self.agent), copy.deepcopy(self.mixer)
        self.opt = torch.optim.Adam(list(self.agent.parameters()) + list(self.mixer.parameters()), lr=self.cfg.lr)
        self.buffer = ReplayBuffer(self.cfg.buffer_size, n, D, S, A)
        self.slots = torch.arange(n)
        self.steps = 0  # decision steps seen
        self.updates = 0
        self._losses: list = []

    @property
    def epsilon(self) -> float:
        c = self.cfg
        f = min(1.0, self.steps / max(1, c.eps_decay_steps))
        return c.eps_start + (c.eps_end - c.eps_start) * f

    def set_exploration(self, eps: float) -> None:
        """Restart exploration at `eps` (curriculum stage change)."""
        c = self.cfg
        frac = (c.eps_start - eps) / max(1e-9, c.eps_start - c.eps_end)
        self.steps = min(self.steps, int(frac * c.eps_decay_steps))

    def model_size(self) -> dict:
        return {"decentralised_params": n_params(self.agent), "centralised_params": n_params(self.mixer)}

    @torch.no_grad()
    def act(self, obs: np.ndarray, avail: np.ndarray, decide: np.ndarray | None = None, explore: bool = True) -> np.ndarray:
        """obs (n, D), avail (n, A) -> actions (n,). Each agent uses only its own row (decentralised)."""
        q = self.agent(torch.as_tensor(obs, dtype=torch.float32), self.slots)
        q[~torch.as_tensor(avail)] = -1e9
        a = q.argmax(-1).numpy()
        if explore:
            eps = self.epsilon
            for i in range(self.n):
                if avail[i].sum() > 1 and self.rng.random() < eps:
                    a[i] = self.rng.choice(np.nonzero(avail[i])[0])
        return a

    def record(self, tr: dict) -> None:
        self.buffer.add(tr["obs"], tr["state"], tr["act"], tr["avail"], tr["active"], tr["rew"], tr["gk"],
                        tr["nobs"], tr["nstate"], tr["navail"], tr["done"])

    def after_decision(self) -> None:
        self.steps += 1
        if self.steps % self.cfg.update_every == 0:
            loss = self.update()
            if loss is not None:
                self._losses.append(loss)

    def end_episode(self) -> dict:
        out = {"loss": None if not self._losses else round(float(np.mean(self._losses)), 5)}
        self._losses = []
        return out

    def policy(self) -> InMemoryPolicy:
        return InMemoryPolicy(self.agent, self.spec, self.algorithm)

    def update(self) -> float | None:
        c = self.cfg
        if len(self.buffer) < max(c.min_buffer, c.batch_size):
            return None
        b = self.buffer.sample(self.rng, c.batch_size)
        B = c.batch_size
        slots = self.slots.expand(B, -1)
        q = self.agent(b["obs"], slots)  # (B, n, A)
        q_taken = q.gather(-1, b["act"].unsqueeze(-1)).squeeze(-1) * b["active"]
        with torch.no_grad():
            qn_t = self.t_agent(b["nobs"], slots)
            qn_t[~b["navail"]] = -1e9
            if c.double_q:
                qn_o = self.agent(b["nobs"], slots)
                qn_o[~b["navail"]] = -1e9
                a_star = qn_o.argmax(-1, keepdim=True)
            else:
                a_star = qn_t.argmax(-1, keepdim=True)
            qn = qn_t.gather(-1, a_star).squeeze(-1) * b["active"]
            y = b["rew"] + b["gk"] * (1 - b["done"]) * self.t_mixer(qn, b["nstate"])
        qtot = self.mixer(q_taken, b["state"])
        loss = F.mse_loss(qtot, y)
        self.opt.zero_grad()
        loss.backward()
        torch.nn.utils.clip_grad_norm_(list(self.agent.parameters()) + list(self.mixer.parameters()), c.grad_clip)
        self.opt.step()
        self.updates += 1
        if self.updates % c.target_update == 0:
            self.t_agent.load_state_dict(self.agent.state_dict())
            self.t_mixer.load_state_dict(self.mixer.state_dict())
        return float(loss.item())

    # ------------------------------------------------------------------ checkpoints
    def save(self, path: str | Path, env_config: dict, train_state: dict, metrics: list | None = None) -> Path:
        return save_checkpoint(self, path, env_config, train_state, metrics,
                               {"agent": self.agent.state_dict(), "mixer": self.mixer.state_dict(),
                                "target_agent": self.t_agent.state_dict(), "target_mixer": self.t_mixer.state_dict(),
                                "optim": self.opt.state_dict()})

    @classmethod
    def load(cls, path: str | Path, expected_spec: dict | None = None) -> tuple["QMIXLearner", dict]:
        ck = read_checkpoint(path, expected_spec, "qmix")
        qc = dict(ck.get("config") or ck["qmix_config"])
        qc["hidden"] = tuple(qc["hidden"])
        lr = cls(ck["spec"], QMixConfig(**qc))
        lr.agent.load_state_dict(ck["agent"])
        lr.mixer.load_state_dict(ck["mixer"])
        lr.t_agent.load_state_dict(ck["target_agent"])
        lr.t_mixer.load_state_dict(ck["target_mixer"])
        lr.opt.load_state_dict(ck["optim"])
        lr.steps, lr.updates = ck["steps"], ck["updates"]
        return lr, ck


def save_checkpoint(learner, path, env_config: dict, train_state: dict, metrics, tensors: dict) -> Path:
    """Common checkpoint writer for all algorithms (+ a readable .json summary next to it)."""
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    cfg = asdict(learner.cfg)
    torch.save({"format": FORMAT, "algorithm": learner.algorithm, "spec": learner.spec, "config": cfg,
                "env_config": env_config, **tensors, "steps": learner.steps, "updates": learner.updates,
                "train_state": train_state, "metrics": metrics or [], "saved_at": time.time(),
                "torch": torch.__version__, "model_size": learner.model_size()}, p)
    p.with_suffix(".json").write_text(json.dumps({"format": FORMAT, "algorithm": learner.algorithm, "spec": learner.spec,
                                                  "config": cfg, "env_config": env_config, "train_state": train_state,
                                                  "steps": learner.steps, "updates": learner.updates,
                                                  "model_size": learner.model_size()},
                                                 indent=2, ensure_ascii=False, default=str), encoding="utf-8")
    return p


LearnerPolicy = InMemoryPolicy  # name used by earlier code

__all__ = ["QMIXLearner", "QMixConfig", "QMixer", "DecentralizedPolicy", "CheckpointError", "read_checkpoint",
           "save_checkpoint", "AgentNet"]

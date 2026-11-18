"""QMIX (Rashid et al. 2018) for the macro-action navigation Dec-POMDP. PyTorch, CPU is enough.

Centralised training:  agent Q-net (shared parameters + agent-id one-hot) for every slot, monotonic mixing network
                       conditioned on the GLOBAL state (training only), joint replay, target networks, double-Q TD.
Decentralised execution: only AgentNet is needed; an agent's action = argmax over ITS available actions of
                       Q(own observation, own id). `DecentralizedPolicy` loads just the agent network from a
                       checkpoint, so execution cannot depend on the mixer or the global state.

Macro-actions (semi-MDP): a transition is recorded only at decision ticks (some agent idle). Busy agents keep their
running action (mask = that action only); rewards between two decision ticks are summed with discount and the
bootstrap uses gamma**k (k = ticks in between). Inactive slots (curriculum stage 1: one robot) are masked out of the
mixer (Q = 0).
Recurrent agents (GRU) are not used in this first version: the shared world model already accumulates what the team
has seen, and the observation carries the previous action and action progress. Noted as a limitation.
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

FORMAT = "dogistics-qmix.v1"


class CheckpointError(RuntimeError):
    pass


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


class AgentNet(nn.Module):
    def __init__(self, obs_dim: int, n_slots: int, n_actions: int, hidden=(256, 128)):
        super().__init__()
        layers, d = [], obs_dim + n_slots
        for h in hidden:
            layers += [nn.Linear(d, h), nn.ReLU()]
            d = h
        layers.append(nn.Linear(d, n_actions))
        self.net = nn.Sequential(*layers)
        self.n_slots = n_slots

    def forward(self, obs: torch.Tensor, slot: torch.Tensor) -> torch.Tensor:
        """obs (..., obs_dim), slot (...) long -> Q (..., n_actions)"""
        return self.net(torch.cat([obs, F.one_hot(slot, self.n_slots).float()], -1))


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
        return (torch.bmm(h.unsqueeze(1), w2).squeeze(-1).squeeze(-1) + self.v(s).squeeze(-1))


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

    @property
    def epsilon(self) -> float:
        c = self.cfg
        f = min(1.0, self.steps / max(1, c.eps_decay_steps))
        return c.eps_start + (c.eps_end - c.eps_start) * f

    @torch.no_grad()
    def act(self, obs: np.ndarray, avail: np.ndarray, explore: bool = True) -> np.ndarray:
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
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        torch.save({"format": FORMAT, "spec": self.spec, "qmix_config": asdict(self.cfg), "env_config": env_config,
                    "agent": self.agent.state_dict(), "mixer": self.mixer.state_dict(),
                    "target_agent": self.t_agent.state_dict(), "target_mixer": self.t_mixer.state_dict(),
                    "optim": self.opt.state_dict(), "steps": self.steps, "updates": self.updates,
                    "train_state": train_state, "metrics": metrics or [], "saved_at": time.time(),
                    "torch": torch.__version__}, p)
        meta = {k: v for k, v in train_state.items()}
        (p.with_suffix(".json")).write_text(json.dumps({"format": FORMAT, "spec": self.spec, "qmix_config": asdict(self.cfg),
                                                        "env_config": env_config, "train_state": meta,
                                                        "steps": self.steps, "updates": self.updates},
                                                       indent=2, ensure_ascii=False, default=str), encoding="utf-8")
        return p

    @classmethod
    def load(cls, path: str | Path, expected_spec: dict | None = None) -> tuple["QMIXLearner", dict]:
        ck = read_checkpoint(path, expected_spec)
        qc = ck["qmix_config"]
        qc["hidden"] = tuple(qc["hidden"])
        lr = cls(ck["spec"], QMixConfig(**qc))
        lr.agent.load_state_dict(ck["agent"])
        lr.mixer.load_state_dict(ck["mixer"])
        lr.t_agent.load_state_dict(ck["target_agent"])
        lr.t_mixer.load_state_dict(ck["target_mixer"])
        lr.opt.load_state_dict(ck["optim"])
        lr.steps, lr.updates = ck["steps"], ck["updates"]
        return lr, ck


def read_checkpoint(path: str | Path | None, expected_spec: dict | None = None) -> dict:
    if path is None:
        raise CheckpointError("marl navigation needs a checkpoint (--checkpoint PATH); none given")
    p = Path(path)
    if not p.is_file():
        raise CheckpointError(f"checkpoint not found: {p}")
    try:
        ck = torch.load(p, map_location="cpu", weights_only=False)
    except Exception as e:
        raise CheckpointError(f"checkpoint unreadable ({type(e).__name__}: {e})") from e
    if not isinstance(ck, dict) or ck.get("format") != FORMAT:
        raise CheckpointError(f"not a {FORMAT} checkpoint: {p}")
    if expected_spec is not None:
        diff = {k: (ck["spec"].get(k), v) for k, v in expected_spec.items() if ck["spec"].get(k) != v}
        if diff:
            raise CheckpointError(f"checkpoint does not match this environment (checkpoint vs env): {diff}")
    return ck


class LearnerPolicy:
    """In-memory view of a learner's agent network with the DecentralizedPolicy interface (validation runs)."""

    def __init__(self, learner: "QMIXLearner", train_state: dict | None = None):
        self.net, self.spec, self.train_state = learner.agent, learner.spec, train_state or {}

    @torch.no_grad()
    def act(self, obs: np.ndarray, slot: int, avail: np.ndarray | None = None) -> tuple[int, np.ndarray]:
        q = self.net(torch.as_tensor(obs, dtype=torch.float32)[None], torch.tensor([slot]))[0].numpy()
        qm = q.copy() if avail is None else np.where(avail, q, -np.inf)
        return int(np.argmax(qm)), q


class DecentralizedPolicy:
    """Execution-time policy: the agent network only. One call per agent with that agent's own observation."""

    def __init__(self, path: str | Path, expected_spec: dict | None = None):
        ck = read_checkpoint(path, expected_spec)
        s = ck["spec"]
        self.spec = s
        self.path = str(path)
        self.train_state = ck.get("train_state", {})
        self.net = AgentNet(s["obs_dim"], s["n_slots"], s["n_actions"], tuple(ck["qmix_config"]["hidden"]))
        self.net.load_state_dict(ck["agent"])
        self.net.eval()

    @torch.no_grad()
    def q_values(self, obs: np.ndarray, slot: int) -> np.ndarray:
        return self.net(torch.as_tensor(obs, dtype=torch.float32)[None], torch.tensor([slot]))[0].numpy()

    def act(self, obs: np.ndarray, slot: int, avail: np.ndarray | None = None) -> tuple[int, np.ndarray]:
        q = self.q_values(obs, slot)
        qm = q.copy() if avail is None else np.where(avail, q, -np.inf)
        return int(np.argmax(qm)), q


__all__ = ["QMIXLearner", "QMixConfig", "DecentralizedPolicy", "LearnerPolicy", "CheckpointError", "read_checkpoint"]

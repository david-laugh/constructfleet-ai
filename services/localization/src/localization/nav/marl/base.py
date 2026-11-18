"""Common pieces for the MARL navigation learners (QMIX, COMA, MAPPO).

Learner protocol (training runner in train.py talks only to this):
    algorithm: str                     "qmix" | "coma" | "mappo"
    spec: dict                         env.spec() the networks were built for (obs/state dims, actions, slots)
    steps / updates                    decision steps seen / gradient updates done
    act(obs[N,D], avail[N,A], decide[N], explore) -> actions[N]
                                       each agent from ITS OWN row only (decentralised); busy / parked agents
                                       have a single available action and keep it
    record(tr)                         one semi-MDP transition (dict, see Transition below)
    end_episode() -> dict              on-policy learners update here when their rollout is full
    policy() -> object                 .act(vec, slot, avail) for validation with the in-memory actor
    save(path, env_config, train_state, metrics) / load(path, spec)

Transitions (semi-MDP): recorded at decision ticks only. rew = discounted reward until the next decision tick,
gk = gamma ** ticks_between, decide[i] = agent i actually chose this step (idle, active, not parked).
act = the PROPOSED actions; `executed` / `intervened` record what the safety layer did. The next state shows the
executed outcome and the reward contains the intervention penalty, identically for all three algorithms.

Execution: every algorithm's decentralised network is an AgentNet (obs + agent id -> one score per action:
Q-values for QMIX, policy logits for COMA / MAPPO). `DecentralizedPolicy` loads only that network from any of the
three checkpoints and acts greedily over the available actions. Mixer / critics are never loaded for execution.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

FORMAT = "dogistics-marl.v1"
LEGACY_FORMATS = {"dogistics-qmix.v1": "qmix"}  # 11-18 pilot checkpoints
ALGORITHMS = ("qmix", "coma", "mappo")


class CheckpointError(RuntimeError):
    pass


class AgentNet(nn.Module):
    """Decentralised network shared by all agents (parameter sharing + agent-id one-hot)."""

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
        return self.net(torch.cat([obs, F.one_hot(slot, self.n_slots).float()], -1))


def mlp(d_in: int, hidden, d_out: int) -> nn.Sequential:
    layers, d = [], d_in
    for h in hidden:
        layers += [nn.Linear(d, h), nn.ReLU()]
        d = h
    layers.append(nn.Linear(d, d_out))
    return nn.Sequential(*layers)


def masked_logits(logits: torch.Tensor, avail: torch.Tensor) -> torch.Tensor:
    return logits.masked_fill(~avail, -1e9)


def n_params(*mods) -> int:
    return int(sum(p.numel() for m in mods for p in m.parameters()))


# ============================================================================================ on-policy storage
@dataclass
class RolloutBuffer:
    """Episodes of semi-MDP transitions for COMA / MAPPO (cleared after every update)."""

    episodes: list = field(default_factory=list)
    _cur: list = field(default_factory=list)

    def add(self, tr: dict):
        self._cur.append(tr)

    def end_episode(self):
        if self._cur:
            self.episodes.append(self._cur)
        self._cur = []

    def __len__(self):
        return sum(len(e) for e in self.episodes)

    def clear(self):
        self.episodes, self._cur = [], []

    def stacked(self) -> dict:
        """All transitions in order, as tensors, plus `ep_end` (last transition of an episode)."""
        rows = [tr for ep in self.episodes for tr in ep]
        ends = np.zeros(len(rows), bool)
        i = 0
        for ep in self.episodes:
            i += len(ep)
            ends[i - 1] = True
        out = {}
        for k in ("obs", "state", "act", "avail", "active", "decide", "rew", "gk", "nobs", "nstate", "navail", "done"):
            a = np.stack([r[k] for r in rows])
            dt = torch.long if k == "act" else (torch.bool if k in ("avail", "navail", "active", "decide") else
                                                 torch.float32)
            out[k] = torch.as_tensor(a).to(dt)
        out["ep_end"] = torch.as_tensor(ends)
        return out


def semi_mdp_gae(rew, gk, done, ep_end, v, v_next, lam: float):
    """GAE with a per-transition discount gk = gamma**k (macro-actions). Episodes may be truncated (done = 0 at the
    episode end -> bootstrap from v_next). Returns (advantages, returns)."""
    n = rew.shape[0]
    adv = torch.zeros(n)
    last = 0.0
    for t in range(n - 1, -1, -1):
        nonterm = 1.0 - float(done[t])
        delta = rew[t] + gk[t] * nonterm * v_next[t] - v[t]
        cont = 0.0 if bool(ep_end[t]) else 1.0
        last = delta + gk[t] * lam * nonterm * cont * last
        adv[t] = last
    return adv, adv + v


# ============================================================================================ checkpoints
def read_checkpoint(path, expected_spec: dict | None = None, algorithm: str | None = None) -> dict:
    if path is None:
        raise CheckpointError("marl navigation needs a checkpoint (--checkpoint PATH); none given")
    p = Path(path)
    if not p.is_file():
        raise CheckpointError(f"checkpoint not found: {p}")
    try:
        ck = torch.load(p, map_location="cpu", weights_only=False)
    except Exception as e:
        raise CheckpointError(f"checkpoint unreadable ({type(e).__name__}: {e})") from e
    if not isinstance(ck, dict):
        raise CheckpointError(f"not a navigation checkpoint: {p}")
    fmt = ck.get("format")
    if fmt in LEGACY_FORMATS:
        ck.setdefault("algorithm", LEGACY_FORMATS[fmt])
    elif fmt != FORMAT:
        raise CheckpointError(f"not a {FORMAT} checkpoint: {p}")
    if ck.get("algorithm") not in ALGORITHMS:
        raise CheckpointError(f"checkpoint algorithm {ck.get('algorithm')!r} unknown")
    if algorithm is not None and ck["algorithm"] != algorithm:
        raise CheckpointError(f"checkpoint was trained with {ck['algorithm']}, but {algorithm} was requested")
    if expected_spec is not None:
        diff = {k: (ck["spec"].get(k), v) for k, v in expected_spec.items() if ck["spec"].get(k) != v}
        if diff:
            raise CheckpointError(f"checkpoint does not match this environment (checkpoint vs env): {diff}")
    return ck


class DecentralizedPolicy:
    """Execution-time policy for any of the three algorithms: the agent network only, greedy over available actions."""

    def __init__(self, path, expected_spec: dict | None = None, algorithm: str | None = None):
        ck = read_checkpoint(path, expected_spec, algorithm)
        s = ck["spec"]
        self.spec, self.path, self.algorithm = s, str(path), ck["algorithm"]
        self.train_state = ck.get("train_state", {})
        cfg = ck.get("config") or ck.get("qmix_config") or {}
        key = "agent" if self.algorithm == "qmix" else "actor"
        self.net = AgentNet(s["obs_dim"], s["n_slots"], s["n_actions"], tuple(cfg.get("hidden", (256, 128))))
        self.net.load_state_dict(ck[key])
        self.net.eval()

    @torch.no_grad()
    def act(self, obs: np.ndarray, slot: int, avail: np.ndarray | None = None) -> tuple[int, np.ndarray]:
        q = self.net(torch.as_tensor(obs, dtype=torch.float32)[None], torch.tensor([slot]))[0].numpy()
        qm = q.copy() if avail is None else np.where(avail, q, -np.inf)
        return int(np.argmax(qm)), q

    def describe(self) -> dict:
        return {"algorithm": self.algorithm, "checkpoint": self.path,
                "trained": {k: self.train_state.get(k) for k in ("total_episodes", "env_steps", "stage_index")}}


class InMemoryPolicy:
    """Same interface, on a learner's live decentralised network (validation during training)."""

    def __init__(self, net: nn.Module, spec: dict, algorithm: str):
        self.net, self.spec, self.algorithm, self.train_state = net, spec, algorithm, {}

    @torch.no_grad()
    def act(self, obs, slot, avail=None):
        q = self.net(torch.as_tensor(obs, dtype=torch.float32)[None], torch.tensor([slot]))[0].numpy()
        qm = q.copy() if avail is None else np.where(avail, q, -np.inf)
        return int(np.argmax(qm)), q


def make_learner(algorithm: str, spec: dict, cfg: dict | None = None, seed: int = 0, threads: int = 4):
    """Algorithm registry."""
    if algorithm == "qmix":
        from .qmix import QMixConfig, QMIXLearner

        c = QMixConfig(**{**(cfg or {}), "seed": seed, "threads": threads})
        return QMIXLearner(spec, c)
    if algorithm == "coma":
        from .coma import COMAConfig, COMALearner

        return COMALearner(spec, COMAConfig(**{**(cfg or {}), "seed": seed, "threads": threads}))
    if algorithm == "mappo":
        from .mappo import MAPPOConfig, MAPPOLearner

        return MAPPOLearner(spec, MAPPOConfig(**{**(cfg or {}), "seed": seed, "threads": threads}))
    raise ValueError(f"unknown MARL algorithm {algorithm!r}: choose one of {', '.join(ALGORITHMS)}")


def learner_class(algorithm: str):
    if algorithm == "qmix":
        from .qmix import QMIXLearner as C
    elif algorithm == "coma":
        from .coma import COMALearner as C
    elif algorithm == "mappo":
        from .mappo import MAPPOLearner as C
    else:
        raise ValueError(f"unknown MARL algorithm {algorithm!r}: choose one of {', '.join(ALGORITHMS)}")
    return C


def config_class(algorithm: str):
    if algorithm == "qmix":
        from .qmix import QMixConfig as C
    elif algorithm == "coma":
        from .coma import COMAConfig as C
    elif algorithm == "mappo":
        from .mappo import MAPPOConfig as C
    else:
        raise ValueError(f"unknown MARL algorithm {algorithm!r}: choose one of {', '.join(ALGORITHMS)}")
    return C


def load_learner(path, spec: dict | None = None):
    ck = read_checkpoint(path, spec)
    return learner_class(ck["algorithm"]).load(path, spec)

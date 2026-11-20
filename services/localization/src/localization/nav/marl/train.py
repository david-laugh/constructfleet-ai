"""MARL training runner (QMIX / COMA / MAPPO) with a 4-stage curriculum, validation, checkpoints and resume.

    stage 1  1 robot, small fields, few obstacles, blueprint complete            -> single-robot goal reaching
    stage 2  4 robots, blueprint complete (no hidden obstacles), own goals each    -> joint goal completion
    stage 3  4 robots, hidden obstacles, partial observation, shared world model   -> sharing obstacle information
    stage 4  + dynamic obstacles (added / removed), goal changes, comm delay, localization dropouts, obs. noise
Every algorithm sees the SAME environment, curriculum, rewards and budgets; only the learner differs (base.py
registry). A stage ends when its validation success reaches `pass_success` (if stop_on_pass), or its budget is used:
`max_episodes` and, when set, `max_env_steps` (environment ticks of 0.5 s; the primary budget for comparing
algorithms, since off-policy QMIX and on-policy COMA / MAPPO use samples differently).

Seeds: training missions from TRAIN_SEEDS (below VALIDATION_BASE), validation missions VALIDATION_BASE + i, final
evaluation (evaluate.py) EVAL_SEEDS: three disjoint sets. Replay / rollout buffers are not saved; resume refills them.
"""

from __future__ import annotations

import json
import platform
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from ..controllers import MARLNavigationController
from ..episode import run_episode, summarize
from ..mission import MissionConfig, generate_mission
from .base import ALGORITHMS, config_class, learner_class, make_learner, read_checkpoint
from .env import EnvConfig, MultiRobotNavEnv
from .qmix import QMixConfig

VALIDATION_BASE = 900_000  # validation missions: 900000 + i (inside the training range, never sampled for training)
TRAIN_SAMPLE_MAX = VALIDATION_BASE


@dataclass
class StageConfig:
    name: str
    env: dict  # EnvConfig overrides
    mission: dict  # MissionConfig overrides
    max_episodes: int
    pass_success: float
    eval_every: int = 50
    eval_episodes: int = 20
    eps_restart: float | None = None  # QMIX epsilon when the stage starts (None = keep decaying)
    stop_on_pass: bool = True  # False: keep training for the whole budget even after the threshold is reached
    max_env_steps: int | None = None  # environment ticks budget for this stage (None = episodes only)


@dataclass
class LogConfig:
    """`log` block of a training config. Paths are relative to the run's output folder; null / "" = off.
    Files are appended to, so a resumed run continues the same log."""
    file: str | None = "train.log"  # everything printed to the console (timestamped), plus errors with traceback
    progress_every: int = 20  # every N training episodes: one summary line of the last N episodes (0 = off)
    episodes_jsonl: str | None = "episodes.jsonl"  # one JSON line per training episode / validation, written live

    def __post_init__(self):
        if int(self.progress_every) < 0:
            raise ValueError("log.progress_every must be >= 0")
        self.progress_every = int(self.progress_every)
        self.file = self.file or None
        self.episodes_jsonl = self.episodes_jsonl or None


STAGE4_ENV = {"knowledge": "shared", "max_ticks": 400, "dynamic_obstacles": (0, 2), "dynamic_remove_prob": 0.5,
              "comm_delay_ticks": 1, "loc_dropout_prob": 0.005, "obs_false_occupied": 0.002,
              "obs_missed_occupied": 0.02, "goal_change_prob": 0.3}


def default_curriculum(scale: float = 1.0) -> list[StageConfig]:
    e = lambda n: max(10, int(n * scale))  # noqa: E731
    return [
        StageConfig("stage1_single", {"knowledge": "blueprint_full", "max_ticks": 300},
                    {"n_robots": 1, "sizes_m": (1.5, 2.0), "n_obstacles": (0, 2), "n_hidden": (0, 0)},
                    e(600), 0.8, eval_every=e(50)),
        StageConfig("stage2_four_known", {"knowledge": "blueprint_full", "max_ticks": 400},
                    {"n_robots": 4, "n_hidden": (0, 0)}, e(800), 0.6, eval_every=e(50), eps_restart=0.3),
        StageConfig("stage3_partial_shared", {"knowledge": "shared", "max_ticks": 400},
                    {"n_robots": 4, "n_hidden": (0, 2)}, e(600), 0.5, eval_every=e(50), eps_restart=0.2),
        StageConfig("stage4_dynamic_noisy", dict(STAGE4_ENV), {"n_robots": 4, "n_hidden": (0, 2)}, e(400), 0.4,
                    eval_every=e(50), eps_restart=0.15),
    ]


def comparison_curriculum(env_steps=(150_000, 250_000, 200_000, 150_000)) -> list[StageConfig]:
    """Equal ENVIRONMENT-STEP budget per stage for every algorithm (episode cap set high, never the binding one)."""
    cur = default_curriculum()
    for st, n in zip(cur, env_steps):
        st.max_env_steps, st.max_episodes, st.stop_on_pass, st.eval_every = n, 100_000, False, 50
    return cur


# ============================================================================================ config files
CONFIG_FORMAT = "dogistics-marl-train.v1"
LEGACY_CONFIG_FORMAT = "dogistics-qmix-train.v1"


def _tuples(d: dict) -> dict:
    return {k: tuple(v) if isinstance(v, list) else v for k, v in d.items()}


def _check_keys(where: str, d: dict, allowed) -> None:
    bad = sorted(set(d) - set(allowed))
    if bad:
        raise ValueError(f"{where}: unknown key(s) {bad}; allowed: {sorted(allowed)}")


def motion_block() -> dict:
    """Editable motion parameters for config files (MotionConfig.from_dict format) + where each value comes from."""
    from ..motion import MotionConfig

    d = MotionConfig().to_dict()
    keep = ("actions", "forward_speed_mps", "backward_speed_mps", "turn_rate_left_dps", "turn_rate_right_dps",
            "settle_s", "stop_hold_s", "noise")
    out = {k: d[k] for k in keep}
    out["_sources"] = {
        "forward_speed_mps": "measured 9.1 cm/s, move(50, 0): docs/reports/member-01/2026-11-09-p0-2-speed-and-turn.md "
                             "(= firmware/mechdog/config/calibration.json fwd50)",
        "backward_speed_mps": "measured 6.8 cm/s, move(-50, 0): docs/reports/member-01/2026-11-09-p0-2-speed-and-turn.md "
                              "(= calibration.json back50)",
        "turn_rate_left_dps / turn_rate_right_dps": "measured 11.0 / 10.1 deg/s, move(0, +-30): same report",
        "settle_s": "measured: settled 361-563 ms after stop (same report, step 10); 0.6 s = rounded-up maximum",
        "actions": "ASSUMED learning macro-actions (distance_m, turn_deg); not robot commands",
        "noise": "off = deterministic. Measured effects you can switch on: lateral drift ~0.10-0.16 m per m "
                 "(fwd50 -3.7 cm / 36.7 cm), right-turn centre shift 13-15 cm per ~35 deg (same report)",
    }
    return out


def training_config_template(algorithm: str = "qmix", episodes=(2000, 4000, 3000, 2000),
                             max_ticks=(400, 600, 600, 600)) -> dict:
    """An editable config for `train-marl --config`. Default = longer than the 11-18 pilot: 4-5x the episodes and
    1.5x the episode length (stage 1: 200 s, stages 2-4: 300 s of simulated time)."""
    from .coma import COMAConfig
    from .mappo import MAPPOConfig

    cur = default_curriculum()
    for st, n, mt in zip(cur, episodes, max_ticks):
        st.max_episodes = n
        st.env = {**st.env, "max_ticks": mt}
        st.eval_every = 100
    return {
        "format": CONFIG_FORMAT,
        "note": "Edit freely. algorithm = qmix | coma | mappo (its block below is used). stages[].env -> EnvConfig, "
                "stages[].mission -> MissionConfig (nav/marl/env.py, nav/mission.py). Unknown keys are rejected. "
                "stages[].max_env_steps (optional) caps a stage by environment ticks.",
        "algorithm": algorithm,
        "seed": 0,
        "threads": 4,
        "out": None,
        "qmix": {**asdict(QMixConfig()), "eps_decay_steps": 300_000, "buffer_size": 50_000},
        "coma": asdict(COMAConfig()),
        "mappo": asdict(MAPPOConfig()),
        "log": {**asdict(LogConfig()),
                "_help": "paths relative to the output folder (null = off), appended on resume. file = console "
                         "log, progress_every = summary line every N episodes (0 = off), episodes_jsonl = one JSON "
                         "line per episode / validation (live; metrics.json is only written at checkpoints)"},
        "motion": motion_block(),
        "stages": [asdict(s) for s in cur],
    }


def load_training_config(path: str | Path) -> dict:
    """-> {"algorithm", "algo_config": dict, "curriculum": [StageConfig], "seed", "threads", "out", "log": LogConfig,
    "raw"}."""
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    fmt = raw.get("format")
    if fmt not in (CONFIG_FORMAT, LEGACY_CONFIG_FORMAT):
        raise ValueError(f"{path}: format must be {CONFIG_FORMAT!r}")
    _check_keys("config", raw, {"format", "note", "algorithm", "seed", "threads", "out", "qmix", "coma", "mappo",
                                "motion", "stages", "log"})
    algo = raw.get("algorithm", "qmix")
    if algo not in ALGORITHMS:
        raise ValueError(f"algorithm {algo!r}: choose one of {', '.join(ALGORITHMS)}")
    blocks = {}
    for a in ALGORITHMS:
        b = {k: v for k, v in (raw.get(a) or {}).items() if k not in ("seed", "threads")}
        _check_keys(a, b, config_class(a).__dataclass_fields__)
        config_class(a)(**_tuples(b))  # validate every block, not only the selected one
        blocks[a] = _tuples(b)
    log_raw = {k: v for k, v in (raw.get("log") or {}).items() if not k.startswith("_")}
    _check_keys("log", log_raw, LogConfig.__dataclass_fields__)
    log_cfg = LogConfig(**log_raw)
    motion = {k: v for k, v in (raw.get("motion") or {}).items() if not k.startswith("_")}
    if motion:
        from ..motion import MotionConfig

        _check_keys("motion", motion, {"actions", "forward_speed_mps", "backward_speed_mps", "turn_rate_left_dps",
                                       "turn_rate_right_dps", "settle_s", "stop_hold_s", "noise"})
        MotionConfig.from_dict(motion)
    stages = []
    for i, sd in enumerate(raw.get("stages") or []):
        _check_keys(f"stages[{i}]", sd, StageConfig.__dataclass_fields__)
        env, mis = sd.get("env") or {}, sd.get("mission") or {}
        _check_keys(f"stages[{i}].env", env, EnvConfig.__dataclass_fields__)
        _check_keys(f"stages[{i}].mission", mis, MissionConfig.__dataclass_fields__)
        if motion and "motion" not in env:
            env = {**env, "motion": motion}
        st = StageConfig(**{**sd, "env": _tuples(env), "mission": _tuples(mis)})
        if st.max_episodes < 1 or not 0 < st.pass_success <= 1.0 or st.eval_every < 1 or st.eval_episodes < 1 or \
                (st.max_env_steps is not None and st.max_env_steps < 1):
            raise ValueError(f"stages[{i}] ({st.name}): max_episodes / eval_every / eval_episodes / max_env_steps "
                             ">= 1, 0 < pass_success <= 1")
        EnvConfig(**st.env), MissionConfig(**st.mission)  # build once: type errors surface now, not hours later
        stages.append(st)
    if not stages:
        raise ValueError(f"{path}: no stages")
    names = [s.name for s in stages]
    if len(set(names)) != len(names):
        raise ValueError("stage names must be unique (they name the checkpoints)")
    return {"algorithm": algo, "algo_config": blocks[algo], "curriculum": stages, "seed": int(raw.get("seed", 0)),
            "threads": int(raw.get("threads", 4)), "out": raw.get("out"), "log": log_cfg, "raw": raw}


# ============================================================================================ episodes
def make_env(stage: StageConfig) -> MultiRobotNavEnv:
    return MultiRobotNavEnv(EnvConfig(**stage.env))  # EnvConfig turns a motion / reward dict into typed configs


def mission_cfg(stage: StageConfig) -> MissionConfig:
    return MissionConfig(**stage.mission)


def collect_episode(env: MultiRobotNavEnv, learner, mission, seed: int, explore: bool = True,
                    train: bool = True) -> dict:
    """One episode; semi-MDP transitions at decision ticks go to the learner (any algorithm)."""
    g = learner.cfg.gamma
    obs, info = env.reset(seed=seed, options={"mission": mission})
    agents = env.possible_agents
    pending, R, k, ret = None, 0.0, 0, 0.0
    intervened_total = 0

    def pack():
        O = np.stack([obs[a] for a in agents])
        M = np.stack([info[a]["action_mask"] for a in agents])
        act = np.array([info[a]["active"] for a in agents])
        dec = np.array([info[a]["needs_decision"] for a in agents])
        return O, env.state(), M, act, dec

    def push(nxt, done):
        O2, S2, M2, _, _ = nxt
        learner.record({**pending, "rew": np.float32(R), "gk": np.float32(g ** k), "nobs": O2, "nstate": S2,
                        "navail": M2, "done": np.float32(done)})

    while True:
        if any(info[a]["needs_decision"] for a in agents):
            cur = pack()
            if pending is not None and train:
                push(cur, 0.0)
            O, S, M, act, dec = cur
            a = learner.act(O, M, dec, explore)
            pending = {"obs": O, "state": S, "act": a, "avail": M, "active": act, "decide": dec}
            R, k = 0.0, 0
            if train:
                learner.after_decision()
            acts = {agents[i]: int(a[i]) for i in range(len(agents)) if dec[i]}
        else:
            acts = {}
        obs, rew, term, trunc, info = env.step(acts)
        if pending is not None and env.last_decisions:  # what the safety layer did with the proposals
            ex = pending["act"].copy()
            iv = np.zeros(len(agents), bool)
            for i, rid in enumerate(agents):
                d = env.last_decisions.get(rid)
                if d is not None:
                    ex[i] = d["action"]
                    iv[i] = bool(d["safety"] and not d["safety"]["ok"])
            pending["executed"], pending["intervened"] = ex, iv
            intervened_total += int(iv.sum())
        r = env.team_reward
        R += (g ** k) * r
        k += 1
        ret += r
        if any(term.values()) or any(trunc.values()):
            if pending is not None and train:
                push(pack(), 1.0 if any(term.values()) else 0.0)
            break
    upd = learner.end_episode() if train else {"loss": None}
    m = env.metrics()
    m.update(team_return=round(ret, 3), interventions_on_proposals=intervened_total, **{f"upd_{k_}": v for k_, v in
                                                                                       upd.items()})
    return m


def validate(learner, stage: StageConfig, n: int, base: int = VALIDATION_BASE) -> dict:
    env = make_env(stage)
    ctl = MARLNavigationController(None, policy=learner.policy(), encoder=env.encoder)
    mc = mission_cfg(stage)
    res = [run_episode(env, ctl, generate_mission(base + i, mc), seed=base + i) for i in range(n)]
    return summarize(res)


@dataclass
class TrainState:
    stage_index: int = 0
    stage_episode: int = 0
    stage_env_steps: int = 0
    total_episodes: int = 0
    env_steps: int = 0
    stage_results: list = field(default_factory=list)
    history: list = field(default_factory=list)  # per-episode summaries (compact)
    evals: list = field(default_factory=list)
    wall_s: float = 0.0
    seed: int = 0
    algorithm: str = "qmix"


def compute_env() -> dict:
    import torch

    return {"device": "cpu", "torch": torch.__version__, "threads": torch.get_num_threads(),
            "cpu": platform.processor() or platform.machine(), "python": platform.python_version(),
            "os": platform.platform()}


def train(out_dir: str | Path, curriculum: list[StageConfig] | None = None, algo_cfg=None, seed: int = 0,
          resume: str | Path | None = None, log=print, stop_after_stage: int | None = None,
          algorithm: str = "qmix", threads: int = 4, progress_every: int = 0,
          episodes_jsonl: str | Path | None = None) -> dict:
    """algo_cfg: a config dataclass (QMixConfig / COMAConfig / MAPPOConfig) or a dict of its fields.
    progress_every: log a summary of the last N training episodes every N episodes (0 = off).
    episodes_jsonl: append one JSON line per training episode / validation to this file (relative to out_dir)."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    cur = curriculum or default_curriculum()
    probe = make_env(cur[0])
    if resume:
        ck = read_checkpoint(resume, probe.spec())
        algorithm = ck["algorithm"]
        learner, ck = learner_class(algorithm).load(resume, probe.spec())
        st = TrainState(**{k: v for k, v in ck["train_state"].items() if k in TrainState.__dataclass_fields__})
        st.algorithm = algorithm
        log(f"resumed {algorithm} from {resume}: stage {st.stage_index}, episode {st.total_episodes}, "
            f"env steps {st.env_steps}")
    else:
        if algo_cfg is not None and not isinstance(algo_cfg, dict):
            algorithm = {"QMixConfig": "qmix", "COMAConfig": "coma", "MAPPOConfig": "mappo"}[type(algo_cfg).__name__]
            d = {k: v for k, v in asdict(algo_cfg).items() if k not in ("seed", "threads")}
            seed = algo_cfg.seed if seed is None else seed
            threads = algo_cfg.threads
        else:
            d = dict(algo_cfg or {})
        learner = make_learner(algorithm, probe.spec(), d, seed=seed, threads=threads)
        st = TrainState(seed=seed, algorithm=algorithm)
    rng = np.random.default_rng(seed + st.total_episodes)
    jl = None
    if episodes_jsonl:
        jp = Path(episodes_jsonl)
        jl = (jp if jp.is_absolute() else out / jp).open("a", encoding="utf-8")

    def jsonl(rec):
        if jl is not None:
            rec = {k: (None if isinstance(v, float) and not np.isfinite(v) else v) for k, v in rec.items()}
            jl.write(json.dumps(rec, default=str) + "\n")  # NaN (e.g. MAPPO has no epsilon) -> null: valid JSON
            jl.flush()

    t_progress = time.time()
    t_start = time.time() - st.wall_s
    (out / "curriculum.json").write_text(json.dumps({"algorithm": algorithm, "stages": [asdict(s) for s in cur],
                                                     "algo_config": asdict(learner.cfg), "compute": compute_env(),
                                                     "model_size": learner.model_size()},
                                                    indent=2, default=str), encoding="utf-8")

    def save(tag):
        env_cfg = make_env(cur[min(st.stage_index, len(cur) - 1)]).cfg.to_dict()
        st.wall_s = time.time() - t_start
        p = learner.save(out / f"{tag}.pt", env_cfg, asdict(st), st.evals)
        (out / "metrics.json").write_text(json.dumps({"algorithm": algorithm, "evals": st.evals,
                                                      "stage_results": st.stage_results, "history": st.history,
                                                      "env_steps": st.env_steps, "updates": learner.updates,
                                                      "wall_s": round(st.wall_s, 1), "compute": compute_env(),
                                                      "model_size": learner.model_size()},
                                                     indent=1, default=str), encoding="utf-8")
        return p

    def budget_left(stage):
        if st.stage_episode >= stage.max_episodes:
            return False
        return stage.max_env_steps is None or st.stage_env_steps < stage.max_env_steps

    while st.stage_index < len(cur):
        stage = cur[st.stage_index]
        env, mc = make_env(stage), mission_cfg(stage)
        if st.stage_episode == 0 and stage.eps_restart is not None:
            learner.set_exploration(stage.eps_restart)
        passed = False
        log(f"== {algorithm} {stage.name}: up to {stage.max_episodes} episodes"
            + (f" / {stage.max_env_steps} env steps" if stage.max_env_steps else "")
            + f", pass at success >= {stage.pass_success}")
        next_eval = (st.stage_episode // stage.eval_every + 1) * stage.eval_every
        while budget_left(stage):
            s = int(rng.integers(0, TRAIN_SAMPLE_MAX))
            m = collect_episode(env, learner, generate_mission(s, mc), s)
            st.stage_episode += 1
            st.total_episodes += 1
            st.stage_env_steps += m["ticks"]
            st.env_steps += m["ticks"]
            st.history.append({"ep": st.total_episodes, "stage": st.stage_index, "ret": m["team_return"],
                               "succ": m["success"], "goals": m["goals_reached"], "coll": m["collisions"],
                               "ticks": m["ticks"], "env_steps": st.env_steps,
                               "eps": round(getattr(learner, "epsilon", float("nan")), 3),
                               "loss": m.get("upd_loss"), "vetoed": m["interventions_on_proposals"]})
            jsonl({"type": "episode", "algorithm": algorithm, "stage_name": stage.name,
                   "stage_episode": st.stage_episode, "t": round(time.time() - t_start, 1), **st.history[-1]})
            if progress_every and st.stage_episode % progress_every == 0:
                r = st.history[-progress_every:]
                losses = [h["loss"] for h in r if isinstance(h["loss"], (int, float))]
                now = time.time()
                log(f"[{algorithm} {stage.name} ep {st.stage_episode}/{stage.max_episodes} env {st.env_steps}] "
                    f"train last {len(r)}: ret {np.mean([h['ret'] for h in r]):.1f} "
                    f"succ {np.mean([bool(h['succ']) for h in r]):.2f} goals {np.mean([h['goals'] for h in r]):.2f} "
                    f"coll/ep {np.mean([h['coll'] for h in r]):.2f} ticks {np.mean([h['ticks'] for h in r]):.0f} "
                    f"loss {f'{np.mean(losses):.4g}' if losses else '-'} updates {learner.updates} "
                    f"| {len(r) / max(now - t_progress, 1e-9):.2f} ep/s t {now - t_start:.0f}s")
                t_progress = now
            if st.stage_episode >= next_eval or not budget_left(stage):
                next_eval = st.stage_episode + stage.eval_every
                v = validate(learner, stage, stage.eval_episodes)
                rec = {"stage": stage.name, "stage_episode": st.stage_episode, "total_episodes": st.total_episodes,
                       "env_steps": st.env_steps, "steps": learner.steps, "updates": learner.updates,
                       "wall_s": round(time.time() - t_start, 1), **v}
                st.evals.append(rec)
                jsonl({"type": "validation", "algorithm": algorithm, **rec})
                recent = st.history[-stage.eval_every:]
                log(f"[{algorithm} {stage.name} ep {st.stage_episode} env {st.env_steps}] val success "
                    f"{v['success_rate']} goals {v['goal_rate']} coll/ep "
                    f"{v['collisions']['mean'] if v['collisions'] else None} | train ret "
                    f"{np.mean([h['ret'] for h in recent]):.1f} updates {learner.updates} t {time.time() - t_start:.0f}s")
                save("latest")
                if v["success_rate"] >= stage.pass_success:
                    passed = True
                    if stage.stop_on_pass:
                        break
        st.stage_results.append({"stage": stage.name, "episodes": st.stage_episode, "env_steps": st.stage_env_steps,
                                 "passed": passed, "pass_success": stage.pass_success,
                                 "final_validation": st.evals[-1] if st.evals else None})
        save(f"{stage.name}")
        jsonl({"type": "stage_end", "algorithm": algorithm, **st.stage_results[-1]})
        log(f"== {algorithm} {stage.name} {'PASSED' if passed else 'NOT passed'} (budget used: {st.stage_episode} "
            f"episodes, {st.stage_env_steps} env steps)")
        st.stage_index += 1
        st.stage_episode = 0
        st.stage_env_steps = 0
        if stop_after_stage is not None and st.stage_index > stop_after_stage:
            break
    final = save("final")
    if jl is not None:
        jl.close()
    return {"algorithm": algorithm, "checkpoint": str(final), "stage_results": st.stage_results,
            "episodes": st.total_episodes, "env_steps": st.env_steps, "steps": learner.steps,
            "updates": learner.updates, "wall_s": round(time.time() - t_start, 1)}


__all__ = ["train", "StageConfig", "LogConfig", "default_curriculum", "comparison_curriculum", "collect_episode", "validate",
           "load_training_config", "training_config_template", "make_env", "TrainState", "ALGORITHMS"]

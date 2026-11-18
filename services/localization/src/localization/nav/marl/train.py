"""QMIX training with a 4-stage curriculum, validation, checkpoints and resume. Simulation only.

    stage 1  1 robot, small fields, few obstacles, blueprint complete            -> single-robot goal reaching
    stage 2  4 robots, blueprint complete (no hidden obstacles), own goals each    -> joint goal completion
    stage 3  4 robots, hidden obstacles, partial observation, shared world model   -> sharing obstacle information
    stage 4  + dynamic obstacles, goal changes, comm delay, localization dropouts, observation noise
A stage is passed when the greedy policy's success rate on its validation missions reaches `pass_success`, or after
`max_episodes` (then the next stage starts anyway and the report says the threshold was NOT met).

Seeds: training missions come from TRAIN_SEEDS, validation from a separate block of the training range
(VALIDATION_BASE...), final evaluation (evaluate.py) from EVAL_SEEDS: three disjoint sets.
Replay buffer contents are not saved; a resumed run refills the buffer.
"""

from __future__ import annotations

import json
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from ..controllers import MARLNavigationController
from ..episode import run_episode, summarize
from ..mission import MissionConfig, generate_mission
from .env import EnvConfig, MultiRobotNavEnv
from .qmix import LearnerPolicy, QMixConfig, QMIXLearner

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
    eps_restart: float | None = None  # epsilon when the stage starts (None = keep decaying)
    stop_on_pass: bool = True  # False: keep training for the whole budget even after the threshold is reached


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
        StageConfig("stage4_dynamic_noisy", {"knowledge": "shared", "max_ticks": 400, "dynamic_obstacles": (0, 2),
                                             "comm_delay_ticks": 1, "loc_dropout_prob": 0.005,
                                             "obs_false_occupied": 0.002, "obs_missed_occupied": 0.02,
                                             "goal_change_prob": 0.3},
                    {"n_robots": 4, "n_hidden": (0, 2)}, e(400), 0.4, eval_every=e(50), eps_restart=0.15),
    ]


# ============================================================================================ config files
CONFIG_FORMAT = "dogistics-qmix-train.v1"


def _tuples(d: dict) -> dict:
    return {k: tuple(v) if isinstance(v, list) else v for k, v in d.items()}


def _check_keys(where: str, d: dict, allowed) -> None:
    bad = sorted(set(d) - set(allowed))
    if bad:
        raise ValueError(f"{where}: unknown key(s) {bad}; allowed: {sorted(allowed)}")


def training_config_template(episodes=(2000, 4000, 3000, 2000), max_ticks=(400, 600, 600, 600)) -> dict:
    """A config file you can edit and pass to `train-marl --config`. Default = longer than the 11-19 run:
    4-5x the episodes and 1.5x the episode length (stage 1: 200 s, stages 2-4: 300 s of simulated time)."""
    cur = default_curriculum()
    for st, n, mt in zip(cur, episodes, max_ticks):
        st.max_episodes = n
        st.env = {**st.env, "max_ticks": mt}
        st.eval_every = 100
    return {
        "format": CONFIG_FORMAT,
        "note": "Edit freely. stages[].env -> EnvConfig, stages[].mission -> MissionConfig, qmix -> QMixConfig "
                "(see nav/marl/env.py, nav/mission.py, nav/marl/qmix.py). Unknown keys are rejected.",
        "seed": 0,
        "threads": 4,
        "out": None,
        "qmix": {**asdict(QMixConfig()), "eps_decay_steps": 300_000, "buffer_size": 50_000},
        "motion": motion_block(),
        "stages": [asdict(s) for s in cur],
    }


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


def load_training_config(path: str | Path) -> dict:
    """-> {"curriculum": [StageConfig], "qmix": QMixConfig, "seed", "threads", "out", "raw"}; strict validation."""
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    if raw.get("format") != CONFIG_FORMAT:
        raise ValueError(f"{path}: format must be {CONFIG_FORMAT!r}")
    _check_keys("config", raw, {"format", "note", "seed", "threads", "out", "qmix", "motion", "stages"})
    motion = {k: v for k, v in (raw.get("motion") or {}).items() if not k.startswith("_")}
    if motion:
        from ..motion import MotionConfig

        _check_keys("motion", motion, {"actions", "forward_speed_mps", "backward_speed_mps", "turn_rate_left_dps",
                                       "turn_rate_right_dps", "settle_s", "stop_hold_s", "noise"})
        MotionConfig.from_dict(motion)  # validate now
    q = raw.get("qmix") or {}
    _check_keys("qmix", q, QMixConfig.__dataclass_fields__)
    qc = QMixConfig(**{**_tuples(q), "seed": int(raw.get("seed", q.get("seed", 0)))})
    stages = []
    for i, sd in enumerate(raw.get("stages") or []):
        _check_keys(f"stages[{i}]", sd, StageConfig.__dataclass_fields__)
        env, mis = sd.get("env") or {}, sd.get("mission") or {}
        _check_keys(f"stages[{i}].env", env, EnvConfig.__dataclass_fields__)
        _check_keys(f"stages[{i}].mission", mis, MissionConfig.__dataclass_fields__)
        if motion and "motion" not in env:
            env = {**env, "motion": motion}
        st = StageConfig(**{**sd, "env": _tuples(env), "mission": _tuples(mis)})
        if st.max_episodes < 1 or not 0 < st.pass_success <= 1.0 or st.eval_every < 1 or st.eval_episodes < 1:
            raise ValueError(f"stages[{i}] ({st.name}): max_episodes / eval_every / eval_episodes >= 1, "
                             "0 < pass_success <= 1")
        EnvConfig(**st.env), MissionConfig(**st.mission)  # build once: type errors surface now, not hours later
        stages.append(st)
    if not stages:
        raise ValueError(f"{path}: no stages")
    names = [s.name for s in stages]
    if len(set(names)) != len(names):
        raise ValueError("stage names must be unique (they name the checkpoints)")
    return {"curriculum": stages, "qmix": qc, "seed": qc.seed, "threads": int(raw.get("threads", qc.threads)),
            "out": raw.get("out"), "raw": raw}


def make_env(stage: StageConfig) -> MultiRobotNavEnv:
    return MultiRobotNavEnv(EnvConfig(**stage.env))  # EnvConfig turns a motion / reward dict into typed configs


def mission_cfg(stage: StageConfig) -> MissionConfig:
    return MissionConfig(**stage.mission)


def collect_episode(env: MultiRobotNavEnv, learner: QMIXLearner, mission, seed: int, explore: bool = True,
                    train: bool = True) -> dict:
    """One episode with the learner's agents; semi-MDP transitions at decision ticks go to the replay buffer."""
    g = learner.cfg.gamma
    obs, info = env.reset(seed=seed, options={"mission": mission})
    agents = env.possible_agents
    pending, R, k, ret, losses = None, 0.0, 0, 0.0, []

    def pack():
        O = np.stack([obs[a] for a in agents])
        M = np.stack([info[a]["action_mask"] for a in agents])
        act = np.array([info[a]["active"] for a in agents])
        return O, env.state(), M, act

    while True:
        if any(info[a]["needs_decision"] for a in agents):
            O, S, M, act = pack()
            if pending is not None and train:
                learner.buffer.add(*pending, R, g ** k, O, S, M, 0.0)
            a = learner.act(O, M, explore)
            pending = (O, S, a, M, act)
            R, k = 0.0, 0
            learner.steps += 1
            if train and learner.steps % learner.cfg.update_every == 0:
                loss = learner.update()
                if loss is not None:
                    losses.append(loss)
            acts = {agents[i]: int(a[i]) for i in range(len(agents)) if info[agents[i]]["needs_decision"]}
        else:
            acts = {}
        obs, rew, term, trunc, info = env.step(acts)
        r = env.team_reward
        R += (g ** k) * r
        k += 1
        ret += r
        if any(term.values()) or any(trunc.values()):
            if pending is not None and train:
                O, S, M, act = pack()
                learner.buffer.add(*pending, R, g ** k, O, S, M, 1.0 if any(term.values()) else 0.0)
            break
    m = env.metrics()
    m.update(team_return=round(ret, 3), mean_loss=None if not losses else round(float(np.mean(losses)), 5))
    return m


def validate(learner: QMIXLearner, stage: StageConfig, n: int, base: int = VALIDATION_BASE) -> dict:
    env = make_env(stage)
    ctl = MARLNavigationController(None, policy=LearnerPolicy(learner), encoder=env.encoder)
    mc = mission_cfg(stage)
    res = [run_episode(env, ctl, generate_mission(base + i, mc), seed=base + i) for i in range(n)]
    return summarize(res)


@dataclass
class TrainState:
    stage_index: int = 0
    stage_episode: int = 0
    total_episodes: int = 0
    stage_results: list = field(default_factory=list)
    history: list = field(default_factory=list)  # per-episode summaries (compact)
    evals: list = field(default_factory=list)
    wall_s: float = 0.0
    seed: int = 0


def train(out_dir: str | Path, curriculum: list[StageConfig] | None = None, qcfg: QMixConfig | None = None,
          seed: int = 0, resume: str | Path | None = None, log=print, stop_after_stage: int | None = None) -> dict:
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    cur = curriculum or default_curriculum()
    probe = make_env(cur[0])
    if resume:
        learner, ck = QMIXLearner.load(resume, probe.spec())
        st = TrainState(**{k: v for k, v in ck["train_state"].items() if k in TrainState.__dataclass_fields__})
        log(f"resumed from {resume}: stage {st.stage_index}, episode {st.total_episodes}, steps {learner.steps}")
    else:
        learner = QMIXLearner(probe.spec(), qcfg or QMixConfig(seed=seed))
        st = TrainState(seed=seed)
    rng = np.random.default_rng(seed + st.total_episodes)
    t_start = time.time() - st.wall_s
    (out / "curriculum.json").write_text(json.dumps([asdict(s) for s in cur], indent=2, default=str), encoding="utf-8")

    def save(tag):
        env_cfg = make_env(cur[min(st.stage_index, len(cur) - 1)]).cfg.to_dict()
        st.wall_s = time.time() - t_start
        p = learner.save(out / f"{tag}.pt", env_cfg, asdict(st), st.evals)
        (out / "metrics.json").write_text(json.dumps({"evals": st.evals, "stage_results": st.stage_results,
                                                      "history": st.history}, indent=1, default=str), encoding="utf-8")
        return p

    while st.stage_index < len(cur):
        stage = cur[st.stage_index]
        env, mc = make_env(stage), mission_cfg(stage)
        if st.stage_episode == 0 and stage.eps_restart is not None:
            c = learner.cfg
            frac = (c.eps_start - stage.eps_restart) / max(1e-9, c.eps_start - c.eps_end)
            learner.steps = min(learner.steps, int(frac * c.eps_decay_steps))
        passed = False
        log(f"== {stage.name}: up to {stage.max_episodes} episodes, pass at success >= {stage.pass_success}")
        while st.stage_episode < stage.max_episodes:
            s = int(rng.integers(0, TRAIN_SAMPLE_MAX))
            m = collect_episode(env, learner, generate_mission(s, mc), s)
            st.stage_episode += 1
            st.total_episodes += 1
            st.history.append({"ep": st.total_episodes, "stage": st.stage_index, "ret": m["team_return"],
                               "succ": m["success"], "goals": m["goals_reached"], "coll": m["collisions"],
                               "ticks": m["ticks"], "eps": round(learner.epsilon, 3), "loss": m["mean_loss"]})
            if st.stage_episode % stage.eval_every == 0 or st.stage_episode == stage.max_episodes:
                v = validate(learner, stage, stage.eval_episodes)
                rec = {"stage": stage.name, "stage_episode": st.stage_episode, "total_episodes": st.total_episodes,
                       "steps": learner.steps, "updates": learner.updates, "epsilon": round(learner.epsilon, 3),
                       "wall_s": round(time.time() - t_start, 1), **v}
                st.evals.append(rec)
                recent = st.history[-stage.eval_every:]
                log(f"[{stage.name} ep {st.stage_episode}] val success {v['success_rate']} goals {v['goal_rate']} "
                    f"coll/ep {v['collisions']['mean'] if v['collisions'] else None} | train ret "
                    f"{np.mean([h['ret'] for h in recent]):.1f} eps {learner.epsilon:.2f} "
                    f"updates {learner.updates} t {time.time() - t_start:.0f}s")
                save("latest")
                if v["success_rate"] >= stage.pass_success:
                    passed = True
                    if stage.stop_on_pass:
                        break
        st.stage_results.append({"stage": stage.name, "episodes": st.stage_episode, "passed": passed,
                                 "pass_success": stage.pass_success,
                                 "final_validation": st.evals[-1] if st.evals else None})
        save(f"{stage.name}")
        log(f"== {stage.name} {'PASSED' if passed else 'NOT passed (episode budget used up)'}")
        st.stage_index += 1
        st.stage_episode = 0
        if stop_after_stage is not None and st.stage_index > stop_after_stage:
            break
    final = save("final")
    return {"checkpoint": str(final), "stage_results": st.stage_results, "episodes": st.total_episodes,
            "steps": learner.steps, "updates": learner.updates, "wall_s": round(time.time() - t_start, 1)}

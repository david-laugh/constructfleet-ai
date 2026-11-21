"""Part B navigation foundation CLI (host run: cd services/localization; PYTHONPATH=src python -m localization.nav ...)

    build-map   <blueprint.json> [--out DIR] [--resolution 0.05]      grid JSON + PNG, round-trip verified
    replay-slam <slam run dir> --blueprint <bp.json> [--robot-id ID]   saved stella_vslam frames -> RobotPose stream
                [--initial-pose x,y,yaw_deg] [--scale M_PER_UNIT]      (operator anchor / scale: TEST ONLY, labelled)
    fleet-check [--config-dir DIR]                                     common / per-robot config validation
    demo-loopback                                                      blueprint -> grid -> pose -> nav request over the
                                                                       in-process fake broker (no network)
    serve-mqtt  --host H [--port P] [--secrets] [--blueprint F]        run the MQTT node against a real broker
    simulate [--navigation-mode astar|marl|astar,marl] [--checkpoint P] [--mission demo|random]  one mission, viewer
    evaluate-nav [--modes astar,marl] --checkpoint P [...] [--episodes N]   A* vs MARL, unseen missions
    train-marl [--algorithm qmix|coma|mappo] [--config F] [--budget comparison] [--seed N] [--resume CKPT]
    sim-shared-world [--seed N] [--out DIR]                            4 virtual robots: A* + local observations +
                                                                       shared world model + re-planning (scenarios
                                                                       A-D, loopback bus, SIMULATED poses), PNG/HTML
"""

from __future__ import annotations

import argparse
import collections
import json
import math
import sys
import time
from pathlib import Path

from localization.common import utc_iso

from . import messages as M
from .fleet import load_fleet
from .grid import GridConfig, NavGrid
from .localization import LocConfig
from .mqtt_node import LoopbackBroker, NavMqttNode, PahoTransport
from .service import NavigationFoundation

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / "data" / "outputs" / "nav"


class SimClock:
    def __init__(self, t: float):
        self.t = t

    def __call__(self) -> float:
        return self.t


def cmd_build_map(a) -> int:
    nav = NavigationFoundation(GridConfig(resolution_m=a.resolution))
    bp = nav.load_blueprint(a.blueprint)
    g = nav.build_occupancy_map(bp)
    out = Path(a.out or OUT / f"map_{bp.map_id}_v{bp.map_version}")
    gp = g.save(out / "navgrid.json")
    NavGrid.load(gp)  # round trip + consistency check (raises on mismatch)
    poses = {s.robot_id: (s.x, s.y, s.yaw) for s in bp.robot_starts}
    png = g.render_png(out / "navgrid.png", poses=poses)
    print(json.dumps({"blueprint": bp.summary(), "grid": {**g.version(), "size": [g.ny, g.nx],
                      "counts": g.counts(), "config": g.cfg.to_dict()},
                      "starts": {s.robot_id: g.class_at(s.x, s.y) for s in bp.robot_starts},
                      "files": [str(gp), str(png)],
                      "note": "robot markers = PLANNED start spots from the blueprint, not localization"},
                     indent=2, ensure_ascii=False))
    return 0


def cmd_replay_slam(a) -> int:
    run = Path(a.run_dir)
    frames = [json.loads(l) for l in (run / "frames.jsonl").read_text(encoding="utf-8").splitlines() if l.strip()]
    meta = json.loads((run / "run.json").read_text(encoding="utf-8")) if (run / "run.json").is_file() else {}
    base = time.time() - (frames[-1]["ts"] if frames else 0) - 1.0
    clock = SimClock(base)
    nav = NavigationFoundation(loc_cfg=LocConfig(allow_operator_initial_pose=a.initial_pose is not None), clock=clock)
    nav.build_occupancy_map(nav.load_blueprint(a.blueprint))
    out = Path(a.out or OUT / f"replay_{run.name}")
    out.mkdir(parents=True, exist_ok=True)
    counts, reasons = collections.Counter(), collections.Counter()
    anchored = False
    with (out / "poses.jsonl").open("w", encoding="utf-8") as fh:
        for rec in frames:
            clock.t = base + float(rec["ts"])
            res = nav.feed_slam_frame(a.robot_id, rec, stamp=clock.t, timestamp_basis="replay")
            if a.initial_pose and not anchored and rec.get("state") == "Tracking":
                x, y, yd = (float(v) for v in a.initial_pose.split(","))
                kw = {}
                if a.scale:
                    kw = {"scale_m_per_unit": a.scale, "scale_status": "estimated",
                          "scale_source": "CLI --scale (operator supplied, not measured in this run)"}
                nav.set_initial_pose(a.robot_id, x, y, math.radians(yd), **kw)
                nav.feed_slam_frame(a.robot_id, rec, stamp=clock.t, timestamp_basis="replay")
                anchored = True
            msg = M.robot_pose_message(nav.get_robot_pose(a.robot_id))
            counts[msg["localization_status"]] += 1
            reasons[msg["status_reason"]] += 1
            fh.write(json.dumps({"seq": rec.get("seq"), "engine_state": rec.get("state"), "accepted": res["accepted"],
                                 "pose": msg}) + "\n")
    summary = {"run": run.name, "source": (meta.get("source") or {}).get("kind"), "frames": len(frames),
               "engine_states": dict(collections.Counter(r.get("state") for r in frames)),
               "localization_status": dict(counts), "reasons": dict(reasons.most_common(6)),
               "initial_pose": a.initial_pose, "scale": a.scale,
               "label": "REPLAY of saved SLAM output; operator anchor / scale are test inputs, not measurements",
               "final": nav.get_localization_status(a.robot_id), "file": str(out / "poses.jsonl")}
    (out / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0


def cmd_fleet_check(a) -> int:
    f = load_fleet(a.config_dir, repo_data_dir=ROOT / "data")
    print(json.dumps(f.report(), indent=2, ensure_ascii=False))
    return 1 if f.errors else 0


def cmd_demo_loopback(a) -> int:
    """Everything over the fake broker: what Part A / C / D would see. Pose values are SIMULATED (labelled)."""
    br = LoopbackBroker()
    nav = NavigationFoundation(loc_cfg=LocConfig(allow_operator_initial_pose=True))
    node = NavMqttNode(nav, br.client())
    dash = br.client()
    bp = json.loads(Path(a.blueprint).read_text(encoding="utf-8"))
    dash.publish(M.T_BLUEPRINT, json.dumps(bp), 1, True)
    rid = "mechdog-01"
    from .frames import Pose2D
    from .localization import MapPoseObservation
    print("before any pose input :", json.dumps(nav.publish_robot_pose(rid), ensure_ascii=False))
    nav.update_robot_pose(MapPoseObservation(rid, time.time(), Pose2D(0.6, 0.2, math.pi / 2), bp["map_id"],
                                             bp["map_version"], source="simulated", timestamp_basis="simulated"))
    print("simulated pose        :", json.dumps(nav.publish_robot_pose(rid), ensure_ascii=False))
    dash.publish(M.T_NAV_REQUEST.format(robot_id=rid), json.dumps(
        {"request_id": "req-1", "goal": {"map_id": bp["map_id"], "x_m": 2.5, "y_m": 2.6}}), 1, False)
    print("nav status            :", json.dumps(br.messages(M.T_NAV_STATUS.format(robot_id=rid))[-1],
                                                ensure_ascii=False))
    print("topics seen           :", sorted({t for t, _ in br.log}))
    print("node errors           :", node.errors)
    return 0


def cmd_serve_mqtt(a) -> int:
    user = pw = None
    if a.secrets:
        from localization.robot.mqtt_link import load_mqtt_secrets
        s = load_mqtt_secrets()["pc"]
        user, pw = s["user"], s["password"]
    nav = NavigationFoundation(loc_cfg=LocConfig())
    tr = PahoTransport(a.host, a.port, user, pw)
    node = NavMqttNode(nav, tr, pose_rate_hz=a.rate)
    if a.blueprint:
        tr.publish(M.T_BLUEPRINT, Path(a.blueprint).read_text(encoding="utf-8"), 1, True)
    node.start(a.robot)
    print(f"{utc_iso(time.time())} nav node on {a.host}:{a.port}; Ctrl+C to stop", flush=True)
    try:
        while True:
            time.sleep(5)
            if node.errors:
                print("errors:", node.errors[-3:], flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        tr.close()
    return 0


def _plan_summary(r) -> dict:
    d = r.to_dict()
    return {k: d[k] for k in ("ok", "error_code", "reason", "length_m", "cost", "expanded", "planner",
                              "grid_cells", "map_version", "waypoints_m")}


def cmd_sim_shared_world(a) -> int:
    from . import scenarios as S
    from .sim_viz import write_frames, write_html

    out = Path(a.out or OUT / f"shared_world_{time.strftime('%Y%m%dT%H%M%S')}")
    out.mkdir(parents=True, exist_ok=True)
    res = S.run_all(a.seed)
    A, B, C, D = res["A"], res["B"], res["C"], res["D"]
    a_png = A["grid"].render_png(out / "A_single_astar.png", poses={"mechdog-01": A["start"]},
                                 path_xy=A["plan_with_box"].waypoints)
    steps = [{"title": "A. single-robot A*", "png": a_png,
              "caption": "dog1 start spot -> zone C on the blueprint grid + a known box (operator obstacle). "
                         f"length {A['plan_with_box'].length_m:.2f} m, {A['plan_with_box'].expanded} nodes expanded."}]
    for key, r in (("B", B), ("C", C), ("D", D)):
        sim = r["sim"]
        pngs = write_frames(sim.frames, sim.world.base, sim.sensor, out, key)
        steps += [{"title": f.title, "caption": f.caption, "png": p} for f, p in zip(sim.frames, pngs)]
    rp = C["replan"]
    summary = {
        "label": "PC SIMULATION: simulated poses, simulated sensor on a simulated ground truth; no robot moved",
        "sensor": B["sim"].sensor.provenance(), "fusion_policy": B["sim"].world.world_message()["policy"],
        "A": {"start": A["start"], "goal": A["goal"], "blueprint_only": _plan_summary(A["plan_blueprint_only"]),
              "with_box": _plan_summary(A["plan_with_box"]), "with_box_blocked_samples": A["with_box_hits_blocked"],
              "old_path_samples_in_box": A["plain_hits_box_now"], "turns": A["plan_with_box"].turns},
        "B": {"seed": B["seed"], "poses": B["poses"], "placement_problems": B["placement_problems"],
              "per_robot": B["per_robot"], "shared_counts": B["shared_counts"],
              "shared_map_version": B["shared_map_version"], "observation_messages": B["messages_on_bus"],
              "world_counters": B["world_counters"]},
        "C": {"poses": S.C_POSES, "goal": C["goal"], "dog2_saw_box_itself": C["dog2_saw_box_itself"],
              "dog2_local_unknown_box_cells": f"{C['dog2_local_box_cells_unknown']}/{C['box_cells']}",
              "shared_map_version": [C["shared_version_before"], C["shared_version_after"]],
              "before": {**_plan_summary(C["before"]), **C["before_truth"]},
              "after": {**_plan_summary(C["after"]), **(C["after_truth"] or {})},
              "replan_trigger": rp.trigger if rp else None, "blocked_cells": rp.blocked_cells if rp else None,
              "central_plan_length_m": C["central_plan"].length_m,
              "world_events": [e["event"] for e in C["events"]]},
        "D": {"conflict_cells": D["conflict_cells"], "blocked_in_planning": D["blocked_in_planning"],
              "after_one_reobservation": D["conflicts_after_one_reobs"],
              "after_two_reobservations": D["conflicts_after_two_reobs"], "conflicts": D["conflicts"][:3]},
    }
    (out / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False, default=str), encoding="utf-8")
    page = write_html(steps, summary, out / "index.html")
    print(json.dumps({"out": str(out), "html": str(page), "A_len": summary["A"]["with_box"]["length_m"],
                      "B_problems": B["placement_problems"], "C_before": summary["C"]["before"]["length_m"],
                      "C_after": summary["C"]["after"]["length_m"],
                      "C_truth_collision_before_after": [summary["C"]["before"]["collision_free_in_truth"],
                                                         summary["C"]["after"].get("collision_free_in_truth")],
                      "D": [D["conflict_cells"], D["conflicts_after_two_reobs"]]}, indent=2, default=str))
    return 0


def cmd_train_marl(a) -> int:
    from .marl.train import (LogConfig, comparison_curriculum, default_curriculum, load_training_config, train,
                             training_config_template)

    if a.write_config:
        p = Path(a.write_config)
        if p.exists() and not a.force:
            raise ValueError(f"{p} exists (use --force to overwrite)")
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(training_config_template(a.algorithm or "qmix"), indent=2, ensure_ascii=False) + "\n",
                     encoding="utf-8")
        print(f"wrote training config template {p} (edit it, then: train-marl --config {p})")
        return 0
    if a.config:
        tc = load_training_config(a.config)
        algo = a.algorithm or tc["algorithm"]
        cur, acfg = tc["curriculum"], (tc["algo_config"] if algo == tc["algorithm"] else
                                       {k: v for k, v in (tc["raw"].get(algo) or {}).items()
                                        if k not in ("seed", "threads")})
        seed = a.seed if a.seed is not None else tc["seed"]
        threads = a.threads or tc["threads"]
        out = Path(a.out or tc["out"] or OUT / "marl" / f"{Path(a.config).stem}_{algo}_seed{seed}")
        log_cfg = tc["log"]
    else:
        algo = a.algorithm or "qmix"
        seed = a.seed if a.seed is not None else 0
        threads = a.threads or 4
        cur, acfg = (comparison_curriculum() if a.budget == "comparison" else default_curriculum()), {}
        out = Path(a.out or OUT / "marl" / f"{a.budget}_{algo}_seed{seed}")
        log_cfg = LogConfig()
    if a.log_file is not None:
        log_cfg.file = a.log_file or None
    if a.progress_every is not None:
        log_cfg.progress_every = max(0, a.progress_every)
    if a.episodes_jsonl is not None:
        log_cfg.episodes_jsonl = a.episodes_jsonl or None
    if a.scale != 1.0:
        for st in cur:
            st.max_episodes = max(1, int(st.max_episodes * a.scale))
            st.eval_every = max(1, int(st.eval_every * a.scale))
    if a.stages:
        keep = [int(x) for x in a.stages.split(",")]
        cur = [s for i, s in enumerate(cur, 1) if i in keep]
    plan = " / ".join(f"{s.name}: " + (f"{s.max_env_steps} env steps" if s.max_env_steps else f"{s.max_episodes} ep")
                      + f" x <= {s.env.get('max_ticks', 600)} ticks" for s in cur)
    out.mkdir(parents=True, exist_ok=True)
    log_fh = None
    if log_cfg.file:
        lp = Path(log_cfg.file)
        log_fh = (lp if lp.is_absolute() else out / lp).open("a", encoding="utf-8")

    def log(msg):
        line = f"{utc_iso(time.time())} {msg}"
        print(line, flush=True)
        if log_fh is not None:
            log_fh.write(line + "\n")
            log_fh.flush()

    log(f"train-marl: {algo} seed {seed}, out {out}" + (f", config {a.config}" if a.config else "")
        + (f", resume {a.resume}" if a.resume else "") + f"\n  {plan}")
    log(f"logging: file {log_cfg.file}, progress every {log_cfg.progress_every} ep, "
        f"episodes {log_cfg.episodes_jsonl}")
    try:
        res = train(out, cur, acfg, seed=seed, resume=a.resume, algorithm=algo, threads=threads, log=log,
                    progress_every=log_cfg.progress_every, episodes_jsonl=log_cfg.episodes_jsonl)
        log("finished:\n" + json.dumps(res, indent=2, default=str))
    except BaseException as e:  # KeyboardInterrupt too: the log shows where / why the run stopped
        import traceback

        log(f"STOPPED: {type(e).__name__}: {e}\n" + traceback.format_exc()
            + f"  (continue with --resume {out / 'latest.pt'} if it exists)")
        raise
    finally:
        if log_fh is not None:
            log_fh.close()
    return 0


NAV_CONFIG = ROOT / "config" / "navigation" / "navigation.v1.json"


def _nav_config(path) -> dict:
    p = Path(path) if path else NAV_CONFIG
    return json.loads(p.read_text(encoding="utf-8")) if p.is_file() else {}


def cmd_simulate(a) -> int:
    """One mission in one or more navigation modes (same mission / env / safety), episode viewer HTML."""
    from .controllers import make_controller
    from .episode import run_episode
    from .episode_viz import frames_b64, write_compare_html
    from .evaluate import SCENARIOS
    from .marl.env import EnvConfig, MultiRobotNavEnv
    from .mission import EVAL_SEEDS, MissionConfig, demo_mission, generate_mission

    cfg = _nav_config(a.config)
    marl_cfg = cfg.get("marl") or {}
    modes = (a.navigation_mode or cfg.get("default_mode") or "astar").split(",")
    cks = a.checkpoint or ([marl_cfg["checkpoint"]] if marl_cfg.get("checkpoint") else [None])
    # the config's algorithm belongs to the config's checkpoint; CLI checkpoints use their own recorded algorithm
    # unless --marl-algorithm is given (then it must match)
    algo_src = a.marl_algorithm or (marl_cfg.get("algorithm") if not a.checkpoint and marl_cfg.get("checkpoint") else None)
    algos = algo_src.split(",") if algo_src else []
    if "astar" in modes and a.marl_algorithm and modes == ["astar"]:
        raise ValueError("--marl-algorithm only applies to --navigation-mode marl")
    if algos and len(algos) not in (1, len(cks)):
        raise ValueError("--marl-algorithm: give one algorithm, or one per --checkpoint (comma list, same order)")
    fallback = a.fallback if a.fallback is not None else cfg.get("fallback")
    runs_plan = [("astar", None, None)] if "astar" in modes else []
    if "marl" in modes:
        for i, ck in enumerate(cks):
            runs_plan.append(("marl", ck, (algos[i] if len(algos) == len(cks) else algos[0]) if algos else None))
    for m in modes:
        if m not in ("astar", "marl"):
            raise ValueError(f"unknown navigation mode {m!r}: choose one of astar, marl")
    env_over, mc = SCENARIOS[a.scenario]
    if a.mission == "demo":
        mission = demo_mission()
    else:
        mission = generate_mission(EVAL_SEEDS.start + a.seed, MissionConfig(**(mc or {})))
    out = Path(a.out or OUT / f"simulate_{mission.mission_id}_{'-'.join(modes)}")
    runs, summary = [], {"label": "PC SIMULATION ONLY: simulated poses / sensors / ground truth, no robot moved",
                         "mission": mission.mission_id, "scenario": a.scenario, "env": env_over, "modes": {}}
    for mode, ck, algo in runs_plan:
        env = MultiRobotNavEnv(EnvConfig(**env_over))
        ctl = make_controller(mode, checkpoint=ck, env_spec=env.spec() if mode == "marl" else None, fallback=fallback,
                              algorithm=algo if mode == "marl" else None)
        label = "A*" if ctl.mode == "astar" else f"MARL / {ctl.algorithm.upper()}"
        if ctl.fallback_from:
            label += " (FALLBACK to A*)"
        print(f"{utc_iso(time.time())} navigation mode: {ctl.mode}"
              + (f" / algorithm {ctl.algorithm}" if ctl.mode == "marl" else "")
              + (f" (requested {mode}, FALLBACK: {ctl.fallback_from})" if ctl.fallback_from else "")
              + (f" checkpoint {ck}" if ctl.mode == "marl" else ""), flush=True)
        r = run_episode(env, ctl, mission, seed=mission.seed or 0, record=True, frame_every=a.frame_every)
        key = mode if mode == "astar" else f"marl:{getattr(ctl, 'algorithm', None) or 'astar-fallback'}:{Path(ck).parent.name if ck else ''}"
        summary["modes"][key] = {"controller": ctl.describe(), "metrics": r["metrics"],
                                 "env_config": env.cfg.to_dict(), "decisions": r["decisions"][-40:]}
        runs.append({"label": label, "frames": frames_b64(r, env.base, label, env.cfg.sensor),
                     "metrics": {**r["metrics"], "controller": ctl.describe()}})
        print(json.dumps(r["metrics"], ensure_ascii=False, default=str), flush=True)
    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.json").write_text(json.dumps(summary, indent=1, ensure_ascii=False, default=str), encoding="utf-8")
    page = write_compare_html(runs, out / "index.html", f"Navigation simulation - {mission.mission_id}",
                              "PC 시뮬레이션. 위치·센서·지형은 모두 시뮬레이션이며 실제 MechDog 주행 결과가 아니다.")
    print(json.dumps({"out": str(out), "html": str(page)}))
    return 0


def cmd_evaluate_nav(a) -> int:
    from .evaluate import SCENARIOS, evaluate

    cks = [c for c in (a.checkpoint or [])]
    modes = a.modes.split(",")
    if "marl" in modes and not cks:
        raise SystemExit("evaluate-nav: mode marl needs --checkpoint (repeat for several training seeds)")
    scen = a.scenarios.split(",") if a.scenarios else list(SCENARIOS)
    out = Path(a.out or OUT / "evaluation")
    res = evaluate(modes, cks, scen, a.episodes, out, log=lambda m: print(m, flush=True))
    from .evaluate import table

    print(table(res))
    print(json.dumps({"out": str(out)}))
    return 0


def cmd_sim_astar_dashboard(a) -> int:
    """Part B A* navigation test dashboard (SIMULATION): web page on 127.0.0.1:8096, no MQTT, no robot."""
    from .dashsim.server import serve

    serve(host=a.host, port=a.port, robots=a.robots, out_dir=a.out, scenario=a.scenario)
    return 0


def cmd_sim_astar_eval(a) -> int:
    """Reproducible A* dashboard-simulation evaluation: preset scenarios + random missions (1 / 2 robots)."""
    from .dashsim.evaluate import evaluate

    out = Path(a.out or OUT / "astar_dashboard_sim" / f"eval_{time.strftime('%Y%m%d-%H%M%S')}")
    rep = evaluate(out, n_random=a.missions, robots=[int(x) for x in a.robots.split(",")],
                   modes=a.modes.split(","), log=lambda m: print(m, flush=True))
    for g, d in rep["groups"].items():
        s = d["summary"]
        print(f"{g:22s} robots {s['robots']:3d} arrived {s['arrived']:3d} success {s['robot_success_rate']} "
              + (f"expectations {s['expectations_met']}/{s['scenarios']} " if "expectations_met" in s else "")
              + f"collisions {s['collisions']} deadlocks {s['deadlocks']} outcomes {s['outcomes']}")
    print(json.dumps({"out": str(out), "html": str(out / "index.html")}))
    return 0


def cmd_footprint_eval(a) -> int:
    """Footprint safety review: baseline vs footprint profile on the 1.2 m x 1.8 m dashboard maps (SIMULATION)."""
    from .footprint_eval import drift_sensitivity, evaluate

    out = Path(a.out or OUT / "footprint_eval" / f"eval_{time.strftime('%Y%m%d-%H%M%S')}")
    rep = evaluate(seeds=a.seeds, only=a.scenarios.split(",") if a.scenarios else None, out=out)
    for sid, d in rep["scenarios"].items():
        for prof in ("baseline", "footprint"):
            s = d[prof]["all"]
            print(f"{sid:18s} {prof:9s} plan {s['path_planning_success_rate']:.2f} arrive {s['goal_arrival_rate']:.2f} "
                  f"body {s['body_collisions']} rot {s['rotation_collisions']} other {s['other_contacts']} "
                  f"veto {s['safety_interventions']} replan {s['replans']} deadlock {s['deadlocks']}", flush=True)
    if a.drift:
        ds = drift_sensitivity(seeds=a.seeds)
        (out / "drift_sensitivity.json").write_text(json.dumps(ds, indent=1), encoding="utf-8")
        for d, v in ds.items():
            for prof, s in v.items():
                print(f"drift {d:>5s} {prof:9s} plan {s['path_planning_success_rate']:.2f} "
                      f"arrive {s['goal_arrival_rate']:.2f} veto {s['safety_interventions']}", flush=True)
    print(json.dumps({"out": str(out), "overall": rep["overall"]}, ensure_ascii=False))
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m localization.nav")
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("build-map")
    p.add_argument("blueprint")
    p.add_argument("--out")
    p.add_argument("--resolution", type=float, default=0.05)
    p.set_defaults(fn=cmd_build_map)
    p = sp.add_parser("replay-slam")
    p.add_argument("run_dir")
    p.add_argument("--blueprint", required=True)
    p.add_argument("--robot-id", default="mechdog-01")
    p.add_argument("--initial-pose", help="x_m,y_m,yaw_deg  (TEST ONLY operator anchor)")
    p.add_argument("--scale", type=float, help="m per SLAM unit (TEST ONLY, labelled 'estimated')")
    p.add_argument("--out")
    p.set_defaults(fn=cmd_replay_slam)
    p = sp.add_parser("fleet-check")
    p.add_argument("--config-dir")
    p.set_defaults(fn=cmd_fleet_check)
    p = sp.add_parser("demo-loopback")
    p.add_argument("--blueprint", default=str(ROOT / "config" / "blueprints" / "site-demo.v1.json"))
    p.set_defaults(fn=cmd_demo_loopback)
    p = sp.add_parser("serve-mqtt")
    p.add_argument("--host", required=True)
    p.add_argument("--port", type=int, default=1883)
    p.add_argument("--secrets", action="store_true", help="use data/secrets/mqtt.json pc user (1884 LAN listener)")
    p.add_argument("--blueprint", help="publish this blueprint (retained) at start")
    p.add_argument("--robot", action="append", help="robot ids to publish poses for (default: known robots)")
    p.add_argument("--rate", type=float, default=5.0)
    p.set_defaults(fn=cmd_serve_mqtt)
    p = sp.add_parser("simulate", help="run one mission in astar and/or marl mode (simulation, viewer HTML)")
    p.add_argument("--navigation-mode", help="astar | marl | astar,marl (default: config default_mode)")
    p.add_argument("--marl-algorithm", help="qmix | coma | mappo (checked against the checkpoint); comma list = one "
                                            "per --checkpoint")
    p.add_argument("--checkpoint", action="append", help="MARL checkpoint (mode marl); repeat to compare several")
    p.add_argument("--fallback", choices=["astar"], default=None, help="EXPLICIT fallback when marl cannot load")
    p.add_argument("--config", help=f"navigation config (default {NAV_CONFIG.relative_to(ROOT)})")
    p.add_argument("--mission", choices=["demo", "random"], default="demo")
    p.add_argument("--scenario", default="C_partial", help="A_single | B_crossing | C_partial | D_dynamic | E_generalize | demo")
    p.add_argument("--seed", type=int, default=0, help="random mission index inside the evaluation seed range")
    p.add_argument("--frame-every", type=int, default=10)
    p.add_argument("--out")
    p.set_defaults(fn=cmd_simulate)
    p = sp.add_parser("evaluate-nav", help="A* vs MARL on unseen missions, identical conditions")
    p.add_argument("--modes", default="astar,marl")
    p.add_argument("--checkpoint", action="append", help="QMIX checkpoint; repeat for several training seeds")
    p.add_argument("--scenarios", help="comma list (default: all)")
    p.add_argument("--episodes", type=int, default=30)
    p.add_argument("--out")
    p.set_defaults(fn=cmd_evaluate_nav)
    p = sp.add_parser("train-marl", help="QMIX curriculum training (simulation)")
    p.add_argument("--config", help="training config JSON (make one with --write-config)")
    p.add_argument("--algorithm", choices=["qmix", "coma", "mappo"], help="overrides the config's algorithm")
    p.add_argument("--budget", choices=["default", "comparison"], default="default",
                   help="without --config: default curriculum (episodes) or the equal env-step comparison budget")
    p.add_argument("--write-config", metavar="FILE", help="write an editable training config template and exit")
    p.add_argument("--force", action="store_true", help="overwrite with --write-config")
    p.add_argument("--seed", type=int, default=None, help="overrides the config seed")
    p.add_argument("--out")
    p.add_argument("--scale", type=float, default=1.0, help="multiply every stage's episode budget")
    p.add_argument("--stages", help="comma list of stages to run, e.g. 1,2")
    p.add_argument("--resume", help="checkpoint to continue from (e.g. <out>/latest.pt)")
    p.add_argument("--threads", type=int, default=None)
    p.add_argument("--log-file", default=None,
                   help="log file in the output folder (overrides config log.file, default train.log; '' = off)")
    p.add_argument("--progress-every", type=int, default=None,
                   help="training summary line every N episodes (overrides log.progress_every; 0 = off)")
    p.add_argument("--episodes-jsonl", default=None,
                   help="per-episode JSONL in the output folder (overrides log.episodes_jsonl; '' = off)")
    p.set_defaults(fn=cmd_train_marl)
    p = sp.add_parser("sim-shared-world")
    p.add_argument("--seed", type=int, default=7, help="random placement seed (scenario B)")
    p.add_argument("--out")
    p.set_defaults(fn=cmd_sim_shared_world)
    p = sp.add_parser("sim-astar-dashboard", help="Part B A* navigation test dashboard (SIMULATION, web page)")
    p.add_argument("--robots", type=int, choices=[1, 2], default=1, help="start with a 1- or 2-robot scenario")
    p.add_argument("--scenario", help="preset scenario id to load first (default S1_open / A_independent)")
    p.add_argument("--host", default="127.0.0.1", help="bind address (default: this PC only)")
    p.add_argument("--port", type=int, default=8096, help="Part B port (team dashboard 8095, localization 8090)")
    p.add_argument("--out", help="result folder (default data/outputs/nav/astar_dashboard_sim)")
    p.set_defaults(fn=cmd_sim_astar_dashboard)
    p = sp.add_parser("sim-astar-eval", help="A* dashboard simulation: scenarios + random missions (SIMULATION)")
    p.add_argument("--missions", type=int, default=30, help="random missions per robot count")
    p.add_argument("--robots", default="1,2")
    p.add_argument("--modes", default="recovery,base", help="recovery = Part B controller, base = unmodified follower")
    p.add_argument("--out")
    p.set_defaults(fn=cmd_sim_astar_eval)
    p = sp.add_parser("footprint-eval", help="baseline vs footprint safety profile on the 1.2 x 1.8 m maps (SIMULATION)")
    p.add_argument("--seeds", type=int, default=10, help="runs with measured motion noise per scenario and profile")
    p.add_argument("--scenarios", help="comma list (default: all, see footprint_eval.scenarios)")
    p.add_argument("--drift", action="store_true", help="also run the lateral-drift sensitivity")
    p.add_argument("--out")
    p.set_defaults(fn=cmd_footprint_eval)
    a = ap.parse_args(argv)
    try:
        return a.fn(a)
    except ValueError as e:  # bad mode / bad input: a clear message, no fallback
        print(f"error: {e}", file=sys.stderr)
        return 2
    except RuntimeError as e:
        if type(e).__name__ != "CheckpointError":
            raise
        print(f"error: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())

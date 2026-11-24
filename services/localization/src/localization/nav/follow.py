"""Real-robot A* waypoint following, operator-supervised (P8 / P9 of the Arduino nav integration plan).

    python -m localization.nav.follow --blueprint <map.json> --goal 60,120 --pose-source manual --confirm-motion
        [--host <broker IP> --port 1883|1885] [--robot-id mechdog-01] [--max-steps 20]
    python -m localization.nav.follow --blueprint <map.json> --goal 60,120 --sim --start 60,30,90
        rehearsal with a SIMULATED robot and pose (no broker, no hardware) - prints the same log

Rules (same pattern as `python -m localization.motioncal run`):
  * the pose source is the operator's MEASURED ground truth (x_cm y_cm yaw_deg in the map frame, typed after every
    motion) - there is no live localization yet, so this is the only real pose source;
  * preflight over MQTT: telemetry fresh, ready=1, estop=0, link ok, sonar valid; refuses otherwise;
  * nothing moves before --confirm-motion AND the operator typing `go`;
  * Ctrl-C at any time sends STOP; every failure path sends STOP;
  * the result JSON (data/outputs/nav_follow/<time>.json) records every command, robot result and measured pose.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

from localization.robot.bridge import DATA_DIR

OUT = DATA_DIR / "outputs" / "nav_follow"


def _xy(s: str) -> tuple[float, float]:
    x, y = (float(v) for v in s.split(","))
    return x / 100.0, y / 100.0


def preflight(link) -> list[str]:
    """Reasons the robot must not be driven now (empty list = ok)."""
    try:
        st = link.get_status()
    except Exception as e:  # noqa: BLE001
        return [f"no fresh telemetry: {e}"]
    tel = link.tel or {}
    out = []
    if not tel.get("ready"):
        out.append("robot not calibrated (ready=0): keep it still after power-on")
    if st.get("estop"):
        out.append(f"e-stop latched ({tel.get('estop_reason')}): check the robot, then `robot --mqtt clear`")
    if not tel.get("sonar_valid"):
        out.append("ultrasonic not valid")
    if tel.get("gait") == "dry":
        out.append("firmware gait backend is DRY (no servo): the robot cannot walk - rebuild with DGA_GAIT_HIWONDER")
    elif tel.get("gait") and tel.get("gait_state") != "ready":
        out.append(f"gait not started ({tel.get('gait_state')}): offsets set + USB `gait on` first (README 10-4)")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m localization.nav.follow")
    ap.add_argument("--blueprint", required=True)
    ap.add_argument("--goal", required=True, help="x_cm,y_cm in the map frame")
    ap.add_argument("--pose-source", choices=["manual"], default="manual")
    ap.add_argument("--confirm-motion", action="store_true")
    ap.add_argument("--sim", action="store_true", help="simulated robot + pose (rehearsal, no hardware)")
    ap.add_argument("--start", default="60,30,90", help="--sim only: x_cm,y_cm,yaw_deg")
    ap.add_argument("--host", default=None)
    ap.add_argument("--port", type=int, default=None)
    ap.add_argument("--robot-id", default=None)
    ap.add_argument("--max-steps", type=int, default=20)
    a = ap.parse_args(argv)

    from localization.nav.executor import FollowerConfig, PathFollower
    from localization.nav.pose_source import ManualPoseSource
    from localization.nav.service import NavigationFoundation

    nav = NavigationFoundation()
    grid = nav.build_occupancy_map(nav.load_blueprint(a.blueprint))
    goal = _xy(a.goal)
    cfg = FollowerConfig(max_steps=a.max_steps)
    events: list[dict] = []

    def on_event(e: dict) -> None:
        events.append(e)
        c = e.get("command")
        print(f"[{e['status']}] {e.get('reason') or ''} {json.dumps(c) if c else ''}", flush=True)

    if a.sim:
        from localization.nav.sim_robot import SimPoseSource, SimRobot

        sx, sy, syaw = (float(v) for v in a.start.split(","))
        robot = SimRobot(sx / 100, sy / 100, math.radians(syaw), fwd_gain=0.85, turn_gain=0.9, drift_deg_per_m=6)
        tick = iter(range(10**9))
        clock = lambda: time.time() + next(tick) * 1e-3  # noqa: E731 - sim motions take no time: keep order strict
        poses = SimPoseSource(robot, clock, noise_m=0.005, noise_deg=1.0)
        link = None
    else:
        if not a.confirm_motion:
            print("refused: real motion needs --confirm-motion (and typing `go`)")
            return 2
        from localization.robot.mqtt_link import MechDogMqttLink

        link = MechDogMqttLink(host=a.host, port=a.port, robot_id=a.robot_id)
        link.wait_telemetry(5.0)
        problems = preflight(link)
        if problems:
            print(json.dumps({"refused": problems}, indent=2, ensure_ascii=False))
            link.close()
            return 2
        robot = link
        poses = ManualPoseSource(input)
        first = poses.request(link.robot_id, "start pose")
        if first is None:
            link.close()
            return 2
        print(f"goal {goal}, start {first.to_dict()}. Clear the area; keep a hand near the robot / Ctrl-C = STOP.")
        if input("type `go` to start> ").strip() != "go":
            link.close()
            return 2

    rid = getattr(link, "robot_id", "mechdog-01")
    f = PathFollower(grid, robot, poses, robot_id=rid, cfg=cfg, on_event=on_event, clock=clock if a.sim else time.time)
    t0 = time.strftime("%Y%m%dT%H%M%S")
    try:
        res = f.follow(goal)
    except KeyboardInterrupt:
        robot.stop()
        print("Ctrl-C: STOP sent")
        res = None
    finally:
        if link is not None:
            try:
                link.stop()
            finally:
                link.close()
    out = {"created": t0, "mode": "sim" if a.sim else "robot", "blueprint": a.blueprint, "goal_m": list(goal),
           "pose_source": "sim" if a.sim else "operator_measured", "config": cfg.__dict__ | {
               "short": cfg.short.__dict__, "long": cfg.long.__dict__},
           "result": res.to_dict() if res else {"status": "failed", "reason": "operator Ctrl-C"}, "events": events}
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / f"{t0}_{'sim' if a.sim else 'robot'}.json"
    path.write_text(json.dumps(out, indent=2, ensure_ascii=False, default=str), encoding="utf-8")
    print(json.dumps({"status": out["result"]["status"], "reason": out["result"]["reason"], "log": str(path)},
                     ensure_ascii=False))
    return 0 if res and res.status == "arrived" else 1


if __name__ == "__main__":
    sys.exit(main())

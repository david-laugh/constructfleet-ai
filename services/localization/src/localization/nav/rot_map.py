"""Prior map by ROTATING IN PLACE (plan step b, 2026-11-25): the robot builds the SLAM map by itself.

    python -m localization.nav.rot_map --map-out area-rot.msg --confirm-motion [--step-deg 15] [--total-deg 390]
            [--pause 1.5] [--init-forward-ms 0] [--host 172.30.1.89]

Sequence: preflight -> gyro calibration (robot still) -> live stella_vslam (mapping, map_out) -> a few still frames
-> TURN_LEFT step_deg, pause, repeated until total_deg -> STOP -> the engine saves the map. Every step logs the
SLAM state seen during the step, so the result says how much of the turn was tracked.

Known risk (report 2026-11-17 E3): a monocular map from pure rotation had tracking 0.06-0.21 and covered 16-35 deg,
because rotation gives almost no parallax. --init-forward-ms adds ONE straight step first (parallax for the
initialisation) when the operator allows it; default 0 = pure rotation as asked.

The camera serves one client: do not run `localization preview` at the same time. Real motion needs --confirm-motion.
"""
from __future__ import annotations

import argparse
import collections
import json
import threading
import time

from localization.robot.bridge import DATA_DIR

OUT = DATA_DIR / "outputs" / "rot_map"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m localization.nav.rot_map")
    ap.add_argument("--map-out", required=True, help="map file name saved in data/slam_maps")
    ap.add_argument("--confirm-motion", action="store_true")
    ap.add_argument("--step-deg", type=float, default=15.0)
    ap.add_argument("--total-deg", type=float, default=390.0, help="a bit over 360 so the start view is seen again")
    ap.add_argument("--pause", type=float, default=1.5, help="still time after each turn step [s]")
    ap.add_argument("--settle", type=float, default=3.0, help="still frames before the first turn [s]")
    ap.add_argument("--init-forward-ms", type=int, default=0, help="one FORWARD step 50 before turning (0 = none)")
    ap.add_argument("--host", default=None)
    ap.add_argument("--url", default=None, help="camera stream (default settings)")
    ap.add_argument("--slam-fps", type=float, default=5.0, help="frames/s sent to the SLAM engine")
    a = ap.parse_args(argv)
    if not a.confirm_motion:
        print("refused: real motion needs --confirm-motion (user approval)")
        return 2

    from localization.config import Settings
    from localization.nav.follow import preflight
    from localization.robot.mqtt_link import MechDogMqttLink
    from localization.slam.api import engine_address, probe_engine
    from localization.slam.session import RunOptions, SlamRun

    eng = probe_engine(engine_address())
    if not eng["reachable"]:
        print(f"SLAM engine not reachable at {eng['address']}: {eng.get('error')}")
        return 2
    s = Settings.from_env()
    if a.url:
        s.camera_url = a.url
    link = MechDogMqttLink(host=a.host)
    t0 = time.strftime("%Y%m%dT%H%M%S")
    lock = threading.Lock()
    window: collections.Counter = collections.Counter()

    def on_frame(rec):
        with lock:
            window[rec.get("state", "Unknown")] += 1

    def take():
        with lock:
            c = dict(window)
            window.clear()
        return c

    run = None
    steps = []
    try:
        link.wait_telemetry(5.0)
        bad = preflight(link)
        if bad:
            print(json.dumps({"refused": bad}, ensure_ascii=False))
            return 2
        tel = link.tel or {}
        print(f"start: sonar {tel.get('sonar_cm')} cm, yaw {tel.get('yaw_deg')} deg", flush=True)
        link.calibrate_gyro()
        run = SlamRun(s, engine_address(), RunOptions(source="live", map_out=a.map_out, mapping=True, max_fps=a.slam_fps,
                                                     annotated_every=0, label=f"rot_map/{a.map_out}"))
        run.frame_listeners.append(on_frame)
        run.start()
        time.sleep(a.settle)
        steps.append({"step": "settle", "states": take()})
        print(f"settle: {steps[-1]['states']}", flush=True)
        if a.init_forward_ms:
            r = link.move_forward(50, a.init_forward_ms)
            link.stop()
            time.sleep(a.pause)
            steps.append({"step": "init_forward", "status": r.status, "reason": r.reason, "run_ms": r.run_ms,
                          "states": take()})
            print(f"init forward {r.status}/{r.reason}: {steps[-1]['states']}", flush=True)
        turned = 0.0
        n = 0
        while turned < a.total_deg - 1e-6:
            n += 1
            deg = min(a.step_deg, a.total_deg - turned)
            r = link.turn_left(deg)
            time.sleep(a.pause)
            turned += abs(r.yaw_deg or 0.0)
            st = run.status_dict()
            steps.append({"step": n, "cmd_deg": deg, "status": r.status, "reason": r.reason, "gyro_deg": r.yaw_deg,
                          "turned_deg": round(turned, 1), "states": take(), "keyframes": st.get("num_keyframes"),
                          "landmarks": st.get("num_landmarks")})
            print(f"#{n} turn {deg:.0f} -> {r.status}/{r.reason} gyro {r.yaw_deg} total {turned:.0f} deg | "
                  f"{steps[-1]['states']} kf {st.get('num_keyframes')} lm {st.get('num_landmarks')}", flush=True)
            if r.status not in ("completed",):
                print("turn not completed: stop turning", flush=True)
                break
            if not r.yaw_deg:
                print("no gyro yaw reported: stop turning", flush=True)
                break
    except KeyboardInterrupt:
        print("interrupted", flush=True)
    finally:
        try:
            link.stop()
        except Exception as e:  # noqa: BLE001
            print(f"STOP: {e}")
        if run is not None:
            run.stop()
            run.join(30)
        link.close()
    summary = run.summary or run.status_dict() if run else {}
    keys = ["run_id", "status", "outcome", "frames_sent", "state_counts", "first_init_seq", "final_map", "map_resets",
            "relocalizations", "map_reuse", "out_dir"]
    res = {"created": t0, "map_out": a.map_out, "args": vars(a), "steps": steps,
           "slam": {k: summary.get(k) for k in keys}}
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / f"{t0}_rot_map.json"
    path.write_text(json.dumps(res, indent=2, ensure_ascii=False, default=str), encoding="utf-8")
    print(json.dumps({"slam": res["slam"], "log": str(path)}, indent=2, ensure_ascii=False, default=str))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

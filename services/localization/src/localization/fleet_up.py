"""One command for the live multi-robot system (2026-11-30). Starts, in order, and stops on Ctrl+C:

  1. camera relay      localization.camera.relay        one connection per ESP32 camera, re-served on :8180
  2. SLAM engines      docker dogistics-slam-engine:dev  one container per robot (--slam), port 7100 + n
  3. live fleet        localization.nav.live_fleet      shared world model + per-robot nav/task executor
  4. coordinator       coordinator/sim/process_live.py  process FSM (hopper mission), waits for the dashboard order

The dashboard (services/dashboard) and the MQTT broker are started as before (they are already running services).
Default is a dry run that prints the plan. Real motion needs --confirm-motion (passed to the live fleet).

    python -m localization.fleet_up --host 172.30.1.70 --port 1885 --robots mechdog-01,mechdog-02 \
        --blueprint <applied map json> [--slam mechdog-01=map.msg,align.json] --confirm-motion
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve()
LOC = HERE.parents[2]                      # services/localization
COORD = LOC.parent / "coordinator" / "sim"


# 11-30: the older image "dogistics/slam-engine:dev" (built before map reuse) silently IGNORES map_in / mapping=false
# and builds a new map. Only "dogistics-slam-engine:dev" loads prior maps (log: "load the MessagePack file ...").
ENGINE_IMAGE = "dogistics-slam-engine:dev"


def engine_port(rid: str) -> int:
    n = int(rid.rsplit("-", 1)[-1])
    return 7100 if n == 1 else 7100 + n     # mechdog-01 keeps the existing 7100 engine (dga-slam-engine)


def ensure_engine(rid: str, dry: bool) -> str:
    port = engine_port(rid)
    name = f"slam-{rid}"
    cmd = ["docker", "run", "-d", "--name", name, "-p", f"127.0.0.1:{port}:7100", "-v",
           f"{LOC / 'data' / 'slam_maps'}:/maps", ENGINE_IMAGE]
    if dry:
        return f"(dry) {' '.join(cmd)}  # unless 127.0.0.1:{port} already serves an engine"
    import socket
    with socket.socket() as s:
        s.settimeout(0.5)
        if s.connect_ex(("127.0.0.1", port)) == 0:
            return f"engine for {rid} already on {port}"
    subprocess.run(["docker", "rm", "-f", name], capture_output=True)
    subprocess.run(cmd, check=True, capture_output=True)
    return f"started {name} on {port}"


def calibration_file(rid: str) -> str | None:
    """Per-robot camera intrinsics from config/fleet/robots.json (mechdog-02: copied from mechdog-01, not measured)."""
    import json
    fleet = json.loads((LOC / "config" / "fleet" / "robots.json").read_text(encoding="utf-8"))
    for r in fleet["robots"]:
        if r["robot_id"] == rid:
            cal = ((r.get("calibration") or {}).get("camera_intrinsics") or {})
            f = cal.get("file")
            return str(LOC / f) if f else None
    return None


def check(rids: list[str], seconds: float, max_frames: int, relay_port: int, mqtt: str | None, label: str,
          maps: dict | None = None) -> dict:
    """Live check without motion: real cameras -> relay -> one SLAM engine per robot (slam-run live, mapping mode)
    at the same time, plus the relay network check. Stationary cameras only prove connection, tracking
    initialisation attempts and state keeping - not localisation accuracy (that needs motion)."""
    import json
    from localization.camera.relay import run_check
    out_dir = LOC / "data" / "outputs" / "fleet_check"
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%dT%H%M%S")
    procs = {}
    relay_res = {}
    import threading
    th = threading.Thread(target=lambda: relay_res.update(run_check(rids, seconds, 1, relay_port, label,
                                                                    out_dir / "net", mqtt)), daemon=True)
    th.start()
    time.sleep(4.0)                               # relay up and cameras resolved
    for rid in rids:
        print(ensure_engine(rid, False), flush=True)
        env = {**os.environ, "PYTHONPATH": str(LOC / "src"), "PYTHONIOENCODING": "utf-8", "LOC_ROBOT_ID": rid,
               "LOC_CAMERA_URL": f"http://127.0.0.1:{relay_port}/{rid}/stream"}
        cal = calibration_file(rid)
        if cal:
            env["LOC_CALIBRATION_FILE"] = cal
        cmd = [sys.executable, "-m", "localization", "slam-run", "live", "--engine", f"127.0.0.1:{engine_port(rid)}",
               "--max-frames", str(max_frames)]
        if maps and rid in maps:                  # demo mode: prior map, localisation only
            cmd += ["--map-in", maps[rid], "--localize-only"]
        procs[rid] = (subprocess.Popen(cmd, cwd=LOC, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                       text=True, encoding="utf-8", errors="replace"), time.time(), cal)
    res = {"label": label, "created": stamp, "seconds": seconds, "max_frames": max_frames, "slam": {}}
    for rid, (p, t0, cal) in procs.items():
        try:
            txt, _ = p.communicate(timeout=max(5.0, seconds - (time.time() - t0)) + 20)
            timed_out = False
        except subprocess.TimeoutExpired:
            p.kill()
            txt, _ = p.communicate()
            timed_out = True
        summary = None
        i = txt.rfind("\n{")
        if i >= 0:
            try:
                summary = json.loads(txt[i + 1:])
            except ValueError:
                summary = None
        prog = [ln for ln in txt.splitlines() if ln.startswith("[running]")]
        res["slam"][rid] = {"calibration": cal, "engine": engine_port(rid), "timed_out": timed_out,
                            "mode": f"localize-only on {maps[rid]}" if maps and rid in maps else "mapping",
                            "wall_s": round(time.time() - t0, 1),
                            "last_progress": prog[-1] if prog else None,
                            **({k: summary.get(k) for k in ("status", "frames_sent", "state_counts", "map_resets",
                                                             "relocalizations", "engine_ms_median", "first_init_seq",
                                                             "out_dir", "error")} if summary else
                               {"status": "no_summary (killed after timeout: too few frames)"})}
    th.join(timeout=30)
    res["network"] = relay_res.get("verdict")
    (out_dir / f"{stamp}_{label}.json").write_text(json.dumps(res, ensure_ascii=False, indent=1, default=str),
                                                   encoding="utf-8")
    res["saved"] = str(out_dir / f"{stamp}_{label}.json")
    return res


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="fleet-up")
    ap.add_argument("--host", required=True)
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--robots", required=True)
    ap.add_argument("--blueprint", default=None, help="applied map JSON (required unless --check)")
    ap.add_argument("--slam", action="append", default=[], help="ROBOT=map,align (engine + relay camera added)")
    ap.add_argument("--relay-port", type=int, default=8180)
    ap.add_argument("--no-coordinator", action="store_true")
    ap.add_argument("--confirm-motion", action="store_true")
    ap.add_argument("--check", type=float, default=None,
                    help="no motion: relay network check + one live SLAM per robot for this many seconds, then exit")
    ap.add_argument("--check-frames", type=int, default=120, help="--check: frames per robot sent to SLAM")
    ap.add_argument("--label", default="run", help="--check: network setup name (hotspot | router | ap_direct)")
    ap.add_argument("--check-map", action="append", default=[],
                    help="--check: ROBOT=map.msg -> localisation only on that prior map (demo mode)")
    a = ap.parse_args(argv)
    if a.check:
        import json
        rids = [r.strip() for r in a.robots.split(",") if r.strip()]
        maps = dict(m.split("=", 1) for m in a.check_map)
        res = check(rids, a.check, a.check_frames, a.relay_port, f"{a.host}:{a.port}", a.label, maps or None)
        print(json.dumps(res, ensure_ascii=False, indent=1, default=str))
        return 0
    dry = not a.confirm_motion
    rids = [r.strip() for r in a.robots.split(",") if r.strip()]
    py = sys.executable
    env = {**os.environ, "PYTHONPATH": str(LOC / "src"), "PYTHONIOENCODING": "utf-8"}
    relay = f"http://127.0.0.1:{a.relay_port}"
    plan = [("camera relay", [py, "-m", "localization.camera.relay", "--robots", ",".join(rids),
                              "--port", str(a.relay_port)], LOC)]
    slam_args = []
    for s in a.slam:
        rid, rest = s.split("=", 1)
        print(ensure_engine(rid, dry), flush=True)
        slam_args += ["--slam", f"{rid}={rest},127.0.0.1:{engine_port(rid)},{relay}/{rid}/stream"]
    plan.append(("live fleet", [py, "-m", "localization.nav.live_fleet", "--host", a.host, "--port", str(a.port),
                                "--robots", ",".join(rids), "--blueprint", a.blueprint, "--camera-relay", relay,
                                *slam_args, *(["--confirm-motion"] if a.confirm_motion else [])], LOC))
    if not a.no_coordinator:
        plan.append(("coordinator", [py, "-X", "utf8", str(COORD / "process_live.py"), "--host", a.host,
                                     "--port", str(a.port), "--robots", ",".join(rids)], COORD))
    if dry:
        print("dry run (add --confirm-motion to start; the live fleet then accepts nav requests):")
        for name, cmd, cwd in plan:
            print(f"  [{name}] (cd {cwd}) {' '.join(cmd)}")
        return 0
    procs = []
    try:
        for name, cmd, cwd in plan:
            procs.append((name, subprocess.Popen(cmd, cwd=cwd, env=env)))
            print(f"started {name} (pid {procs[-1][1].pid})", flush=True)
            time.sleep(3.0)
        while all(p.poll() is None for _, p in procs):
            time.sleep(1.0)
        for name, p in procs:
            if p.poll() is not None:
                print(f"{name} exited with {p.returncode} — stopping the rest", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        for _, p in reversed(procs):
            if p.poll() is None:
                p.terminate()
        for _, p in procs:
            try:
                p.wait(10)
            except subprocess.TimeoutExpired:
                p.kill()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""ConstructFleet AI day-2 SIMULATION rehearsal: the real Bridge + Central AI Server, virtual robots (12-02).

    python deploy/sim/run_sim.py            # start everything, apply the sim map, print the dashboard URL
    python deploy/sim/run_sim.py --stop     # stop the native Bridge processes and the sim containers

What runs (only the physical layer is simulated):
    AI server (Docker, deploy/ai/compose.yaml + compose.sim.yaml): ai-mqtt, ai-gateway, ai-tls-proxy (localhost
        certificate from the same internal CA), ai-fleet (MAPPO+A* hybrid, --sim-robots all --process-link), dashboard
    Bridge (this PC, like the Windows laptop): bridge-mqtt (Docker), uplink + ActionGate (native, --fsm-source process),
        coordinator FSM process_live.py --sim (native)
    Virtual MechDogs x4 (native, localization.sim_site.robots) on the Bridge broker
Then on the dashboard (http://127.0.0.1:8095): the sim map is applied -> "작업 시작" -> at P1-05b "승인".
Logs: services/localization/data/outputs/sim_day2/  (robots / uplink / coordinator, bridge_events.jsonl)
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
LOC = REPO / "services" / "localization"
PY = LOC / (".venv/Scripts/python.exe" if os.name == "nt" else ".venv/bin/python")
OUT = LOC / "data" / "outputs" / "sim_day2"
ROBOTS = "mechdog-01,mechdog-02,mechdog-03,mechdog-04"
SIM_MAP = ("sim-site-day2-1202061459", 2)
PIDS = OUT / "pids.json"
AI = ["docker", "compose", "-f", str(REPO / "deploy/ai/compose.yaml"), "-f", str(REPO / "deploy/ai/compose.sim.yaml"),
      "--env-file", str(REPO / "deploy/ai/.env")]
BRIDGE = ["docker", "compose", "-f", str(REPO / "deploy/bridge/compose.yaml"), "--env-file", str(REPO / "deploy/bridge/.env")]


def env_file(p: Path) -> dict:
    out = {}
    for line in p.read_text(encoding="utf-8").splitlines():
        if line.strip() and not line.lstrip().startswith("#") and "=" in line:
            k, v = line.split("=", 1)
            out[k.strip()] = v.strip()
    return out


def wait_http(url: str, timeout_s: float = 120.0) -> bool:
    end = time.time() + timeout_s
    while time.time() < end:
        try:
            urllib.request.urlopen(url, timeout=3)
            return True
        except Exception:  # noqa: BLE001
            time.sleep(2)
    return False


def spawn(name: str, args: list[str], cwd: Path, env: dict) -> int:
    log = open(OUT / f"{name}.log", "w", encoding="utf-8")
    flags = subprocess.CREATE_NEW_PROCESS_GROUP if os.name == "nt" else 0
    p = subprocess.Popen(args, cwd=cwd, env=env, stdout=log, stderr=subprocess.STDOUT, creationflags=flags)
    print(f"  {name}: pid {p.pid}  (log {OUT / (name + '.log')})")
    return p.pid


def stop() -> None:
    if PIDS.is_file():
        for name, pid in json.loads(PIDS.read_text()).items():
            subprocess.run(["taskkill", "/F", "/T", "/PID", str(pid)] if os.name == "nt" else ["kill", str(pid)],
                           capture_output=True)
            print(f"  stopped {name} ({pid})")
        PIDS.unlink()
    subprocess.run(BRIDGE + ["stop", "bridge-mqtt"])
    subprocess.run(AI + ["stop", "ai-fleet", "dashboard", "ai-gateway", "ai-tls-proxy", "ai-mqtt"])


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--stop", action="store_true")
    ap.add_argument("--speed", type=float, default=1.0, help="virtual robot body time scale")
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    if a.stop:
        stop()
        return 0
    if PIDS.is_file():
        print("already running (deploy/sim/run_sim.py --stop first)")
        return 1
    env = dict(os.environ, CF_ROBOTS=ROBOTS, CF_REMOTE_EXEC=ROBOTS, PYTHONPATH=str(LOC / "src"), PYTHONIOENCODING="utf-8")
    print("[1/5] AI server (sim overlay) + Bridge broker")
    subprocess.run(AI + ["up", "-d", "ai-mqtt", "ai-gateway", "ai-tls-proxy", "ai-fleet", "dashboard"], env=env, check=True)
    subprocess.run(BRIDGE + ["up", "-d", "bridge-mqtt"], env=env, check=True)
    if not wait_http("http://127.0.0.1:8095/api/mission"):
        print("dashboard did not come up")
        return 1
    pids = {}
    print("[2/5] virtual robots")
    pids["robots"] = spawn("robots", [str(PY), "-u", "-m", "localization.sim_site.robots", "--host", "127.0.0.1",
                                      "--port", "1883", "--robots", ROBOTS, "--speed", str(a.speed)], LOC, env)
    print("[3/5] Bridge uplink (wss://localhost/bridge, gate --fsm-source process)")
    benv = dict(env, CF_BRIDGE_TOKEN=env_file(REPO / "deploy/bridge/.env")["CF_BRIDGE_TOKEN"])
    pids["uplink"] = spawn("uplink", [str(PY), "-u", "-m", "localization.remote.uplink", "--ai-url",
                                      "wss://localhost/bridge", "--robots", ROBOTS, "--relay", "http://127.0.0.1:8180",
                                      "--mqtt-host", "127.0.0.1", "--mqtt-port", "1883", "--map-id",
                                      "constructfleet-demo-site-v1", "--map-version", "0", "--fsm-source", "process",
                                      "--metrics-port", "8190", "--log", str(OUT / "bridge_events.jsonl"),
                                      "--ca-file", str(REPO / "deploy/bridge/caddy-root.crt")], LOC, benv)
    if not wait_http("http://127.0.0.1:8190/", 30):
        print("uplink metrics not reachable")
    # the FSM checks localisation at P0-04: start it only when every robot has a valid pose at the Bridge gate
    end = time.time() + 90
    while time.time() < end:
        try:
            poses = json.loads(urllib.request.urlopen("http://127.0.0.1:8190/", timeout=3).read())["poses"]
            if poses and all(p.get("valid") for p in poses.values()):
                break
        except Exception:  # noqa: BLE001
            pass
        time.sleep(2)
    else:
        print("  warning: not every robot has a valid pose yet (the FSM will stop at P0-04)")
    print("[4/5] coordinator FSM (process_live.py --sim)")
    pids["coordinator"] = spawn("coordinator", [str(PY), "-u", "process_live.py", "--host", "127.0.0.1", "--port", "1883",
                                                "--robots", ROBOTS, "--sim", "--out", "data/process_live_sim"],
                                REPO / "services" / "coordinator" / "sim", env)
    PIDS.write_text(json.dumps(pids))
    time.sleep(6)
    print("[5/5] apply the sim map on the dashboard")
    req = urllib.request.Request(f"http://127.0.0.1:8095/api/maps/{SIM_MAP[0]}/apply", method="POST",
                                 data=json.dumps({"v": SIM_MAP[1]}).encode(), headers={"Content-Type": "application/json"})
    print("  ", urllib.request.urlopen(req, timeout=10).read().decode()[:120])
    print("\nDashboard: http://127.0.0.1:8095   (Bridge link metrics: http://127.0.0.1:8190/)")
    print("Press '작업 시작', then '승인' at P1-05b. Stop: python deploy/sim/run_sim.py --stop")
    return 0


if __name__ == "__main__":
    sys.exit(main())

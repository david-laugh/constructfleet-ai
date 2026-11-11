"""Manual MechDog bridge tool (host PC).

USB (cable connected):
    python -m localization.robot probe                     read-only
    python -m localization.robot robot-log                 read-only: robot event log (survives reboots)
    python -m localization.robot upload                    write /dgbridge.py + /dgnet.py (main.py untouched)
    python -m localization.robot start                     start control thread (no motion, keep robot still)
    python -m localization.robot wifi-setup                upload + start + join Wi-Fi (data/secrets/wifi.json)
    python -m localization.robot mqtt-setup [--host IP]     upload dgbridge+dgmqtt, join Wi-Fi + broker (robot still)
MQTT broker / link (PC):
    python -m localization.robot mqtt-secrets              robot + PC broker users (data/secrets/mqtt.json, git-ignored)
    python -m localization.robot --mqtt mqtt-watch --secs 30    telemetry / heap / loop statistics (no motion)
    python -m localization.robot --mqtt ping -n 50              command round trip (ping action)
    python -m localization.robot --mqtt status | sonar | stop | estop | clear | forward ... | turn ...
Wi-Fi (add --wifi; uses data/outputs/robot_bridge/wifi_session.json written by wifi-setup):
    python -m localization.robot --wifi ping -n 50         link round-trip times
    python -m localization.robot [--wifi] status | sonar | imu | stop | estop | clear | calib
    python -m localization.robot [--wifi] forward --step 50 --ms 500 --confirm-motion
    python -m localization.robot [--wifi] turn --deg 10 --confirm-motion       (+ left, - right)

Motion subcommands refuse to run without --confirm-motion. Every call is appended to
data/outputs/robot_bridge/<date>.jsonl (credentials are never logged).
"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
import time
from pathlib import Path

from localization.robot.bridge import MechDogBridge, MechDogWifiBridge
from localization.robot.mqtt_link import DEFAULT_ROBOT_ID, MechDogMqttLink, broker_addr, make_mqtt_secrets
from localization.scan.mechdog_serial import RawRepl

LOG_DIR = Path(__file__).resolve().parents[3] / "data" / "outputs" / "robot_bridge"
USB_ONLY = ("probe", "robot-log", "upload", "start", "shutdown", "wifi-setup", "install-boot", "restore-factory", "usb-interrupt",
            "mqtt-setup", "heap")
PC_ONLY = ("mqtt-secrets",)


def _log(rec: dict) -> None:
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    with open(LOG_DIR / (time.strftime("%Y-%m-%d") + ".jsonl"), "a", encoding="utf-8") as f:
        f.write(json.dumps({"wall": time.strftime("%Y-%m-%dT%H:%M:%S"), **rec}, ensure_ascii=False, default=str) + "\n")


def _ping(b, n: int) -> dict:
    for _ in range(n):
        try:
            b.ping()
        except Exception:
            pass
        time.sleep(0.1)
    r = sorted(b.rtt_ms)
    q = lambda p: r[min(len(r) - 1, int(p * len(r)))] if r else None  # noqa: E731
    return {"sent": n, "replies": len(r), "timeouts": b.lost, "rtt_ms": {"min": r[0] if r else None, "p50": q(0.5),
            "p95": q(0.95), "max": r[-1] if r else None, "mean": statistics.mean(r) if r else None}}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m localization.robot")
    ap.add_argument("cmd", choices=["probe", "robot-log", "upload", "start", "wifi-setup", "install-boot", "restore-factory", "usb-interrupt", "ping", "status", "sonar", "imu", "stop",
                                    "estop", "clear", "shutdown", "calib", "forward", "turn", "mqtt-secrets", "mqtt-setup",
                                    "mqtt-watch", "heap"])
    ap.add_argument("--mqtt", action="store_true")
    ap.add_argument("--host", default=None, help="broker LAN address (default: MQTT_LAN_BIND or the PC LAN address)")
    ap.add_argument("--robot-id", default=DEFAULT_ROBOT_ID)
    ap.add_argument("--secs", type=float, default=30.0)
    ap.add_argument("--port", default="COM8")
    ap.add_argument("--wifi", action="store_true")
    ap.add_argument("--step", type=int, default=50)
    ap.add_argument("--ms", type=int, default=500)
    ap.add_argument("--deg", type=float, default=10.0)
    ap.add_argument("-n", type=int, default=10)
    ap.add_argument("--note", default="")
    ap.add_argument("--confirm-motion", action="store_true")
    a = ap.parse_args(argv)
    if a.cmd in ("forward", "turn") and not a.confirm_motion:
        print("refused: motion needs --confirm-motion (user approval)")
        return 2
    if (a.wifi or a.mqtt) and a.cmd in USB_ONLY:
        print(f"refused: {a.cmd} needs the USB cable")
        return 2
    if a.cmd in ("ping", "mqtt-watch") and not (a.wifi or a.mqtt):
        print(f"{a.cmd} is a network command (add --wifi or --mqtt)")
        return 2
    if a.cmd == "mqtt-secrets":
        print(json.dumps(make_mqtt_secrets(), indent=2))
        return 0
    if a.mqtt:
        b = MechDogMqttLink(host=a.host, robot_id=a.robot_id)
        b.wait_telemetry(5.0)
    elif a.wifi:
        b = MechDogWifiBridge()
    else:
        b = MechDogBridge(a.port)
        b.repl = RawRepl(a.port, timeout=5.0)
    try:
        if a.cmd == "probe":
            out = b.probe()
        elif a.cmd == "robot-log":
            out = b.read_log()
        elif a.cmd == "upload":
            out = b.upload()
        elif a.cmd == "start":
            out = b.start()
        elif a.cmd == "usb-interrupt":
            out = b.interrupt()
        elif a.cmd == "install-boot":
            out = b.install_boot()
        elif a.cmd == "restore-factory":
            out = b.restore_factory()
        elif a.cmd == "wifi-setup":
            out = b.wifi_setup()
        elif a.cmd == "heap":
            out = b.heap()
        elif a.cmd == "mqtt-setup":
            host, port = broker_addr(a.host)
            out = b.mqtt_setup(host, port, a.robot_id)
        elif a.cmd == "mqtt-watch":
            t0 = time.monotonic()
            b.wait_telemetry(5.0)
            st0 = b.request_status()
            time.sleep(a.secs)
            out = {"secs": a.secs, "telemetry": b.telemetry_stats(since=t0), "status_start": st0,
                   "status_end": b.request_status(), "connection_log": b.avail_log}
        elif a.cmd == "ping":
            out = _ping(b, a.n)
        elif a.cmd == "status":
            out = b.get_status()
        elif a.cmd == "sonar":
            out = b.get_ultrasonic_distance(n=a.n)
        elif a.cmd == "imu":
            out = b.get_imu()
        elif a.cmd == "stop":
            out = b.stop()
        elif a.cmd == "estop":
            out = b.emergency_stop()
        elif a.cmd == "clear":
            out = b.clear_estop()
        elif a.cmd == "shutdown":
            out = b.shutdown()
        elif a.cmd == "calib":
            out = b.calibrate_gyro()
        elif a.cmd == "forward":
            out = b.move_forward(a.step, a.ms).raw
        else:
            out = (b.turn_left(a.deg) if a.deg > 0 else b.turn_right(a.deg)).raw
        _log({"cmd": a.cmd, "transport": "mqtt" if a.mqtt else "wifi" if a.wifi else "usb", "args": vars(a), "out": out})
        print(json.dumps(out, indent=2, ensure_ascii=False, default=str))
        return 0
    except KeyboardInterrupt:
        try:
            b.stop()
        finally:
            print("interrupted -> stop sent")
        return 130
    finally:
        b.close()


if __name__ == "__main__":
    sys.exit(main())

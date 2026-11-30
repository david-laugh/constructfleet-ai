"""Turn in place by a fixed angle and save one camera photo per heading (object-detection data, 2026-11-29).

    python -m localization.robot.turn_capture --confirm-motion [--step-deg 7] [--total-deg 360] [--host 172.30.1.70]
            [--out <dir>] [--settle-s 0.8] [--direction left]

Per step: TURN (gyro) -> wait settle_s (no motion blur) -> open the MJPEG stream, drop the first frames (old buffer)
-> save the next JPEG as-is. Without --confirm-motion it only saves one photo (camera check). A manifest.json lists
every photo with the commanded and gyro angle. The camera serves one client: nothing else may read the stream.

Wrong-camera guard (2026-11-29): every Hiwonder camera module is SSID HW_ESP32S3CAM at 192.168.5.1, and Windows
roamed to another robot's camera mid-run (run 20261129T035437: 52 photos of a static scene while the robot turned).
Every photo is checked against the expected camera MAC (robots.json camera.ap_bssid, or --camera-mac); a mismatch
stops the run. `--show-mac` prints the MAC of the connected camera (power only one camera when recording it).
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import time
from pathlib import Path

import requests

from localization.camera.mjpeg import MjpegParser, _BOUNDARY_RE
from localization.robot.bridge import DATA_DIR

STREAM = "http://192.168.5.1:81/stream"
CAM_IP = "192.168.5.1"
FLEET = Path(__file__).resolve().parents[3] / "config" / "fleet" / "robots.json"


def camera_mac(ip: str = CAM_IP) -> str | None:
    """MAC of the camera AP from the PC ARP table (Windows `arp -a`), lower case with '-'; None = not in the table.
    All Hiwonder camera modules share SSID HW_ESP32S3CAM and 192.168.5.1: the MAC is what tells them apart."""
    out = subprocess.run(["arp", "-a", ip], capture_output=True, text=True, errors="replace").stdout
    m = re.search(rf"^\s*{re.escape(ip)}\s+([0-9a-fA-F]{{2}}(?:[-:][0-9a-fA-F]{{2}}){{5}})", out, re.M)
    return m.group(1).lower().replace(":", "-") if m else None


def fleet_camera_mac(robot_id: str) -> str | None:
    try:
        for r in json.loads(FLEET.read_text(encoding="utf-8"))["robots"]:
            if r["robot_id"] == robot_id:
                return (r.get("camera") or {}).get("ap_bssid")
    except (OSError, KeyError, ValueError):
        pass
    return None


def grab_jpeg(url: str = STREAM, skip: int = 2, timeout_s: float = 8.0) -> bytes:
    """A fresh JPEG: skip the first `skip` parts (frames buffered before the call)."""
    with requests.get(url, stream=True, timeout=(3, 5)) as r:
        r.raise_for_status()
        m = _BOUNDARY_RE.search(r.headers.get("Content-Type", ""))
        parser = MjpegParser(m.group(1) if m else "123456789000000000000987654321")
        t_end, n = time.time() + timeout_s, 0
        for chunk in r.iter_content(8192):
            for _h, body in parser.feed(chunk):
                if body[:2] == b"\xff\xd8":
                    n += 1
                    if n > skip:
                        return body
            if time.time() > t_end:
                break
    raise TimeoutError("no camera frame")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="turn_capture")
    ap.add_argument("--step-deg", type=float, default=7.0)
    ap.add_argument("--total-deg", type=float, default=360.0)
    ap.add_argument("--direction", choices=("left", "right"), default="left")
    ap.add_argument("--settle-s", type=float, default=0.8)
    ap.add_argument("--host", default=None)
    ap.add_argument("--camera-url", default=STREAM)
    ap.add_argument("--out", default=None)
    ap.add_argument("--confirm-motion", action="store_true")
    ap.add_argument("--robot-id", default="mechdog-01", help="whose camera MAC to expect (config/fleet/robots.json)")
    ap.add_argument("--camera-mac", default=None, help="expected camera AP MAC (default: robots.json ap_bssid)")
    ap.add_argument("--show-mac", action="store_true", help="print the MAC of the connected camera and exit")
    a = ap.parse_args(argv)

    if a.show_mac:
        grab_jpeg(a.camera_url, skip=0)  # traffic -> fresh ARP entry
        print(f"connected camera MAC: {camera_mac()}")
        return 0
    want = (a.camera_mac or fleet_camera_mac(a.robot_id) or "").lower().replace(":", "-") or None
    if want is None:
        print(f"refused: no camera MAC for {a.robot_id} (robots.json camera.ap_bssid or --camera-mac). "
              "Use --show-mac with only this robot's camera powered.")
        return 2

    def check_mac():
        got = camera_mac()
        if got != want:
            raise RuntimeError(f"wrong camera: connected {got}, expected {want} ({a.robot_id})")

    t0 = time.strftime("%Y%m%dT%H%M%S")
    out = Path(a.out) if a.out else DATA_DIR / "outputs" / "turn_capture" / t0
    out.mkdir(parents=True, exist_ok=True)
    shots = []

    def shoot(i, cmd_total, gyro_total, r=None):
        for attempt in range(3):  # the camera sometimes misses a 5 s read: retry at the same heading
            try:
                jpg = grab_jpeg(a.camera_url)
                break
            except Exception as e:  # noqa: BLE001
                if attempt == 2:
                    raise
                print(f"  photo {i} retry ({e.__class__.__name__})", flush=True)
                time.sleep(0.5)
        check_mac()  # after the frame: the ARP entry is fresh; a roam to another robot's camera stops the run
        ang = cmd_total if gyro_total is None else gyro_total
        name = f"{t0}_{i:03d}_{ang:05.1f}deg.jpg"
        (out / name).write_bytes(jpg)
        shots.append({"file": name, "index": i, "cmd_deg": round(cmd_total, 1),
                      "gyro_deg": None if gyro_total is None else round(gyro_total, 1), "bytes": len(jpg),
                      "turn_status": None if r is None else f"{r.status}/{r.reason}", "t": time.time()})
        print(f"{i:3d}  cmd {cmd_total:6.1f}  gyro {gyro_total if gyro_total is None else round(gyro_total, 1)}  "
              f"{len(jpg)} B  {name}", flush=True)

    if not a.confirm_motion:
        shoot(0, 0.0, None)
        print(f"camera ok (no motion: add --confirm-motion). saved in {out}")
        return 0

    from localization.nav.follow import preflight
    from localization.robot.mqtt_link import MechDogMqttLink

    link = MechDogMqttLink(host=a.host)
    n = int(round(a.total_deg / a.step_deg))
    record = {"created": t0,"args": vars(a), "robot_id": link.robot_id, "shots": shots}
    try:
        link.wait_telemetry(5.0)
        if (link.tel or {}).get("gait_state") == "off":
            print(f"gait off: GAIT_ON -> {link.gait_on()}")
            time.sleep(1.5)
        bad = preflight(link)
        if bad:
            print("refused:", bad)
            return 2
        gyro = 0.0
        time.sleep(a.settle_s)
        shoot(0, 0.0, 0.0)
        turn = link.turn_left if a.direction == "left" else link.turn_right
        for i in range(1, n + 1):
            r = turn(a.step_deg)
            if r.status not in ("completed", "stopped"):
                print(f"turn {i} failed: {r.status}/{r.reason} - stop")
                break
            gyro += abs(r.yaw_deg or 0.0)
            time.sleep(a.settle_s)
            try:
                shoot(i, i * a.step_deg, gyro, r)
            except RuntimeError as e:  # wrong camera: every later photo would be someone else's
                print(f"stop: {e}")
                record["stopped"] = str(e)
                break
            except Exception as e:  # noqa: BLE001
                print(f"photo {i} failed: {e}")
    except KeyboardInterrupt:
        print("interrupted")
    finally:
        try:
            link.stop()
        except Exception:  # noqa: BLE001
            pass
        (out / "manifest.json").write_text(json.dumps(record, indent=1, default=str), encoding="utf-8")
        link.close()
    print(f"{len(shots)} photos in {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""Phase 0 gate on the Raspberry Pi: which camera transport physically exists, and can we get one REAL frame?

    python -m dg_camera_bridge.probe --broker 172.30.1.70 --out ~/dg_probe            # inventory only
    python -m dg_camera_bridge.probe --broker 172.30.1.70 --out ~/dg_probe --capture  # + one real JPEG

Records raw outputs of lsusb, v4l2-ctl --list-devices, /dev/video*, serial ports, rpicam-hello --list-cameras,
ip route / ip -br addr / iw dev and `ip route get` for the broker and the ESP32 AP (192.168.5.1).

Classification rules (no guessing):
- CSI camera  : rpicam-hello (or libcamera-hello) lists >= 1 camera           -> source picamera2
- UVC / V4L2  : a /dev/videoN NOT belonging to Pi platform blocks (codec, ISP, HEVC, PiSP BE, CFE) that reports
                "Video Capture" in its device caps                           -> source v4l2:/dev/videoN
- ESP32 AP    : HTTP MJPEG at --esp32-url answers with a JPEG from the Pi     -> source mjpeg-http:<url>
- serial only : /dev/ttyUSB* / ttyACM* are listed as serial, NEVER as a camera
A source only counts once --capture produced a JPEG that decodes. Otherwise the verdict is a hardware blocker.
"""

from __future__ import annotations

import argparse
import glob
import json
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

from dg_camera_bridge.jpeg import jpeg_size

PLATFORM_V4L2 = re.compile(r"bcm2835-codec|bcm2835-isp|rpivid|hevc|pispbe|rp1-cfe|rpi-hevc", re.I)


def sh(cmd: list[str], timeout: float = 8.0) -> dict:
    if shutil.which(cmd[0]) is None:
        return {"cmd": " ".join(cmd), "missing": True}
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return {"cmd": " ".join(cmd), "rc": p.returncode, "out": p.stdout[-6000:], "err": p.stderr[-2000:]}
    except subprocess.TimeoutExpired:
        return {"cmd": " ".join(cmd), "timeout": True}


def parse_v4l2_groups(text: str) -> dict[str, list[str]]:
    """`v4l2-ctl --list-devices` -> {group title: [/dev/... nodes]}."""
    groups, cur = {}, None
    for line in text.splitlines():
        if not line.strip():
            continue
        if not line.startswith((" ", "\t")):
            cur = line.strip().rstrip(":")
            groups[cur] = []
        elif cur is not None:
            groups[cur].append(line.strip())
    return groups


def csi_cameras(text: str) -> int:
    """Count `N : <sensor> [...]` lines of rpicam-hello --list-cameras."""
    return len(re.findall(r"^\s*\d+\s*:\s*\S+", text, re.M))


def uvc_candidates(groups: dict[str, list[str]]) -> list[str]:
    return [n for g, nodes in groups.items() if not PLATFORM_V4L2.search(g)
            for n in nodes if n.startswith("/dev/video")]


def has_video_capture(dev: str) -> bool:
    r = sh(["v4l2-ctl", "-d", dev, "--info"])
    out = r.get("out", "")
    m = re.search(r"Device Caps.*?\n((?:\t\t.*\n)+)", out)
    return "Video Capture" in (m.group(1) if m else out)


def try_capture(spec: str, out_dir: Path, width: int, height: int) -> dict:
    from dg_camera_bridge.sources import CameraLost, open_source
    res: dict = {"source": spec}
    try:
        src = open_source(spec, width, height)
    except (CameraLost, ImportError, ValueError) as e:
        return res | {"ok": False, "error": f"open: {e}"}
    try:
        frames = []
        t_end = time.monotonic() + 8
        while len(frames) < 5 and time.monotonic() < t_end:     # skip warm-up frames, keep the newest
            frames.append(src.read())
        f = frames[-1]
    except CameraLost as e:
        return res | {"ok": False, "error": f"read: {e}"}
    finally:
        src.close()
    size_hdr = jpeg_size(f.jpeg)
    decoded = None
    try:
        import cv2
        import numpy as np
        img = cv2.imdecode(np.frombuffer(f.jpeg, np.uint8), cv2.IMREAD_COLOR)
        decoded = None if img is None else [img.shape[1], img.shape[0]]
    except ImportError:
        decoded = "opencv-missing"
    out_dir.mkdir(parents=True, exist_ok=True)
    p = out_dir / f"probe_{spec.split(':')[0]}_{time.strftime('%Y%m%dT%H%M%S')}.jpg"
    p.write_bytes(f.jpeg)
    ok = size_hdr is not None and decoded not in (None,)
    return res | {"ok": ok, "jpeg_path": str(p), "jpeg_bytes": len(f.jpeg), "sof_size": size_hdr,
                  "decoded_size": decoded, "frames_read": len(frames), "capture_wall": f.capture_ts_ns / 1e9}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--broker", default=None, help="broker IP, for `ip route get`")
    ap.add_argument("--esp32-url", default="http://192.168.5.1:81/stream")
    ap.add_argument("--out", default="dg_probe")
    ap.add_argument("--capture", action="store_true", help="grab one real frame from the best source")
    ap.add_argument("--source", default=None, help="force a source for --capture")
    ap.add_argument("--width", type=int, default=320)
    ap.add_argument("--height", type=int, default=240)
    a = ap.parse_args(argv)
    out = Path(a.out).expanduser()

    raw = {
        "hostname": sh(["hostname"]),
        "uname": sh(["uname", "-a"]),
        "os_release": sh(["cat", "/etc/os-release"]),
        "lsusb": sh(["lsusb"]),
        "lsusb_tree": sh(["lsusb", "-t"]),
        "v4l2_list": sh(["v4l2-ctl", "--list-devices"]),
        "rpicam_list": sh(["rpicam-hello", "--list-cameras"], timeout=15),
        "libcamera_list": sh(["libcamera-hello", "--list-cameras"], timeout=15),
        "ip_route": sh(["ip", "route"]),
        "ip_addr": sh(["ip", "-br", "addr"]),
        "iw_dev": sh(["iw", "dev"]),
        "route_esp32_ap": sh(["ip", "route", "get", "192.168.5.1"]),
    }
    if a.broker:
        raw["route_broker"] = sh(["ip", "route", "get", a.broker])
    video_nodes = sorted(glob.glob("/dev/video*"))
    serial_nodes = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))

    groups = parse_v4l2_groups(raw["v4l2_list"].get("out", ""))
    n_csi = max(csi_cameras(raw["rpicam_list"].get("out", "") + raw["rpicam_list"].get("err", "")),
                csi_cameras(raw["libcamera_list"].get("out", "") + raw["libcamera_list"].get("err", "")))
    uvc = [d for d in uvc_candidates(groups) if has_video_capture(d)]
    candidates = (["picamera2"] if n_csi else []) + [f"v4l2:{d}" for d in uvc]

    rep = {"t": time.strftime("%Y-%m-%dT%H:%M:%S"), "video_nodes": video_nodes, "serial_nodes": serial_nodes,
           "v4l2_groups": groups, "csi_cameras": n_csi, "uvc_capture_nodes": uvc, "candidates": candidates,
           "notes": ["serial nodes are NOT cameras", "platform V4L2 nodes (codec/ISP/HEVC/PiSP) are not cameras"]}
    if a.capture:
        order = [a.source] if a.source else candidates + [f"mjpeg-http:{a.esp32_url}"]
        attempts = []
        for spec in order:
            r = try_capture(spec, out, a.width, a.height)
            attempts.append(r)
            if r.get("ok"):
                break
        rep["capture_attempts"] = attempts
        win = next((r for r in attempts if r.get("ok")), None)
        rep["P0"] = "PASS" if win else "FAIL"
        rep["P0_source"] = win["source"] if win else None
        if not win:
            rep["blocker"] = ("no real camera frame on this Pi. Options: (1) attach a Pi CSI camera or UVC webcam; "
                              "(2) ESP32-S3 firmware exposing UVC over USB; (3) Pi joins the ESP32 AP on one "
                              "interface while reaching the broker on another (Ethernet / 2nd Wi-Fi).")
    else:
        rep["P0"] = "NOT RUN (use --capture)"
    rep["raw"] = raw
    out.mkdir(parents=True, exist_ok=True)
    path = out / f"probe_{time.strftime('%Y%m%dT%H%M%S')}.json"
    path.write_text(json.dumps(rep, indent=2), encoding="utf-8")
    summary = {k: v for k, v in rep.items() if k != "raw"}
    print(json.dumps(summary, indent=2))
    print("->", path)
    return 0 if rep["P0"] == "PASS" or not a.capture else 1


if __name__ == "__main__":
    sys.exit(main())

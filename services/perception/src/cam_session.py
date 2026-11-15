"""Windows 무선랜 1개 PC 용: 카메라 AP 접속 → ball_bench.py 실행 → 원래 Wi-Fi 로 복귀.

카메라 AP(HW_ESP32S3CAM)에 붙으면 인터넷이 끊기므로, 측정이 끝나면(실패해도) 원래 SSID 로 되돌린다.
ball_bench.py run(기본) / capture 인자를 그대로 넘긴다 (--url 은 자동).

  python services/perception/src/cam_session.py --session d100 --distance-m 1.0 --show
  python services/perception/src/cam_session.py capture --frames 60 --every 1 --out data/vision/raw/multi
"""

import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

CAM_SSID = "HW_ESP32S3CAM"
CAM_URL = "http://192.168.5.1:81/stream"
BENCH = Path(__file__).with_name("ball_bench.py")

PROFILE = f"""<?xml version="1.0"?>
<WLANProfile xmlns="http://www.microsoft.com/networking/WLAN/profile/v1">
  <name>{CAM_SSID}</name>
  <SSIDConfig><SSID><name>{CAM_SSID}</name></SSID></SSIDConfig>
  <connectionType>ESS</connectionType>
  <connectionMode>manual</connectionMode>
  <MSM><security><authEncryption><authentication>open</authentication>
  <encryption>none</encryption><useOneX>false</useOneX></authEncryption></security></MSM>
</WLANProfile>"""


def netsh(args: str) -> str:
    r = subprocess.run(f"netsh wlan {args}", capture_output=True, shell=True)
    return (r.stdout + r.stderr).decode("cp949", "ignore").strip()


def current_ssid() -> str | None:
    for line in netsh("show interfaces").splitlines():
        key, sep, val = line.partition(":")
        if sep and key.strip() == "SSID":
            return val.strip()
    return None


def connect(ssid: str, wait_s: int) -> bool:
    netsh(f'connect name="{ssid}"')
    for _ in range(wait_s):
        if current_ssid() == ssid:
            return True
        time.sleep(1)
    return False


def main():
    home = current_ssid()
    if home != CAM_SSID:
        with tempfile.NamedTemporaryFile("w", suffix=".xml", delete=False, encoding="utf-8") as f:
            f.write(PROFILE)
        netsh(f'add profile filename="{f.name}" user=current')
        os.unlink(f.name)
    try:
        if home != CAM_SSID:
            print(f"{home} -> {CAM_SSID} 접속 중 (인터넷 끊김)")
            if not connect(CAM_SSID, 25):
                sys.exit("카메라 AP 접속 실패: 로봇 전원과 비전 모듈 LED 를 확인하세요")
            time.sleep(3)  # DHCP 주소 받기
        env = dict(os.environ, YOLO_OFFLINE="True", YOLO_AUTOINSTALL="False")
        args = sys.argv[1:]
        cmd = args.pop(0) if args and args[0] in ("run", "capture") else "run"
        subprocess.run([sys.executable, str(BENCH), cmd, "--url", CAM_URL, *args], env=env)
    finally:
        if home and home != CAM_SSID:
            ok = connect(home, 40)
            print(f"\n{home} 복귀 {'완료' if ok else '실패 — 작업 표시줄에서 직접 연결하세요'}")


if __name__ == "__main__":
    main()

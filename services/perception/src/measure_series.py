"""P0-1 측정 시리즈: 카메라 AP 에 한 번만 접속해 조건을 차례로 안내하며 측정한다.

조건마다 "공을 OO 로 옮기고 Enter" 안내가 나온다. s = 건너뛰기, q = 그만.
끝나면(중단해도) 원래 Wi-Fi 로 복귀하고 요약표를 출력한다.

  python services/perception/src/measure_series.py
  python services/perception/src/measure_series.py --only dist --balls 3 --mqtt-host 127.0.0.1
"""

import argparse
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from cam_session import CAM_SSID, CAM_URL, PROFILE, connect, current_ssid, netsh  # noqa: E402

BENCH = Path(__file__).with_name("ball_bench.py")

# (그룹, 세션 이름, 안내 문구, ball_bench 인자)
STEPS = [
    ("dist", "d030", "공 {balls}개를 렌즈에서 줄자로 30 cm 에 나란히", ["--distance-m", "0.3"]),
    ("dist", "d060", "공을 60 cm 로", ["--distance-m", "0.6"]),
    ("dist", "d090", "공을 90 cm 로", ["--distance-m", "0.9"]),
    ("dist", "d120", "공을 120 cm 로", ["--distance-m", "1.2"]),
    ("occl", "o25", "60 cm 에서 상자로 공 아래쪽 25 % 가리기", ["--distance-m", "0.6", "--occlusion", "25", "--obstacle", "box"]),
    ("occl", "o50", "60 cm 에서 공 50 % 가리기", ["--distance-m", "0.6", "--occlusion", "50", "--obstacle", "box"]),
    ("occl", "o75", "60 cm 에서 공 75 % 가리기", ["--distance-m", "0.6", "--occlusion", "75", "--obstacle", "box"]),
    ("move", "walk", "공을 90 cm 앞에 두고 로봇을 공 쪽으로 천천히 걷게 한 뒤", ["--distance-m", "0.9", "--robot-state", "walking"]),
    ("move", "turn", "공을 60 cm 앞에 두고 로봇을 제자리 회전시키면서", ["--distance-m", "0.6", "--robot-state", "turning"]),
    ("empty", "empty", "공을 모두 치우고 (공 없는 바닥)", ["--no-ball"]),
]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--only", nargs="*", choices=["dist", "occl", "move", "empty"], help="이 그룹만 측정")
    ap.add_argument("--balls", type=int, default=3, help="나란히 놓은 공 수 (기본 3: 파랑·빨강·초록)")
    ap.add_argument("--ball-color", default="blue,red,green")
    ap.add_argument("--frames", type=int, default=100)
    ap.add_argument("--prefix", default="", help="세션 이름 앞에 붙일 말 (예: 1112-)")
    ap.add_argument("--out", default="data/vision")
    args, extra = ap.parse_known_args()  # 나머지(--model, --classes, --mqtt-host …)는 ball_bench 로 넘긴다

    steps = [s for s in STEPS if not args.only or s[0] in args.only]
    home = current_ssid()
    if home != CAM_SSID:
        with tempfile.NamedTemporaryFile("w", suffix=".xml", delete=False, encoding="utf-8") as f:
            f.write(PROFILE)
        netsh(f'add profile filename="{f.name}" user=current')
        os.unlink(f.name)
    env = dict(os.environ, YOLO_OFFLINE="True", YOLO_AUTOINSTALL="False")
    done = []
    try:
        if home != CAM_SSID:
            print(f"{home} -> {CAM_SSID} 접속 중 (측정이 끝날 때까지 인터넷 끊김)")
            if not connect(CAM_SSID, 25):
                sys.exit("카메라 AP 접속 실패: 로봇 전원과 비전 모듈을 확인하세요")
            time.sleep(3)
        for n, (group, name, guide, bench_args) in enumerate(steps, 1):
            session = f"{args.prefix}{name}"
            ans = input(f"\n[{n}/{len(steps)}] {guide.format(balls=args.balls)} → 준비되면 Enter (s 건너뛰기, q 그만): ")
            if ans.strip().lower() == "q":
                break
            if ans.strip().lower() == "s":
                continue
            balls = [] if "--no-ball" in bench_args else ["--balls", str(args.balls), "--ball-color", args.ball_color]
            subprocess.run([sys.executable, str(BENCH), "run", "--url", CAM_URL, "--session", session,
                            "--frames", str(args.frames), "--out", args.out, *balls, *bench_args, *extra], env=env)
            done.append(session)
    finally:
        if home and home != CAM_SSID:
            ok = connect(home, 40)
            print(f"\n{home} 복귀 {'완료' if ok else '실패 — 작업 표시줄에서 직접 연결하세요'}")
    if done:
        print(f"\n측정한 세션: {', '.join(done)}")
        subprocess.run([sys.executable, str(BENCH), "summary", "--out", args.out], env=env)


if __name__ == "__main__":
    main()

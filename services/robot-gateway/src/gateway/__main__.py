"""수동 조작 CLI (v0.1).

사용 (services/robot-gateway/src 에서):
  python -m gateway COM5 ping
  python -m gateway COM5 status
  python -m gateway COM5 forward 50        # cm
  python -m gateway COM5 backup 20         # cm
  python -m gateway COM5 turn 90           # deg, + 좌회전
  python -m gateway COM5 stop
  python -m gateway COM5 calib             # 로봇이 정지한 상태에서 gyro 영점
  python -m gateway COM5 cmd '<RobotCommand JSON>'   # contracts 형식 그대로 실행
옵션: -v (로봇 출력 전부 표시)
"""

from __future__ import annotations

import argparse
import json
import sys
import time

from .commands import execute
from .link import MechDogLink


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="gateway")
    ap.add_argument("port")
    ap.add_argument("action", choices=["ping", "status", "forward", "backup", "turn", "stop",
                                       "calib", "cmd"])
    ap.add_argument("value", nargs="?")
    ap.add_argument("--robot-id", default="mechdog-01")
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args(argv)

    log = (lambda s: print("  <", s, file=sys.stderr)) if a.verbose else None
    link = MechDogLink(a.port, a.robot_id, log=log)
    link.open()
    try:
        t0 = time.time()
        if a.action == "cmd":
            for res in execute(link, json.loads(a.value)):
                print(json.dumps(res, ensure_ascii=False))
            return 0
        fn = {"ping": link.ping, "status": link.status, "stop": link.stop, "calib": link.calib}
        if a.action in fn:
            r = fn[a.action]()
        elif a.action == "forward":
            r = link.forward(float(a.value))
        elif a.action == "backup":
            r = link.backup(float(a.value))
        else:
            r = link.turn(float(a.value))
        dt = (time.time() - t0) * 1000
        if r is None:
            print(f"no reply ({dt:.0f} ms)")
            return 1
        print(f"{r.status} {r.fields}  ({dt:.0f} ms)")
        return 0 if r.status in ("ok", "completed") else 1
    finally:
        link.close()


if __name__ == "__main__":
    raise SystemExit(main())

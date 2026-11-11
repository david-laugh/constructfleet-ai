"""시리얼 포트를 한 번만 열어 두고 TCP 로 명령을 받는 게이트웨이 서버 (v0.1).

포트를 닫았다 다시 열면 로봇 → PC 응답이 끊기는 현상이 있어 (2026-11-10, CH340 + ESP32)
연결을 계속 유지한다. 명령은 localhost TCP 로 한 줄씩 받는다.

실행:   python -m gateway.server COM5 [--port 8765]
요청 (한 줄):
  forward 50 | backup 20 | turn 90 | stop | status | ping | calib | set KEY=VALUE ...
  cmd {RobotCommand JSON}
응답 (한 줄 JSON): {"status": ..., "fields": {...}, "ms": 왕복 시간} 또는 CommandResult 목록
"""

from __future__ import annotations

import argparse
import json
import socketserver
import sys
import threading
import time

from .commands import execute
from .link import MechDogLink

LINK: MechDogLink | None = None
LOCK = threading.Lock()          # 로봇 1대 → 명령 1개씩


def run_line(line: str):
    parts = line.split(None, 1)
    if not parts:
        return {"error": "empty"}
    op = parts[0]
    arg = parts[1] if len(parts) > 1 else ""
    t0 = time.time()
    if op == "cmd":
        return {"results": list(execute(LINK, json.loads(arg))),
                "ms": round((time.time() - t0) * 1000)}
    if op == "forward":
        r = LINK.forward(float(arg))
    elif op == "backup":
        r = LINK.backup(float(arg))
    elif op == "turn":
        r = LINK.turn(float(arg))
    elif op == "set":
        r = LINK.request("set", *arg.split())
    elif op in ("stop", "status", "ping", "calib"):
        r = getattr(LINK, op)()
    else:
        return {"error": f"unknown {op}"}
    ms = round((time.time() - t0) * 1000)
    if r is None:
        return {"status": "no_reply", "ms": ms}
    return {"status": r.status, "fields": r.fields, "ms": ms}


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        for raw in self.rfile:
            line = raw.decode("utf-8").strip()
            if not line:
                continue
            with LOCK:
                try:
                    out = run_line(line)
                except Exception as e:  # noqa: BLE001
                    out = {"error": repr(e)}
            print(">", line, "->", json.dumps(out, ensure_ascii=False), flush=True)
            self.wfile.write((json.dumps(out, ensure_ascii=False) + "\n").encode("utf-8"))


def main(argv=None) -> int:
    global LINK
    ap = argparse.ArgumentParser(prog="gateway.server")
    ap.add_argument("serial_port")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--robot-id", default="mechdog-01")
    a = ap.parse_args(argv)
    LINK = MechDogLink(a.serial_port, a.robot_id,
                       log=lambda s: print("  <", s, flush=True))
    LINK.open()
    print("serial open", a.serial_port, flush=True)
    srv = socketserver.ThreadingTCPServer(("127.0.0.1", a.port), Handler)
    srv.daemon_threads = True
    print(f"listening 127.0.0.1:{a.port}", flush=True)
    try:
        srv.serve_forever()
    finally:
        LINK.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())

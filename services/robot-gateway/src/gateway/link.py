"""MechDog USB 시리얼 연결 (v0.1).

로봇에서 firmware/mechdog/src/gw_robot.py 가 main.py 로 실행 중이어야 한다.
한 줄 텍스트 프로토콜: PC → 로봇 "<seq> <명령> [인자]", 로봇 → PC "@<seq> <상태> key=value ...".
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field

import serial

FINAL = {"ok", "completed", "failed", "cancelled", "superseded", "rejected"}


@dataclass
class Reply:
    seq: int
    status: str
    fields: dict = field(default_factory=dict)
    t_recv: float = 0.0          # time.time() 수신 시각 (gateway_observed)

    @classmethod
    def parse(cls, line: str, t: float) -> "Reply | None":
        if not line.startswith("@"):
            return None
        parts = line[1:].split()
        if len(parts) < 2:
            return None
        try:
            seq = int(parts[0])
        except ValueError:
            return None
        kv = {}
        for p in parts[2:]:
            if "=" in p:
                k, v = p.split("=", 1)
                try:
                    kv[k] = float(v) if any(c in v for c in ".e") else int(v)
                except ValueError:
                    kv[k] = v
        return cls(seq, parts[1], kv, t)


class MechDogLink:
    """로봇 1대와의 USB 시리얼 연결."""

    def __init__(self, port: str, robot_id: str = "mechdog-01", baud: int = 115200,
                 log=None):
        self.port = port
        self.robot_id = robot_id
        self.baud = baud
        self.log = log or (lambda s: None)
        self._ser: serial.Serial | None = None
        self._seq = 0
        self._lock = threading.Lock()
        self._cv = threading.Condition()
        self._replies: dict[int, list[Reply]] = {}
        self._stop = threading.Event()
        self._reader: threading.Thread | None = None

    # ---- 연결 ----------------------------------------------------------------
    def open(self, wait_ready_s: float = 0.0) -> None:
        s = serial.Serial()
        s.port = self.port
        s.baudrate = self.baud
        s.timeout = 0.05
        # CH340 의 DTR/RTS 가 바뀌면 ESP32 가 재부팅되므로 열기 전에 꺼 둔다
        s.dtr = False
        s.rts = False
        s.open()
        self._ser = s
        self._stop.clear()
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()
        if wait_ready_s:
            self.wait(0, wait_ready_s)

    def close(self) -> None:
        self._stop.set()
        if self._reader:
            self._reader.join(1)
        if self._ser:
            self._ser.close()
            self._ser = None

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, *exc):
        try:
            self.stop()
        finally:
            self.close()

    def _read_loop(self) -> None:
        buf = b""
        while not self._stop.is_set():
            try:
                data = self._ser.read(256)
            except serial.SerialException:
                break
            if not data:
                continue
            buf += data
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").strip()
                if not line:
                    continue
                self.log(line)
                r = Reply.parse(line, time.time())
                if r is None:
                    continue
                with self._cv:
                    self._replies.setdefault(r.seq, []).append(r)
                    self._cv.notify_all()

    # ---- 송수신 --------------------------------------------------------------
    def send(self, cmd: str, *args) -> int:
        with self._lock:
            self._seq += 1
            seq = self._seq
            line = " ".join([str(seq), cmd] + [str(a) for a in args]) + "\n"
            self._ser.write(line.encode())
            self._ser.flush()
        return seq

    def wait(self, seq: int, timeout: float, statuses=FINAL) -> Reply | None:
        """seq 의 응답 중 statuses 에 해당하는 첫 응답을 기다린다."""
        end = time.time() + timeout
        with self._cv:
            while True:
                for r in self._replies.get(seq, []):
                    if seq == 0 or r.status in statuses:
                        return r
                left = end - time.time()
                if left <= 0:
                    return None
                self._cv.wait(left)

    def replies(self, seq: int) -> list[Reply]:
        with self._cv:
            return list(self._replies.get(seq, []))

    def request(self, cmd: str, *args, timeout: float = 2.0) -> Reply | None:
        return self.wait(self.send(cmd, *args), timeout)

    # ---- 편의 API (cm, deg) --------------------------------------------------
    def ping(self) -> Reply | None:
        return self.request("ping")

    def status(self) -> Reply | None:
        return self.request("status")

    def stop(self) -> Reply | None:
        return self.request("stop")

    def calib(self) -> Reply | None:
        return self.request("calib", timeout=4.0)

    def forward(self, cm: float, step: int = 100, hold: bool = True,
                timeout: float | None = None) -> Reply | None:
        return self._move(abs(cm) / 100.0, step, hold, timeout)

    def backup(self, cm: float, step: int = 50, timeout: float | None = None) -> Reply | None:
        return self._move(-abs(cm) / 100.0, step, False, timeout)

    def turn(self, deg: float, timeout: float | None = None) -> Reply | None:
        t = timeout or abs(deg) / 10.0 * 2 + 5
        return self.request("turn", "%.4f" % math.radians(deg), timeout=t)

    def _move(self, dist_m: float, step: int, hold: bool, timeout: float | None):
        t = timeout or abs(dist_m) * 100 / 6.0 + 5
        return self.request("move", "%.4f" % dist_m, "step=%d" % step,
                            "hold=%d" % int(hold), timeout=t)

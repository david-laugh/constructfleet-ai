"""MechDog USB serial (MicroPython raw REPL) client + rotation-scan controller.

Verified on 2026-11-09: COM8 = CH340, MicroPython 1.21 "MechDog with ESP32", factory main.py (BLE app)
running in background threads, REPL idle. The port is opened with DTR/RTS low to avoid resetting the board.

Only used when the service runs on the HOST (Docker Desktop on Windows cannot pass COM ports through).
The robot side is firmware/mechdog/localization_rotscan/rotscan.py (uploaded as /rotscan.py).
"""

from __future__ import annotations

import ast
import threading
import time
import uuid
from pathlib import Path

from localization.common import utc_iso, wall_time

ROTSCAN_SOURCE = Path(__file__).resolve().parents[5] / "firmware" / "mechdog" / "localization_rotscan" / "rotscan.py"


class ReplError(RuntimeError):
    pass


class RawRepl:
    """Minimal MicroPython raw-REPL protocol (Ctrl-A ... Ctrl-D). Never sends Ctrl-C / soft reset."""

    def __init__(self, port: str, baud: int = 115200, timeout: float = 5.0):
        import serial  # pyserial (host only)

        s = serial.Serial()
        s.port, s.baudrate, s.timeout = port, baud, 0.05
        s.dtr = False
        s.rts = False
        s.open()
        self.s = s
        self.timeout = timeout

    def close(self) -> None:
        try:
            self.s.close()
        except Exception:
            pass

    def _read_until(self, marker: bytes, timeout: float) -> bytes:
        buf = b""
        t_end = time.time() + timeout
        while time.time() < t_end:
            chunk = self.s.read(4096)
            if chunk:
                buf += chunk
                if marker in buf:
                    return buf
        raise ReplError(f"timeout waiting for {marker!r}; got {buf[-200:]!r}")

    def exec(self, code: str, timeout: float | None = None) -> str:
        t = timeout or self.timeout
        self.s.reset_input_buffer()
        self.s.write(b"\r\x01")  # enter raw REPL
        self._read_until(b"raw REPL; CTRL-B to exit\r\n>", t)
        data = code.encode()
        for i in range(0, len(data), 64):  # small slices: the ESP32 UART drops bytes on long bursts
            self.s.write(data[i:i + 64])
            self.s.flush()
            time.sleep(0.02)
        self.s.write(b"\x04")
        # reply: "OK" <stdout> \x04 <stderr> \x04 ">"  (accumulate in ONE buffer)
        buf = b""
        t_end = time.time() + t
        while time.time() < t_end:
            buf += self.s.read(4096)
            i = buf.find(b"OK")
            if i >= 0 and buf.count(b"\x04", i) >= 2 and buf.rstrip().endswith(b">"):
                break
        else:
            self.s.write(b"\x02")
            raise ReplError(f"raw REPL timeout; got {buf[-200:]!r}")
        body = buf[buf.find(b"OK") + 2:]
        out, err = body.split(b"\x04")[:2]
        self.s.write(b"\x02")  # back to friendly REPL (background threads keep running)
        time.sleep(0.05)
        if err.strip():
            raise ReplError(err.decode(errors="replace").strip())
        return out.decode(errors="replace").strip()

    def eval_literal(self, expr: str, timeout: float | None = None):
        return ast.literal_eval(self.exec(f"print(repr({expr}))", timeout))

    def write_file(self, name: str, text: str) -> None:
        self.exec(f"_f=open({name!r},'w')")
        try:
            for i in range(0, len(text), 192):
                self.exec(f"_f.write({text[i:i + 192]!r})")
        finally:
            self.exec("_f.close(); del _f")
        size = self.eval_literal(f"__import__('os').stat({name!r})[6]")
        if size != len(text.encode()):
            raise ReplError(f"upload size mismatch: robot {size} B, local {len(text.encode())} B")


class MechDogRotationController:
    """Stepwise rotation scan executed autonomously on the robot (rotscan.py)."""

    DEFAULTS = {"step_mm": 10, "angle_deg": 25, "move_ms": 1200, "settle_ms": 1200, "steps": 1,
                "countdown_s": 15, "max_total_s": 120, "min_dist_cm": 8, "min_battery_mv": 7000}

    def __init__(self, robot_id: str, port: str):
        self.robot_id = robot_id
        self.port = port
        self.lock = threading.Lock()
        self.last_status: dict | None = None
        self.last_error: str | None = None
        self.firmware: dict | None = None
        self.commands: list[dict] = []

    def _with_repl(self, fn):
        with self.lock:
            repl = RawRepl(self.port)
            try:
                return fn(repl)
            finally:
                repl.close()

    # ---------------------------------------------------------------- probe
    def probe(self) -> dict:
        def f(r: RawRepl):
            impl = r.exec("import sys, os; print(sys.implementation._machine)")
            files = r.eval_literal("os.listdir('/')")
            has_dog = r.eval_literal("'mechdog' in globals()")
            st = r.eval_literal("__import__('rotscan').status()") if "rotscan.py" in files else None
            return {"machine": impl, "files": files, "mechdog_object": has_dog, "rotscan": st}

        try:
            self.firmware = self._with_repl(f)
            self.last_status = (self.firmware or {}).get("rotscan")
            self.last_error = None
        except Exception as exc:
            self.firmware = None
            self.last_error = f"{type(exc).__name__}: {exc}"
        return self.capabilities()

    def upload(self) -> dict:
        text = ROTSCAN_SOURCE.read_text(encoding="utf-8")

        def f(r: RawRepl):
            r.write_file("rotscan.py", text)
            # drop a previously imported (old) module so the new file is used without a reboot
            r.exec("import sys\n"
                   "if 'rotscan' in sys.modules:\n"
                   "    sys.modules['rotscan'].stop()\n"
                   "    del sys.modules['rotscan']\n")
            return r.eval_literal("__import__('rotscan').VERSION")

        version = self._with_repl(f)
        self.probe()
        return {"uploaded": "rotscan.py", "version": version}

    # ---------------------------------------------------------- interface
    def capabilities(self) -> dict:
        fw = self.firmware or {}
        installed = fw.get("rotscan") is not None
        ok = bool(fw) and fw.get("mechdog_object") and installed
        reason = None
        if not fw:
            reason = f"MechDog USB REPL 응답 없음 ({self.port}): {self.last_error or '미확인'}"
        elif not fw.get("mechdog_object"):
            reason = "로봇 REPL 에 mechdog 객체가 없음 (factory main.py 미실행)"
        elif not installed:
            reason = "로봇에 rotscan.py 가 없음 → 업로드 필요"
        return {
            "available": bool(ok),
            "controller": "mechdog_serial_rotscan",
            "port": self.port,
            "reason": reason,
            "scan_mode": "commanded_stepwise",
            "defaults": self.DEFAULTS,
            "firmware": fw or None,
            "robot_status": self.last_status,
            "note": "명령 회전각은 측정값이 아님. 실제 회전은 카메라 영상 Yaw 로 측정. 비상 시 로봇 전원 스위치 OFF.",
        }

    def start_scan(self, params: dict) -> dict:
        p = {**self.DEFAULTS, **{k: v for k, v in params.items() if k in self.DEFAULTS and v is not None}}
        for k in p:
            p[k] = int(p[k])
        args = ", ".join(f"{k}={v}" for k, v in p.items())
        command_id = f"rotscan-{uuid.uuid4().hex[:8]}"
        args += f", tag={command_id!r}"  # pairs the robot log with this PC scan
        code = ("import rotscan\n"
                "_d = lambda: _SONER_DISTANCE\n"
                "_b = getattr(__import__('Hiwonder'), 'Battery_power', None)\n"
                f"print(repr(rotscan.start(mechdog, sonar=globals().get('i2csonar'), dist=_d, battery=_b, {args})))")
        accepted = ast.literal_eval(self._with_repl(lambda r: r.exec(code)))
        rec = {
            "robot_id": self.robot_id,
            "command_id": command_id,
            "timestamp": utc_iso(wall_time()),
            "params": accepted,
            # commanded (not measured) total turn = steps x angle parameter
            "requested_yaw_change_rad": None,
            "commanded_angle_param_deg_per_step": accepted["angle_deg"],
            "execution_status": "accepted",
        }
        self.commands.append(rec)
        return rec

    def rotate_relative(self, yaw_change_rad: float):
        raise NotImplementedError("use start_scan(); open-loop yaw per step is measured by the camera")

    def refresh_status(self) -> dict | None:
        try:
            self.last_status = self._with_repl(lambda r: r.eval_literal("__import__('rotscan').status()"))
            self.last_error = None
        except Exception as exc:  # cable unplugged during the scan is expected
            self.last_error = f"{type(exc).__name__}: {exc}"
            return None
        return self.last_status

    def fetch_log(self) -> dict | None:
        """Full rotscan status incl. the whole log (ranging samples). Needs the USB cable (after the scan)."""
        def f(r: RawRepl):
            # the whole log does not fit into one repr on the robot (MemoryError at ~200 entries): read slices
            st = r.eval_literal("__import__('gc').collect() or __import__('rotscan').status()")
            n = r.eval_literal("len(__import__('rotscan')._state['log'])")
            log = []
            for i in range(0, n, 20):
                log += r.eval_literal(f"__import__('rotscan')._state['log'][{i}:{i + 20}]")
            st["log"] = log
            return st

        try:
            st = self._with_repl(f)
            self.last_status = {**st, "log": st.get("log", [])[-40:]}
            self.last_error = None
            return st
        except Exception as exc:
            self.last_error = f"{type(exc).__name__}: {exc}"
            return None

    def stop(self) -> bool:
        try:
            self._with_repl(lambda r: r.exec("import rotscan; rotscan.stop(); mechdog.move(0, 0)"))
            return True
        except Exception as exc:
            self.last_error = f"stop failed (cable unplugged?): {exc}"
            return False

"""PC side of the Dogistics MechDog bridge (firmware/mechdog/dogistics_bridge/dgbridge.py + dgnet.py).

Two transports to the same robot-side functions:
  * USB  (MechDogBridge):      CH340 COM port -> MicroPython raw REPL (115200 bps). Used for upload / setup.
  * Wi-Fi (MechDogWifiBridge): UDP datagrams to dgnet.py on the robot (after `wifi_setup` over USB the cable
                               can be removed).
The official UART slave protocol (IO32/IO33, 9600 bps, `CMD|..|$`) is NOT used: no stop/time/distance
parameters, no yaw, no link-loss stop.

Every motion is executed and supervised by the robot-side control thread. While a motion runs the PC polls
`poll(seq)` (= heartbeat) every `hb_period_s`; if the PC goes silent (crash, cable pulled, Wi-Fi lost) the robot stops
by itself after `hb_timeout_ms` (robot-side, default 800 ms).

Commanded values are not measurements: results carry the robot-measured gyro yaw change and the calibrated
ultrasonic distance before/after; travelled distance must be measured (tape, SLAM after scale calibration).
"""

from __future__ import annotations

import ast
import hashlib
import json
import math
import secrets
import socket
import time
from dataclasses import dataclass
from pathlib import Path

from localization.common import repo_root
from localization.explore.robot import Health, Outcome, RangeReading
from localization.scan.mechdog_serial import RawRepl, ReplError

FW_DIR = repo_root() / "firmware" / "mechdog" / "dogistics_bridge"
BRIDGE_SOURCE = FW_DIR / "dgbridge.py"
NET_SOURCE = FW_DIR / "dgnet.py"
MODULE_SOURCES = {"dgbridge": FW_DIR / "dgbridge.py", "dgnet": FW_DIR / "dgnet.py", "dgmqtt": FW_DIR / "dgmqtt.py"}
BOOT_SOURCE = FW_DIR / "dg_main.py"
# 2026-11-11 mechdog-01 was reflashed with MechDog_260306 firmware: its factory main.py (BLE+Wi-Fi, MechDog instance
# named `doghw`) differs from the 2024 one kept in mechdog-01_factory/ (sha256 8e9604878bb3...).
FACTORY_MAIN = Path(__file__).resolve().parents[3] / "data" / "robot_backup" / "mechdog-01_factory_260306" / "main.py"
FACTORY_MAIN_SHA256 = "1bf4592bef08948004508984b9fce34747a3ef5a6dd94751ae07425ca3e19c37"
DATA_DIR = Path(__file__).resolve().parents[3] / "data"
WIFI_CRED_FILE = DATA_DIR / "secrets" / "wifi.json"          # user-provided, git-ignored
SESSION_FILE = DATA_DIR / "outputs" / "robot_bridge" / "wifi_session.json"

# measured 2026-11-11 (mechdog-01, flat board, perpendicular, 10-76 cm): sensor = A * true + B
SONAR_A, SONAR_B = 0.9438, 5.21
SONAR_VERIFIED_CM = (10.0, 76.2)
MULTI_ECHO_SPREAD_CM = 3.0  # standstill spread above this = more than one echo source

START_CODE = (
    "import dgbridge, Hiwonder, Hiwonder_IIC\n"
    "if not dgbridge._running:\n"
    # QMI8658() starts its own reader thread; the board allows only a few threads -> reuse an existing instance
    "    _dg_imu = globals().get('_dg_imu') or globals().get('_i') or Hiwonder_IIC.QMI8658(Hiwonder_IIC.IIC(1))\n"
    "    dgbridge.start(mechdog, sonar=i2csonar, imu=_dg_imu, battery=Hiwonder.Battery_power{cfg})\n"
    "print(repr(dgbridge.status()))"
)


class BridgeError(RuntimeError):
    pass


@dataclass
class MotionResult:
    seq: int
    kind: str
    status: str            # completed | stopped | rejected | lost
    reason: str | None
    run_ms: int | None
    yaw_deg: float | None  # robot gyro, measured (incl. settle)
    sonar_cm_before: float | None
    sonar_cm_after: float | None
    raw: dict

    @property
    def ok(self) -> bool:
        return self.status == "completed"


class _BridgeAPI:
    """Robot-function calls shared by both transports. Subclasses implement `_call(op, *args)`."""

    real = True
    hb_period_s = 0.15
    range_samples = 5

    def _init_common(self):
        self.seq = int(time.time()) % 100000
        self.log: list[dict] = []
        self._t0 = time.monotonic()

    def _call(self, op: str, *args):  # pragma: no cover - abstract
        raise NotImplementedError

    # ------------------------------------------------------------------ sensors / status
    def get_status(self) -> dict:
        return self._call("status")

    def get_ultrasonic_distance(self, n: int | None = None, gap_s: float = 0.12) -> dict:
        """Median of n bridge readings (robot standing still). cm = calibrated, raw = sensor value."""
        raws, cms = [], []
        for _ in range(n or self.range_samples):
            st = self.get_status()
            raws.append(st["sonar_raw"])
            cms.append(st["sonar_cm"])
            time.sleep(gap_s)
        valid = sorted(c for c in cms if c is not None)
        if len(valid) != len(cms) or not valid:
            return {"cm": None, "valid": False, "in_verified_range": False, "multi_echo": False, "raw": raws,
                    "samples_cm": cms}
        # Two echo groups were observed on 2026-11-11 (e.g. 53 and 73 cm in one standstill): a side object inside
        # the wide beam. Then the NEAREST group is reported (conservative for stopping) and flagged.
        multi = valid[-1] - valid[0] > MULTI_ECHO_SPREAD_CM
        near = [c for c in valid if c - valid[0] <= MULTI_ECHO_SPREAD_CM]
        cm = near[len(near) // 2] if multi else valid[len(valid) // 2]
        verified = SONAR_VERIFIED_CM[0] <= cm <= SONAR_VERIFIED_CM[1]
        return {"cm": cm, "valid": True, "in_verified_range": verified, "multi_echo": multi, "raw": raws,
                "samples_cm": cms}

    def get_imu(self) -> dict:
        st = self.get_status()
        return {"roll_pitch_deg": st["angle"], "yaw_deg_integrated": st["yaw_deg"], "gyro_bias": st["gyro_bias"],
                "note": "yaw = gyro z integral since bridge start (drifts); roll/pitch from QMI8658.read_angle()"}

    def get_battery_mv(self) -> int | None:
        return self.get_status()["battery_mv"]

    # ------------------------------------------------------------------ motion
    def _next_seq(self) -> int:
        self.seq += 1
        return self.seq

    def _wait(self, seq: int, timeout_s: float) -> MotionResult:
        """Heartbeat (poll) while the robot executes; return the robot-side result."""
        t_end = time.monotonic() + timeout_s
        r = None
        while time.monotonic() < t_end:
            try:
                r = self._call("poll", seq)
            except (BridgeError, ReplError, OSError):
                r = None  # one lost poll is tolerated; the robot stops by itself if the link stays down
            if r is not None and r.get("status") in ("completed", "stopped", "rejected"):
                break
            time.sleep(self.hb_period_s)
        else:
            self.stop()
            r = {"seq": seq, "kind": "?", "status": "lost", "reason": "pc_wait_timeout"}
        res = MotionResult(seq, r.get("kind", "?"), r["status"], r.get("reason"), r.get("run_ms"), r.get("yaw_deg"),
                           r.get("sonar_cm_before"), r.get("sonar_cm_after"), r)
        self.log.append({"t": time.monotonic() - self._t0, **r})
        return res

    def _request(self, op: str, seq: int, args: tuple, timeout_s: float) -> MotionResult:
        r = self._call(op, seq, *args)
        if r.get("status") == "rejected":
            self.log.append({"t": time.monotonic() - self._t0, **r})
            return MotionResult(seq, "request", "rejected", r.get("reason"), None, None, None, None, r)
        return self._wait(seq, timeout_s)

    def move_forward(self, step_mm: int, ms: int) -> MotionResult:
        """move(step_mm, 0) for at most ms (robot stops early on obstacle, link loss, invalid sonar)."""
        seq = self._next_seq()
        return self._request("forward", seq, (int(step_mm), int(ms)), ms / 1000 + 4.0)

    def turn_left(self, deg: float) -> MotionResult:
        seq = self._next_seq()
        return self._request("turn", seq, (abs(float(deg)),), 15.0)

    def turn_right(self, deg: float) -> MotionResult:
        seq = self._next_seq()
        return self._request("turn", seq, (-abs(float(deg)),), 15.0)

    def calibrate_gyro(self, ms: int = 1500) -> dict:
        seq = self._next_seq()
        self._call("calib", seq, int(ms))
        t_end = time.monotonic() + ms / 1000 + 3
        while time.monotonic() < t_end:
            r = self._call("result", seq)
            if r:
                return r
            time.sleep(0.2)
        raise BridgeError("calibration result missing")

    def stop(self) -> bool:
        return self._call("stop")

    def emergency_stop(self) -> bool:
        return self._call("estop")

    def clear_estop(self) -> bool:
        return self._call("clear_estop")

    # --------------------------------------------- exploration controller interface (explore/robot.py)
    def now(self) -> float:
        return time.monotonic() - self._t0

    def read_range(self) -> RangeReading:
        d = self.get_ultrasonic_distance()
        t = self.now()
        if not d["valid"]:
            return RangeReading(t, None, False, "no_echo", d["samples_cm"])
        if not d["in_verified_range"]:
            return RangeReading(t, None, False, "out_of_range", d["samples_cm"])
        return RangeReading(t, d["cm"] / 100.0, True, "multi_echo_nearest" if d["multi_echo"] else None, d["samples_cm"])

    def health(self) -> Health:
        try:
            st = self.get_status()
        except (ReplError, BridgeError, OSError) as exc:
            return Health(False, None, False, None, f"error:{exc}")
        return Health(bool(st["running"] and st["ready"]), 0.0, bool(st["estop"]),
                      (st["battery_mv"] or 0) / 1000 or None, st["mode"])

    def turn(self, angle_rad: float) -> Outcome:
        deg = math.degrees(angle_rad)
        r = self.turn_left(deg) if deg > 0 else self.turn_right(deg)
        return _outcome(r, angle_rad)

    def forward(self, distance_m: float) -> Outcome:
        """Distance -> (step, ms) needs the forward calibration (Phase 4). Until then refuse."""
        cal = FORWARD_CAL
        if cal is None:
            return Outcome("rejected", "forward_not_calibrated", distance_m)
        ms = int(max(300, distance_m * 100 / cal["cm_per_s"] * 1000))
        return _outcome(self.move_forward(cal["step_mm"], ms), distance_m)


class MechDogBridge(_BridgeAPI):
    """USB raw-REPL transport (also used for upload and Wi-Fi setup)."""

    name = "mechdog_bridge_usb"

    def __init__(self, port: str = "COM8", robot_id: str = "mechdog-01"):
        self.port = port
        self.robot_id = robot_id
        self.repl: RawRepl | None = None
        self._init_common()

    def connect(self) -> dict:
        if self.repl is None:
            self.repl = RawRepl(self.port, timeout=5.0)
        return self.probe()

    def close(self) -> None:
        if self.repl is not None:
            self.repl.close()
            self.repl = None

    def _x(self, code: str, timeout: float = 5.0) -> str:
        if self.repl is None:
            raise BridgeError("not connected")
        return self.repl.exec(code, timeout)

    def _ev(self, expr: str, timeout: float = 5.0):
        return ast.literal_eval(self._x(f"print(repr({expr}))", timeout))

    def _call(self, op: str, *args):
        return self._ev(f"__import__('dgbridge').{op}({', '.join(repr(a) for a in args)})")

    def probe(self) -> dict:
        files = self._ev("__import__('os').listdir('/')")
        info = {"machine": self._x("import sys; print(sys.implementation._machine)"), "files": files,
                "mechdog_object": self._ev("'mechdog' in globals()"),
                "bridge_file": "dgbridge.py" in files or "dgbridge.mpy" in files}
        if info["bridge_file"]:
            info["bridge_version"] = self._ev("__import__('dgbridge').VERSION")
            info["bridge_running"] = self._ev("__import__('dgbridge')._running")
        info["local_version"] = local_version()
        return info

    def remote_sha256(self, name: str) -> str | None:
        """Chunked hash on the robot (reading the whole file at once raises MemoryError)."""
        if name not in self._ev("__import__('os').listdir('/')"):
            return None
        return self._x("import gc, uhashlib, ubinascii\ngc.collect()\n_h=uhashlib.sha256()\n"
                       f"_f=open({name!r},'rb')\nwhile True:\n  _c=_f.read(512)\n  if not _c: break\n  _h.update(_c)\n"
                       "_f.close()\nprint(ubinascii.hexlify(_h.digest()).decode())\ndel _h, _f, _c\ngc.collect()")

    def _write_bin(self, name: str, data: bytes) -> None:
        self._x(f"_f=open({name!r},'wb')")
        try:
            for i in range(0, len(data), 128):
                self._x(f"_f.write({data[i:i + 128]!r})")
        finally:
            self._x("_f.close(); del _f")
        size = self._ev(f"__import__('os').stat({name!r})[6]")
        if size != len(data):
            raise BridgeError(f"{name}: upload size mismatch robot {size} B local {len(data)} B")

    def _upload_one(self, src: Path, module: str) -> dict:
        """Upload the module PRE-COMPILED as /<module>.mpy and remove /<module>.py.

        Compiling a .py on the robot makes MicroPython 1.21 grow its heap by ~47 KB out of the ESP-IDF heap,
        which leaves Wi-Fi without memory (link dropped seconds after DGNET READY, measured 2026-11-11).
        Importing bytecode avoids the compiler entirely."""
        name = module + ".mpy"
        data = compile_mpy(src)
        local = hashlib.sha256(data).hexdigest()
        files = self._ev("__import__('os').listdir('/')")
        if self.remote_sha256(name) == local and module + ".py" not in files:
            return {"file": name, "sha256": local, "changed": False}
        if self._ev(f"'{module}' in __import__('sys').modules and getattr(__import__('sys').modules['{module}'], '_running', False)"):
            raise BridgeError(f"{module} is running on the robot; power-cycle it before re-uploading")
        tmp = module + ".tmp"
        self._write_bin(tmp, data)
        if self.remote_sha256(tmp) != local:
            self._x(f"import os; os.remove({tmp!r})")
            raise BridgeError(f"{name}: hash mismatch after transfer")
        # .py is imported before .mpy, so the source copy must go (the repo keeps the source)
        self._x(f"import os, sys\nfor _n in ({name!r}, {module + '.py'!r}):\n  try:\n    os.remove(_n)\n  except OSError:\n"
                f"    pass\nos.rename({tmp!r}, {name!r})\nif '{module}' in sys.modules: del sys.modules['{module}']")
        h = self.remote_sha256(name)
        if h != local:
            raise BridgeError(f"{name}: hash mismatch robot {h} local {local}")
        return {"file": name, "sha256": h, "changed": True}

    def upload(self, modules: tuple[str, ...] = ("dgbridge", "dgnet")) -> dict:
        """Write /<module>.mpy (bytecode; main.py untouched). Skips identical files."""
        files = [self._upload_one(MODULE_SOURCES[m], m) for m in modules]
        # transports hold a reference to the dgbridge module object: drop ALL so the next import loads the new code
        self._x("import sys\nfor _m in ('dgnet', 'dgmqtt', 'dgbridge'):\n  if _m in sys.modules: del sys.modules[_m]")
        return {"files": files, "version": self._ev("__import__('dgbridge').VERSION")}

    def read_log(self) -> list[str]:
        """Robot event log (/dglog.1 then /dglog.txt, written by dgbridge >= 0.3.1), read in chunks."""
        lines: list[str] = []
        files = self._ev("__import__('os').listdir('/')")
        for name in ("dglog.1", "dglog.txt"):
            if name not in files:
                continue
            size = self._ev(f"__import__('os').stat({name!r})[6]")
            text = ""
            for off in range(0, size, 384):
                text += self._ev(f"(lambda f:(f.seek({off}),f.read(384),f.close())[1])(open({name!r}))")
            lines += text.splitlines()
        return lines

    def _write_verified(self, name: str, text: str) -> str:
        """Write via a temporary file, check the hash, then rename (a broken transfer never replaces `name`)."""
        local = hashlib.sha256(text.encode()).hexdigest()
        tmp = name + ".tmp"
        self.repl.write_file(tmp, text)
        h = self.remote_sha256(tmp)
        if h != local:
            self._x(f"import os; os.remove({tmp!r})")
            raise BridgeError(f"{name}: hash mismatch robot {h} local {local}")
        self._x(f"import os\ntry:\n  os.remove({name!r})\nexcept OSError:\n  pass\nos.rename({tmp!r}, {name!r})")
        if self.remote_sha256(name) != local:
            raise BridgeError(f"{name}: hash mismatch after rename")
        return local

    def install_boot(self) -> dict:
        """Keep the factory main.py as /factory_main.py, then install dg_main.py as /main.py (approved 2026-11-11)."""
        factory = FACTORY_MAIN.read_bytes().decode("utf-8")  # keep original line endings
        if hashlib.sha256(factory.encode()).hexdigest() != FACTORY_MAIN_SHA256:
            raise BridgeError("PC factory backup hash differs from the recorded one")
        out = {}
        cur = self.remote_sha256("main.py")
        if self.remote_sha256("factory_main.py") != FACTORY_MAIN_SHA256:
            if cur != FACTORY_MAIN_SHA256:
                raise BridgeError(f"robot main.py is not the factory file ({cur}); refusing to continue")
            out["factory_main.py"] = self._write_verified("factory_main.py", factory)
        out["main.py"] = self._write_verified("main.py", BOOT_SOURCE.read_text(encoding="utf-8"))
        out["files"] = self._ev("__import__('os').listdir('/')")
        out["note"] = "power-cycle the robot (USB out -> switch OFF -> ON -> USB in) to boot the new main.py"
        return out

    def restore_factory(self) -> dict:
        factory = FACTORY_MAIN.read_bytes().decode("utf-8")  # keep original line endings
        h = self._write_verified("main.py", factory)
        if h != FACTORY_MAIN_SHA256:
            raise BridgeError("restored main.py hash differs from the factory hash")
        return {"main.py": h, "factory": True, "note": "power-cycle the robot"}

    def start(self, **cfg) -> dict:
        """Start the robot control thread (no motion; ~1.5 s gyro bias calibration, keep the robot still)."""
        extra = "".join(f", {k}={v!r}" for k, v in cfg.items())
        st = ast.literal_eval(self._x(START_CODE.format(cfg=extra), 8.0))
        t_end = time.monotonic() + 5.0
        while not st.get("ready") and time.monotonic() < t_end:
            time.sleep(0.3)
            st = self.get_status()
        if not st.get("ready"):
            raise BridgeError(f"bridge not ready: {st}")
        return st

    def shutdown(self) -> bool:
        return self._call("shutdown")

    def wifi_setup(self, cred_file: Path = WIFI_CRED_FILE, udp_port: int = 9750, timeout_s: float = 60.0) -> dict:
        """Upload (if changed), then launch dgnet.run() on the robot: join Wi-Fi, start the bridge (gyro calibration,
        robot still) and serve UDP in the REPL thread. Returns once the robot prints DGNET READY; the robot keeps
        running and the USB cable can be removed. Credentials are read from a local git-ignored file and passed in
        the call only (never written to the robot or to any log)."""
        if not cred_file.is_file():
            raise BridgeError(f"credential file missing: {cred_file} (JSON with 'ssid' and 'password')")
        cred = json.loads(cred_file.read_text(encoding="utf-8"))
        if self._ev("'dgbridge' in __import__('sys').modules and __import__('dgbridge')._running"):
            raise BridgeError("bridge already running on the robot; power-cycle it first")
        up = self.upload()
        token = secrets.token_hex(8)
        code = ("import dgnet, Hiwonder\n"
                f"dgnet.run({cred['ssid']!r}, {cred['password']!r}, {token!r}, {int(udp_port)}, dog=mechdog, "
                "sonar=i2csonar, imu=globals().get('_dg_imu'), battery=Hiwonder.Battery_power)\n")
        line = self._launch(code, b"DGNET READY", timeout_s)
        _, _, ip, port = line.split()
        session = {"ip": ip, "port": int(port), "token": token, "created": time.strftime("%Y-%m-%dT%H:%M:%S"),
                   "bridge_version": local_version()}
        SESSION_FILE.parent.mkdir(parents=True, exist_ok=True)
        SESSION_FILE.write_text(json.dumps(session, indent=2), encoding="utf-8")
        return {"upload": up, "ip": ip, "port": int(port), "session_file": str(SESSION_FILE),
                "note": "robot serves Wi-Fi in its REPL thread; USB may be removed. USB Ctrl-C (usb-interrupt) stops it."}

    def heap(self) -> dict:
        """MicroPython GC heap and ESP-IDF data heap (what Wi-Fi allocates from), measured in the idle REPL."""
        return self._ev("(lambda gc, e: (gc.collect(), {'gc_free': gc.mem_free(), 'gc_alloc': gc.mem_alloc(), "
                        "'idf': [list(h) for h in e.idf_heap_info(e.HEAP_DATA)]})[1])"
                        "(__import__('gc'), __import__('esp32'))")

    def mqtt_setup(self, host: str, port: int, robot_id: str, cred_file: Path = WIFI_CRED_FILE,
                   timeout_s: float = 60.0) -> dict:
        """Upload dgbridge + dgmqtt, then launch dgmqtt.run() on the robot (joins Wi-Fi, connects to the broker,
        gyro calibration - robot must stand still - and serves in the REPL thread). Wi-Fi and MQTT credentials are
        passed in the call only (never written to the robot or to a log). Writes mqtt_session.json."""
        from localization.robot.mqtt_link import SESSION_FILE as MQTT_SESSION, load_mqtt_secrets

        if not cred_file.is_file():
            raise BridgeError(f"credential file missing: {cred_file} (JSON with 'ssid' and 'password')")
        cred = json.loads(cred_file.read_text(encoding="utf-8"))
        robot = load_mqtt_secrets()["robot"]
        if robot["user"] != robot_id:
            raise BridgeError(f"broker user {robot['user']} != robot_id {robot_id} (the ACL ties each robot to its own topics)")
        if self._ev("'dgbridge' in __import__('sys').modules and __import__('dgbridge')._running"):
            raise BridgeError("bridge already running on the robot; power-cycle it first")
        up = self.upload(("dgbridge", "dgmqtt"))
        heap_before = self.heap()
        session = secrets.token_hex(6)
        if not self._ev("globals().get('mechdog') is not None"):
            raise BridgeError("mechdog object missing: servos not initialised at boot (battery off / USB-only?)")
        code = ("import dgmqtt, Hiwonder\n"
                f"dgmqtt.run({cred['ssid']!r}, {cred['password']!r}, {host!r}, {int(port)}, {robot['user']!r}, "
                f"{robot['password']!r}, {robot_id!r}, {session!r}, dog=mechdog, sonar=i2csonar, "
                "imu=globals().get('_dg_imu'), battery=Hiwonder.Battery_power)\n")
        line = self._launch(code, b"DGMQTT READY", timeout_s)
        _, _, ip, boot = line.split()
        out = {"host": host, "port": int(port), "robot_id": robot_id, "session_id": session, "robot_ip": ip, "boot_id": boot,
               "created": time.strftime("%Y-%m-%dT%H:%M:%S"), "bridge_version": local_version()}
        MQTT_SESSION.parent.mkdir(parents=True, exist_ok=True)
        MQTT_SESSION.write_text(json.dumps(out, indent=2), encoding="utf-8")
        return {"upload": up, "heap_before_launch": heap_before, **out,
                "note": "robot serves MQTT in its REPL thread; USB may be removed. USB Ctrl-C (usb-interrupt) stops it."}

    def _launch(self, code: str, marker: bytes, timeout_s: float) -> str:
        """Run code in the raw REPL WITHOUT waiting for it to finish; return the line that contains marker."""
        r = self.repl
        s = r.s
        s.reset_input_buffer()
        s.write(b"\r\x01")
        r._read_until(b"raw REPL; CTRL-B to exit\r\n>", 5.0)
        data = code.encode()
        for i in range(0, len(data), 64):
            s.write(data[i:i + 64])
            s.flush()
            time.sleep(0.02)
        s.write(b"\x04")
        buf = b""
        t_end = time.time() + timeout_s
        while time.time() < t_end:
            buf += s.read(4096)
            i = buf.find(marker)
            if i >= 0 and b"\n" in buf[i:]:
                return buf[i:buf.index(b"\n", i)].decode(errors="replace").strip()
            k = buf.find(b"OK")
            if k >= 0 and buf.count(b"\x04", k) >= 2:  # program ended -> error text after the first \x04
                out, err = buf[k + 2:].split(b"\x04")[:2]
                s.write(b"\x02")
                raise BridgeError("robot: " + (err or out).decode(errors="replace").strip()[-400:])
        raise BridgeError(f"no {marker!r} within {timeout_s}s; got {buf[-200:]!r}")

    def interrupt(self) -> str:
        """USB Ctrl-C: ends dgnet.run()/dgbridge.serve() (finally -> move(0,0)) and returns to the friendly REPL."""
        s = self.repl.s
        s.write(b"\x03")
        time.sleep(0.5)
        s.write(b"\x02")
        time.sleep(0.3)
        return s.read(4096).decode(errors="replace")[-300:]


class MechDogWifiBridge(_BridgeAPI):
    """UDP transport to dgnet.py. Requests are retried; the robot de-duplicates by id."""

    name = "mechdog_bridge_wifi"

    def __init__(self, ip: str | None = None, port: int | None = None, token: str | None = None,
                 timeout_s: float = 0.35, retries: int = 3):
        if ip is None:
            s = json.loads(SESSION_FILE.read_text(encoding="utf-8"))
            ip, port, token = s["ip"], s["port"], s["token"]
        self.addr = (ip, int(port))
        self.token = token
        self.timeout_s = timeout_s
        self.retries = retries
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(timeout_s)
        self.mid = int(time.time() * 1000) % 1_000_000_000
        self.rtt_ms: list[float] = []
        self.lost = 0
        self._init_common()

    def close(self) -> None:
        self.sock.close()

    def _call(self, op: str, *args):
        self.mid += 1
        msg = json.dumps({"id": self.mid, "tok": self.token, "op": op, "a": list(args)}).encode()
        for _ in range(self.retries):
            t0 = time.perf_counter()
            self.sock.sendto(msg, self.addr)
            t_end = t0 + self.timeout_s
            while True:
                left = t_end - time.perf_counter()
                if left <= 0:
                    break
                self.sock.settimeout(left)
                try:
                    data, _ = self.sock.recvfrom(4096)
                except (socket.timeout, ConnectionResetError):
                    break
                rep = json.loads(data)
                if rep.get("id") != self.mid:
                    continue  # late reply to an earlier retry
                self.rtt_ms.append((time.perf_counter() - t0) * 1000)
                if not rep.get("ok"):
                    raise BridgeError(f"robot error for {op}: {rep.get('err')}")
                return rep.get("r")
            self.lost += 1
        raise BridgeError(f"no reply from {self.addr} for {op} after {self.retries} tries")

    def ping(self) -> dict:
        return self._call("ping")


# Filled from tape-measured forward trials (Phase 4). None = metre-based forward() refused.
FORWARD_CAL: dict | None = None


def _outcome(r: MotionResult, requested: float) -> Outcome:
    if r.status == "completed":
        return Outcome("completed", None, requested)
    if r.status == "rejected":
        return Outcome("rejected", r.reason, requested)
    err = {"obstacle": "safety_stop", "budget": "safety_stop", "sonar_suspect": "safety_stop",
           "link_timeout": "robot_unreachable", "timeout": "timeout"}.get(r.reason, r.reason)
    return Outcome("failed", err, requested)


def local_version() -> str | None:
    try:
        for line in BRIDGE_SOURCE.read_text(encoding="utf-8").splitlines():
            if line.startswith("VERSION"):
                return line.split("=")[1].strip().strip('"')
    except OSError:
        return None
    return None


def compile_mpy(src: Path) -> bytes:
    """Compile a robot module to MicroPython bytecode with mpy-cross 1.21 (mpy v6.1, matches the robot firmware
    v1.21.0). Bytecode only (no native code), so it is architecture independent."""
    import subprocess
    import sys
    import tempfile

    with tempfile.TemporaryDirectory() as d:
        out = Path(d) / (src.stem + ".mpy")
        r = subprocess.run([sys.executable, "-m", "mpy_cross", "-s", src.name, "-o", str(out), str(src)],
                           capture_output=True, text=True)
        if r.returncode != 0 or not out.is_file():
            raise BridgeError(f"mpy-cross failed for {src.name}: {r.stderr.strip() or r.stdout.strip()} "
                              "(pip install mpy-cross==1.21.0)")
        return out.read_bytes()

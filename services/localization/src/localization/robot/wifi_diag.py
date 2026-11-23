"""Wi-Fi fault isolation runner for MechDog (diagnostic only - never sends a motion command).

The robot module firmware/mechdog/diag/dgdiag.py prints one record per second (and one line per event) on the USB
serial port; this runner writes every line to a file the moment it arrives, so the record continues through a Wi-Fi
loss. Nothing is logged on the robot flash during a run. In parallel the PC pings the robot (1 Hz) and, for MQTT
runs, counts the telemetry the broker delivers (1 Hz).

    python -m localization.robot.wifi_diag preflight --port COM9         read-only state (battery, servo, heap ...)
    python -m localization.robot.wifi_diag flag --noservo on|off         create / remove /dg_noservo (next boot)
    python -m localization.robot.wifi_diag run --exp A --port COM9       A: Wi-Fi only        (expects servo OFF)
    python -m localization.robot.wifi_diag run --exp B --port COM9       B: Wi-Fi, servo init (expects servo ON)
    python -m localization.robot.wifi_diag run --exp C1 --servo on       C1: + MQTT (PINGREQ only, no telemetry)
    python -m localization.robot.wifi_diag run --exp C2 --servo on       C2: + 5 Hz telemetry (640 B, as dgmqtt)
    python -m localization.robot.wifi_diag run --exp D --robot-id mechdog-02 --port COMx   D: A on another robot
    python -m localization.robot.wifi_diag run --exp M3 --test-broker <PC IP>:1885 --secs 660
        M3: Arduino A-3 conditions on MicroPython (E1 path, 5 Hz x 640 B, idle sensors 200 ms, Wi-Fi drop at
            120 s / 300 s, separate anonymous TEST broker only - never the team broker; servo OFF at boot)
    python -m localization.robot.wifi_diag summarize <file.log>          re-compute the summary of a recorded run

Output: data/outputs/wifi_diag/<time>_<exp>_<robot>.log (raw lines with PC time), .jsonl (parsed), .summary.json.
Credentials (data/secrets/wifi.json, mqtt.json) are passed to the robot in the call only, never written to a log.
Ctrl-C on the PC ends the run (USB Ctrl-C to the robot, then back to the friendly REPL; no reset).
"""
from __future__ import annotations

import argparse
import json
import os
import re
import statistics
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

from localization.common import repo_root
from localization.robot.bridge import DATA_DIR, WIFI_CRED_FILE, BridgeError, compile_mpy
from localization.robot.bridge import MechDogBridge as Bridge
from localization.scan.mechdog_serial import RawRepl

DIAG_SRC = repo_root() / "firmware" / "mechdog" / "diag" / "dgdiag.py"
BRIDGE_SRC = repo_root() / "firmware" / "mechdog" / "dogistics_bridge" / "dgbridge.py"
OUT_DIR = DATA_DIR / "outputs" / "wifi_diag"
MIN_BAT_MV = 7000
GAP_S = 2.5  # no 1 s record for this long -> GAP start (last record PC time + robot t); GAP end when it resumes
CONTROL_MODULES = ("dgbridge", "dgmqtt", "dgnet", "umqtt.simple")
OFFSETS_BACKUP = {"mechdog-01": ([9, -59, 20, -14, 5, 58, 2, -45, -2], -2)}

# exp -> (expected servo state at boot: True/False/None=any, MQTT, telemetry period ms)
EXPERIMENTS = {
    "A": (False, False, 0),
    "B": (True, False, 0),
    "C1": ("arg", True, 0),
    "C2": ("arg", True, 200),
    "D": (None, False, 0),
    "E1": ("arg", True, 200),  # C2 + production dgbridge.loop_once() with the real sonar / IMU (no motion)
    "M3": (False, True, 200),  # Arduino A-3 conditions on MicroPython (see M3_* below)
}
BRIDGE_EXPS = {"E1", "M3"}
# M3 (2026-11-23): same conditions as the Arduino A-3 run (firmware/mechdog/arduino_bridge README 9).
# dgbridge CFG for this run only (dgbridge.start(**cfg); dgbridge.py unchanged): idle sensor reads every 200 ms.
M3_BRIDGE_CFG = {"idle_imu_ms": 200, "idle_sonar_ms": 200}
M3_DROPS = (120, 300)
M3_TOPIC = "dogistics/diag/micropython/{robot_id}/telemetry"  # test broker only (anonymous, no ACL)
# E1: dgbridge gets the boot objects from dg_main.py; `mechdog` is never passed (dgdiag gives it a _NoDog)
BRIDGE_ARG = "{'sonar': i2csonar, 'imu': _dg_imu, 'battery': Hiwonder.Battery_power}"

PREFLIGHT = (
    "import os, gc, sys, machine\n"
    "def _i():\n"
    "  try:\n"
    "    import esp32\n"
    "    h = esp32.idf_heap_info(esp32.HEAP_DATA)\n"
    "    return [sum(x[1] for x in h), max(x[2] for x in h), sum(x[3] for x in h)]\n"
    "  except Exception:\n"
    "    return None\n"
    "def _b():\n"
    "  try:\n"
    "    import Hiwonder\n"
    "    return int(Hiwonder.Battery_power())\n"
    "  except Exception:\n"
    "    return None\n"
    "_g = globals(); _m = _g.get('mechdog') or _g.get('doghw')\n"
    "_o = None\n"
    "if _m is not None:\n"
    "  try:\n"
    "    _o = [_m.read_all_offset(), _m.read_angleoffset()]\n"
    "  except Exception as e:\n"
    "    _o = repr(e)\n"
    "_w = None\n"
    "if 'network' in sys.modules:\n"
    "  _n = sys.modules['network'].WLAN(sys.modules['network'].STA_IF)\n"
    "  _w = [_n.active(), _n.isconnected(), _n.status()]\n"
    "gc.collect()\n"
    "print(repr({'files': sorted(os.listdir('/')), 'bat_mv': _b(), 'servo_obj': _m is not None,\n"
    "  'servo_name': 'mechdog' if _g.get('mechdog') is not None else 'doghw' if _g.get('doghw') is not None else None,\n"
    "  'offsets': _o, 'gc_free': gc.mem_free(), 'idf': _i(), 'uptime_ms': __import__('time').ticks_ms(),\n"
    "  'reset_cause': machine.reset_cause(), 'wlan': _w, 'modules': sorted(sys.modules.keys()),\n"
    "  'dgbridge_running': 'dgbridge' in sys.modules and getattr(sys.modules['dgbridge'], '_running', False),\n"
    "  'dgdiag_running': 'dgdiag' in sys.modules and getattr(sys.modules['dgdiag'], '_running', False),\n"
    "  'boot_log': (lambda f: f[-160:])(open('dglog.txt').read()) if 'dglog.txt' in os.listdir('/') else None}))\n"
    "del _g, _m, _o, _w\n"
)


def _bridge(port: str, robot_id: str) -> Bridge:
    b = Bridge(port, robot_id)
    b.repl = RawRepl(port, timeout=8.0)  # no probe(): it would import dgbridge and change the robot's memory state
    return b


def preflight(b: Bridge) -> dict:
    import ast

    return ast.literal_eval(b._x(PREFLIGHT, 10.0))


def set_flag(b: Bridge, noservo: bool) -> dict:
    if noservo:
        b._x("open('dg_noservo', 'w').close()")
    else:
        b._x("import os\ntry:\n  os.remove('dg_noservo')\nexcept OSError:\n  pass")
    files = b._ev("__import__('os').listdir('/')")
    return {"dg_noservo": "dg_noservo" in files, "files": sorted(files),
            "note": "takes effect at the NEXT boot (power OFF -> ON by the user)"}


# ------------------------------------------------------------------ recording
class Recorder:
    def __init__(self, path: Path):
        self.path = path
        self.f = path.open("a", encoding="utf-8", newline="\n")
        self.lock = threading.Lock()
        self.t0 = time.monotonic()

    def line(self, src: str, text: str) -> None:
        now = datetime.now().isoformat(timespec="milliseconds")
        with self.lock:
            self.f.write(f"{now} {time.monotonic() - self.t0:9.3f} {src} {text}\n")
            self.f.flush()
            os.fsync(self.f.fileno())  # each line reaches the disk at once (a crash keeps everything up to it)

    def close(self) -> None:
        with self.lock:
            self.f.close()


def _pinger(rec: Recorder, ip_box: dict, stop: threading.Event) -> None:
    while not stop.is_set():
        ip = ip_box.get("ip")
        t = time.monotonic()
        if ip:
            r = subprocess.run(["ping", "-n", "1", "-w", "800", ip], capture_output=True, text=True,
                               encoding="cp949", errors="replace")
            m = re.search(r"[=<](\d+)ms", r.stdout)
            ok = "TTL=" in r.stdout.upper()
            rec.line("PING", f"ip={ip} ok={int(ok)} rtt_ms={m.group(1) if (ok and m) else '-'}")
        stop.wait(max(0.0, 1.0 - (time.monotonic() - t)))


def _mqtt_rx(rec: Recorder, robot_id: str, stop: threading.Event, test_broker: tuple | None = None,
             topic: str | None = None) -> None:
    """test_broker: (host, port) of the separate anonymous test broker; None = team broker with the pc account."""
    import paho.mqtt.client as mqtt

    if test_broker:
        (host, port), sec = test_broker, None
    else:
        from localization.robot.mqtt_link import broker_addr, load_mqtt_secrets

        host, port = broker_addr()
        sec = load_mqtt_secrets()["pc"]
    topic = topic or f"dogistics/robots/{robot_id}/telemetry"
    box = {"n": 0, "last": None, "gap": 0.0, "seq": None, "lost": 0, "dup": 0}
    lk = threading.Lock()

    def on_msg(c, u, m):
        try:
            d = json.loads(m.payload)
        except ValueError:
            return
        if not d.get("diag"):
            return
        now = time.monotonic()
        with lk:
            box["n"] += 1
            if box["last"] is not None:
                box["gap"] = max(box["gap"], now - box["last"])
            box["last"] = now
            if box["seq"] is not None and d["seq"] > box["seq"] + 1:
                box["lost"] += d["seq"] - box["seq"] - 1
            if box["seq"] is not None and d["seq"] <= box["seq"]:
                box["dup"] += 1  # repeated or out-of-order seq
            else:
                box["seq"] = d["seq"]

    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"dogistics-pc-diag-{int(time.time()) % 100000}")
    if sec:
        c.username_pw_set(sec["user"], sec["password"])
    c.on_message = on_msg
    c.on_connect = lambda c, u, f, rc, p=None: c.subscribe(topic, 0)
    c.connect(host, port, keepalive=10)
    c.loop_start()
    try:
        while not stop.wait(1.0):
            with lk:
                age = None if box["last"] is None else time.monotonic() - box["last"]
                rec.line("RX", f"n={box['n']} gap_max_s={box['gap']:.2f} age_s={'-' if age is None else f'{age:.2f}'} "
                               f"seq={box['seq']} lost={box['lost']} dup={box['dup']}")
                box["n"], box["gap"] = 0, 0.0
    finally:
        c.loop_stop()
        c.disconnect()


def parse_test_broker(v: str | None) -> tuple[str, int] | None:
    """'HOST[:PORT]' -> (host, port); port defaults to 1885 (arduino_bridge/tools/mosquitto.test.conf)."""
    if not v:
        return None
    host, _, port = v.partition(":")
    if not host:
        raise ValueError(f"bad --test-broker {v!r}")
    return host, int(port or 1885)


def m3_guard(exp: str, test_broker, team_port: int = 1883) -> list[str]:
    """M3 must publish to the separate test broker only (never the team broker)."""
    if exp != "M3":
        return []
    if not test_broker:
        return ["M3 needs --test-broker HOST[:PORT] (separate anonymous test broker); the team broker is not used"]
    if test_broker[1] == team_port:
        return [f"--test-broker port {test_broker[1]} is the team broker port: use the test broker (1885)"]
    return []


def robot_call(cred: dict, args, exp: str, tel_ms: int, mq: str) -> str:
    """The one line sent to the robot raw REPL (credentials only here, never logged)."""
    extra = ""
    if exp == "M3":
        extra = (f", bridge_cfg={M3_BRIDGE_CFG!r}, drops={tuple(args.drops)!r}, "
                 f"topic={M3_TOPIC.format(robot_id=args.robot_id)!r}, tel_exact=True")
    return ("import dgdiag\n"
            f"dgdiag.run({cred['ssid']!r}, {cred['password']!r}, secs={int(args.secs)}, mqtt={mq}, "
            f"tel_ms={tel_ms}, tel_bytes={int(args.tel_bytes)}, rejoin={not args.no_rejoin}, "
            f"idf_log={args.idf_log!r}, robot_id={args.robot_id!r}, "
            f"bridge={BRIDGE_ARG if exp in BRIDGE_EXPS else None}{extra})\n")


def run(args) -> dict:
    exp = args.exp
    test_broker = parse_test_broker(getattr(args, "test_broker", None))
    guard = m3_guard(exp, test_broker)
    if guard:  # checked before the serial port is opened
        return {"aborted": guard}
    want_servo, use_mqtt, tel_ms = EXPERIMENTS[exp]
    if want_servo == "arg":
        want_servo = {"on": True, "off": False}[args.servo]
    b = _bridge(args.port, args.robot_id)
    try:
        pf = preflight(b)
        problems = []
        if pf["bat_mv"] is None or pf["bat_mv"] < MIN_BAT_MV:
            problems.append(f"battery {pf['bat_mv']} mV < {MIN_BAT_MV}")
        if want_servo is not None and pf["servo_obj"] != want_servo:
            problems.append(f"servo initialised at boot = {pf['servo_obj']}, experiment {exp} needs {want_servo} "
                            f"(`flag --noservo {'off' if want_servo else 'on'}` then power-cycle)")
        if pf["dgbridge_running"] or pf["dgdiag_running"]:
            problems.append("dgbridge / dgdiag already running: power-cycle first")
        loaded = [m for m in CONTROL_MODULES if m in pf["modules"]]
        if loaded:
            problems.append(f"control / MQTT modules already loaded since boot {loaded}: power-cycle for a clean start")
        if pf["wlan"] and (pf["wlan"][0] or pf["wlan"][1]):
            problems.append(f"Wi-Fi already active since boot {pf['wlan']}: power-cycle for a clean start")
        exp_off = OFFSETS_BACKUP.get(args.robot_id)
        if pf["servo_obj"] and exp_off and pf["offsets"] != list(exp_off):
            problems.append(f"servo offsets {pf['offsets']} differ from the backup {list(exp_off)}")
        bridge_chk = None
        if exp in BRIDGE_EXPS:
            # production dgbridge must already be on the robot and identical to the repo (never uploaded here)
            local = __import__("hashlib").sha256(compile_mpy(BRIDGE_SRC)).hexdigest()
            remote = b.remote_sha256("dgbridge.mpy")
            objs = b._ev("(('i2csonar' in globals()), ('_dg_imu' in globals() and _dg_imu is not None), "
                         "('Hiwonder' in globals()))")
            bridge_chk = {"dgbridge_sha256_robot": remote, "dgbridge_sha256_repo": local, "boot_objects": objs}
            if remote != local:
                problems.append(f"robot dgbridge.mpy {remote} != repo build {local}: E1 must run the production module")
            if not all(objs):
                problems.append(f"boot objects missing (i2csonar, _dg_imu, Hiwonder) = {objs}")
        if problems and not args.force:
            return {"aborted": problems, "preflight": pf, "bridge_check": bridge_chk}
        up = b._upload_one(DIAG_SRC, "dgdiag")  # writes /dgdiag.mpy only if the bytecode changed
        cred = json.loads(WIFI_CRED_FILE.read_text(encoding="utf-8"))
        mq = "None"
        if use_mqtt and test_broker:
            mq = f"({test_broker[0]!r}, {test_broker[1]}, None, None)"  # anonymous test broker
        elif use_mqtt:
            from localization.robot.mqtt_link import broker_addr, load_mqtt_secrets

            host, port = broker_addr(args.host)
            r = load_mqtt_secrets()["robot"]
            if r["user"] != args.robot_id:
                raise BridgeError(f"broker user {r['user']} != robot_id {args.robot_id} (ACL)")
            mq = f"({host!r}, {port}, {r['user']!r}, {r['password']!r})"
        stamp = time.strftime("%Y%m%dT%H%M%S")
        OUT_DIR.mkdir(parents=True, exist_ok=True)
        base = OUT_DIR / f"{stamp}_{exp}_{args.robot_id}"
        rec = Recorder(base.with_suffix(".log"))
        meta = {"exp": exp, "robot_id": args.robot_id, "port": args.port, "secs": args.secs, "servo_expected": want_servo,
                "mqtt": use_mqtt, "tel_ms": tel_ms, "tel_bytes": args.tel_bytes, "rejoin": not args.no_rejoin,
                "idf_log": args.idf_log, "note": args.note, "upload": up, "preflight": pf,
                "test_broker": test_broker and f"{test_broker[0]}:{test_broker[1]}",
                "bridge_cfg": M3_BRIDGE_CFG if exp == "M3" else None,
                "drops": list(args.drops) if exp == "M3" else [],
                "topic": M3_TOPIC.format(robot_id=args.robot_id) if exp == "M3" else None,
                "forced_despite": problems if args.force else [], "bridge_check": bridge_chk}
        rec.line("META", json.dumps(meta, ensure_ascii=False))
        code = robot_call(cred, args, exp, tel_ms, mq)
        stop = threading.Event()
        ip_box: dict = {}
        threads = [threading.Thread(target=_pinger, args=(rec, ip_box, stop), daemon=True)]
        if use_mqtt:
            threads.append(threading.Thread(
                target=_mqtt_rx, args=(rec, args.robot_id, stop, test_broker,
                                       M3_TOPIC.format(robot_id=args.robot_id) if exp == "M3" else None),
                daemon=True))
        s = b.repl.s
        s.reset_input_buffer()
        s.write(b"\r\x01")
        b.repl._read_until(b"raw REPL; CTRL-B to exit\r\n>", 5.0)
        data = code.encode()
        for i in range(0, len(data), 64):
            s.write(data[i:i + 64])
            s.flush()
            time.sleep(0.02)
        s.write(b"\x04")
        for t in threads:
            t.start()
        print(f"recording -> {base.with_suffix('.log')}  ({args.secs:.0f} s, Ctrl-C to stop early)", flush=True)
        buf = b""
        ended = "timeout"
        t_end = time.monotonic() + args.secs + 90
        last_print = 0.0
        gap = {"last_mono": None, "last_wall": None, "last_t": None, "open": False, "n": 0}

        def _gap_check(now_mono: float) -> None:
            if gap["last_mono"] is None or gap["open"] or now_mono - gap["last_mono"] < GAP_S:
                return
            gap["open"], gap["n"] = True, gap["n"] + 1
            if buf:  # keep whatever arrived without a newline: it may be the last thing the robot said
                rec.line("PARTIAL", buf.decode("utf-8", "replace").strip("\r\n\x04>"))
            rec.line("GAP", f"start n={gap['n']} last_record_pc={gap['last_wall']} last_robot_t={gap['last_t']} "
                            f"silent_s={now_mono - gap['last_mono']:.2f}")
            print(f"GAP start: no 1 s record since {gap['last_wall']} (robot t={gap['last_t']})", flush=True)

        try:
            while time.monotonic() < t_end:
                buf += s.read(4096)
                _gap_check(time.monotonic())
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    text = raw.decode("utf-8", "replace").strip("\r\x04>").strip()
                    if not text or text == "OK":
                        continue
                    if text.startswith("OK"):
                        text = text[2:]
                    src = "DG" if text.startswith("DG ") else "EV" if text.startswith("EV ") else \
                        "ROBOT" if text.startswith("DGDIAG") else "IDF" if re.match(r"^[IWE] \(\d+\)", text) else "RAW"
                    if src == "DG":
                        now_mono = time.monotonic()
                        if gap["open"]:
                            rec.line("GAP", f"end n={gap['n']} silent_s={now_mono - gap['last_mono']:.2f} "
                                            f"last_record_pc={gap['last_wall']} last_robot_t={gap['last_t']}")
                            print(f"GAP end after {now_mono - gap['last_mono']:.1f} s", flush=True)
                            gap["open"] = False
                        mt = re.search(r"\bt=(\d+)", text)
                        gap.update(last_mono=now_mono, last_wall=datetime.now().isoformat(timespec="milliseconds"),
                                   last_t=mt and int(mt.group(1)))
                    rec.line(src, text)
                    m = re.search(r"wifi up ip=(\S+)", text)
                    if m:
                        ip_box["ip"] = m.group(1)
                    if src in ("EV", "ROBOT", "IDF") or time.monotonic() - last_print >= 10:
                        print(text[:200], flush=True)
                        last_print = time.monotonic() if src == "DG" else last_print
                    if text.startswith("DGDIAG END"):
                        ended = "end"
                        break
                    if text.startswith("Traceback") or "Error:" in text:
                        ended = "robot_error"
                if ended == "end":
                    break
                if buf.endswith(b"\x04>"):  # raw REPL: the robot program returned (its error text is recorded)
                    if buf.strip(b"\x04>\r\n"):
                        rec.line("ROBOT", buf.decode("utf-8", "replace").strip("\r\n\x04>").strip())
                    ended = "robot_exit" if ended == "timeout" else ended
                    break
        except KeyboardInterrupt:
            ended = "pc_ctrl_c"
            s.write(b"\x03")
            t2 = time.monotonic() + 5
            while time.monotonic() < t2:
                chunk = s.read(4096)
                buf += chunk
                if b"DGDIAG END" in buf:
                    break
            for ln in buf.decode("utf-8", "replace").splitlines():
                if ln.strip():
                    rec.line("ROBOT", ln.strip("\r\x04>").strip())
        if gap["open"]:
            rec.line("GAP", f"open_at_end n={gap['n']} silent_s={time.monotonic() - gap['last_mono']:.2f} "
                            f"last_record_pc={gap['last_wall']} last_robot_t={gap['last_t']}")
        stop.set()
        time.sleep(0.3)
        s.read(4096)
        s.write(b"\x02")  # back to the friendly REPL (no soft reset)
        time.sleep(0.3)
        s.read(4096)
        rec.line("META", json.dumps({"ended": ended}))
        rec.close()
        summ = summarize(base.with_suffix(".log"))
        summ["ended"] = ended
        base.with_suffix(".summary.json").write_text(json.dumps(summ, indent=2, ensure_ascii=False), encoding="utf-8")
        return summ
    finally:
        b.close()


# ------------------------------------------------------------------ analysis
_KV = re.compile(r"(\w+)=(\S+)")


def _parse(path: Path) -> list[dict]:
    rows = []
    for ln in path.read_text(encoding="utf-8").splitlines():
        parts = ln.split(None, 3)
        if len(parts) < 4:
            continue
        pc_time, rel, src, text = parts
        r = {"pc_time": pc_time, "t_rel": float(rel), "src": src, "text": text}
        if src in ("DG", "PING", "RX"):
            for k, v in _KV.findall(text):
                if k == "idf" and "/" in v:
                    r["idf_free"], r["idf_largest"], r["idf_low"] = (int(x) for x in v.split("/"))
                else:
                    try:
                        r[k] = int(v)
                    except ValueError:
                        try:
                            r[k] = float(v)
                        except ValueError:
                            r[k] = v
        rows.append(r)
    return rows


def _stat(xs):
    xs = [x for x in xs if isinstance(x, (int, float))]
    if not xs:
        return None
    return {"min": min(xs), "median": statistics.median(xs), "max": max(xs), "n": len(xs)}


def _heap_phases(dg: list, ev: list) -> dict:
    """IDF heap at each step (event snapshots) and the drift while steady, kept apart:
    one-off cost of Wi-Fi join / MQTT connect vs. a continuing decrease."""
    def ev_idf(pat):
        r = next((e for e in ev if re.search(pat, e["text"])), None)
        m = r and re.search(r"idf=(\d+)/(\d+)/(\d+)", r["text"])
        return m and {"t_rel": r["t_rel"], "free": int(m[1]), "largest": int(m[2]), "low": int(m[3])}

    out = {"before_wifi": ev_idf(r"wifi None -> "), "wifi_up": ev_idf(r"wifi 1001 -> 1010"),
           "mqtt_up": ev_idf(r"mqtt up ")}
    # steady part: connected (and MQTT up if MQTT is used), from 10 s after the last connect step
    use_mq = any(r.get("mq") in (0, 1) for r in dg)
    t_ref = (out["mqtt_up"] or out["wifi_up"] or {}).get("t_rel", 0) + 10
    st = [r for r in dg if r.get("conn") == 1 and (not use_mq or r.get("mq") == 1) and r["t_rel"] >= t_ref
          and isinstance(r.get("idf_free"), int)]
    if len(st) >= 20:
        xs = [r["t_rel"] for r in st]
        ys = [r["idf_free"] for r in st]
        mx, my = statistics.fmean(xs), statistics.fmean(ys)
        sxx = sum((x - mx) ** 2 for x in xs)
        slope = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx if sxx else 0.0
        out["steady"] = {"from_t_rel": round(xs[0], 1), "n": len(st),
                         "free_first_60s_median": statistics.median(ys[:60]),
                         "free_last_60s_median": statistics.median(ys[-60:]),
                         "free_min": min(ys), "largest_min": min(r["idf_largest"] for r in st),
                         "slope_bytes_per_min": round(slope * 60, 1)}
    return out


def _pct(xs: list, q: float):
    if not xs:
        return None
    s = sorted(xs)
    return s[min(len(s) - 1, int(round(q * (len(s) - 1))))]


def _telemetry_stats(dg: list, rx: list, last: dict) -> dict:
    """publish() timing from the robot (ptu, us) and delivery seen by the PC subscriber (RX)."""
    per_s = []  # (t_rel, [us...], pim)
    for r in dg:
        v = r.get("ptu")
        us = [int(x) for x in str(v).split(",") if x.isdigit()] if v not in (None, "-") else []
        per_s.append((r["t_rel"], us, r.get("pim") if isinstance(r.get("pim"), int) else 0))
    act = [p for p in per_s if p[1]]
    allms = [u / 1000 for _, us, _ in act for u in us]
    out = {
        "publish_ok": last.get("tx"), "publish_err": last.get("txe"),
        "robot_publish_per_s": _stat([len(us) for _, us, _ in act]),
        "publish_ms": {"p50": _pct(allms, 0.5), "p95": _pct(allms, 0.95), "max": max(allms) if allms else None,
                       "n": len(allms)},
        "publish_interval_max_ms": _stat([pim for _, _, pim in act if pim]),
    }
    if len(act) >= 120:
        med = [statistics.median(us) / 1000 for _, us, _ in act]
        out["publish_ms_trend"] = {"first_60s_median": round(statistics.median(med[:60]), 2),
                                   "last_60s_median": round(statistics.median(med[-60:]), 2)}
        xs = [t for t, _, _ in act]
        mx, my = statistics.fmean(xs), statistics.fmean(med)
        sxx = sum((x - mx) ** 2 for x in xs)
        out["publish_ms_trend"]["slope_ms_per_min"] = round(
            (sum((x - mx) * (y - my) for x, y in zip(xs, med)) / sxx * 60) if sxx else 0.0, 4)
        base = statistics.median(allms)
        slow = next(((t, max(us) / 1000) for t, us, _ in act if max(us) / 1000 > max(5 * base, 20)), None)
        out["first_slow_publish"] = slow and {"t_rel": slow[0], "ms": slow[1], "baseline_p50_ms": base}
        last_ok = None
        for t, us, pim in act:
            if len(us) >= 4 and pim <= 400:
                last_ok = t
        out["last_normal_5hz_t_rel"] = last_ok
    if rx:
        n_rx = sum(r.get("n", 0) for r in rx if isinstance(r.get("n"), int))
        out["pc_rx"] = {"received": n_rx, "per_s": _stat([r.get("n") for r in rx[2:-1]]),
                        "lost_seq": rx[-1].get("lost"), "dup_seq": rx[-1].get("dup"),
                        "gap_max_s": max((r.get("gap_max_s", 0) for r in rx if isinstance(r.get("gap_max_s"), float)),
                                         default=None),
                        "delivery_pct": round(100 * n_rx / last["tx"], 2) if last.get("tx") else None}
    return out


def _slash(v, n):
    try:
        xs = [int(x) for x in str(v).split("/")]
        return xs if len(xs) == n else None
    except ValueError:
        return None


def _bridge_stats(dg: list, ev: list, last: dict) -> dict:
    """E1: production dgbridge.loop_once() timing, real loop period, sensor (I2C) call timing and errors."""
    rows = [r for r in dg if "bl" in r]
    bp = [(r["t_rel"], _slash(r.get("bp"), 2)) for r in rows]
    bp = [(t, v) for t, v in bp if v]
    out = {
        "loop_once_max_ms": _stat([r["bl"] / 1000 for r in rows if isinstance(r.get("bl"), int)]),
        "loop_once_mean_ms": _stat([r["bla"] / 1000 for r in rows if isinstance(r.get("bla"), int)]),
        "period_max_ms": _stat([v[0] for _, v in bp]),
        "period_min_ms": _stat([v[1] for _, v in bp if v[1]]),
        "secs_period_over_40ms": sum(1 for _, v in bp if v[0] > 40),
        "first_period_over_100ms": next(({"t_rel": t, "ms": v[0]} for t, v in bp if v[0] > 100), None),
        "loops_per_s": _stat([r.get("n") for r in rows]),
        "sensors": {},
        "dgbridge_err_sonar_imu_loop": _slash(last.get("be"), 3),
        "nodog_move_calls_total_nonzero": _slash(last.get("mv"), 2),
        "modes": sorted({r.get("bm") for r in rows if r.get("bm")}),
        "sonar_cm": _stat([r.get("cm") for r in rows]),
        "bridge_events": [f"{r['t_rel']:.1f}s {r['text']}" for r in ev if "bridge" in r["text"] or "BUG" in r["text"]],
        # 0.3.0: IMU values seen by dgbridge (a still robot: gz near 0; roll / pitch steady)
        "imu_gz_dps": _stat([r.get("gz") for r in rows]),
        "imu_angle_first_last": [next((r["ang"] for r in rows if isinstance(r.get("ang"), str) and r["ang"] != "-"), None),
                                 next((r["ang"] for r in reversed(rows)
                                       if isinstance(r.get("ang"), str) and r["ang"] != "-"), None)],
    }
    for key, nm in (("so", "getDistance"), ("gy", "read_gyro_data"), ("an", "read_angle")):
        # dgdiag 0.2.1: calls/exc/max/slow/mean/invalid; 0.2.0: the first four
        v = [(r["t_rel"], _slash(r.get(key), 6) or _slash(r.get(key), 4)) for r in rows]
        v = [(t, x) for t, x in v if x]
        if not v:
            continue
        out["sensors"][nm] = {
            "calls": sum(x[0] for _, x in v), "exceptions": sum(x[1] for _, x in v),
            "calls_per_s": _stat([x[0] for _, x in v]),
            "max_call_ms": max(x[2] for _, x in v) / 1000,
            "per_s_max_call_ms": _stat([x[2] / 1000 for _, x in v]),
            "slow_calls_over_10ms": sum(x[3] for _, x in v),
            "per_s_mean_call_ms": _stat([x[4] / 1000 for _, x in v if len(x) == 6]),
            "invalid_values": sum(x[5] for _, x in v if len(x) == 6),
            "first_invalid_t_rel": next((t for t, x in v if len(x) == 6 and x[5]), None),
            "first_exception_t_rel": next((t for t, x in v if x[1]), None),
            "first_slow_t_rel": next((t for t, x in v if x[3]), None),
        }
    return out


def _drop_recovery(ev: list) -> list[dict]:
    """M3: per scheduled drop, seconds (PC clock) until Wi-Fi up and until MQTT up again."""
    out = []
    for i, d in enumerate(r for r in ev if "cmd_wifi_drop n=" in r["text"]):
        after = [r for r in ev if r["t_rel"] > d["t_rel"]]
        w = next((r for r in after if "wifi up ip=" in r["text"]), None)
        m = next((r for r in after if re.search(r"\bmqtt up ", r["text"])), None)
        out.append({"n": i + 1, "t_rel": d["t_rel"],
                    "wifi_up_s": w and round(w["t_rel"] - d["t_rel"], 2),
                    "mqtt_up_s": m and round(m["t_rel"] - d["t_rel"], 2)})
    return out


def summarize(path: Path) -> dict:
    rows = _parse(path)
    path.with_suffix(".jsonl").write_text("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in rows),
                                          encoding="utf-8")
    dg = [r for r in rows if r["src"] == "DG"]
    ev = [r for r in rows if r["src"] == "EV"]
    pings = [r for r in rows if r["src"] == "PING"]
    rx = [r for r in rows if r["src"] == "RX"]
    conn = [r for r in dg if r.get("conn") == 1]
    first_drop = next((r for r in ev if re.search(r"wifi 1010 -> (?!1010)", r["text"])), None)
    last = dg[-1] if dg else {}
    out = {
        "log": str(path),
        "records_1hz": len(dg),
        "duration_s": last.get("up"),
        "wifi_drops": last.get("wd"),
        "rejoin_attempts": last.get("rc"),
        "mqtt_drops": last.get("md"),
        "mqtt_connects": last.get("mc"),
        "publishes": last.get("tx"),
        "publish_errors": last.get("txe"),
        "first_wifi_drop": first_drop and {"pc_time": first_drop["pc_time"], "t_rel": first_drop["t_rel"],
                                           "text": first_drop["text"]},
        "wifi_events": [f"{r['t_rel']:.1f}s {r['text']}" for r in ev if " wifi " in r["text"] or "rejoin" in r["text"]
                        or "mqtt" in r["text"] or "cmd_wifi_drop" in r["text"]][:60],
        "drop_recovery": _drop_recovery(ev),
        "connected_fraction": round(len(conn) / len(dg), 3) if dg else None,
        "rssi_dbm_connected": _stat([r.get("rssi") for r in conn]),
        "idf_free": _stat([r.get("idf_free") for r in dg]),
        "idf_largest": _stat([r.get("idf_largest") for r in dg]),
        "idf_low_water_end": last.get("idf_low"),
        "gc_free": _stat([r.get("gc") for r in dg]),
        "battery_mv": _stat([r.get("bat") for r in dg if r.get("bat", -1) > 0]),
        "loop_max_ms": _stat([r.get("lmax") for r in dg]),
        "ping": {"sent": len(pings), "ok": sum(1 for p in pings if p.get("ok") == 1),
                 "rtt_ms": _stat([p.get("rtt_ms") for p in pings])} if pings else None,
        "mqtt_rx": {"per_s": _stat([r.get("n") for r in rx]), "gap_max_s": max((r.get("gap_max_s", 0) for r in rx),
                                                                               default=None),
                    "lost_seq": rx[-1].get("lost") if rx else None,
                    "dup_seq": rx[-1].get("dup") if rx else None} if rx else None,
        "idf_driver_lines": sum(1 for r in rows if r["src"] == "IDF"),
        "record_gaps": [r["text"] for r in rows if r["src"] == "GAP"],
        "record_interval_s": _stat([round(b["t_rel"] - a["t_rel"], 3) for a, b in zip(dg, dg[1:])]),
        "robot_errors": [r["text"] for r in rows if r["src"] in ("RAW", "ROBOT") and
                         ("Error" in r["text"] or "Traceback" in r["text"])][:10],
    }
    out["heap_phases"] = _heap_phases(dg, ev)
    mq_rows = [r for r in dg if r.get("mq") == 1]
    if any("pq" in r for r in dg):
        out["mqtt_keepalive"] = {
            "pingreq_sent": last.get("pq"), "pingresp_read": last.get("pr"),
            "since_last_resp_ms": _stat([r.get("lra") for r in mq_rows]),
            "connected_records": len(mq_rows),
            "resp_stale_events": [f"{r['t_rel']:.1f}s {r['text']}" for r in ev if "resp_stale" in r["text"]],
        }
    if any("ptu" in r for r in dg):
        out["telemetry"] = _telemetry_stats(dg, rx, last)
    if any("bl" in r for r in dg):
        out["bridge"] = _bridge_stats(dg, ev, last)
    if out["ping"]:
        out["ping"]["loss_pct"] = round(100 * (1 - out["ping"]["ok"] / max(1, out["ping"]["sent"])), 1)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m localization.robot.wifi_diag")
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("preflight", "flag", "run"):
        p = sub.add_parser(name)
        p.add_argument("--port", default="COM9")
        p.add_argument("--robot-id", default="mechdog-01")
    sub.choices["flag"].add_argument("--noservo", choices=["on", "off"], required=True)
    r = sub.choices["run"]
    r.add_argument("--exp", choices=list(EXPERIMENTS), required=True)
    r.add_argument("--servo", choices=["on", "off"], default="on", help="C1/C2/E1: servo state expected at boot")
    r.add_argument("--secs", type=float, default=600)
    r.add_argument("--tel-bytes", type=int, default=640)
    r.add_argument("--no-rejoin", action="store_true")
    r.add_argument("--idf-log", choices=["error", "warning", "info"], default="info",
                   help="ESP-IDF driver log level on the USB UART (Wi-Fi disconnect reason codes)")
    r.add_argument("--host", default=None)
    r.add_argument("--note", default="")
    r.add_argument("--force", action="store_true", help="run despite failed preflight checks (recorded in META)")
    r.add_argument("--test-broker", default=None,
                   help="HOST[:PORT] of the separate anonymous test broker (required by M3; port default 1885)")
    r.add_argument("--drops", type=lambda v: [int(x) for x in v.split(",") if x], default=list(M3_DROPS),
                   help="M3: seconds since start of the scheduled Wi-Fi drops (default 120,300)")
    s = sub.add_parser("summarize")
    s.add_argument("log", type=Path)
    a = ap.parse_args(argv)
    if a.cmd == "summarize":
        out = summarize(a.log)
    else:
        b = None
        try:
            if a.cmd == "run":
                out = run(a)
            else:
                b = _bridge(a.port, a.robot_id)
                out = preflight(b) if a.cmd == "preflight" else set_flag(b, a.noservo == "on")
        finally:
            if b is not None:
                b.close()
    print(json.dumps(out, indent=2, ensure_ascii=False, default=str))
    return 0 if not (isinstance(out, dict) and out.get("aborted")) else 2


if __name__ == "__main__":
    sys.exit(main())

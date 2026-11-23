"""USB serial capture + summary for the Arduino bridge A1 PoC (firmware/mechdog/arduino_bridge).

    python dga_log.py capture --port COM8 --secs 660 --out logs/T3_run1.log [--note "AP 3 m, battery 8.2 V"]
    python dga_log.py summary logs/T3_run1.log            # prints JSON, also writes logs/T3_run1.summary.json

capture: reads the robot's USB serial (115200), prefixes every line with the PC time (ms), writes it to the file as
it arrives (nothing is lost if the PC script is killed), and can send serial test commands at given times:
    --cmd 120:"wifi drop" --cmd 300:"block 3000"
It only READS the serial port and writes the listed commands; it never uploads firmware.

summary: parses "DGA t=..." 1 s lines, "DGA EV ..." events and "DGA HEAP ..." checkpoints.
Requires pyserial for capture only (the services/localization venv has it).
"""

from __future__ import annotations

import argparse
import json
import re
import sys
import time
from pathlib import Path

KV = re.compile(r"(\w+)=(\S+)")


def parse_kv(s: str) -> dict:
    out = {}
    for k, v in KV.findall(s):
        if "/" in v and all(p.lstrip("-").isdigit() for p in v.split("/")):
            out[k] = [int(p) for p in v.split("/")]
        else:
            try:
                out[k] = int(v)
            except ValueError:
                out[k] = v
    return out


def _strip_pc_time(line: str) -> tuple[int | None, str]:
    m = re.match(r"^(\d{10,})\s(.*)$", line)
    return (int(m.group(1)), m.group(2)) if m else (None, line)


def summarize(lines: list[str]) -> dict:
    status, events, heaps, boots = [], [], [], []
    for raw in lines:
        _, line = _strip_pc_time(raw.rstrip("\r\n"))
        i = line.find("DGA ")
        if i < 0:
            continue
        line = line[i:]
        if line.startswith("DGA BOOT"):
            boots.append(parse_kv(line))
        elif line.startswith("DGA EV "):
            name = line[7:].split(" ", 1)[0]
            events.append({"ev": name, **parse_kv(line)})
        elif line.startswith("DGA HEAP "):
            tag = line[9:].split(" ", 1)[0]
            heaps.append({"tag": tag, **parse_kv(line)})
        elif line.startswith("DGA t="):
            status.append(parse_kv(line))
    if boots:  # summarise the LAST boot only (a reboot restarts every counter)
        last_boot_idx = max(i for i, r in enumerate(lines) if "DGA BOOT" in r)
        if last_boot_idx > 0:
            return {**summarize(lines[last_boot_idx:]), "boots_in_file": len(boots)}

    def first(ev, key=None):
        for e in events:
            if e["ev"] == ev:
                return e.get(key) if key else e
        return None

    def all_of(ev, key):
        return [e[key] for e in events if e["ev"] == ev and key in e]

    last = status[-1] if status else {}
    pavg = [s["pavg"] for s in status if s.get("pn")]
    out = {
        "boot": boots[-1] if boots else None,
        "duration_s": last.get("up"),
        "status_lines": len(status),
        "wifi": {"first_connect_ms": first("wifi_up", "connect_ms"), "connects": len(all_of("wifi_up", "connect_ms")),
                 "connect_ms_all": all_of("wifi_up", "connect_ms"), "drops": last.get("wd"), "fails": last.get("wf"), "spurious_ignored": last.get("wsp"),
                 "last_reason": last.get("wr"),
                 "outage_ms": [int(e["ev"].split("=")[1]) for e in events if e["ev"].startswith("wifi_outage_ms=")],
                 "rssi_min": min((s["rssi"] for s in status if s.get("ws") == 2), default=None),
                 "rssi_max": max((s["rssi"] for s in status if s.get("ws") == 2), default=None)},
        "mqtt": {"first_connect_ms": first("mqtt_up", "connect_ms"), "connects": last.get("mc"),
                 "connect_ms_all": all_of("mqtt_up", "connect_ms"), "drops": last.get("md"), "errors": last.get("me"),
                 "last_errno": last.get("errno"),
                 "outage_ms": [int(e["ev"].split("=")[1]) for e in events if e["ev"].startswith("mqtt_outage_ms=")]},
        "publish": {"first_us": first("first_pub", "us"), "payload_len": first("first_pub", "len"),
                    "ok": last.get("tx"), "fail": last.get("txe"), "skipped_not_connected": last.get("skip"),
                    "late_slots": last.get("late"), "slow": last.get("slow"), "timeouts": last.get("to"),
                    "outbox_full": last.get("obf"), "fail_streak_max": (last.get("fs") or [None, None])[1],
                    "avg_us": round(sum(pavg) / len(pavg)) if pavg else None, "max_us": last.get("pmaxall")},
        "tick": {"per_s_min": min((s["tk"] for s in status[1:]), default=None),
                 "per_s_max": max((s["tk"] for s in status[1:]), default=None),
                 "max_interval_us": last.get("tkmaxall"), "max_late_us": max((s.get("tklate", 0) for s in status),
                                                                             default=None),
                 "deadline_miss": last.get("tkmiss"), "big_gaps": last.get("tkbig")},
        "heap_int": _heap_series(status, "int"),
        "heap_d8": _heap_series(status, "d8"),
        "heap_checkpoints": heaps,
        "imu": _imu(status, events),
        "sonar": _sonar(status, events),
        "events": len(events),
    }
    return out


def _imu(status: list[dict], events: list[dict]) -> dict | None:
    """A-2 sensor task: "imu=<ok total>/<err total> ipn=<reads this second> iavg=<us> imax=<us> imaxall=<us>"."""
    s = [x for x in status if isinstance(x.get("imu"), list)]
    if not s:
        return None
    ipn = [x["ipn"] for x in s[1:]] or [s[0]["ipn"]]
    iavg = [x["iavg"] for x in s if x.get("ipn")]
    return {"init": [e for e in events if e["ev"] in ("imu_init", "imu_probe")], "reads": s[-1]["imu"][0],
            "errors": s[-1]["imu"][1], "per_s_min": min(ipn), "per_s_max": max(ipn),
            "avg_us": round(sum(iavg) / len(iavg)) if iavg else None, "max_us": s[-1]["imaxall"]}


def _sonar(status: list[dict], events: list[dict]) -> dict | None:
    """A-3: "son=<ok total>/<err total> spn=<reads this second> savg=<us> smax=<us> smaxall=<us>"."""
    s = [x for x in status if isinstance(x.get("son"), list)]
    if not s or (not s[-1]["son"][0] and not s[-1]["son"][1]):
        return None
    spn = [x["spn"] for x in s[1:]] or [s[0]["spn"]]
    savg = [x["savg"] for x in s if x.get("spn")]
    return {"first": [e for e in events if e["ev"] in ("sonar_first", "sonar_first_error")], "reads": s[-1]["son"][0],
            "errors": s[-1]["son"][1], "per_s_min": min(spn), "per_s_max": max(spn),
            "avg_us": round(sum(savg) / len(savg)) if savg else None, "max_us": s[-1]["smaxall"]}


def _heap_series(status: list[dict], key: str) -> dict | None:
    v = [s[key] for s in status if isinstance(s.get(key), list) and len(s[key]) == 3]
    if not v:
        return None
    free = [x[0] for x in v]
    n = len(free)
    head, tail = free[: max(1, n // 10)], free[-max(1, n // 10):]
    return {"free_first": free[0], "free_last": free[-1], "free_min": min(free), "largest_min": min(x[1] for x in v),
            "low_water": v[-1][2], "free_first10pct_avg": round(sum(head) / len(head)),
            "free_last10pct_avg": round(sum(tail) / len(tail))}


def capture(port: str, secs: float, out: Path, cmds: list[tuple[float, str]], note: str | None) -> None:
    import serial  # pyserial

    out.parent.mkdir(parents=True, exist_ok=True)
    cmds = sorted(cmds)
    with serial.Serial(port, 115200, timeout=0.2) as s, out.open("a", encoding="utf-8") as f:
        f.write(f"{int(time.time() * 1000)} # capture port={port} secs={secs} note={note or ''}\n")
        t0 = time.monotonic()
        buf = b""
        while time.monotonic() - t0 < secs:
            if cmds and time.monotonic() - t0 >= cmds[0][0]:
                at, c = cmds.pop(0)
                s.write((c + "\n").encode())
                f.write(f"{int(time.time() * 1000)} # sent cmd at {at:.0f}s: {c}\n")
            buf += s.read(4096)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                txt = line.decode("utf-8", "replace").rstrip("\r")
                f.write(f"{int(time.time() * 1000)} {txt}\n")
                f.flush()
                if txt.startswith("DGA EV") or txt.startswith("DGA BOOT"):
                    print(txt, flush=True)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="mode", required=True)  # not "cmd": capture's --cmd option uses that name
    c = sub.add_parser("capture")
    c.add_argument("--port", required=True)
    c.add_argument("--secs", type=float, default=660)
    c.add_argument("--out", type=Path, required=True)
    c.add_argument("--note")
    c.add_argument("--cmd", action="append", default=[], help='"<seconds>:<command>", e.g. 120:"wifi drop"')
    s = sub.add_parser("summary")
    s.add_argument("log", type=Path)
    a = ap.parse_args(argv)
    if a.mode == "capture":
        cmds = []
        for x in a.cmd:
            at, _, cmd = x.partition(":")
            # drop terminal escape sequences / control chars (T4 11-23: an arrow key turned "wifi drop" into "wifi drop<ESC>[D")
            cmd = re.sub(r"\x1b\[[0-9;]*[A-Za-z]|[\x00-\x1f\x7f]", "", cmd)
            cmds.append((float(at), cmd.strip().strip('"')))
        capture(a.port, a.secs, a.out, cmds, a.note)
        return 0
    res = summarize(a.log.read_text(encoding="utf-8", errors="replace").splitlines())
    a.log.with_suffix(".summary.json").write_text(json.dumps(res, indent=2), encoding="utf-8")
    json.dump(res, sys.stdout, indent=2)
    print()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

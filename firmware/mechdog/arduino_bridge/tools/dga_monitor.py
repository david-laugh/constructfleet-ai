"""PC-side receiver for the Arduino bridge A1 synthetic telemetry: what actually ARRIVED at the broker.

QoS 0 publish "success" on the robot only means the bytes went into the TCP stack. This script counts what the
broker delivered: rate, seq gaps (lost messages), duplicates, reboots (boot_id change), payload size, inter-arrival.

    python dga_monitor.py --host 192.168.0.10 --port 1885 --topic dogistics/diag/arduino/mechdog-01/telemetry \
        --secs 660 --out logs/T3_run1.rx.jsonl
    # broker with authentication: --user dogistics-pc and the password in the DGA_MQTT_PASSWORD environment variable
    # (never on the command line, never written to the output)

Only messages with "diag":1 and "synthetic":true are counted; anything else on the topic is reported as foreign.
Needs paho-mqtt 2.x (the services/localization venv has it). Read-only: subscribes, never publishes.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path


class Tracker:
    def __init__(self):
        self.n = 0
        self.foreign = 0
        self.bad_json = 0
        self.dups = 0
        self.lost = 0
        self.boots: list[str] = []
        self.last_seq: int | None = None
        self.sizes: list[int] = []
        self.gaps_ms: list[float] = []
        self.t_last: float | None = None
        self.t_first: float | None = None
        self.max_gap_at: float | None = None

    def add(self, payload: bytes, t: float) -> dict | None:
        try:
            d = json.loads(payload)
        except Exception:
            self.bad_json += 1
            return None
        if d.get("diag") != 1 or d.get("synthetic") is not True:
            self.foreign += 1
            return None
        boot, seq = d.get("boot_id"), d.get("seq")
        if not self.boots or self.boots[-1] != boot:
            self.boots.append(boot)
            self.last_seq = None  # new boot: seq restarts at 1
        if self.last_seq is not None and isinstance(seq, int):
            if seq <= self.last_seq:
                self.dups += 1
                return d
            self.lost += seq - self.last_seq - 1
        self.last_seq = seq
        self.n += 1
        self.sizes.append(len(payload))
        if self.t_last is not None:
            g = (t - self.t_last) * 1000
            if not self.gaps_ms or g > max(self.gaps_ms):
                self.max_gap_at = t - (self.t_first or t)
            self.gaps_ms.append(g)
        else:
            self.t_first = t
        self.t_last = t
        return d

    def summary(self) -> dict:
        span = (self.t_last - self.t_first) if self.n > 1 else 0.0
        g = sorted(self.gaps_ms)

        def pct(p):
            return round(g[min(len(g) - 1, int(p * len(g)))], 1) if g else None

        return {"received": self.n, "lost_by_seq": self.lost, "duplicates": self.dups, "foreign": self.foreign,
                "bad_json": self.bad_json, "boot_ids": self.boots, "span_s": round(span, 1),
                "rate_hz": round((self.n - 1) / span, 3) if span else None,
                "payload_bytes": {"min": min(self.sizes), "max": max(self.sizes)} if self.sizes else None,
                "interarrival_ms": {"p50": pct(0.5), "p95": pct(0.95), "p99": pct(0.99), "max": pct(1.0)},
                "max_gap_at_s": round(self.max_gap_at, 1) if self.max_gap_at is not None else None,
                "gaps_over_1s": sum(1 for x in g if x > 1000)}


def main(argv=None) -> int:
    import paho.mqtt.client as mqtt

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", required=True)
    ap.add_argument("--port", type=int, default=1885)
    ap.add_argument("--topic", required=True)
    ap.add_argument("--user")
    ap.add_argument("--secs", type=float, default=660)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)

    tr = Tracker()
    a.out.parent.mkdir(parents=True, exist_ok=True)
    f = a.out.open("a", encoding="utf-8")
    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"dga-monitor-{os.getpid()}")
    if a.user:
        c.username_pw_set(a.user, os.environ.get("DGA_MQTT_PASSWORD", ""))

    def on_connect(cl, u, flags, rc, props=None):
        print(f"{time.strftime('%H:%M:%S')} connected rc={rc}; subscribing {a.topic}", flush=True)
        cl.subscribe(a.topic, qos=0)

    def on_message(cl, u, m):
        t = time.time()
        d = tr.add(m.payload, t)
        rec = {"pc_t": round(t, 3), "len": len(m.payload)}
        if d:
            rec.update(boot_id=d.get("boot_id"), seq=d.get("seq"), t_ms=d.get("t_ms"), pub_prev_us=d.get("pub_prev_us"),
                       int_free=d.get("int_free"), imu_n=d.get("imu_n"), imu_age_ms=d.get("imu_age_ms"),
                       ax=d.get("ax"), ay=d.get("ay"), az=d.get("az"), gx=d.get("gx"), gy=d.get("gy"),
                       gz=d.get("gz"), sonar_cm=d.get("sonar_cm"), sonar_n=d.get("sonar_n"),
                       sonar_age_ms=d.get("sonar_age_ms"))
        f.write(json.dumps(rec) + "\n")

    def on_disconnect(cl, u, flags, rc, props=None):
        print(f"{time.strftime('%H:%M:%S')} monitor disconnected rc={rc} (retrying every 1-2 s)", flush=True)

    c.on_connect, c.on_message, c.on_disconnect = on_connect, on_message, on_disconnect
    # T5 stops the broker: retry fast so the monitor's own reconnect delay (paho default backs off to 120 s) does not
    # show up as a robot-side gap. on_connect re-subscribes.
    c.reconnect_delay_set(min_delay=1, max_delay=2)
    c.connect(a.host, a.port, keepalive=10)
    c.loop_start()
    t_end = time.monotonic() + a.secs
    try:
        while time.monotonic() < t_end:
            time.sleep(10)
            s = tr.summary()
            print(f"rx={s['received']} lost={s['lost_by_seq']} rate={s['rate_hz']} max_gap_ms="
                  f"{s['interarrival_ms']['max']} boots={len(s['boot_ids'])}", flush=True)
    except KeyboardInterrupt:
        pass
    c.loop_stop()
    c.disconnect()
    f.close()
    res = tr.summary()
    a.out.with_suffix(".summary.json").write_text(json.dumps(res, indent=2), encoding="utf-8")
    json.dump(res, sys.stdout, indent=2)
    print()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

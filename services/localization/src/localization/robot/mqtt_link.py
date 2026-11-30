"""PC side of the MQTT robot link (robot firmware: firmware/mechdog/dogistics_bridge/dgmqtt.py + dgbridge.py).

Same interface as the UDP bridge (`_BridgeAPI`: get_status, get_ultrasonic_distance, move_forward, turn_left/right,
stop, emergency_stop, clear_estop, health / read_range / turn / forward for the explorer), so mapping and
exploration code switch transport without changes.

Topics (base = dogistics/robots/<robot_id>): telemetry, status (retained; Last Will = offline), command,
command_result - see dgmqtt.py.
* telemetry (5 Hz) is the only sensor source: get_status() fails when the newest sample is older than STALE_S
  (stale data is never used for control)
* HEARTBEAT is published at 5 Hz (QoS 0) while the link object lives; the robot stops a motion by itself
  1.5 s after the last accepted command (dgbridge hb timeout), whatever the broker / Last Will says
* motion commands are QoS 1, never retained, carry session_id + boot_id + robot_t_ms (newest telemetry time)
  so the robot refuses commands from an old session, from before a reboot, or delayed by a Wi-Fi gap

Credentials: services/localization/data/secrets/mqtt.json (git-ignored, made by `mqtt-secrets`); broker host from
--host / MQTT_LAN_BIND / auto-detected LAN address.
"""

from __future__ import annotations

import json
import os
import secrets
import socket
import statistics
import subprocess
import threading
import time
from collections import deque

from localization.common import repo_root
from localization.robot.bridge import (BridgeError, DATA_DIR, MULTI_ECHO_SPREAD_CM, MotionResult, SONAR_VERIFIED_CM,
                                       _BridgeAPI)

REPO = repo_root()
SECRETS_FILE = DATA_DIR / "secrets" / "mqtt.json"
PASSWD_DIR = REPO / "infra" / "mqtt" / "secrets"
SESSION_FILE = DATA_DIR / "outputs" / "robot_bridge" / "mqtt_session.json"
TOPIC_PREFIX = "dogistics/robots"
DEFAULT_ROBOT_ID = "mechdog-01"
DEFAULT_BASE = f"{TOPIC_PREFIX}/{DEFAULT_ROBOT_ID}"
STALE_S = 1.0
HB_PERIOD_S = 0.2
CMD_TTL_MS = 1000


# ------------------------------------------------------------------ secrets / broker address
def load_mqtt_secrets() -> dict:
    if not SECRETS_FILE.is_file():
        raise BridgeError(f"{SECRETS_FILE} missing: run `python -m localization.robot mqtt-secrets`")
    return json.loads(SECRETS_FILE.read_text(encoding="utf-8"))


def make_mqtt_secrets(force: bool = False) -> dict:
    """Random passwords for the robot and the PC users -> data/secrets/mqtt.json (plain, git-ignored) and
    infra/mqtt/secrets/passwd (mosquitto hashes, git-ignored). Passwords are never printed."""
    if SECRETS_FILE.is_file() and not force:
        sec = load_mqtt_secrets()
    else:
        sec = {"robot": {"user": "mechdog-01", "password": secrets.token_urlsafe(18)},
               "pc": {"user": "dogistics-pc", "password": secrets.token_urlsafe(18)}}
        SECRETS_FILE.parent.mkdir(parents=True, exist_ok=True)
        SECRETS_FILE.write_text(json.dumps(sec, indent=2), encoding="utf-8")
    PASSWD_DIR.mkdir(parents=True, exist_ok=True)
    pw = PASSWD_DIR / "passwd"
    pw.write_text("".join(f"{v['user']}:{v['password']}\n" for v in sec.values()), encoding="utf-8", newline="\n")
    r = subprocess.run(["docker", "run", "--rm", "-v", f"{PASSWD_DIR}:/s", "eclipse-mosquitto:2",
                        "mosquitto_passwd", "-U", "/s/passwd"], capture_output=True, text=True, timeout=120)
    if r.returncode != 0 or ":$7$" not in pw.read_text(encoding="utf-8") and ":$6$" not in pw.read_text(encoding="utf-8"):
        pw.unlink(missing_ok=True)  # never leave plain passwords in the broker folder
        raise BridgeError(f"mosquitto_passwd failed: {r.stderr.strip()[-300:]}")
    return {"secrets_file": str(SECRETS_FILE), "passwd_file": str(pw), "users": [v["user"] for v in sec.values()]}


def lan_address() -> str:
    """Address of the interface that routes to the LAN default gateway (no packet is sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))
        return s.getsockname()[0]
    finally:
        s.close()


def broker_addr(host: str | None = None, port: int | None = None) -> tuple[str, int]:
    host = host or os.environ.get("MQTT_LAN_BIND") or lan_address()
    port = int(port or os.environ.get("MQTT_LAN_PORT", 1883))
    return host, port


def _q(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(p * len(xs)))] if xs else None


# ------------------------------------------------------------------ link
class MechDogMqttLink(_BridgeAPI):
    name = "mechdog_mqtt"

    def __init__(self, host: str | None = None, port: int | None = None, robot_id: str | None = None,
                 session_id: str | None = None, connect_timeout_s: float = 5.0):
        import paho.mqtt.client as mqtt

        sess = json.loads(SESSION_FILE.read_text(encoding="utf-8")) if SESSION_FILE.is_file() else {}
        self.host, self.port = broker_addr(host or sess.get("host"), port or sess.get("port"))
        self.robot_id = robot_id or sess.get("robot_id") or DEFAULT_ROBOT_ID
        self.base = f"{TOPIC_PREFIX}/{self.robot_id}"
        self.session_id = session_id or sess.get("session_id")
        if not self.session_id:
            raise BridgeError("no MQTT session: run `python -m localization.robot mqtt-setup` over USB first")
        self._init_common()
        self.seq = int(time.time() * 10) % 1_000_000_000  # robot requires an increasing sequence per session
        self._lock = threading.Condition()
        self.tel: dict | None = None
        self.tel_rx = 0.0
        self.tel_listeners: list = []  # f(pc_monotonic, telemetry dict), called on the MQTT thread; must be quick
        self.tel_log: deque = deque(maxlen=3000)  # (pc_t, seq, t_ms)
        self.status_msg: dict | None = None
        self.availability: str | None = None
        self.avail_log: list = []
        self.results: dict[str, list] = {}
        self.sent: dict[str, float] = {}
        self.rtt_ms: list[float] = []
        self.lost = 0
        self._n = 0
        sec = load_mqtt_secrets()["pc"]
        self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"dogistics-pc-{secrets.token_hex(3)}",
                             clean_session=True)
        self.c.username_pw_set(sec["user"], sec["password"])
        self.c.on_message = self._on_message
        self._connected = threading.Event()
        self.c.on_connect = lambda c, u, f, rc, p=None: (self._subscribe(), self._connected.set())
        self.c.connect(self.host, self.port, keepalive=10)
        self.c.loop_start()
        if not self._connected.wait(connect_timeout_s):
            self.close()
            raise BridgeError(f"MQTT broker {self.host}:{self.port} not reachable")
        self._stop_hb = threading.Event()
        self._hb = threading.Thread(target=self._hb_loop, daemon=True)
        self._hb.start()

    # ---------------------------------------------------------------- MQTT plumbing
    def _t(self, s):
        return f"{self.base}/{s}"

    def _subscribe(self):
        for s in ("telemetry", "status", "command_result"):
            self.c.subscribe(self._t(s), qos=0)

    def _on_message(self, c, u, m):
        now = time.monotonic()
        try:
            d = json.loads(m.payload)
        except Exception:
            return
        if m.topic.endswith("/telemetry"):
            for f in list(getattr(self, "tel_listeners", ())):
                try:
                    f(now, d)
                except Exception:  # noqa: BLE001 - a consumer bug must not break the link
                    pass
        with self._lock:
            if m.topic.endswith("/telemetry"):
                self.tel, self.tel_rx = d, now
                self.tel_log.append((now, d.get("seq"), d.get("t_ms"), d.get("heap_free"), d.get("loop_max_ms"),
                                     d.get("rssi"), d.get("mqtt_drops"), d.get("boot_id"), d.get("idf_free"),
                                     d.get("idf_largest"), d.get("idf_min_free")))
            elif m.topic.endswith("/status"):
                if d.get("connection") != self.availability:
                    self.avail_log.append((time.strftime("%H:%M:%S"), d.get("connection"), d.get("boot_id")))
                self.availability = d.get("connection")
                if d.get("connection") == "online":
                    self.status_msg = d
            elif m.topic.endswith("/command_result"):
                cid = d.get("command_id")
                self.results.setdefault(cid, []).append(d)
                if d.get("status") in ("accepted", "rejected") or d.get("reason") == "pong":
                    t0 = self.sent.get(cid)
                    if t0 is not None and len(self.results[cid]) == 1:
                        self.rtt_ms.append((now - t0) * 1000)
            self._lock.notify_all()

    def _send(self, action: str, params: dict | None = None, seq: int | None = None, max_ms: int | None = None,
              qos: int = 1) -> str:
        tel = self.tel or {}
        self._n += 1
        cid = f"c-{self.session_id[:6]}-{self.seq}-{self._n}"
        msg = {"command_id": cid, "session_id": self.session_id, "boot_id": tel.get("boot_id"),
               "sequence": seq, "action": action, "parameters": params or {}, "max_duration_ms": max_ms,
               "robot_t_ms": tel.get("t_ms"), "ttl_ms": CMD_TTL_MS,
               "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime()) + "Z"}
        if action != "HEARTBEAT":
            self.sent[cid] = time.monotonic()
        self.c.publish(self._t("command"), json.dumps(msg, separators=(",", ":")), qos=qos, retain=False)
        return cid

    def _hb_loop(self):
        while not self._stop_hb.wait(HB_PERIOD_S):
            if self.tel is not None and time.monotonic() - self.tel_rx < 3.0:
                try:
                    self._send("HEARTBEAT", qos=0)
                except Exception:
                    pass

    def _wait(self, cid: str, pred, timeout_s: float) -> dict | None:
        t_end = time.monotonic() + timeout_s
        with self._lock:
            while True:
                for r in self.results.get(cid, []):
                    if pred(r):
                        return r
                left = t_end - time.monotonic()
                if left <= 0:
                    return None
                self._lock.wait(left)

    def wait_telemetry(self, timeout_s: float = 5.0) -> dict:
        t_end = time.monotonic() + timeout_s
        while time.monotonic() < t_end:
            if self.tel is not None and time.monotonic() - self.tel_rx < STALE_S:
                return self.tel
            time.sleep(0.05)
        raise BridgeError(f"no fresh telemetry on {self._t('telemetry')} within {timeout_s}s")

    def close(self):
        try:
            self._stop_hb.set()
        except AttributeError:
            pass
        try:
            self.c.loop_stop()
            self.c.disconnect()
        except Exception:
            pass

    # ---------------------------------------------------------------- _BridgeAPI overrides
    def _call(self, op, *args):  # pragma: no cover - not used (explicit methods below)
        raise BridgeError(f"{op}: not available over MQTT")

    def get_status(self) -> dict:
        tel = self.tel
        if tel is None or time.monotonic() - self.tel_rx > STALE_S:
            raise BridgeError("telemetry stale (> %.1f s): link down?" % STALE_S)
        st = self.status_msg or {}
        return {"version": st.get("bridge"), "node_version": st.get("node"), "running": True,
                "ready": bool(tel.get("ready", 1)), "mode": tel["state"], "action": tel.get("action"),
                "estop": bool(tel["estop"]), "estop_reason": tel.get("estop_reason"),
                "near_lock": bool(tel["near_lock"]), "link_ok": bool(tel["link_ok"]), "yaw_deg": tel["yaw_deg"],
                "gyro_z_dps": tel.get("gyro_z_dps"), "gyro_bias": None,
                "angle": [tel.get("roll_deg"), tel.get("pitch_deg")], "sonar_raw": tel["sonar_raw"],
                "sonar_cm": tel["sonar_cm"] if tel["sonar_valid"] else None, "battery_mv": tel["battery_mv"],
                "t_ms": tel["t_ms"], "heap_free": tel.get("heap_free"), "rssi": tel.get("rssi"),
                "boot_id": tel.get("boot_id"), "age_s": time.monotonic() - self.tel_rx}

    def get_ultrasonic_distance(self, n: int | None = None, gap_s: float = 0.0) -> dict:
        """n DISTINCT telemetry samples (5 Hz), same median / multi-echo rule as the UDP bridge."""
        n = n or self.range_samples
        raws, cms, seen = [], [], set()
        t_end = time.monotonic() + n * 0.2 + 3.0
        while len(cms) < n:
            if time.monotonic() > t_end:
                raise BridgeError("telemetry stopped while sampling the ultrasonic")
            st = self.get_status()
            if st["t_ms"] not in seen:
                seen.add(st["t_ms"])
                raws.append(st["sonar_raw"])
                cms.append(st["sonar_cm"])
            time.sleep(0.05)
        valid = sorted(c for c in cms if c is not None)
        if len(valid) != len(cms) or not valid:
            return {"cm": None, "valid": False, "in_verified_range": False, "multi_echo": False, "raw": raws,
                    "samples_cm": cms}
        multi = valid[-1] - valid[0] > MULTI_ECHO_SPREAD_CM
        near = [c for c in valid if c - valid[0] <= MULTI_ECHO_SPREAD_CM]
        cm = near[len(near) // 2] if multi else valid[len(valid) // 2]
        verified = SONAR_VERIFIED_CM[0] <= cm <= SONAR_VERIFIED_CM[1]
        return {"cm": cm, "valid": True, "in_verified_range": verified, "multi_echo": multi, "raw": raws,
                "samples_cm": cms}

    def _motion(self, kind: str, params: dict, max_ms: int | None, timeout_s: float) -> MotionResult:
        self.wait_telemetry(2.0)  # robot_t_ms / boot_id must be current
        seq = self._next_seq()
        cid = self._send(kind, params, seq=seq, max_ms=max_ms)
        ack = self._wait(cid, lambda r: r.get("status") in ("accepted", "rejected"), 2.5)
        if ack is None:
            self.lost += 1
            self.stop()
            r = {"seq": seq, "kind": kind, "status": "lost", "reason": "no_ack", "command_id": cid}
            return MotionResult(seq, kind, "lost", "no_ack", None, None, None, None, r)
        if ack["status"] == "rejected":
            r = dict(ack, seq=seq, kind=kind)
            self.log.append(r)
            return MotionResult(seq, "request", "rejected", ack.get("reason"), None, None, None, None, r)
        fin = self._wait(cid, lambda r: r.get("status") in ("completed", "stopped"), timeout_s)
        if fin is None:
            self.lost += 1
            self.stop()
            r = {"seq": seq, "kind": kind, "status": "lost", "reason": "pc_wait_timeout", "command_id": cid}
            return MotionResult(seq, kind, "lost", "pc_wait_timeout", None, None, None, None, r)
        r = dict(fin, seq=seq, kind=kind)
        self.log.append(r)
        return MotionResult(seq, kind, fin["status"], fin.get("reason"), fin.get("run_ms"), fin.get("yaw_deg"),
                            fin.get("sonar_cm_before"), fin.get("sonar_cm_after"), r)

    def move_forward(self, step_mm: int, ms: int) -> MotionResult:
        return self._motion("FORWARD", {"step_mm": int(step_mm), "duration_ms": int(ms)}, int(ms), ms / 1000 + 5.0)

    def move_backward(self, step_mm: int, ms: int) -> MotionResult:
        """No sensor looks behind the robot: the robot limits BACKWARD to 1 s (dgbridge max_back_ms)."""
        return self._motion("BACKWARD", {"step_mm": int(step_mm), "duration_ms": int(ms)}, int(ms), ms / 1000 + 5.0)

    def turn_left(self, deg: float) -> MotionResult:
        return self._motion("TURN_LEFT", {"angle_deg": abs(float(deg))}, None, 15.0)

    def turn_right(self, deg: float) -> MotionResult:
        return self._motion("TURN_RIGHT", {"angle_deg": abs(float(deg))}, None, 15.0)

    def _simple(self, action: str, timeout_s: float = 2.0):
        cid = self._send(action)
        r = self._wait(cid, lambda r: True, timeout_s)
        if r is None:
            raise BridgeError(f"no reply to {action}")
        return r.get("status") == "completed"

    def stop(self) -> bool:
        return self._simple("STOP")

    def emergency_stop(self) -> bool:
        return self._simple("EMERGENCY_STOP")

    def clear_estop(self) -> bool:
        self.wait_telemetry(2.0)
        return self._simple("CLEAR_ESTOP")

    def calibrate_gyro(self, ms: int = 1500) -> dict:
        self.wait_telemetry(2.0)
        cid = self._send("CALIBRATE", {"duration_ms": int(ms)}, seq=self._next_seq())
        r = self._wait(cid, lambda r: True, 2.0)
        time.sleep(ms / 1000 + 0.5)
        return r or {"status": "lost"}

    def request_status(self, timeout_s: float = 3.0) -> dict | None:
        self.wait_telemetry(2.0)
        old = self.status_msg
        self._send("STATUS")
        t_end = time.monotonic() + timeout_s
        while time.monotonic() < t_end:
            if self.status_msg is not old:
                return self.status_msg
            time.sleep(0.05)
        return None

    def gait_on(self, timeout_s: float = 6.0) -> str:
        """Arduino 0.4.3-a4+: stand up over MQTT (no USB `gait on`). LEGS MOVE. Returns the final gait_state."""
        self.wait_telemetry(2.0)
        cid = self._send("GAIT_ON")
        r = self._wait(cid, lambda r: True, 2.0)
        if r is None:
            raise BridgeError("no reply to GAIT_ON")
        if r.get("status") != "completed":
            raise BridgeError(f"GAIT_ON {r.get('status')}: {r.get('reason')}")
        t_end = time.monotonic() + timeout_s
        while time.monotonic() < t_end:
            st = (self.tel or {}).get("gait_state")
            if st in ("ready", "refused_no_offsets", "dry"):
                return st
            time.sleep(0.1)
        return (self.tel or {}).get("gait_state") or "unknown"

    def set_posture(self, height_mm: int, duration_ms: int = 500) -> dict:
        """Arduino SET_POSTURE (11-29): body height in mm, negative = lower, 0 = default stance, range -25..15.
        LEGS MOVE. The height is kept while walking. Returns the command_result (status completed / rejected)."""
        self.wait_telemetry(2.0)
        cid = self._send("SET_POSTURE", {"height_mm": int(height_mm), "duration_ms": int(duration_ms)})
        r = self._wait(cid, lambda r: True, 2.0)
        if r is None:
            raise BridgeError("no reply to SET_POSTURE")
        time.sleep(duration_ms / 1000 + 0.2)
        return r

    def ping(self) -> float | None:
        self.wait_telemetry(2.0)
        cid = self._send("PING")
        r = self._wait(cid, lambda r: r.get("reason") == "pong", 2.0)
        if r is None:
            self.lost += 1
            return None
        return self.rtt_ms[-1]

    def shutdown(self) -> bool:  # pragma: no cover
        raise BridgeError("shutdown needs USB (Ctrl-C)")

    # ---------------------------------------------------------------- link statistics
    def telemetry_stats(self, since: float | None = None) -> dict:
        """Arrival statistics of telemetry received after `since` (monotonic). Delay is RELATIVE: robot and PC clocks
        are not synchronised, so (pc_rx - t_ms) minus its minimum over the window = extra delay vs the best sample."""
        rows = [r for r in list(self.tel_log) if since is None or r[0] >= since]
        if len(rows) < 2:
            return {"samples": len(rows)}
        gaps = [(b[0] - a[0]) * 1000 for a, b in zip(rows, rows[1:])]
        seqs = [r[1] for r in rows if r[1] is not None]
        boots = {r[7] for r in rows}
        missing = sum(max(0, b - a - 1) for a, b in zip(seqs, seqs[1:]) if b > a)
        off = [r[0] * 1000 - r[2] for r in rows if r[2] is not None]
        rel = [o - min(off) for o in off] if off else []
        heap = [r[3] for r in rows if r[3] is not None]
        loop = [r[4] for r in rows if r[4] is not None]
        rssi = [r[5] for r in rows if r[5] is not None]
        idf = [r[8] for r in rows if len(r) > 8 and r[8] is not None]
        idl = [r[9] for r in rows if len(r) > 9 and r[9] is not None]
        idm = [r[10] for r in rows if len(r) > 10 and r[10] is not None]
        return {"samples": len(rows), "missing_by_seq": missing, "boot_ids": sorted(b for b in boots if b),
                "interval_ms": {"p50": _q(gaps, 0.5), "p95": _q(gaps, 0.95), "max": max(gaps)},
                "gaps_over_1s": sum(1 for g in gaps if g > 1000),
                "relative_delay_ms": {"p50": _q(rel, 0.5), "p95": _q(rel, 0.95), "max": max(rel) if rel else None},
                "heap_free": {"min": min(heap), "max": max(heap), "first": heap[0], "last": heap[-1]} if heap else None,
                "idf_free": {"min": min(idf), "max": max(idf), "first": idf[0], "last": idf[-1],
                             "change": idf[-1] - idf[0]} if idf else None,
                "idf_largest_min": min(idl) if idl else None,
                "idf_min_free_ever": idm[-1] if idm else None,
                "loop_max_ms": {"p50": _q(loop, 0.5), "p95": _q(loop, 0.95), "max": max(loop)} if loop else None,
                "rssi": {"min": min(rssi), "max": max(rssi)} if rssi else None,
                "mqtt_drops_reported": rows[-1][6]}

    def rtt_stats(self) -> dict:
        r = self.rtt_ms
        return {"replies": len(r), "lost": self.lost, "p50": _q(r, 0.5), "p95": _q(r, 0.95),
                "max": max(r) if r else None, "mean": statistics.mean(r) if r else None}

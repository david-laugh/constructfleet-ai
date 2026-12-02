"""Virtual MechDogs on the SITE broker (Bridge side), speaking the Arduino firmware contract (dg_arduino_bridge).

One process = N robots. Each robot, base dogistics/robots/<id>:
    command         <- HEARTBEAT / PING / STATUS / GAIT_ON / STOP / EMERGENCY_STOP / CLEAR_ESTOP /
                       FORWARD / BACKWARD / TURN_LEFT / TURN_RIGHT  (same fields as MechDogMqttLink sends)
    command_result  -> accepted | rejected, then completed | stopped  (same fields as dg_net.cpp build_result)
    telemetry 5 Hz  -> the firmware fields (state, estop, near_lock, link_ok, sonar_cm, sonar_valid, yaw_deg, ...)
                       + SIMULATION-ONLY fields: sim=true, sim_est=[x, y, yaw] (pose a localiser would report:
                       true pose + gaussian noise), sim_est_std=[pos_std_m, yaw_std_rad]
    status retained -> online (Last Will offline)

Body model (numbers from the team's measurements, see coordinator/sim/process_flow.P):
    Localiser stand-in: exact true pose by default (--pose-std / --yaw-std add per-sample noise if wanted).
    FORWARD  0.091 m/s nominal (FORWARD_10CM = 1100 ms), distance error 3 %, per-robot drift to the left
             0.12-0.20 m per metre (measured 0.16), small yaw noise per step
    BACKWARD 0.10 m/s nominal (1000 ms = 10 cm), no drift measured -> noise only
    TURN     10 deg/s, gyro closed loop: angle error 3 % + 1 deg
    Firmware safety kept: sonar stop at 15 cm while walking forward (status stopped / sonar_stop), near_lock refuses a
    FORWARD, heartbeat watchdog 1.5 s (stops the motion), E-STOP latches until CLEAR_ESTOP.
Front sonar = 3 rays (cone 25 deg) from 0.12 m ahead of the body centre against the field border, the map's static
obstacles (NavGrid of the applied blueprint, movable materials left out) and the other robots' bodies (radius 0.11 m). Range 1.5 m.

Also publishes dogistics/sim/truth (2 Hz): true poses + robot-robot contacts, for the dashboard and the run report.

    python -m localization.sim_site.robots --host 127.0.0.1 --port 1883 --robots mechdog-01,mechdog-02,mechdog-03,mechdog-04
"""

from __future__ import annotations

import argparse
import json
import math
import random
import secrets
import threading
import time


def DEFAULT_START(i: int):
    """지도에 출발 위치가 없을 때 (12-02 도면 입력 흐름): 대기 구역(아래 0.45 m)에 0.4 m 간격, 위(+y)를 봄.
    실물에서는 사람이 로봇을 이 근처에 내려놓고 로봇이 스스로 위치를 추정한다."""
    return (0.55 + 0.4 * i, 0.22, math.pi / 2)

import numpy as np

PREFIX = "dogistics/robots"
T_BLUEPRINT = "dogistics/site/blueprint"
T_TRUTH = "dogistics/sim/truth"
T_SIM_CONTROL = "dogistics/sim/control"
FW = "sim-0.4.3-a4"
BODY_R = 0.11                 # body radius for sonar echoes and contact detection
SONAR_MOUNT_M = 0.12
SONAR_RANGE_M = 1.5
SONAR_STOP_CM = 15.0
HB_TIMEOUT_S = 1.5
V_FWD = 0.10 / 1.1            # FORWARD_10CM = 1100 ms
V_BACK = 0.10 / 1.0
TURN_DPS = 10.0
TICK_S = 0.05


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


class Field:
    """Static geometry of the applied blueprint (any accepted blueprint form)."""

    def __init__(self, bp_msg: dict | None):
        self.w, self.h, self.grid, self.starts, self.id = 2.44, 2.73, None, {}, None
        self.parking: list = []        # 12-02 v2: site_layout.parking.spots (출발 위치가 없는 지도에서 로봇을 놓는 자리)
        if not bp_msg:
            return
        from localization.nav.blueprint import parse_blueprint
        from localization.nav.blueprint_compat import normalize_blueprint
        from localization.nav.grid import NavGrid
        nb = dict(normalize_blueprint(bp_msg).blueprint)
        nb["materials"] = []           # movable: pushed / carried by the robots (coordinator world), not a fixed echo
        nb.pop("plank", None)
        bp = parse_blueprint(nb)
        self.grid = NavGrid(bp)
        self.w, self.h = bp.width_m, bp.height_m
        self.id = bp_msg.get("blueprint_id") or f"{bp.map_id}@v{bp.map_version}"
        pk = (bp_msg.get("site_layout") or {}).get("parking") or {}
        hd = math.radians(float(pk.get("heading_deg", 90.0)))
        self.parking = [(float(p[0]), float(p[1]), hd) for p in pk.get("spots") or []]
        for s in bp_msg.get("robot_starts") or []:
            yaw = s.get("heading_rad")
            if yaw is None:
                yaw = math.radians(float(s.get("heading_deg", 90.0)))
            self.starts[s["robot_id"]] = (float(s.get("x_m", s.get("x"))), float(s.get("y_m", s.get("y"))), float(yaw))

    def blocked(self, x: float, y: float) -> bool:
        if x <= 0.0 or y <= 0.0 or x >= self.w or y >= self.h:
            return True
        if self.grid is None:
            return False
        c = self.grid.world_to_cell(x, y)
        return c is not None and bool(self.grid.static[c[0], c[1]])


class SimRobot:
    def __init__(self, sim: "SiteSim", rid: str, pose: tuple[float, float, float], rng: random.Random):
        self.sim, self.rid, self.rng = sim, rid, rng
        self.base = f"{PREFIX}/{rid}"
        self.x, self.y, self.yaw = pose
        self.yaw0 = self.yaw                       # gyro zero at boot (telemetry yaw_deg is relative, like the IMU)
        self.boot_id = secrets.token_hex(4)
        self.t0 = time.monotonic()
        self.seq = 0
        self.estop, self.estop_reason = False, None
        self.mode, self.action = "IDLE", None
        self.motion: threading.Thread | None = None
        self.stop_evt = threading.Event()
        self.last_cmd = time.monotonic()
        self.last_seq = -1
        self.drift_per_m = rng.uniform(0.12, 0.20) if sim.drift else 0.0   # measured: 0.16 m left per m
        self.contacts = 0
        self.travel_m = 0.0
        self.lock = threading.RLock()

    # ------------------------------------------------------------------ sensing
    def t_ms(self) -> int:
        return int((time.monotonic() - self.t0) * 1000)

    def sonar_cm(self) -> float | None:
        best = None
        sx, sy = self.x + SONAR_MOUNT_M * math.cos(self.yaw), self.y + SONAR_MOUNT_M * math.sin(self.yaw)
        others = [(o.x, o.y) for o in self.sim.robots.values() if o is not self]
        for da in (-12.5, 0.0, 12.5):
            a = self.yaw + math.radians(da)
            ca, sa = math.cos(a), math.sin(a)
            d = 0.0
            while d < SONAR_RANGE_M:
                px, py = sx + d * ca, sy + d * sa
                if self.sim.field.blocked(px, py) or any((px - ox) ** 2 + (py - oy) ** 2 <= BODY_R ** 2 for ox, oy in others):
                    best = d if best is None else min(best, d)
                    break
                d += 0.01
        if best is None:
            return None
        return round(max(2.0, best * 100.0 + self.rng.gauss(0.0, 0.5)), 1)

    # ------------------------------------------------------------------ MQTT out
    def pub(self, sub: str, msg: dict, qos: int = 0, retain: bool = False):
        self.sim.c.publish(f"{self.base}/{sub}", json.dumps(msg, separators=(",", ":")), qos=qos, retain=retain)

    def status(self):
        self.pub("status", {"robot_id": self.rid, "connection": "online", "node": FW, "bridge": FW, "src": "sim",
                            "gait": "mechdog", "gait_state": "ready", "posture_mm": 0, "boot_id": self.boot_id,
                            "session_id": None, "ip": "127.0.0.1", "reset_cause": 1,
                            "uptime_ms": self.t_ms(), "estop": int(self.estop), "estop_reason": self.estop_reason,
                            "near_lock": 0, "mode": self.mode, "ready": 1, "sim": True}, qos=1, retain=True)

    def telemetry(self):
        cm = self.sonar_cm()
        self.seq += 1
        ps, ys = self.sim.pose_std_m, math.radians(self.sim.yaw_std_deg)
        est = [round(self.x + self.rng.gauss(0, ps), 4), round(self.y + self.rng.gauss(0, ps), 4),
               round(wrap(self.yaw + self.rng.gauss(0, ys)), 5)]
        moving = self.mode not in ("IDLE",)
        self.pub("telemetry", {
            "robot_id": self.rid, "seq": self.seq, "t_ms": self.t_ms(), "boot_id": self.boot_id, "state": self.mode,
            "action": self.action if moving else None, "ready": 1, "estop": int(self.estop),
            "estop_reason": self.estop_reason, "near_lock": int(cm is not None and cm < SONAR_STOP_CM),
            "link_ok": int(time.monotonic() - self.last_cmd < HB_TIMEOUT_S), "sonar_cm": cm,
            "sonar_raw": cm, "sonar_valid": int(cm is not None),
            "yaw_deg": round(math.degrees(wrap(self.yaw - self.yaw0)), 2), "gyro_z_dps": 0.0, "roll_deg": 0.0,
            "pitch_deg": 0.0, "battery_mv": None, "heap_free": 120000, "rssi": -50, "wifi_drops": 0, "mqtt_drops": 0,
            "src": "sim", "fw": FW, "gait": "mechdog", "gait_state": "ready", "imu": 1,
            "sim": True, "sim_est": est, "sim_est_std": [ps, round(ys, 4)]})

    def result(self, cmd: dict, status: str, reason=None, final: dict | None = None):
        msg = {"robot_id": self.rid, "command_id": cmd.get("command_id"), "sequence": cmd.get("sequence"),
               "status": status, "reason": reason, "boot_id": self.boot_id, "t_ms": self.t_ms()}
        if final is not None:
            msg.update(final)
        self.pub("command_result", msg, qos=1)

    # ------------------------------------------------------------------ commands
    def on_command(self, cmd: dict):
        act = cmd.get("action")
        self.last_cmd = time.monotonic()
        if act == "HEARTBEAT":
            return
        if act == "PING":
            return self.result(cmd, "completed", "pong")
        if act == "STATUS":
            self.status()
            return self.result(cmd, "completed", None)
        if act in ("GAIT_ON", "SET_POSTURE", "CALIBRATE"):
            return self.result(cmd, "completed", None)
        if act == "STOP":
            self.stop_evt.set()
            return self.result(cmd, "completed", None)
        if act == "EMERGENCY_STOP":
            self.estop, self.estop_reason = True, "remote"
            self.stop_evt.set()
            self.status()
            return self.result(cmd, "completed", None)
        if act == "CLEAR_ESTOP":
            self.estop, self.estop_reason = False, None
            self.status()
            return self.result(cmd, "completed", None)
        if act not in ("FORWARD", "BACKWARD", "TURN_LEFT", "TURN_RIGHT"):
            return self.result(cmd, "rejected", "unknown_action")
        if self.estop:
            return self.result(cmd, "rejected", "estop")
        if self.motion is not None and self.motion.is_alive():
            return self.result(cmd, "rejected", "busy")
        seq = cmd.get("sequence")
        if seq is not None and int(seq) <= self.last_seq:
            return self.result(cmd, "rejected", "old_sequence")
        if seq is not None:
            self.last_seq = int(seq)
        cm = self.sonar_cm()
        if act == "FORWARD" and cm is not None and cm < SONAR_STOP_CM:
            return self.result(cmd, "rejected", "near_lock")
        self.result(cmd, "accepted", None)
        self.stop_evt.clear()
        self.motion = threading.Thread(target=self._run, args=(cmd, cm), daemon=True, name=f"{self.rid}-motion")
        self.motion.start()

    def _run(self, cmd: dict, cm0):
        act, p = cmd["action"], cmd.get("parameters") or {}
        k = self.sim.speed
        g = self.rng.gauss
        self.mode, self.action = ("WALK" if act in ("FORWARD", "BACKWARD") else "TURN"), act
        yaw_start = self.yaw
        t_start = time.monotonic()
        status, reason = "completed", None
        if act in ("FORWARD", "BACKWARD"):
            dur = float(p.get("duration_ms") or cmd.get("max_duration_ms") or 1000) / 1000.0
            if act == "BACKWARD":
                dur = min(dur, 1.0)                                   # dgbridge max_back_ms
            v = (V_FWD if act == "FORWARD" else -V_BACK) * (1.0 + g(0, 0.03))
            side = self.drift_per_m if act == "FORWARD" else 0.0
            dyaw_rate = math.radians(g(0, 1.0)) / max(dur, 0.1)      # small heading noise per step
            n = max(1, int(dur / TICK_S))
            for _ in range(n):
                if self.stop_evt.is_set() or self.estop:
                    status, reason = "stopped", "stop" if not self.estop else "estop"
                    break
                if time.monotonic() - self.last_cmd > HB_TIMEOUT_S:
                    status, reason = "stopped", "hb_timeout"
                    break
                if act == "FORWARD":
                    cm = self.sonar_cm()
                    if cm is not None and cm < SONAR_STOP_CM:
                        status, reason = "stopped", "sonar_stop"
                        break
                ds = v * TICK_S
                with self.lock:
                    c, s = math.cos(self.yaw), math.sin(self.yaw)
                    lat = side * abs(ds) + g(0, 0.0015)
                    self.x += ds * c - lat * s
                    self.y += ds * s + lat * c
                    self.yaw = wrap(self.yaw + dyaw_rate * TICK_S)
                    self.travel_m += abs(ds)
                    self.x = min(max(self.x, 0.05), self.sim.field.w - 0.05)
                    self.y = min(max(self.y, 0.05), self.sim.field.h - 0.05)
                time.sleep(TICK_S / k)
        else:
            want = math.radians(float(p.get("angle_deg") or 15.0)) * (1.0 + g(0, 0.03)) + math.radians(g(0, 1.0))
            sign = 1.0 if act == "TURN_LEFT" else -1.0
            n = max(1, int(math.degrees(abs(want)) / TURN_DPS / TICK_S))
            for _ in range(n):
                if self.stop_evt.is_set() or self.estop:
                    status, reason = "stopped", "stop" if not self.estop else "estop"
                    break
                if time.monotonic() - self.last_cmd > HB_TIMEOUT_S:
                    status, reason = "stopped", "hb_timeout"
                    break
                with self.lock:
                    self.yaw = wrap(self.yaw + sign * want / n)
                time.sleep(TICK_S / k)
        self.mode, self.action = "IDLE", None
        time.sleep(0.15 / k)                                          # settle
        self.result(cmd, status, reason, {
            "action": act, "run_ms": int((time.monotonic() - t_start) * 1000 * k), "plan_ms": 0,
            "yaw_deg": round(math.degrees(wrap(self.yaw - yaw_start)), 2),
            "sonar_cm_before": cm0, "sonar_cm_after": self.sonar_cm(), "budget_ms": None})


class SiteSim:
    def __init__(self, host: str, port: int, rids: list[str], speed: float = 1.0, seed: int = 1, drift: bool = True,
                 pose_std_m: float = 0.0, yaw_std_deg: float = 0.0):
        import paho.mqtt.client as mqtt
        self.rids, self.speed, self.drift = rids, max(0.1, speed), drift
        self.pose_std_m, self.yaw_std_deg = pose_std_m, yaw_std_deg
        self.rng = random.Random(seed)
        self.field = Field(None)
        self.robots: dict[str, SimRobot] = {}
        self.contacts: list[dict] = []
        self._touching: set = set()
        self.placed_for: str | None = None
        self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"dg-sim-robots-{secrets.token_hex(3)}")
        self.c.on_message = self._on_msg
        self.c.on_connect = lambda c, u, f, rc, p=None: self._subscribe()
        self._place_default()
        for rid in rids:
            self.c.will_set(f"{PREFIX}/{rid}/status", json.dumps({"robot_id": rid, "connection": "offline"}), 1, True)
            break                                                     # one Last Will per client (first robot)
        self.c.connect(host, port, keepalive=10)
        self.c.loop_start()

    def _place_default(self):
        for i, rid in enumerate(self.rids):
            pose = self.field.starts.get(rid) or (self.field.parking[i] if i < len(self.field.parking) else DEFAULT_START(i))
            self.robots[rid] = SimRobot(self, rid, pose, random.Random(self.rng.random()))

    def _subscribe(self):
        self.c.subscribe(f"{PREFIX}/+/command", 1)
        self.c.subscribe(T_BLUEPRINT, 1)
        self.c.subscribe(T_SIM_CONTROL, 1)
        for r in self.robots.values():
            r.status()

    def _on_msg(self, c, u, m):
        try:
            d = json.loads(m.payload)
        except ValueError:
            return
        if m.topic == T_BLUEPRINT:
            return self._on_blueprint(d)
        if m.topic == T_SIM_CONTROL:
            if d.get("cmd") == "reset":
                self.placed_for = None
                self._place(force=True)
            return
        parts = m.topic.split("/")
        r = self.robots.get(parts[2]) if len(parts) == 4 else None
        if r is not None:
            r.on_command(d)

    def _on_blueprint(self, d: dict):
        try:
            f = Field(d)
        except Exception as e:  # noqa: BLE001  (a map this sim cannot read: keep the old one, say why)
            print(json.dumps({"sim": "blueprint refused", "why": str(e)[:200]}), flush=True)
            return
        self.field = f
        self._place()

    def _place(self, force: bool = False):
        """Robots stand on the map's robot_starts when a NEW map is applied before they moved (or on reset)."""
        if self.placed_for == self.field.id and not force:
            return
        moved = any(r.travel_m > 0.05 for r in self.robots.values())
        if moved and not force:
            print(json.dumps({"sim": "new map applied after motion: robots stay where they are (reset with "
                                     "dogistics/sim/control {\"cmd\":\"reset\"})"}), flush=True)
            self.placed_for = self.field.id
            return
        for i, rid in enumerate(self.rids):
            r = self.robots[rid]
            x, y, yaw = self.field.starts.get(rid) or (self.field.parking[i] if i < len(self.field.parking) else DEFAULT_START(i))
            with r.lock:
                r.x, r.y, r.yaw, r.yaw0, r.travel_m = x, y, yaw, yaw, 0.0
        self.placed_for = self.field.id
        print(json.dumps({"sim": "robots placed", "map": self.field.id,
                          "poses": {k: [round(v.x, 3), round(v.y, 3), round(math.degrees(v.yaw), 1)]
                                    for k, v in self.robots.items()}}), flush=True)

    def _contacts(self):
        rs = list(self.robots.values())
        now = set()
        for i in range(len(rs)):
            for j in range(i + 1, len(rs)):
                d = math.hypot(rs[i].x - rs[j].x, rs[i].y - rs[j].y)
                if d < 2 * BODY_R:
                    key = (rs[i].rid, rs[j].rid)
                    now.add(key)
                    if key not in self._touching:
                        rs[i].contacts += 1
                        rs[j].contacts += 1
                        ev = {"t": time.time(), "robots": list(key), "distance_m": round(d, 3)}
                        self.contacts.append(ev)
                        print(json.dumps({"sim": "robot contact", **ev}), flush=True)
        self._touching = now

    def run(self):
        k = 0
        while True:
            t0 = time.monotonic()
            for r in self.robots.values():
                r.telemetry()
            self._contacts()
            k += 1
            if k % 3 == 0:
                for r in self.robots.values():
                    if k % 25 == 0:
                        r.status()
                self.c.publish(T_TRUTH, json.dumps({
                    "t": time.time(), "map": self.field.id, "speed": self.speed,
                    "robots": {rid: {"x": round(r.x, 4), "y": round(r.y, 4), "yaw_deg": round(math.degrees(r.yaw), 2),
                                     "mode": r.mode, "action": r.action, "estop": r.estop, "contacts": r.contacts,
                                     "travel_m": round(r.travel_m, 3)} for rid, r in self.robots.items()},
                    "contacts": self.contacts[-20:]}), qos=0, retain=False)
            time.sleep(max(0.0, 0.2 - (time.monotonic() - t0)))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m localization.sim_site.robots")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--robots", default="mechdog-01,mechdog-02,mechdog-03,mechdog-04")
    ap.add_argument("--speed", type=float, default=1.0, help="body time scale (2 = motions take half the time)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--no-drift", action="store_true", help="no measured left drift (ideal walking)")
    ap.add_argument("--pose-std", type=float, default=0.0, help="localiser stand-in noise [m] (12-02: 0 = exact pose; "
                                                                "per-sample noise only made the dashboard jitter)")
    ap.add_argument("--yaw-std", type=float, default=0.0, help="localiser stand-in heading noise [deg]")
    a = ap.parse_args(argv)
    np.random.seed(a.seed)
    sim = SiteSim(a.host, a.port, [r.strip() for r in a.robots.split(",") if r.strip()], a.speed, a.seed,
                  not a.no_drift, a.pose_std, a.yaw_std)
    print(json.dumps({"sim_robots": sim.rids, "broker": f"{a.host}:{a.port}", "speed": sim.speed,
                      "drift": sim.drift}), flush=True)
    try:
        sim.run()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

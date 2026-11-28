"""OPEN-LOOP path following on the real robot: PathFollower + a DEAD-RECKONING pose estimate (+ optional front-sonar
wall correction) + a live browser view. EXPERIMENT TOOL, 2026-11-24.

Why it exists: the follower (nav/executor.py) needs a pose after every motion; no live pose producer exists yet
(SLAM -> pose is not wired) and the operator could not measure between steps. This tool estimates the pose instead:

    start pose          operator (or rough: "top-right corner, facing the bottom wall")
    turn                + robot gyro yaw of the motion (P5 11-24: within 1 deg of the measured turn)
    forward             + run_ms x v_mps along the mean heading (v 0.085 m/s: 11-24 open-floor runs, step 50)
    sonar wall fix      when the heading is within 20 deg of a map wall normal, the front sonar distance to that wall
                        corrects the position ALONG the heading (gain 0.7, skipped when |error| > 30 cm). The map walls
                        must be real walls.

Nothing here is localization: the estimate is labelled "dead_reckoning_unverified" everywhere and an "arrived" result
is an ESTIMATE - the operator measures the final pose to judge it (report 2026-11-23 §10). pose_source.py keeps dead
reckoning OUT of the normal pose sources on purpose; this tool is the explicit, separate exception.

    python -m localization.nav.open_loop <blueprint> --start x_cm,y_cm,yaw_deg --goal "x,y[;x,y]" --confirm-motion
            [--sonar-fix] [--pre-forward-ms 2200] [--turn-overlap-m 0.03] [--targets "A:x,y;B:x,y"]
    python -m localization.nav.open_loop <blueprint> --start none [--targets ...]      (watch only, no command)

Live view: http://127.0.0.1:8097 (this PC only): map, plan, estimated trail, sonar beam + 20 s sonar history.

SLAM pose (2026-11-25, plan steps d/e): with --slam-map <prior map> --slam-align <nav/slam_pose.py align output>, a
localisation-only stella_vslam run on that map feeds LocalizationManager. After every motion the pose is taken from
SLAM when it is LOCALIZED (newer than the motion end); otherwise the dead-reckoned estimate (+ sonar fix) is kept.
`--start slam` waits for the first LOCALIZED pose instead of an operator pose. The trace records the source per step.
"""
from __future__ import annotations

import argparse
import json
import math
import threading
import time
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from localization.robot.bridge import DATA_DIR

SRC = "dead_reckoning_unverified"
V_MPS = 0.085          # forward speed at step 50 (11-24: 55.5 cm / 6.6 s with stops; 0.10 over-estimated by 10 cm)
SONAR_OFF_M = 0.10     # body centre -> sonar along the heading (11-24: top wall 184 cm seen from (50,30) and (88,167))
FIX_TOL_DEG = 20.0
FIX_GAIN = 0.7
FIX_MAX_ERR_M = 0.30
VIEW = Path(__file__).resolve().parent / "open_loop_view.html"
OUT = DATA_DIR / "outputs" / "nav_follow"


# ---------------------------------------------------------------- pure estimate steps (tested)
def dead_reckon(est: tuple[float, float, float], kind: str, status: str, run_ms: int | None, yaw_deg: float | None,
                v_mps: float = V_MPS) -> tuple[float, float, float]:
    """One motion: heading += gyro yaw; a forward that ran (completed / stopped) moves run_ms * v along the mean
    heading. Rejected / lost motions move nothing."""
    x, y, yaw = est
    if status not in ("completed", "stopped"):
        return est
    dyaw = math.radians(yaw_deg or 0.0)
    if kind == "forward":
        d = v_mps * (run_ms or 0) / 1000.0
        h = yaw + dyaw / 2
        x, y = x + d * math.cos(h), y + d * math.sin(h)
    return x, y, yaw + dyaw


def sonar_wall_fix(est: tuple[float, float, float], sonar_cm: float | None, box: tuple[float, float],
                   off_m: float = SONAR_OFF_M, tol_deg: float = FIX_TOL_DEG, gain: float = FIX_GAIN,
                   max_err_m: float = FIX_MAX_ERR_M) -> tuple[tuple[float, float, float], dict | None]:
    """Correct the position along the heading from the front sonar distance to the facing wall of a W x H box (walls
    x=0, x=W, y=0, y=H). Returns (estimate, info); info None = no wall faced within tol_deg / no reading."""
    if sonar_cm is None:
        return est, None
    x, y, yaw = est
    w, h = box
    hd = math.degrees(yaw) % 360
    for ang, axis, wall in ((0, "x", w), (90, "y", h), (180, "x", 0.0), (270, "y", 0.0)):
        if abs((hd - ang + 180) % 360 - 180) > tol_deg:
            continue
        pred = abs(wall - (x if axis == "x" else y))          # wall distance from the body centre
        meas = sonar_cm / 100.0 + off_m
        err = pred - meas
        info = {"sonar_cm": round(sonar_cm, 1), "wall": f"{axis}={wall:g}", "err_cm": round(err * 100, 1)}
        if abs(err) > max_err_m:
            return est, info | {"applied": False}
        step = gain * err * (1 if ang in (0, 90) else -1)
        if axis == "x":
            x += step
        else:
            y += step
        return (x, y, yaw), info | {"applied": True}
    return est, None


# ---------------------------------------------------------------- live state + view
class Live:
    def __init__(self):
        self.lock = threading.Lock()
        self.t0 = time.time()
        self.s = {"status": "starting", "phase": "-", "cmd": None, "plan": [], "trail": [], "pose": None,
                  "goal": None, "targets": [], "tel": None, "tel_age": None, "sonar": [], "log": [], "measured": [],
                  "map": {}}

    def set(self, **kw):
        with self.lock:
            self.s.update(kw)

    def log(self, msg: str):
        line = f"{time.strftime('%H:%M:%S')} {msg}"
        print(line, flush=True)
        with self.lock:
            self.s["log"].append(line)

    def pose(self, est, trail=True):
        with self.lock:
            self.s["pose"] = list(est)
            if trail:
                self.s["trail"].append([est[0], est[1]])

    def snapshot(self) -> bytes:
        with self.lock:
            s = dict(self.s)
            s["now"] = time.time() - self.t0
            s["sonar"] = [q[:3] for q in self.s["sonar"]]
            return json.dumps(s, default=str).encode()


def serve(live: Live, port: int = 8097, on_goal=None) -> ThreadingHTTPServer:
    """on_goal(x_m, y_m) -> str: when given, a click on the map POSTs /goal (nav/twin.py). Bound to 127.0.0.1."""

    class H(BaseHTTPRequestHandler):
        def do_POST(self):
            msg, code = "no goal handler", 404
            # custom header: a cross-site page cannot send it without a CORS preflight, which is never answered
            if on_goal is not None and self.path.startswith("/goal") and self.headers.get("X-Twin-Goal") == "1":
                try:
                    d = json.loads(self.rfile.read(int(self.headers.get("Content-Length") or 0)) or b"{}")
                    msg, code = on_goal(float(d["x"]), float(d["y"])), 200
                except (ValueError, KeyError) as e:
                    msg, code = f"bad goal: {e}", 400
            body = json.dumps({"result": msg}).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path.startswith("/state.json"):
                body, ctype = live.snapshot(), "application/json"
            else:
                body, ctype = VIEW.read_bytes(), "text/html; charset=utf-8"
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *a):
            pass

    H.do_OPTIONS = lambda self: (self.send_response(405), self.end_headers())  # no CORS
    srv = ThreadingHTTPServer(("127.0.0.1", port), H)  # this PC only
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def shape_points(s: dict) -> list:
    if s.get("type") == "polygon":
        return s["points_m"]
    if s.get("type") == "rect":
        c, w, h, a = (s["cx_m"], s["cy_m"]), s["width_m"] / 2, s["height_m"] / 2, s.get("yaw_rad", 0.0)
        return [[c[0] + dx * math.cos(a) - dy * math.sin(a), c[1] + dx * math.sin(a) + dy * math.cos(a)]
                for dx, dy in ((-w, -h), (w, -h), (w, h), (-w, h))]
    return []


# ---------------------------------------------------------------- pose source + actuator for PathFollower
@dataclass
class DeadReckoningPose:
    """PoseSource for PathFollower. hold_until_motion: the estimate stays valid until the next motion."""
    rid: str
    est: tuple[float, float, float]
    live: Live
    v_mps: float = V_MPS
    link: object = None                 # MechDogMqttLink for the sonar fix (None = no fix)
    box: tuple[float, float] | None = None
    trace: list = field(default_factory=list)
    fixes: list = field(default_factory=list)
    cur: object = None
    nav: object = None                  # NavigationFoundation fed by a SlamFeed (None = no SLAM)
    slam_wait_s: float = 2.0
    src: str = SRC
    tag: object = None                  # apriltag LivePipeline (None = no markers): corrected pose preferred
    tag_wait_s: float = 2.5
    gate: object = None                 # apriltag.gate.GateConfig: marker-only gate against dead reckoning (11-28)
    gate_log: list = field(default_factory=list)
    hold_until_motion = True

    def __post_init__(self):
        x, y, yaw = self.est
        self.trace.append({"x": round(x * 100, 1), "y": round(y * 100, 1), "yaw_deg": round(math.degrees(yaw), 1),
                           "why": "start"})

    def _stamp(self):
        from localization.nav.pose_source import PoseSample
        x, y, yaw = self.est
        self.cur = PoseSample(self.rid, x, y, yaw, time.time(), self.src, True, 0.03, math.radians(3))

    def slam_pose(self, after: float, wait_s: float):
        """First LOCALIZED SLAM map pose stamped after `after`, waiting up to wait_s; (None, status) otherwise."""
        t_end = time.time() + wait_s
        while True:
            e = self.nav.loc.get(self.rid)
            st = getattr(e.status, "value", str(e.status))
            if st == "localized" and e.x is not None and e.stamp is not None and e.stamp > after:
                return (e.x, e.y, e.yaw), st
            if time.time() >= t_end:
                return None, f"{st}: {e.reason or ''}"
            time.sleep(0.1)

    def tag_pose(self, after: float, wait_s: float):
        """Corrected (marker-fused) pose stamped after `after` while motion is allowed; (None, reason) otherwise."""
        t_end = time.time() + wait_s
        while True:
            p = self.tag.loc.pose()
            if p.base is not None and p.motion_allowed and p.stamp is not None and p.stamp > after:
                return p.base, p.status
            if time.time() >= t_end:
                return None, f"{p.status}: {p.reason or ''}"
            time.sleep(0.1)

    def latest(self, rid):
        return self.cur

    def invalidate(self, rid):
        self.cur = None

    def request(self, rid, reason):
        if self.cur is None:
            time.sleep(0.05)  # stamp strictly after the follower's motion-end time (Windows clock ~15 ms)
            self._stamp()
        return self.cur

    def update(self, kind: str, r) -> None:
        t_end = time.time()
        self.est = dead_reckon(self.est, kind, r.status, r.run_ms, r.yaw_deg, self.v_mps)
        used = "dead_reckoning"
        if self.nav is not None:
            sp, why = self.slam_pose(t_end + 0.2, self.slam_wait_s)  # a frame taken after the robot settled
            if sp is not None:
                dx, dy = (sp[0] - self.est[0]) * 100, (sp[1] - self.est[1]) * 100
                self.live.log(f"  slam pose ({sp[0] * 100:.1f}, {sp[1] * 100:.1f}) {math.degrees(sp[2]):.1f} deg "
                              f"(dead reckoning was off by {dx:+.1f}, {dy:+.1f} cm)")
                self.est, used = sp, "slam"
            else:
                self.live.log(f"  no slam pose ({why}): dead reckoning kept")
        if self.tag is not None and self.gate is not None:
            g = self.tag.gated_pose(self.est, t_end, self.tag_wait_s, self.gate)
            self.gate_log.append({"kind": kind, "dr": [round(v, 4) for v in self.est], **g.to_dict()})
            if g.pose is not None:
                dx, dy = (g.pose[0] - self.est[0]) * 100, (g.pose[1] - self.est[1]) * 100
                dyaw = math.degrees(math.atan2(math.sin(g.pose[2] - self.est[2]), math.cos(g.pose[2] - self.est[2])))
                self.live.log(f"  marker pose ({g.pose[0] * 100:.1f}, {g.pose[1] * 100:.1f}) "
                              f"{math.degrees(g.pose[2]):.1f} deg [{g.verdict}, markers {g.markers}] "
                              f"({used} was off by {dx:+.1f}, {dy:+.1f} cm, {dyaw:+.1f} deg)")
                self.est, used = g.pose, "apriltag_fused"
            else:
                self.live.log(f"  marker gate: {g.reason}: {used} kept")
            self.tag.prior = self.est
        elif self.tag is not None:
            tp, why = self.tag_pose(t_end + 0.2, self.tag_wait_s)
            if tp is not None:
                dx, dy = (tp[0] - self.est[0]) * 100, (tp[1] - self.est[1]) * 100
                self.live.log(f"  apriltag pose ({tp[0] * 100:.1f}, {tp[1] * 100:.1f}) {math.degrees(tp[2]):.1f} deg "
                              f"({used} was off by {dx:+.1f}, {dy:+.1f} cm)")
                self.est, used = tp, "apriltag_fused"
            else:
                self.live.log(f"  no apriltag pose ({why}): {used} kept")
        self.src = {"slam": "slam_localized", "apriltag_fused": "apriltag_fused"}.get(used, SRC)
        if used not in ("slam", "apriltag_fused") and self.link is not None and self.box:
            time.sleep(0.45)  # a fresh standing sonar reading
            t = self.link.tel or {}
            ok = t.get("sonar_valid", 1)
            self.est, info = sonar_wall_fix(self.est, t.get("sonar_cm") if ok else None, self.box)
            if info:
                self.fixes.append(info)
                self.live.log(f"  sonar fix {info}")
                if info.get("applied"):
                    used = "dead_reckoning+sonar"
        x, y, yaw = self.est
        self.live.set(pose_src=used)
        self.trace.append({"kind": kind, "status": r.status, "reason": r.reason, "run_ms": r.run_ms, "pose_src": used,
                           "gyro_deg": r.yaw_deg, "sonar_before": r.sonar_cm_before, "sonar_after": r.sonar_cm_after,
                           "x": round(x * 100, 1), "y": round(y * 100, 1), "yaw_deg": round(math.degrees(yaw), 1)})
        self.live.pose(self.est)
        self.live.log(f"  {kind} {r.status}/{r.reason} run {r.run_ms} ms gyro {r.yaw_deg} -> est "
                      f"({x * 100:.1f}, {y * 100:.1f}) {math.degrees(yaw):.1f} deg")
        time.sleep(0.3)


class EstimatingRobot:
    """Actuator wrapper: forwards the motion to the link and feeds the result to the estimate."""

    def __init__(self, link, pose: DeadReckoningPose, live: Live):
        self.l, self.p, self.live = link, pose, live

    def _go(self, kind, label, fn):
        self.live.set(cmd=label, phase="moving")
        tag = getattr(self.p, "tag", None)
        if tag is not None and hasattr(tag, "set_moving"):
            tag.set_moving(True)
        try:
            r = fn()
        finally:
            if tag is not None and hasattr(tag, "set_moving"):
                tag.set_moving(False)
        self.live.set(cmd=None, phase="pose / plan")
        self.p.update(kind, r)
        return r

    def turn_left(self, deg):
        return self._go("turn", f"TURN_LEFT {deg:.1f} deg", lambda: self.l.turn_left(deg))

    def turn_right(self, deg):
        return self._go("turn", f"TURN_RIGHT {deg:.1f} deg", lambda: self.l.turn_right(deg))

    def move_forward(self, step, ms):
        return self._go("forward", f"FORWARD step {step} / {ms} ms", lambda: self.l.move_forward(step, ms))

    def stop(self):
        return self.l.stop()


def _tel_loop(link, live: Live, stop: threading.Event):
    last = None
    while not stop.is_set():
        t = link.tel
        if t is not None and t is not last:
            last = t
            with live.lock:
                live.s["tel"] = {k: t.get(k) for k in ("sonar_cm", "state", "gait_state", "estop", "yaw_deg", "fw",
                                                      "boot_id", "t_ms", "action")}
                live.s["sonar"].append([time.time() - live.t0, t.get("sonar_cm"),
                                        1 if t.get("state") not in ("idle", None) else 0, t.get("t_ms"), t.get("state")])
                live.s["sonar"] = live.s["sonar"][-2000:]
        with live.lock:
            live.s["tel_age"] = (time.monotonic() - link.tel_rx) if link.tel is not None else None
        time.sleep(0.05)


def _xy_list(text: str) -> list[tuple[float, float]]:
    return [tuple(float(v) / 100 for v in g.split(",")) for g in text.split(";") if g.strip()]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m localization.nav.open_loop")
    ap.add_argument("blueprint")
    ap.add_argument("--start", required=True, help="x_cm,y_cm,yaw_deg (map frame) or 'none' (watch only)")
    ap.add_argument("--goal", default=None, help="x_cm,y_cm[;x_cm,y_cm...] followed in order")
    ap.add_argument("--confirm-motion", action="store_true")
    ap.add_argument("--sonar-fix", action="store_true", help="correct the estimate from the front sonar (real walls)")
    ap.add_argument("--pre-forward-ms", type=int, default=0, help="one straight FORWARD (step 50) before following")
    ap.add_argument("--turn-overlap-m", type=float, default=0.0, help="operator approved: allow turn sweeps "
                    "overlapping a wall by less than this (unknown start x)")
    ap.add_argument("--v", type=float, default=V_MPS)
    ap.add_argument("--targets", default="", help="labelled markers NAME:x_cm,y_cm;...")
    ap.add_argument("--measured", default="", help="operator-measured points x_cm,y_cm;... (drawn purple)")
    ap.add_argument("--host", default=None)
    ap.add_argument("--port", type=int, default=8097)
    ap.add_argument("--hold", type=float, default=900.0, help="keep the view up this long at the end (no command)")
    ap.add_argument("--slam-map", default=None, help="prior map in data/slam_maps: use the SLAM pose when localized")
    ap.add_argument("--slam-align", default=None, help="alignment JSON from `nav.slam_pose align`")
    ap.add_argument("--slam-wait", type=float, default=2.0, help="seconds to wait for a SLAM pose after a motion")
    ap.add_argument("--cam-x-m", type=float, default=0.0, help="camera ahead of the body centre [m] (as in align)")
    ap.add_argument("--camera-url", default=None)
    ap.add_argument("--slam-fps", type=float, default=5.0, help="frames/s to SLAM when --no-sonar-sync")
    ap.add_argument("--no-sonar-sync", action="store_true", help="do not send a camera frame per sonar telemetry")
    a = ap.parse_args(argv)
    if (a.slam_map is None) != (a.slam_align is None):
        print("--slam-map and --slam-align go together")
        return 2
    if a.start == "slam" and not a.slam_map:
        print("--start slam needs --slam-map/--slam-align")
        return 2
    if a.goal and not a.confirm_motion:
        print("refused: real motion needs --confirm-motion (user approval)")
        return 2

    from localization.nav.executor import FollowerConfig, PathFollower
    from localization.nav.service import NavigationFoundation
    from localization.robot.mqtt_link import MechDogMqttLink

    raw = json.loads(Path(a.blueprint).read_text(encoding="utf-8"))
    nav = NavigationFoundation()
    grid = nav.build_occupancy_map(nav.load_blueprint(a.blueprint))
    live = Live()
    live.set(map={"name": raw.get("map_id"), "w": raw["width_m"], "h": raw["height_m"],
                  "obstacles": [shape_points(o["shape"]) for o in raw.get("obstacles", [])]},
             targets=[[t.split(":")[0], *[float(v) / 100 for v in t.split(":")[1].split(",")]]
                      for t in a.targets.split(";") if t.strip()],
             measured=[list(p) for p in _xy_list(a.measured)])
    srv = serve(live, a.port)
    live.log(f"live view http://127.0.0.1:{a.port}")
    link = MechDogMqttLink(host=a.host)
    stop = threading.Event()
    feed = None
    if a.slam_map:
        from localization.nav.slam_pose import SlamFeed

        feed = SlamFeed(nav, link.robot_id, a.slam_map, a.camera_url, cam_x_m=a.cam_x_m, max_fps=a.slam_fps,
                        link=None if a.no_sonar_sync else link)
        nav.loc.import_alignment(link.robot_id, json.loads(Path(a.slam_align).read_text(encoding="utf-8")))
        feed.start()
        live.log(f"slam: localisation only on {feed.map_id}")
    try:
        try:
            link.wait_telemetry(5.0)
        except Exception as e:
            if a.goal:
                raise
            live.log(f"no telemetry yet ({e}); the view keeps waiting")
        threading.Thread(target=_tel_loop, args=(link, live, stop), daemon=True).start()
        if a.start == "none":
            live.set(status="watch", phase="watch only (no command)")
            live.log(f"view stays up for {a.hold:.0f} s (no commands)")
            time.sleep(a.hold)
            return 0
        if a.start == "slam":
            live.set(status="waiting for slam", phase="start pose from SLAM (relocalisation)")
            probe = DeadReckoningPose(link.robot_id, (0.0, 0.0, 0.0), live, a.v, nav=nav)
            sp, why = probe.slam_pose(0.0, 60.0)
            if sp is None:
                live.log(f"no SLAM start pose in 60 s ({why}); nothing moved")
                print(json.dumps({"status": "no_slam_start_pose", "reason": why}), flush=True)
                return 3
            sx, sy, syaw = sp[0] * 100, sp[1] * 100, math.degrees(sp[2])
            live.log(f"slam start pose ({sx:.1f}, {sy:.1f}) {syaw:.1f} deg")
        else:
            sx, sy, syaw = (float(v) for v in a.start.split(","))
        pose = DeadReckoningPose(link.robot_id, (sx / 100, sy / 100, math.radians(syaw)), live, a.v, nav=nav if feed else None,
                                 slam_wait_s=a.slam_wait)
        live.pose(pose.est)
        if a.sonar_fix:
            pose.link, pose.box = link, (raw["width_m"], raw["height_m"])
        if not a.goal:
            live.set(status="watch", phase="watch only (no command)")
            t_hold = time.time() + a.hold
            while time.time() < t_hold:  # with SLAM: the view follows the SLAM pose (robot carried / standing)
                if feed is not None:
                    sp, why = pose.slam_pose(time.time() - 1.0, 0.0)
                    live.set(pose_src="slam" if sp else f"no slam ({why})")
                    if sp is not None:
                        pose.est = sp
                        live.pose(sp)
                time.sleep(0.5)
            return 0
        cfg = FollowerConfig(max_steps=20, turn_overlap_ok_m=a.turn_overlap_m)
        if a.turn_overlap_m > 0:
            live.log(f"turn sweep overlap up to {a.turn_overlap_m * 100:.0f} cm allowed (operator approved)")

        def on_event(e):
            if e["status"] == "planned" and isinstance(e.get("plan"), dict):
                live.set(plan=e["plan"].get("waypoints") or [])
            live.set(status=e["status"])
            c = e.get("command")
            live.log(f"[{e['status']}] {e.get('reason') or ''} {json.dumps(c) if c else ''}")

        robot = EstimatingRobot(link, pose, live)
        goals = _xy_list(a.goal)
        t0 = time.strftime("%Y%m%dT%H%M%S")
        time.sleep(2.0)  # the view shows the start
        results = []
        if a.pre_forward_ms:
            live.log(f"pre-forward {a.pre_forward_ms} ms (straight ahead)")
            r0 = robot.move_forward(50, a.pre_forward_ms)
            link.stop()
            if r0.status not in ("completed", "stopped"):
                live.log(f"pre-forward {r0.status}/{r0.reason}: abort")
                goals = []
        for gi, (gx, gy) in enumerate(goals):
            live.set(goal=[gx, gy], plan=[])
            live.log(f"=== goal {gi + 1}/{len(goals)}: ({gx * 100:.0f}, {gy * 100:.0f})")
            f = PathFollower(grid, robot, pose, robot_id=link.robot_id, cfg=cfg, on_event=on_event, clock=time.time)
            try:
                res = f.follow((gx, gy))
            except KeyboardInterrupt:
                link.stop()
                raise
            link.stop()
            results.append({"goal_m": [gx, gy], "result": res.to_dict(), "estimated_final": pose.trace[-1]})
            if res.status != "arrived":
                break
            time.sleep(1.5)
        last = results[-1]["result"]["status"] if results else "aborted"
        live.set(status=f"{last} (estimate)", phase="finished - measure the final pose")
        out = {"created": t0, "mode": "robot_open_loop",
               "pose_source": f"slam:{feed.map_id}+{SRC}" if feed else SRC, "slam_align": a.slam_align, "blueprint": a.blueprint,
               "goals_m": goals, "start_cm_deg": [sx, sy, syaw], "v_mps": a.v, "sonar_fix": a.sonar_fix,
               "turn_overlap_m": a.turn_overlap_m, "results": results, "dr_trace": pose.trace,
               "sonar_fixes": pose.fixes, "sonar_tel": live.s["sonar"],
               "note": "arrival is an ESTIMATE; the operator measures the final pose"}
        OUT.mkdir(parents=True, exist_ok=True)
        path = OUT / f"{t0}_robot_open_loop.json"
        path.write_text(json.dumps(out, indent=2, ensure_ascii=False, default=str), encoding="utf-8")
        print(json.dumps({"done": len(results), "of": len(goals), "status": last,
                          "estimated_final": pose.trace[-1], "log": str(path)}, ensure_ascii=False), flush=True)
        live.log(f"view stays up for {a.hold:.0f} s (no commands)")
        time.sleep(a.hold)
        return 0 if last == "arrived" else 1
    finally:
        stop.set()
        if feed is not None:
            feed.stop()
        try:
            if a.goal:
                link.stop()
        finally:
            link.close()
            srv.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())

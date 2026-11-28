"""Dashboard map -> real robot ("digital twin" demo, 2026-11-25). Monocular camera + front sonar, no USB.

The robot explores by itself, the PC builds a map from what it saw, and a click on that map sends the robot there.
Goals are positions on THIS map (the twin), not tape-measured room coordinates.

    python -m localization.nav.twin --confirm-motion [--cam-x-m 0.12] [--host 172.30.1.89] [--port 8097]
            [--init-forward-ms 2200] [--pulses 4] [--pulse-pause 1] [--step-deg 8] [--pause 3] [--total-deg 360] [--map-out twin.msg]

1. stand up over MQTT (GAIT_ON, Arduino 0.4.3-a4) when the gait is off, gyro calibration (robot still)
2. live stella_vslam, mapping (a new map; --map-out also saves it)
3. explore: turn in steps until SLAM tracks (the camera sits 12 cm ahead of the turn axis: some parallax), then
   straight steps while the sonar shows free space (metric scale: the sonar distance change over a straight step /
   the SLAM displacement), then a full turn MIXED WITH STRAIGHT STEPS (11-26): at a heading where the sonar sees
   farther than the reliable range (--reach-cm 80) or SLAM tracks nothing (weak features), and there is room, the
   robot steps forward before turning on (budget --max-forwards, within --max-radius-m of the start).
   Every still pose + sonar reading <= --wall-max-cm becomes a "wall point": at the SLAM pose when tracked in the
   final map, else at the gyro/time dead-reckoned pose (labelled "dr")
4. twin map: SLAM frame -> metres (that scale), start heading = up, box = the wall points + every robot pose with
   room for an in-place turn
5. view http://127.0.0.1:8097: walls, SLAM keyframes, robot; click = goal -> A* + PathFollower; the pose after
   every motion is the SLAM pose when LOCALIZED, else gyro/time dead reckoning (logged per step)

Real motion needs --confirm-motion. The camera serves one client: no `localization preview` at the same time.
"""
from __future__ import annotations

import argparse
import json
import math
import queue
import threading
import time

from localization.nav.open_loop import (OUT, SONAR_OFF_M, V_MPS, DeadReckoningPose, EstimatingRobot, Live, _tel_loop,
                                        dead_reckon, serve)

def scale_from_step(a: tuple[float, float], b: tuple[float, float], sonar_before_cm: float | None,
                    sonar_after_cm: float | None, nominal_m: float) -> tuple[float | None, str]:
    """[m per SLAM unit] from one straight step: the sonar distance change when it is consistent with the nominal
    step (within 50 %), else the nominal step length (time x speed)."""
    du = math.hypot(b[0] - a[0], b[1] - a[1])
    if du < 1e-6:
        return None, "no slam displacement"
    if sonar_before_cm is not None and sonar_after_cm is not None:
        dm = (sonar_before_cm - sonar_after_cm) / 100
        if 0.5 * nominal_m <= dm <= 1.5 * nominal_m:
            return dm / du, "sonar"
    return nominal_m / du, "time_x_speed"


def sonar_check(sonar_cm: float | None, confirm_cm: float | None, *, max_valid_cm: float | None,
                agree_cm: float | None) -> tuple[bool, str]:
    """Is a still sonar reading trustworthy for a forward decision? (11-27 run 2: right in front of a wall the
    sonar read 299 cm, beyond the 216 cm site diagonal, the robot stepped and the next reading was 5 cm.)
    Rejects a reading beyond the site diagonal, and needs a second reading at the same heading within agree_cm."""
    if sonar_cm is None:
        return False, "no sonar"
    if max_valid_cm is not None and sonar_cm > max_valid_cm:
        return False, f"sonar {sonar_cm:.0f} cm > site diagonal {max_valid_cm:.0f} cm"
    if agree_cm is not None:
        if confirm_cm is None:
            return False, "no second sonar reading"
        if max_valid_cm is not None and confirm_cm > max_valid_cm:
            return False, f"second sonar {confirm_cm:.0f} cm > site diagonal {max_valid_cm:.0f} cm"
        if abs(sonar_cm - confirm_cm) > agree_cm:
            return False, f"sonar not repeatable ({sonar_cm:.0f} vs {confirm_cm:.0f} cm)"
    return True, "ok"


def want_forward(sonar_cm: float | None, tracked: bool, *, reach_cm: float, clear_cm: float, step_m: float,
                 used: int, budget: int, dist_m: float, max_radius_m: float, confirm_cm: float | None = None,
                 max_valid_cm: float | None = None, agree_cm: float | None = None) -> tuple[bool, str]:
    """Exploration rule (11-26): step forward when the view is farther than the reliable range or SLAM sees too
    little there, and the sonar leaves room for one step (clear_cm still free after it). 11-27: the sonar must pass
    sonar_check (within the site diagonal, repeatable) first."""
    if used >= budget:
        return False, "forward budget used"
    ok, why = sonar_check(sonar_cm, confirm_cm, max_valid_cm=max_valid_cm, agree_cm=agree_cm)
    if not ok:
        return False, why
    if sonar_cm < clear_cm + step_m * 100:
        return False, "no room"
    if dist_m + step_m > max_radius_m:
        return False, "far from start"
    if sonar_cm > reach_cm:
        return True, "far view"
    if not tracked:
        return True, "weak features"
    return False, "seen"


def to_twin0(theta: float, scale: float, p) -> tuple[float, float]:
    """SLAM xy -> metres, rotated so the start heading is +y (before the box shift)."""
    c, s = math.cos(theta), math.sin(theta)
    return scale * (c * p[0] - s * p[1]), scale * (s * p[0] + c * p[1])


def dr_in_twin(dr, dr0, start0) -> tuple[float, float, float]:
    """Dead-reckoned pose (m, gyro frame) -> twin frame before the shift, anchored at the start row (dr0 / start0;
    start heading = +y)."""
    th = math.pi / 2 - dr0[2]
    c, s = math.cos(th), math.sin(th)
    dx, dy = dr[0] - dr0[0], dr[1] - dr0[1]
    return start0[0] + c * dx - s * dy, start0[1] + s * dx + c * dy, dr[2] + th


def wall_from(pose, sonar_m: float, off_m: float = SONAR_OFF_M) -> tuple[float, float]:
    d = sonar_m + off_m
    return pose[0] + d * math.cos(pose[2]), pose[1] + d * math.sin(pose[2])


def twin_box(walls0: list, robots0: list, clear_m: float, min_size: float = 0.6):
    """Box (tx, ty, w, h): the wall points + every robot pose with clear_m around it, so the robot's own cells are
    not on the inflated border (11-26 run 3: START_BLOCKED)."""
    xs = [p[0] for p in walls0] + [p[0] + d for p in robots0 for d in (-clear_m, clear_m)]
    ys = [p[1] for p in walls0] + [p[1] + d for p in robots0 for d in (-clear_m, clear_m)]
    lo_x, hi_x, lo_y, hi_y = min(xs), max(xs), min(ys), max(ys)
    w, h = max(hi_x - lo_x, min_size), max(hi_y - lo_y, min_size)
    return -lo_x + (w - (hi_x - lo_x)) / 2, -lo_y + (h - (hi_y - lo_y)) / 2, w, h


def blueprint(w: float, h: float, start_xy: tuple[float, float]) -> dict:
    return {"schema_version": "site-blueprint.v1", "blueprint_id": f"twin-{int(time.time())}@v1",
            "map_id": f"twin-{int(time.time())}", "map_version": 1, "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ"),
            "coordinate_frame": {"frame_id": "map", "origin": "bottom_left", "x_axis": "right", "y_axis": "up",
                                 "units": "m"},
            "width_m": round(w, 3), "height_m": round(h, 3), "zones": [], "materials": [], "obstacles": [],
            "robot_starts": [{"robot_id": "mechdog-01", "x_m": start_xy[0], "y_m": start_xy[1],
                              "heading_rad": math.pi / 2}]}


# ---------------------------------------------------------------- run
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m localization.nav.twin")
    ap.add_argument("--confirm-motion", action="store_true")
    ap.add_argument("--host", default=None)
    ap.add_argument("--port", type=int, default=8097)
    ap.add_argument("--camera-url", default=None)
    ap.add_argument("--slam-fps", type=float, default=5.0, help="frames/s to SLAM when --no-sonar-sync")
    ap.add_argument("--no-sonar-sync", action="store_true",
                    help="do not send a camera frame per sonar telemetry (default: paired, 5 Hz)")
    ap.add_argument("--cam-x-m", type=float, default=0.12, help="camera ahead of the body centre [m] (11-25: ~12 cm)")
    ap.add_argument("--init-forward-ms", type=int, default=2200, help="straight steps at the start (0 = none)")
    ap.add_argument("--forward-steps", type=int, default=2, help="straight steps while the sonar shows free space")
    ap.add_argument("--clear-cm", type=float, default=40.0, help="straight step only when the sonar shows more")
    ap.add_argument("--step-deg", type=float, default=8.0, help="turn step (11-26: 15 lost tracking right after init)")
    ap.add_argument("--total-deg", type=float, default=360.0)
    ap.add_argument("--init-max-deg", type=float, default=450.0, help="turn at most this much waiting for SLAM")
    ap.add_argument("--pause", type=float, default=3.0, help="still time after each move [s]")
    ap.add_argument("--pulses", type=int, default=4,
                    help="a straight step = this many short pulses (11-26 run 4: one 2.2 s walk lost SLAM at once)")
    ap.add_argument("--pulse-pause", type=float, default=1.0, help="still time between pulses [s]")
    ap.add_argument("--reach-cm", type=float, default=80.0, help="farther sonar view = step closer (11-26: 70-80 cm)")
    ap.add_argument("--wall-max-cm", type=float, default=80.0, help="sonar readings used as wall points")
    ap.add_argument("--sonar-max-cm", type=float, default=None,
                    help="sonar beyond this is invalid (default: site diagonal from the AprilTag layout, else 216 cm)")
    ap.add_argument("--sonar-agree-cm", type=float, default=10.0,
                    help="two still sonar readings must agree within this before a straight step")
    ap.add_argument("--max-forwards", type=int, default=6, help="straight steps during the full turn")
    ap.add_argument("--max-radius-m", type=float, default=1.0, help="no exploring step beyond this (dead reckoning)")
    ap.add_argument("--map-out", default=None)
    ap.add_argument("--v", type=float, default=V_MPS)
    ap.add_argument("--hold", type=float, default=3600.0)
    ap.add_argument("--apriltag", action="store_true",
                    help="wall AprilTags (markers/marker_layout.yaml): corrected pose + absolute mission map")
    ap.add_argument("--marker-only", action="store_true",
                    help="with --apriltag: no exploration, field map + marker fixes / dead reckoning (11-27)")
    ap.add_argument("--allow-wall-contact", action="store_true",
                    help="marker-only: the body may touch the walls (no edge clearance, turns next to a wall, straight "
                         "plan in the empty field). Goals outside the field are still refused (11-27 H-5)")
    ap.add_argument("--gate-yaw-deg", type=float, default=15.0,
                    help="marker-only: reject a marker fix this far from the gyro heading (11-27 H-2)")
    ap.add_argument("--gate-jump-cm", type=float, default=30.0,
                    help="marker-only: a fix this far from dead reckoning needs 2 markers or 2 agreeing still fixes "
                         "(11-27 H-3)")
    ap.add_argument("--heading-only", action="store_true",
                    help="marker-only, 11-28 operator: marker heights differ, so a recognised marker is used when its "
                         "heading agrees with the gyro (no reprojection / geometry / jump limits), and the follower "
                         "has no stop rules (no motion-mismatch / no-progress / overlap abort)")
    ap.add_argument("--apriltag-layout", default=None)
    ap.add_argument("--apriltag-robots", default=None)
    a = ap.parse_args(argv)
    if a.heading_only and not a.marker_only:
        print("refused: --heading-only needs --marker-only")
        return 2
    if a.marker_only and not a.apriltag:
        print("refused: --marker-only needs --apriltag")
        return 2
    if not a.confirm_motion:
        print("refused: real motion needs --confirm-motion (user approval)")
        return 2

    from localization.nav.executor import FollowerConfig, PathFollower
    from localization.nav.follow import preflight
    from localization.nav.service import NavigationFoundation
    from localization.nav.slam_pose import SlamFeed
    from localization.robot.mqtt_link import MechDogMqttLink

    nav = NavigationFoundation()
    live = Live()
    live.set(map={"name": "twin (exploring)", "w": 1.0, "h": 1.0, "obstacles": []})
    goals: queue.Queue = queue.Queue()
    busy = threading.Event()
    state = {"ready": False, "field": None}

    def on_goal(x, y):
        if not state["ready"]:
            return "탐색 중: 지도가 아직 없습니다"
        fw = state["field"]
        if fw is not None and not (0.0 <= x <= fw[0] and 0.0 <= y <= fw[1]):
            return "실험장 밖 목표는 받지 않습니다"
        if busy.is_set():
            return "이동 중: 끝난 뒤 다시 클릭하세요"
        goals.put((x, y))
        return f"목표 ({x * 100:.0f}, {y * 100:.0f}) cm 접수"

    srv = serve(live, a.port, on_goal)
    live.log(f"live view http://127.0.0.1:{a.port}")
    link = MechDogMqttLink(host=a.host)
    stop = threading.Event()
    feed = None
    tagpipe = None
    t0 = time.strftime("%Y%m%dT%H%M%S")
    record = {"created": t0, "mode": "twin", "args": vars(a), "explore": [], "goals": []}
    try:
        link.wait_telemetry(5.0)
        threading.Thread(target=_tel_loop, args=(link, live, stop), daemon=True).start()
        if (link.tel or {}).get("gait_state") == "off":
            live.log("gait off: GAIT_ON over MQTT (legs move to the standing pose)")
            live.log(f"  gait_state -> {link.gait_on()}")
            time.sleep(1.5)
        bad = preflight(link)
        if bad:
            live.log(f"refused: {bad}")
            return 2
        live.set(status="exploring", phase="gyro calibration (keep still)")
        link.calibrate_gyro()
        feed = SlamFeed(nav, link.robot_id, None, a.camera_url, cam_x_m=a.cam_x_m, map_out=a.map_out,
                        max_fps=a.slam_fps, link=None if a.no_sonar_sync else link)
        tagpipe = None
        if a.apriltag:
            from localization.apriltag.live import LivePipeline
            from localization.apriltag.layout import MarkerLayout
            from localization.apriltag.rig import DEFAULT_LAYOUT_FILE, load_rig

            lay = MarkerLayout.load(a.apriltag_layout or DEFAULT_LAYOUT_FILE)
            if not lay.usable_markers():
                live.log("refused: --apriltag but no measured marker in the layout (markers/README.md)")
                return 2
            pose_cfg = None
            if a.heading_only:
                from localization.apriltag.pose import PoseConfig
                pose_cfg = PoseConfig(max_reproj_px=40.0, planar_vs_free_px=40.0, max_pos_std_m=2.0)
                record["pose_cfg"] = vars(pose_cfg)
            tagpipe = LivePipeline(link.robot_id, lay, load_rig(link.robot_id, a.apriltag_robots), pose_cfg=pose_cfg,
                                   log_path=OUT / f"{t0}_apriltag_session.jsonl")
            tagpipe.attach(feed.run)
            tagpipe.attach_link(link)
            if a.marker_only:
                tagpipe.still_only = True  # 11-27 H-4: no marker fix from frames taken while walking / turning
            live.log(f"apriltag: markers {sorted(lay.usable_markers())}, log {tagpipe.log.path}")
        sonar_max_cm = a.sonar_max_cm
        if sonar_max_cm is None:
            sonar_max_cm = (100 * math.hypot(lay.site.width_m, lay.site.height_m) if a.apriltag
                            else 100 * math.hypot(1.2, 1.8))
        live.log(f"sonar gate: valid <= {sonar_max_cm:.0f} cm (site diagonal), two still readings within "
                 f"{a.sonar_agree_cm:.0f} cm before a straight step")
        record["sonar_gate"] = {"max_valid_cm": round(sonar_max_cm, 1), "agree_cm": a.sonar_agree_cm}

        def sonar_now():
            t = link.tel or {}
            return t.get("sonar_cm") if t.get("sonar_valid", 1) else None

        def sonar_free(row) -> tuple[bool, str]:
            """Room for a straight step: a trusted sonar (sonar_check) showing more than --clear-cm."""
            ok, why = sonar_check(row["sonar_cm"], row.get("sonar_cm2"), max_valid_cm=sonar_max_cm,
                                  agree_cm=a.sonar_agree_cm)
            if not ok:
                return False, why
            return row["sonar_cm"] >= a.clear_cm, "ok" if row["sonar_cm"] >= a.clear_cm else "too close"
        feed.start()
        time.sleep(3.0)

        def still(label, extra=None):
            m = feed.mean_slam_xy(1.0, min_frames=3)
            s1 = sonar_now()
            time.sleep(0.5)  # telemetry 5 Hz: a fresh second reading at the same heading (sonar_check)
            s2 = sonar_now()
            row = {"step": label, "slam": None if m is None else [m[0], m[1], m[2]], "epoch": None if m is None else m[4],
                   "sonar_cm": s1, "sonar_cm2": s2, "slam_state": feed.last_state,
                   "dr": [round(v, 4) for v in dr["est"]],
                   **(extra or {})}
            record["explore"].append(row)
            live.log(f"  {label}: slam {'-' if m is None else f'({m[0]:.3f}, {m[1]:.3f})'} state {feed.last_state} "
                     f"sonar {row['sonar_cm']} / {row['sonar_cm2']}")
            st = feed.run.status_dict()
            row.update(camera_fps=st.get("camera_receive_fps"), slam_input_fps=st.get("input_fps"),
                       pairing=feed.pair_stats())
            live.set(kf_n=feed.frames)
            return row

        # --- explore (11-26 order): 1) turn until SLAM tracks (monocular start), 2) straight steps while SLAM tracks
        #     (metric scale), 3) a full turn mixed with straight steps toward far / weak views (wall points). 11-25 run:
        #     straight steps first never initialised.
        dr = {"est": (0.0, 0.0, 0.0)}  # gyro/time dead reckoning over the whole run (m, rad; start = origin)
        rows = [still("start")]
        scales = []

        def moving(flag):
            if tagpipe is not None:
                tagpipe.set_moving(flag)

        def turn(deg, label):
            moving(True)
            try:
                r = link.turn_left(deg)
            finally:
                moving(False)
            time.sleep(a.pause)
            dr["est"] = dead_reckon(dr["est"], "turn", r.status, r.run_ms, r.yaw_deg, a.v)
            rows.append(still(label, {"status": r.status, "reason": r.reason, "gyro_deg": r.yaw_deg}))
            return r

        def forward(label):
            """One straight step of --init-forward-ms, walked as --pulses short pulses with still time between
            (11-26 option B): smaller view change per camera frame while walking."""
            n = max(1, a.pulses)
            pulse_ms = max(100, round(a.init_forward_ms / n))  # firmware accepts >= 100 ms
            pulses, run_ms, r = [], 0, None
            for k in range(n):
                moving(True)
                try:
                    r = link.move_forward(50, pulse_ms)
                    link.stop()
                finally:
                    moving(False)
                dr["est"] = dead_reckon(dr["est"], "forward", r.status, r.run_ms, r.yaw_deg, a.v)
                run_ms += r.run_ms or 0
                pulses.append({"status": r.status, "reason": r.reason, "run_ms": r.run_ms,
                               "sonar_before": r.sonar_cm_before, "sonar_after": r.sonar_cm_after,
                               "slam_state": feed.last_state})
                if r.status != "completed":
                    break
                if k < n - 1:
                    time.sleep(a.pulse_pause)
            time.sleep(a.pause)
            rows.append(still(label, {"status": r.status, "run_ms": run_ms, "pulse_ms": pulse_ms, "pulses": pulses,
                                      "sonar_before": pulses[0]["sonar_before"],
                                      "sonar_after": pulses[-1]["sonar_after"]}))
            live.log(f"  {label}: {len(pulses)} x {pulse_ms} ms, SLAM after each pulse "
                     f"{[q['slam_state'] for q in pulses]}")
            p, q = rows[-2], rows[-1]
            if p["slam"] and q["slam"] and p["epoch"] == q["epoch"]:
                sc, how = scale_from_step(p["slam"][:2], q["slam"][:2], p["sonar_cm"], q["sonar_cm"],
                                          a.v * run_ms / 1000)
                if sc:
                    scales.append(sc)
                    live.log(f"  scale {sc:.4f} m/unit ({how})")
            else:
                live.log("  SLAM not tracking on both sides of the step: no scale from it")
            return r

        used = 0
        gate_cfg = None
        if a.marker_only:
            from localization.apriltag.gate import GateConfig
            gate_cfg = GateConfig(yaw_gate_deg=a.gate_yaw_deg, jump_m=a.gate_jump_cm / 100,
                                  heading_only=a.heading_only)
            record["gate"] = vars(gate_cfg)
            # 11-27: skip exploration; wait for a marker fix and go straight to the marker-only map
            live.set(phase="marker-only: looking for a marker (turning in place, no exploration)")
            # 11-28: the start pose needs >= 2 markers in one frame or 2 agreeing still fixes (no prior yet, H-3)
            searched = 0.0
            g0 = tagpipe.gated_pose(None, 0.0, 5.0, gate_cfg)
            while g0.pose is None and searched < 360.0:
                live.log(f"  no start fix ({g0.reason})")
                r = turn(a.step_deg, f"marker search {searched + a.step_deg:.0f}")
                t_still = time.time() - a.pause  # turn() waited a.pause after the motion
                searched += abs(r.yaw_deg or 0.0)
                if r.status != "completed" or not r.yaw_deg:
                    live.log(f"  marker search turn {r.status}/{r.reason}: stop")
                    break
                g0 = tagpipe.gated_pose(None, t_still, 4.0, gate_cfg)
            record["start_gate"] = g0.to_dict()
            live.log(f"  marker search: {'fix ' + g0.verdict if g0.pose else 'no fix'} after {searched:.0f} deg")
        else:
            live.set(phase="explore: turning until SLAM starts tracking")
            turned = 0.0
            while not rows[-1]["slam"] and turned < a.init_max_deg:
                r = turn(a.step_deg, f"init turn {turned + a.step_deg:.0f}")
                turned += abs(r.yaw_deg or 0.0)
                if r.status != "completed" or not r.yaw_deg:
                    break
            if not rows[-1]["slam"]:
                live.set(status="failed", phase="SLAM did not start (too little texture?)")
                live.log(f"SLAM never tracked after {turned:.0f} deg: {feed.run.status_dict().get('state_counts')}")
                return 3
            live.set(phase="explore: straight steps (scale)")
            for i in range(a.forward_steps if a.init_forward_ms else 0):
                k = 0
                free, why = sonar_free(rows[-1])
                while not free and k * a.step_deg < 360:
                    k += 1
                    turn(a.step_deg, f"clear turn {k} (before: {why})")
                    free, why = sonar_free(rows[-1])
                if not free:
                    live.log(f"  no free direction for a straight step ({why})")
                    break
                forward(f"forward_{i}")
            live.set(phase="explore: full turn + straight steps toward far / weak views")
            turned = 0.0
            used = 0
            step_m = a.v * a.init_forward_ms / 1000
            while a.total_deg - turned >= 5.0:  # a smaller remainder is refused by the firmware (angle_out_of_range)
                last = rows[-1]
                go, why = want_forward(last["sonar_cm"], bool(last["slam"]), reach_cm=a.reach_cm, clear_cm=a.clear_cm,
                                       step_m=step_m, used=used, budget=a.max_forwards,
                                       dist_m=math.hypot(dr["est"][0], dr["est"][1]), max_radius_m=a.max_radius_m,
                                       confirm_cm=last.get("sonar_cm2"), max_valid_cm=sonar_max_cm,
                                       agree_cm=a.sonar_agree_cm)
                if go:
                    used += 1
                    live.log(f"  explore forward {used}/{a.max_forwards} ({why}, sonar {last['sonar_cm']})")
                    r = forward(f"explore forward {used} ({why})")
                    if r.status not in ("completed", "stopped"):
                        used = a.max_forwards  # do not try again
                    continue
                r = turn(min(a.step_deg, a.total_deg - turned), f"turn {turned:.0f}+")
                turned += abs(r.yaw_deg or 0.0)
                if r.status != "completed" or not r.yaw_deg:
                    live.log(f"  turn {r.status}/{r.reason}: stop turning")
                    break
        link.stop()
        fp0 = tagpipe.loc.pose() if tagpipe is not None else None
        start_base = None
        if a.marker_only:
            start_base = g0.pose
        elif fp0 is not None and fp0.base is not None and fp0.motion_allowed:
            start_base = fp0.base
        marker_only = (a.marker_only or not scales) and start_base is not None
        if a.marker_only and not marker_only:
            live.set(status="failed", phase="marker-only: no trusted start fix")
            live.log(f"marker-only: no trusted start fix ({g0.reason})")
            return 3
        if not scales and not marker_only:
            live.set(status="failed", phase="no metric scale (SLAM did not track over a straight step)")
            live.log(f"no scale: SLAM states {feed.run.status_dict().get('state_counts')}")
            return 3
        if marker_only:
            # 11-27 run 3: SLAM lost on every straight step, but the wall markers give the absolute pose. Use the
            # measured field as the map; the pose = marker fixes while a marker is seen, dead reckoning between them.
            W, H = tagpipe.layout.site.width_m, tagpipe.layout.site.height_m
            cx, cy, cyaw = start_base
            state["field"] = (W, H)
            bp = blueprint(W, H, (cx, cy))
            bp["map_id"] = f"apriltag-{tagpipe.layout.site.site_id}-marker-only"
            grid = nav.build_occupancy_map(nav.load_blueprint(bp))
            record.update(mode_after_explore="marker_only", scales=[], blueprint=bp, explore_forwards=used)
            live.set(map={"name": f"field {W * 100:.0f}x{H * 100:.0f} cm (markers only, no SLAM scale)", "w": W,
                          "h": H, "obstacles": []}, walls=[], kf=[], trail=[], clickable=True)
            state["ready"] = True
            live.log(f"apriltag: {'--marker-only' if a.marker_only else 'no SLAM scale'} -> marker-only map {W * 100:.0f} x {H * 100:.0f} cm, robot at "
                     f"({cx * 100:.0f}, {cy * 100:.0f}) cm {math.degrees(cyaw):.0f} deg from marker(s) "
                     f"{g0.markers if a.marker_only else fp0.last_marker_ids}: click a goal on the map")
        else:
            scale = sorted(scales)[len(scales) // 2]
            epoch = rows[-1]["epoch"] if rows[-1]["slam"] else next(r for r in reversed(rows) if r["slam"])["epoch"]
            start = next(r for r in rows if r["slam"] and r["epoch"] == epoch)  # the current SLAM frame only
            theta = math.pi / 2 - start["slam"][2]
            start0 = to_twin0(theta, scale, start["slam"][:2])

            def pose0(r):  # (x, y, yaw, src) before the box shift
                if r["slam"] and r["epoch"] == epoch:
                    return (*to_twin0(theta, scale, r["slam"][:2]), r["slam"][2] + theta, "slam")
                return (*dr_in_twin(r["dr"], start["dr"], start0), "dr")

            poses = [(r, pose0(r)) for r in rows]
            walls0 = [(*wall_from(p, r["sonar_cm"] / 100), p[3]) for r, p in poses
                      if r["sonar_cm"] is not None and r["sonar_cm"] <= a.wall_max_cm]
            from localization.nav.frames import Sim2
            from localization.nav.grid import GridConfig
            tx, ty, w, h = twin_box(walls0, [p for _, p in poses], GridConfig().turn_radius_m + 0.05)
            sim = Sim2(theta=theta, scale=scale, scale_status="estimated", scale_source="sonar/straight step",
                       method="fitted")
            sim.tx, sim.ty = tx, ty
            sx, sy = start0[0] + tx, start0[1] + ty
            cur = poses[-1][1]
            cx, cy, cyaw = cur[0] + tx, cur[1] + ty, cur[2]
            bp = blueprint(w, h, (sx, sy))
            walls = [[p[0] + tx, p[1] + ty] for p in walls0]
            kf = [[p[0] + tx, p[1] + ty] for _, p in poses]
            absm = tagpipe.absolute_map(rows, epoch, a.wall_max_cm) if tagpipe is not None else None
            if absm is not None:
                # markers registered the SLAM frame to the mission map: use the real field instead of the twin box
                sim, w, h, walls, kf = absm["sim"], absm["width_m"], absm["height_m"], absm["walls"], absm["kf"]
                fp = tagpipe.loc.pose()
                if fp.base is not None:
                    cx, cy, cyaw = fp.base
                bp = blueprint(w, h, (cx, cy))
                bp["map_id"] = f"apriltag-{tagpipe.layout.site.site_id}"
                record["apriltag_alignment"] = absm["alignment"]
                live.log(f"apriltag: absolute map {w * 100:.0f} x {h * 100:.0f} cm "
                         f"({absm['alignment'].get('mode')}, scale {sim.scale:.4f})")
            elif tagpipe is not None:
                live.log(f"apriltag: no metric marker registration yet ({tagpipe.loc.pose().reason}); twin box kept")
            grid = nav.build_occupancy_map(nav.load_blueprint(bp))
            nav.loc.set_alignment(link.robot_id, sim, epoch, None)
            n_dr = sum(1 for p in walls0 if p[2] == "dr")
            record.update(scale_m_per_unit=scale, scales=scales, sim2=sim.to_dict(), blueprint=bp,
                          walls=[[*xy, p[2]] for xy, p in zip(walls, walls0)], explore_forwards=used)
            live.set(map={"name": f"twin {w * 100:.0f}x{h * 100:.0f} cm (scale {scale:.4f} m/unit)", "w": w, "h": h,
                          "obstacles": []}, walls=walls, kf=kf, trail=[], clickable=True)
            state["ready"] = True
            live.log(f"twin map {w * 100:.0f} x {h * 100:.0f} cm, {len(walls)} wall points ({n_dr} dead-reckoned), "
                     f"{len(scales)} scale samples, {used} explore steps: click a goal on the map")

        # --- goals from the dashboard
        pose = DeadReckoningPose(link.robot_id, (cx, cy, cyaw), live, a.v, nav=None if marker_only else nav,
                                 tag=tagpipe, gate=gate_cfg if marker_only else None)  # robot now
        if marker_only and tagpipe is not None:
            tagpipe.prior = (cx, cy, cyaw)
        else:
            sp, _ = pose.slam_pose(0.0, 3.0)
            if sp:
                pose.est = sp
        live.pose(pose.est)
        robot = EstimatingRobot(link, pose, live)
        cfg = FollowerConfig(max_steps=25, wall_contact_ok=bool(a.allow_wall_contact and marker_only),
                             no_abort=bool(a.heading_only and marker_only))
        record["no_abort"] = cfg.no_abort
        record["wall_contact_ok"] = cfg.wall_contact_ok

        def on_event(e):
            if e["status"] == "planned" and isinstance(e.get("plan"), dict):
                live.set(plan=e["plan"].get("waypoints") or [])
            live.set(status=e["status"])
            c = e.get("command")
            live.log(f"[{e['status']}] {e.get('reason') or ''} {json.dumps(c) if c else ''}")

        live.set(status="ready", phase="click a goal on the map")
        t_end = time.time() + a.hold
        while time.time() < t_end:
            try:
                gx, gy = goals.get(timeout=0.5)
            except queue.Empty:
                if marker_only:
                    if tagpipe is not None:
                        live.set(apriltag=tagpipe.snapshot())
                    continue
                sp, why = pose.slam_pose(time.time() - 1.0, 0.0)
                if tagpipe is not None:
                    live.set(apriltag=tagpipe.snapshot())
                live.set(pose_src="slam" if sp else f"no slam ({why})")
                if sp:
                    pose.est = sp
                    live.pose(sp, trail=False)
                continue
            busy.set()
            live.set(goal=[gx, gy], plan=[], phase="moving to the clicked goal")
            live.log(f"=== goal ({gx * 100:.0f}, {gy * 100:.0f}) cm on the twin map")
            try:
                res = PathFollower(grid, robot, pose, robot_id=link.robot_id, cfg=cfg, on_event=on_event,
                                   clock=time.time).follow((gx, gy))
            finally:
                link.stop()
                busy.clear()
            record["goals"].append({"goal_m": [gx, gy], "result": res.to_dict(), "final": pose.trace[-1],
                                    "gate": list(pose.gate_log)})
            pose.gate_log.clear()
            live.set(status=f"{res.status} (twin map)", phase="click a goal on the map")
        return 0
    except KeyboardInterrupt:
        return 130
    finally:
        stop.set()
        try:
            link.stop()
        except Exception as e:  # noqa: BLE001
            print(f"STOP: {e}")
        if feed is not None:
            feed.stop()
            if tagpipe is not None:
                record["apriltag"] = tagpipe.snapshot()
                tagpipe.close()
            record["slam"] = {k: (feed.run.summary or {}).get(k) for k in ("run_id", "state_counts", "final_map",
                                                                           "map_resets", "out_dir")}
            record["camera_sonar_pairing"] = feed.pair_stats()
        OUT.mkdir(parents=True, exist_ok=True)
        path = OUT / f"{t0}_twin.json"
        path.write_text(json.dumps(record, indent=2, ensure_ascii=False, default=str), encoding="utf-8")
        print(f"log {path}", flush=True)
        link.close()
        srv.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())

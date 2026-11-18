"""Part B navigation foundation (2026-11-17): blueprint -> grid, frames, localization interface, MQTT, failures.

T1 blueprint parsing · T2 occupancy grid · T3 coordinate conversion · T4 localization interface · T5 MQTT (loopback
fake broker + fake Part D consumer) · T6 failure handling · fleet config · MAPF data structures.
All inputs are synthetic or saved files; no robot, camera or broker is used. Passing these tests says the INTERFACES
behave as specified, not that a real MechDog is localized.
"""

from __future__ import annotations

import copy
import json
import math
from pathlib import Path

import numpy as np
import pytest

from localization.common import repo_root
from localization.nav import messages as M
from localization.nav.blueprint import BlueprintError, parse_blueprint
from localization.nav.fleet import load_fleet, validate_fleet
from localization.nav.frames import (FRAME_MAP, FRAME_SLAM, DrawingFrame, Pose2D, Sim2, base_point_to_map,
                                     base_pose_in_slam, camera_point_to_base, wrap)
from localization.nav.grid import FREE, INFLATED, KEEP_OUT, OCCUPIED, TURN_RESTRICTED, GridConfig, NavGrid
from localization.nav.localization import LocConfig, LocStatus, MapPoseObservation, SlamObservation
from localization.nav.mapf import ReservationTable, TimedPath, find_conflicts
from localization.nav.mqtt_node import LoopbackBroker, NavMqttNode, topic_matches
from localization.nav.service import NavigationFoundation
from localization.spatial.frames import R_BC

SVC = Path(__file__).resolve().parents[1]
DEMO = SVC / "config" / "blueprints" / "site-demo.v1.json"
FLEET = SVC / "config" / "fleet"


class Clock:
    def __init__(self, t=1_800_000_000.0):
        self.t = t

    def __call__(self):
        return self.t


def demo() -> dict:
    return json.loads(DEMO.read_text(encoding="utf-8"))


def nav_with(clock=None, allow_op=True, **kw) -> NavigationFoundation:
    nav = NavigationFoundation(loc_cfg=LocConfig(allow_operator_initial_pose=allow_op, **kw), clock=clock or Clock())
    nav.build_occupancy_map(nav.load_blueprint(demo()))
    return nav


def T_wc(x_fwd: float, y_left: float, yaw: float) -> list[float]:
    """stella_vslam camera->world pose for a robot at (x_fwd, y_left, yaw) in the slam plane (camera = body)."""
    c, s = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    R_wc = R_BC.T @ Rz @ R_BC
    t_w = R_BC.T @ np.array([x_fwd, y_left, 0.0])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R_wc, t_w
    return T.ravel().tolist()


def frame(seq, x=0.0, y=0.0, yaw=0.0, state="Tracking", resets=0):
    return {"type": "frame", "seq": seq, "ts": seq * 0.12, "state": state,
            "pose_wc": T_wc(x, y, yaw) if state == "Tracking" else None, "counters": {"map_resets": resets}}


# ============================================================================================ T1 blueprint
def test_t1_demo_blueprint_parses():
    bp = parse_blueprint(demo())
    assert (bp.width_m, bp.height_m, bp.map_id, bp.map_version) == (3.0, 3.0, "site-demo", 1)
    assert {z.item_id for z in bp.zones} >= {"A", "B", "C", "earthwork", "plank-storage"}
    assert bp.zone("earthwork").shape.width == pytest.approx(1.2)
    assert [o.item_id for o in bp.objects] == ["plank-1", "mat-A", "mat-B", "mat-C"]
    assert bp.start_for("mechdog-03").x == pytest.approx(1.6)
    assert bp.to_dict()["coordinate_frame"]["origin"] == "bottom_left"


def test_t1_errors_are_collected_not_first_only():
    d = demo()
    d["map_version"] = 0
    with pytest.raises(BlueprintError) as e:
        parse_blueprint(d)
    assert any("map_version" in x for x in e.value.errors)
    d = demo()
    d["zones"].append({"zone_id": "A", "kind": "material_target",
                       "shape": {"type": "rect", "cx_m": 2.9, "cy_m": 2.9, "width_m": 0.5, "height_m": 0.5}})
    d["zones"].append({"zone_id": "D", "kind": "material_target",
                       "shape": {"type": "rect", "cx_m": 0.6, "cy_m": 2.6, "width_m": 0.5, "height_m": 0.5}})
    d["obstacles"].append({"obstacle_id": "x", "shape": {"type": "triangle"}})
    with pytest.raises(BlueprintError) as e:
        parse_blueprint(d)
    msg = " | ".join(e.value.errors)
    assert "duplicate id 'A'" in msg and "outside the field" in msg and "overlap" in msg and "shape.type" in msg


def test_t1_canvas_pixels_top_left_equal_metres():
    """Dashboard canvas (px, origin top-left, y down) must give the same map as the metre blueprint."""
    m = demo()
    px = copy.deepcopy(m)
    k = 200.0  # px per m
    px["coordinate_frame"] = {"frame_id": "map", "origin": "top_left", "y_axis": "down", "units": "px", "px_per_m": k}

    def conv(d):
        for key in ("cx_m", "x_m", "width_m", "height_m", "radius_m", "length_m"):
            if key in d:
                d[key] = d[key] * k
        for key in ("cy_m", "y_m"):
            if key in d:
                d[key] = (3.0 - d[key]) * k
        for key in ("heading_rad", "yaw_rad"):
            if key in d:
                d[key] = -d[key]
        if "footprint_m" in d:
            d["footprint_m"] = [v * k for v in d["footprint_m"]]

    for z in px["zones"] + px["obstacles"]:
        conv(z["shape"])
    conv(px["plank"])
    for o in px["materials"] + px["robot_starts"]:
        conv(o)
    a, b = parse_blueprint(m), parse_blueprint(px)
    ga, gb = NavGrid(a), NavGrid(b)
    assert np.array_equal(ga.classes, gb.classes)
    sa, sb = a.start_for("mechdog-01"), b.start_for("mechdog-01")
    assert (sb.x, sb.y, sb.yaw) == pytest.approx((sa.x, sa.y, sa.yaw), abs=1e-9)


# ============================================================================================ T2 grid
def test_t2_grid_classes_and_inflation():
    g = NavGrid(parse_blueprint(demo()), GridConfig(resolution_m=0.05))
    assert (g.ny, g.nx) == (60, 60)
    assert g.class_at(2.6, 1.3) == OCCUPIED  # pillar
    assert g.class_at(1.5, 0.45) == OCCUPIED  # plank
    assert g.class_at(2.6 + 0.08 + 0.05, 1.3) == INFLATED  # 5 cm from the pillar edge < 8.3 cm
    assert g.class_at(2.6 + 0.08 + 0.12, 1.3) == TURN_RESTRICTED  # 12 cm < 16.5 cm spin + margin
    assert g.class_at(1.5, 1.0) == FREE
    assert g.class_at(0.02, 1.5) == INFLATED  # field edge acts as a wall
    for s in parse_blueprint(demo()).robot_starts:
        assert g.class_at(s.x, s.y) == FREE, s.robot_id


def test_t2_obstacle_move_updates_grid_and_keep_out():
    nav = nav_with()
    d = demo()
    d["map_version"] = 2
    d["obstacles"][0]["shape"]["cx_m"] = 0.6  # pillar moves 2 m to the left
    d["zones"].append({"zone_id": "ko", "kind": "keep_out",
                       "shape": {"type": "polygon", "points_m": [[2.3, 0.9], [2.8, 0.9], [2.8, 1.1]]}})
    st = nav.handle_blueprint(d)
    assert st["status"] == "accepted"
    g = nav.grid
    assert g.class_at(2.6, 1.3) in (FREE, TURN_RESTRICTED)
    assert g.class_at(0.6, 1.3) == OCCUPIED
    assert g.class_at(2.7, 0.97) == KEEP_OUT
    assert g.version()["map_version"] == 2


def test_t2_dynamic_obstacles_and_expiry():
    clk = Clock()
    nav = nav_with(clk)
    out = nav.update_obstacles([{"obstacle_id": "doll-1", "shape": {"type": "circle", "cx_m": 1.5, "cy_m": 1.0,
                                                                     "radius_m": 0.08}}], source="test", ttl_s=5)
    assert out["cells_changed"] > 0 and nav.grid.class_at(1.5, 1.0) == OCCUPIED
    clk.t += 6
    assert nav.grid.expire(clk.t) == 1
    assert nav.grid.class_at(1.5, 1.0) == FREE


def test_t2_save_load_roundtrip_and_tamper(tmp_path):
    g = NavGrid(parse_blueprint(demo()))
    p = g.save(tmp_path / "g.json")
    g2 = NavGrid.load(p)
    assert np.array_equal(g.classes, g2.classes) and g2.version() == g.version()
    d = json.loads(p.read_text(encoding="utf-8"))
    d["blueprint"]["obstacles"][0]["shape"]["cx_m"] = 0.5  # edited by hand, classes not regenerated
    p.write_text(json.dumps(d), encoding="utf-8")
    with pytest.raises(ValueError, match="inconsistent"):
        NavGrid.load(p)
    png = g.render_png(tmp_path / "g.png", poses={"mechdog-01": (0.6, 0.2, math.pi / 2)})
    assert png.stat().st_size > 1000


def test_t2_version_rules():
    nav = nav_with()
    d = demo()
    d["obstacles"][0]["shape"]["cx_m"] = 1.0  # same version, different content
    assert nav.handle_blueprint(d)["status"] == "rejected"
    d["map_version"] = 2
    assert nav.handle_blueprint(d)["status"] == "accepted"
    old = demo()  # version 1 again (e.g. stale retained message)
    st = nav.handle_blueprint(old)
    assert st["status"] == "rejected" and "older" in st["errors"][0]
    assert nav.blueprint.map_version == 2


def test_t2_plan_reachability():
    g = NavGrid(parse_blueprint(demo()))
    r = g.plan((0.6, 0.2), (2.5, 2.6))
    assert r.ok and r.length_m >= math.dist((0.6, 0.2), (2.5, 2.6)) - 1e-6
    for a, b in zip(r.waypoints, r.waypoints[1:]):  # every segment stays on traversable cells
        for t in np.linspace(0, 1, 50):
            assert g.class_at(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t) <= TURN_RESTRICTED
    assert g.plan((0.6, 0.2), (1.5, 0.45)).error_code == "GOAL_BLOCKED"
    assert g.plan((0.6, 0.2), (3.5, 1.0)).error_code == "OUT_OF_MAP"


# ============================================================================================ T3 frames
def test_t3_drawing_frame_roundtrip():
    f = DrawingFrame(units="px", origin="top_left", y_axis="down", px_per_m=100, width_m=3, height_m=3)
    assert f.point_to_map(0, 0) == pytest.approx((0.0, 3.0))
    assert f.point_to_map(300, 300) == pytest.approx((3.0, 0.0))
    assert f.point_from_map(*f.point_to_map(123, 45)) == pytest.approx((123, 45))
    assert f.yaw_to_map(math.pi / 2) == pytest.approx(-math.pi / 2)
    assert DrawingFrame(units="cm").point_to_map(150, 20) == pytest.approx((1.5, 0.2))
    with pytest.raises(ValueError):
        DrawingFrame(units="px")


def test_t3_camera_base_slam_chain():
    assert base_pose_in_slam(T_wc(0, 0, 0)).as_tuple() == pytest.approx((0, 0, 0), abs=1e-9)
    p = base_pose_in_slam(T_wc(1.0, 0.5, 0.7))
    assert p.frame == FRAME_SLAM and p.as_tuple() == pytest.approx((1.0, 0.5, 0.7), abs=1e-9)
    assert camera_point_to_base([0, 0, 2.0]) == pytest.approx([2.0, 0, 0])  # optical axis = body forward
    assert camera_point_to_base([1.0, 0, 0]) == pytest.approx([0, -1.0, 0])  # image right = body right (-y)
    assert base_point_to_map(Pose2D(1, 1, math.pi / 2), (0.5, 0)) == pytest.approx((1.0, 1.5))


def test_t3_sim2_anchor_and_fit():
    sim = Sim2.from_anchor(Pose2D(0, 0, 0, FRAME_SLAM), Pose2D(0.6, 0.2, math.pi / 2), 0.5, "estimated", "test")
    q = sim.apply(Pose2D(1.0, 0.0, 0.0, FRAME_SLAM))  # 1 SLAM unit forward = 0.5 m along +y
    assert q.as_tuple() == pytest.approx((0.6, 0.7, math.pi / 2))
    assert sim.inverse_xy(0.6, 0.7) == pytest.approx((1.0, 0.0))
    no_scale = Sim2.from_anchor(Pose2D(0, 0, 0.3, FRAME_SLAM), Pose2D(1, 1, 1.0), None)
    assert not no_scale.has_scale and no_scale.apply_yaw(0.3) == pytest.approx(1.0)
    with pytest.raises(ValueError, match="scale unknown"):
        no_scale.apply(Pose2D(0, 0, 0, FRAME_SLAM))
    true = Sim2(theta=0.4, tx=1.2, ty=0.3, scale=0.8, scale_status="metric")
    rng = np.random.default_rng(0)
    pts = rng.uniform(-1, 1, (6, 2))
    fit = Sim2.fit(pts.tolist(), [true.apply_xy(*p) for p in pts])
    assert (fit.theta, fit.tx, fit.ty, fit.scale) == pytest.approx((0.4, 1.2, 0.3, 0.8), abs=1e-9)
    assert fit.scale_status == "estimated" and fit.rms_residual_m < 1e-9
    with pytest.raises(ValueError):
        Sim2.fit([[0, 0], [0.01, 0]], [[1, 1], [1.01, 1]])  # too close together
    assert wrap(3 * math.pi) == pytest.approx(math.pi)


# ============================================================================================ T4 localization
def test_t4_unlocalized_without_alignment():
    clk = Clock()
    nav = nav_with(clk)
    e = nav.get_robot_pose("mechdog-01")
    assert e.status == LocStatus.UNLOCALIZED and e.x is None and e.y is None
    nav.feed_slam_frame("mechdog-01", frame(1, 0.2, 0, 0), stamp=clk.t)
    e = nav.get_robot_pose("mechdog-01")
    assert e.status == LocStatus.UNLOCALIZED and e.x is None and "alignment" in e.reason
    msg = M.robot_pose_message(e)
    assert msg["x_m"] is None and msg["tracking_status"] == "initializing"


def test_t4_operator_pose_is_not_localization_and_disabled_by_default():
    clk = Clock()
    with pytest.raises(PermissionError):
        nav_with(clk, allow_op=False).set_initial_pose("mechdog-01", 0.6, 0.2, math.pi / 2)
    nav = nav_with(clk)
    nav.set_initial_pose("mechdog-01", 0.6, 0.2, math.pi / 2)
    e = nav.get_robot_pose("mechdog-01")
    assert e.status == LocStatus.ASSUMED_INITIAL and e.source == "operator_initial"
    assert e.tracking_status == "initializing" and e.confidence == 0.0
    nav.feed_slam_frame("mechdog-01", frame(1, state="Initializing"), stamp=clk.t)
    assert nav.get_robot_pose("mechdog-01").status == LocStatus.ASSUMED_INITIAL


def test_t4_anchor_without_scale_gives_heading_only():
    clk = Clock()
    nav = nav_with(clk)
    nav.set_initial_pose("mechdog-01", 0.6, 0.2, math.pi / 2)
    nav.feed_slam_frame("mechdog-01", frame(1, 0, 0, 0), stamp=clk.t)
    clk.t += 0.1
    nav.feed_slam_frame("mechdog-01", frame(2, 0.3, 0, 0.2), stamp=clk.t)
    e = nav.get_robot_pose("mechdog-01")
    assert e.status == LocStatus.UNLOCALIZED and e.x is None
    assert e.yaw == pytest.approx(math.pi / 2 + 0.2) and e.alignment == "operator_anchor"
    assert "scale unknown" in e.reason


def test_t4_slam_track_in_map_with_scale():
    clk = Clock()
    nav = nav_with(clk)
    nav.set_initial_pose("mechdog-01", 0.6, 0.2, math.pi / 2, scale_m_per_unit=0.5, scale_status="estimated",
                         scale_source="test")
    for k in range(1, 11):  # 1 SLAM unit straight ahead in 10 frames
        clk.t += 0.12
        r = nav.feed_slam_frame("mechdog-01", frame(k, (k - 1) / 9, 0, 0), stamp=clk.t)
        assert r["accepted"]
    e = nav.get_robot_pose("mechdog-01")
    assert e.status == LocStatus.LOCALIZED and e.source == "visual_slam" and e.alignment == "operator_anchor"
    assert (e.x, e.y, e.yaw) == pytest.approx((0.6, 0.7, math.pi / 2), abs=1e-6)
    assert e.scale_status == "estimated" and 0 < e.confidence < 0.8
    assert e.frame_id == "mechdog-01-frame-000010" and e.timestamp_basis == "pc_receive"
    st = nav.get_localization_status("mechdog-01")
    assert st["alignment_detail"]["sim2"]["scale"] == 0.5 and st["last_slam_state"] == "Tracking"
    msg = M.robot_pose_message(e)
    assert msg["tracking_status"] == "tracking" and msg["x_m"] == pytest.approx(0.6)


def test_t4_degraded_cases_and_dead_reckoning():
    clk = Clock()
    nav = nav_with(clk)
    nav.set_initial_pose("mechdog-01", 0.6, 0.2, math.pi / 2, scale_m_per_unit=1.0, scale_status="estimated")
    rec = frame(1)
    rec["map_valid"] = False
    nav.feed_slam_frame("mechdog-01", rec, stamp=clk.t)
    assert nav.get_robot_pose("mechdog-01").status == LocStatus.DEGRADED
    clk.t += 0.1
    nav.feed_slam_frame("mechdog-01", frame(2, 5.0, 0, 0), stamp=clk.t)  # 5 m ahead: outside the 3 m field
    e = nav.get_robot_pose("mechdog-01")
    assert e.status == LocStatus.DEGRADED and "outside" in e.reason
    clk.t += 0.1
    nav.feed_slam_frame("mechdog-01", frame(3, 0.1, 0, 0), stamp=clk.t)
    r = nav.loc.update_odometry("mechdog-01", 0.2, 0.0, 0.0, clk.t + 0.05, std_growth_m=0.03)
    e = nav.get_robot_pose("mechdog-01")
    assert r["accepted"] and e.status == LocStatus.DEGRADED and e.source == "dead_reckoning"
    assert e.y == pytest.approx(0.2 + 0.1 + 0.2) and e.position_std_m == pytest.approx(0.03)


def test_t4_real_saved_slam_run_replay():
    """Saved stella_vslam output of the 2026-11-11 real MechDog run (data/ is git-ignored: skipped when absent)."""
    run = SVC / "data" / "outputs" / "slam" / "slam-20261111T004434Z-live" / "frames.jsonl"
    if not run.is_file():
        pytest.skip("saved real SLAM run not available")
    recs = [json.loads(l) for l in run.read_text(encoding="utf-8").splitlines() if l.strip()]
    clk = Clock()
    nav = nav_with(clk)
    statuses = []
    for rec in recs:
        clk.t = 1_800_000_000.0 + rec["ts"]
        nav.feed_slam_frame("mechdog-01", rec, stamp=clk.t, timestamp_basis="replay")
        statuses.append(nav.get_robot_pose("mechdog-01").status)
    assert set(statuses) == {LocStatus.UNLOCALIZED}  # no anchor -> never a made-up map position


# ============================================================================================ T5 MQTT
def _schema(name):
    js = pytest.importorskip("jsonschema")
    p = repo_root() / "contracts" / "schemas" / f"{name}.schema.json"
    if not p.is_file():
        pytest.skip("contracts/ not in this build context")
    return js.Draft202012Validator(json.loads(p.read_text(encoding="utf-8")))


def test_t5_loopback_end_to_end_with_fake_part_d():
    br = LoopbackBroker()
    dash, part_d = br.client(), br.client()
    dash.publish(M.T_BLUEPRINT, json.dumps(demo()), 1, True)  # retained BEFORE the node starts
    clk = Clock()
    nav = NavigationFoundation(loc_cfg=LocConfig(allow_operator_initial_pose=True), clock=clk)
    node = NavMqttNode(nav, br.client())
    got = {"pose": [], "nav": []}
    part_d.on_message = lambda t, p: got["pose" if t.endswith("/pose") else "nav"].append(json.loads(p))
    part_d.subscribe("dogistics/robots/+/pose")
    part_d.subscribe("dogistics/robots/+/nav/status")
    assert nav.grid is not None and br.messages(M.T_BLUEPRINT_STATUS)[-1]["status"] == "accepted"
    assert br.messages(M.T_NAV_MAP)[-1]["map_version"] == 1

    part_d_req = {"request_id": "r1", "goal": {"map_id": "site-demo", "x_m": 2.5, "y_m": 2.6}}
    dash.publish(M.T_NAV_REQUEST.format(robot_id="mechdog-01"), json.dumps(part_d_req))
    assert got["nav"][-1]["status"] == "failed" and got["nav"][-1]["error_code"] == "UNLOCALIZED"

    nav.update_robot_pose(MapPoseObservation("mechdog-01", clk.t, Pose2D(0.6, 0.2, math.pi / 2), "site-demo", 1,
                                             source="simulated", timestamp_basis="simulated"))
    nav.tick(["mechdog-01", "mechdog-02"])
    p1 = [m for m in got["pose"] if m["robot_id"] == "mechdog-01"][-1]
    p2 = [m for m in got["pose"] if m["robot_id"] == "mechdog-02"][-1]
    assert p1["x_m"] == 0.6 and p1["source"] == "simulated" and p1["map_version"] == 1
    assert p2["x_m"] is None and p2["localization_status"] == "unlocalized"
    dash.publish(M.T_NAV_REQUEST.format(robot_id="mechdog-01"), json.dumps(part_d_req))
    assert got["nav"][-1]["status"] == "planned" and got["nav"][-1]["execution"] == "not_implemented"

    det = {"schema_version": "object-detection.v1", "detection_id": "det-1", "robot_id": "mechdog-02",
           "frame_id": "f", "timestamp": "2026-11-17T00:00:00.000Z", "object_class": "doll",
           "bounding_box": {"x_px": 1, "y_px": 1, "width_px": 2, "height_px": 2}, "confidence": 0.9,
           "map_position": {"map_id": "site-demo", "x_m": 1.5, "y_m": 1.0}}
    n_maps = len(br.messages(M.T_NAV_MAP))
    dash.publish(M.T_DETECTIONS.format(robot_id="mechdog-02"), json.dumps(det))
    assert nav.grid.class_at(1.5, 1.0) == OCCUPIED and len(br.messages(M.T_NAV_MAP)) == n_maps + 1
    dash.publish(M.T_DETECTIONS.format(robot_id="mechdog-02"), json.dumps({**det, "map_position": None}))
    assert nav.counters["detections_ignored"] == 1
    dash.publish(M.T_NAV_REQUEST.format(robot_id="mechdog-01"), b"not json")
    assert node.errors and node.errors[-1].endswith("not JSON")


def test_t5_messages_match_contracts():
    pose_v, nav_v, bp_v = _schema("robot-pose.v1"), _schema("navigation-status.v1"), _schema("site-blueprint.v1")
    assert not list(bp_v.iter_errors(demo()))
    clk = Clock()
    nav = nav_with(clk)
    msgs = [M.robot_pose_message(nav.get_robot_pose("mechdog-01"))]
    nav.set_initial_pose("mechdog-01", 0.6, 0.2, 1.0)
    msgs.append(M.robot_pose_message(nav.get_robot_pose("mechdog-01")))
    nav.set_initial_pose("mechdog-02", 0.6, 0.2, 1.0, scale_m_per_unit=1.0, scale_status="estimated")
    nav.feed_slam_frame("mechdog-02", frame(1), stamp=clk.t)
    msgs.append(M.robot_pose_message(nav.get_robot_pose("mechdog-02")))
    clk.t += 2
    msgs.append(M.robot_pose_message(nav.get_robot_pose("mechdog-02")))  # stale
    clk.t += 10
    msgs.append(M.robot_pose_message(nav.get_robot_pose("mechdog-02")))  # lost
    assert {m["localization_status"] for m in msgs} == {"unlocalized", "assumed_initial", "localized", "stale",
                                                         "lost"}
    for m in msgs:
        assert not list(pose_v.iter_errors(m)), m
    nav2 = nav_with()
    for goal in ({"x_m": 2.5, "y_m": 2.6}, {}):
        assert not list(nav_v.iter_errors(nav2.check_navigation("mechdog-01", {"request_id": "r", "goal": goal})))


# ============================================================================================ T6 failures
def test_t6_camera_disconnect_and_slam_silence():
    clk = Clock()
    nav = nav_with(clk, stale_after_s=1.0, lost_after_s=5.0)
    nav.set_initial_pose("mechdog-01", 0.6, 0.2, math.pi / 2, scale_m_per_unit=1.0, scale_status="estimated")
    nav.feed_slam_frame("mechdog-01", frame(1), stamp=clk.t)
    assert nav.get_robot_pose("mechdog-01").status == LocStatus.LOCALIZED
    clk.t += 2.0  # SLAM results stop arriving
    e = nav.get_robot_pose("mechdog-01")
    assert e.status == LocStatus.STALE and e.x is not None and e.tracking_status == "degraded"
    clk.t += 4.0
    e = nav.get_robot_pose("mechdog-01")
    assert e.status == LocStatus.LOST and e.x is None
    nav.feed_slam_frame("mechdog-01", frame(2), stamp=clk.t)
    nav.loc.report_camera("mechdog-01", connected=False)
    e = nav.get_robot_pose("mechdog-01")
    assert e.status == LocStatus.LOST and e.reason == "camera_disconnected" and e.x is None


def test_t6_stale_out_of_order_lost_and_map_reset():
    clk = Clock()
    nav = nav_with(clk)
    nav.set_initial_pose("mechdog-01", 0.6, 0.2, math.pi / 2, scale_m_per_unit=1.0, scale_status="estimated")
    nav.feed_slam_frame("mechdog-01", frame(5), stamp=clk.t)
    r = nav.feed_slam_frame("mechdog-01", frame(6), stamp=clk.t - 3.0)  # arrives 3 s late
    assert not r["accepted"] and r["reason"].startswith("stale_observation")
    r = nav.feed_slam_frame("mechdog-01", frame(4), stamp=clk.t - 0.5)
    assert not r["accepted"] and r["reason"].startswith("out_of_order")
    clk.t += 0.1
    nav.feed_slam_frame("mechdog-01", frame(7, state="Lost"), stamp=clk.t)
    assert nav.get_robot_pose("mechdog-01").status == LocStatus.LOST
    clk.t += 0.1
    nav.feed_slam_frame("mechdog-01", frame(8, 0.1, 0, 0, resets=1), stamp=clk.t)  # new SLAM epoch
    e = nav.get_robot_pose("mechdog-01")
    assert e.status == LocStatus.LOST and "reset" in e.reason and e.x is None
    assert nav.get_localization_status("mechdog-01")["rejected"] == {"stale_observation": 1, "out_of_order": 1}


def test_t6_map_version_and_frame_mismatch():
    clk = Clock()
    nav = nav_with(clk)
    r = nav.update_robot_pose(MapPoseObservation("mechdog-01", clk.t, Pose2D(1, 1, 0), "site-demo", 7))
    assert not r["accepted"] and nav.get_robot_pose("mechdog-01").status == LocStatus.MAP_MISMATCH
    nav.set_initial_pose("mechdog-02", 0.6, 0.2, 0.0, scale_m_per_unit=1.0, scale_status="estimated")
    nav.feed_slam_frame("mechdog-02", frame(1), stamp=clk.t)
    d = demo()
    d["map_version"], d["width_m"] = 2, 2.9  # field resized: map frame changed
    d["zones"] = [z for z in d["zones"] if z["zone_id"] != "C"]
    d["materials"] = [m for m in d["materials"] if m["object_id"] != "mat-C"]
    assert nav.handle_blueprint(d)["status"] == "accepted"
    e = nav.get_robot_pose("mechdog-02")
    assert e.status == LocStatus.MAP_MISMATCH and e.x is None
    d2 = demo()
    d2["map_version"] = 3  # obstacles only: same frame -> a fresh anchor is still valid
    nav.handle_blueprint(d2)
    nav.set_initial_pose("mechdog-02", 0.6, 0.2, 0.0, scale_m_per_unit=1.0, scale_status="estimated")
    nav.feed_slam_frame("mechdog-02", frame(2), stamp=clk.t)
    d3 = demo()
    d3["map_version"] = 4
    d3["obstacles"][0]["shape"]["cx_m"] = 0.5
    nav.handle_blueprint(d3)
    nav.feed_slam_frame("mechdog-02", frame(3), stamp=clk.t)
    e = nav.get_robot_pose("mechdog-02")
    assert e.status == LocStatus.LOCALIZED and e.map_version == 4


def test_t6_nav_request_failures():
    clk = Clock()
    nav = NavigationFoundation(loc_cfg=LocConfig(), clock=clk)
    assert nav.check_navigation("mechdog-01", {"goal": {"x_m": 1, "y_m": 1}})["error_code"] == "NO_MAP"
    nav = nav_with(clk)
    assert nav.check_navigation("mechdog-01", {"goal": {}})["error_code"] == "BAD_REQUEST"
    assert nav.check_navigation("mechdog-01", {"goal": {"map_id": "other", "x_m": 1, "y_m": 1}})["error_code"] \
        == "MAP_MISMATCH"
    nav.update_robot_pose(MapPoseObservation("mechdog-01", clk.t, Pose2D(0.6, 0.2, 0), "site-demo", 1))
    clk.t += 2
    assert nav.check_navigation("mechdog-01", {"goal": {"x_m": 2.5, "y_m": 2.6}})["error_code"] == "POSE_STALE"


# ============================================================================================ fleet / MAPF
def test_fleet_config_repo_is_valid():
    f = load_fleet(FLEET)
    assert not f.errors
    assert set(f.robots) == {"mechdog-01", "mechdog-02", "mechdog-03", "mechdog-04"}
    assert f.get("mechdog-02").readiness["sonar_calibration"] is False  # copied, not measured
    assert f.get("mechdog-01").bridge_kwargs() == {}


def test_fleet_rejects_copied_identity_and_secrets():
    common = json.loads((FLEET / "common.json").read_text(encoding="utf-8"))
    robots = json.loads((FLEET / "robots.json").read_text(encoding="utf-8"))["robots"]
    bad = copy.deepcopy(robots)
    bad[1]["mqtt"] = dict(bad[0]["mqtt"])  # 02 copies 01's MQTT identity
    bad[2]["mqtt"]["password"] = "hunter2"
    bad[1]["camera"]["url"] = bad[0]["camera"]["url"]
    c = copy.deepcopy(common)
    c["bridge_cfg_overrides"] = {"stop_cm": 5.0}
    c["camera"]["url"] = "http://192.168.5.1:81/stream"
    errors, warnings = validate_fleet(c, bad)
    text = " | ".join(errors)
    assert "duplicates mechdog-01" in text and "credential value" in text and "safety" in text
    assert "camera.url" in text
    assert warnings and "shared by" in warnings[0]


def test_mapf_conflicts_and_reservations():
    a = TimedPath("mechdog-01", 0.0, 1.0, [(0, 0), (0, 1), (0, 2), (0, 3)])
    b = TimedPath("mechdog-02", 0.0, 1.0, [(0, 3), (0, 2), (0, 1), (0, 0)])  # head-on in a corridor
    kinds = {c.kind for c in find_conflicts([a, b])}
    assert "edge" in kinds or "vertex" in kinds
    c = TimedPath("mechdog-03", 0.0, 1.0, [(5, 5), (5, 6)])
    assert find_conflicts([a, c]) == []
    assert find_conflicts([a, TimedPath("mechdog-04", 0.0, 1.0, [(1, 0), (1, 1)])], min_sep_cells=1)
    with pytest.raises(ValueError):
        find_conflicts([a, TimedPath("mechdog-04", 5.0, 1.0, [(9, 9)])])
    rt = ReservationTable(0.0, 1.0)
    assert rt.reserve(a) == []
    assert rt.reserve(b)  # clashes -> nothing reserved
    assert rt.free((0, 3), 10, "mechdog-02") is False  # mechdog-01 parks at its goal
    rt.release("mechdog-01")
    assert rt.reserve(b) == []


def test_topic_matching_and_robot_from_topic():
    assert topic_matches("dogistics/robots/+/pose", "dogistics/robots/mechdog-01/pose")
    assert not topic_matches("dogistics/robots/+/pose", "dogistics/robots/mechdog-01/nav/status")
    assert topic_matches("dogistics/#", "dogistics/site/blueprint")
    assert M.robot_from_topic("dogistics/robots/mechdog-03/nav/request") == "mechdog-03"
    assert M.T_POSE.format(robot_id="mechdog-01") == "dogistics/robots/mechdog-01/pose"


# ============================================================================================ live hook
def test_t4_live_slam_session_feeds_localization(tmp_path):
    """SlamRun.frame_listeners (fake engine, same TCP protocol): every engine frame reaches the nav interface,
    a broken consumer never stops SLAM."""
    from test_slam import FakeEngine, _make_recording, _settings  # existing fake engine helpers

    from localization.slam.session import RunOptions, SlamRun

    _make_recording(tmp_path, 8)
    eng = FakeEngine(lost={5, 6})
    run = SlamRun(_settings(tmp_path), eng.address, RunOptions(source="recording:rec1", speed=0))
    nav = nav_with()  # real wall clock is not used: stamps come from the listener
    nav.loc.clock = lambda: got[-1]["pc_receive_wall"] if got else 0.0
    got: list[dict] = []

    def feed(rec):
        got.append(rec)
        nav.feed_slam_frame("mechdog-01", rec, stamp=rec["pc_receive_wall"])

    def broken(rec):
        raise RuntimeError("consumer bug")

    run.frame_listeners += [feed, broken]
    run.start()
    run.join(20)
    assert run.status == "finished", run.error
    assert [r["seq"] for r in got] == list(range(1, 9)) and all("epoch" in r for r in got)
    assert run.frame_listener_errors == 8
    st = nav.get_localization_status("mechdog-01")
    assert st["localization_status"] == "unlocalized" and st["x_m"] is None  # no anchor -> no invented position

"""SLAM <-> map registration, Robot Pose Correction (TagLocalizer), timestamps, robot isolation, navigation bridge.
LOGIC tests with synthetic data - no hardware."""
import itertools
import math

import numpy as np
import pytest

from localization.apriltag.alignment import AlignConfig, AlignmentEstimator, Correspondence, local_outliers
from localization.apriltag.fusion import FleetLocalization, FusionConfig, TagLocalizer
from localization.apriltag.nav_bridge import TagPoseSource, publish_fused
from localization.apriltag.pose import TagFix
from localization.nav.frames import Sim2


def fix(t, x, y, yaw, ids=(0,), std=0.02, ystd=math.radians(2), rid="r1"):
    return TagFix(rid, t, int(t * 10), f"{rid}-frame", (x, y, yaw), (x, y, yaw), std, ystd, list(ids), "single", 0.3)


def corr(t, ref, mp, ids=(0,), std=0.01):
    return Correspondence(t, ref, mp, std, math.radians(1), list(ids))


# ------------------------------------------------------------------------------------------- registration
def test_single_correspondence_never_sets_scale():
    est = AlignmentEstimator()
    r = est.fit([corr(0, (0.1, 0.2, 0.0), (0.5, 0.5, 0.3))])
    assert r.mode == "rotation_only" and r.scale_status == "unknown" and not r.has_position
    assert r.sim.theta == pytest.approx(0.3)
    r2 = est.fit([corr(0, (0.1, 0.2, 0.0), (0.5, 0.5, 0.3))], known_scale=1.0)
    assert r2.mode == "se2" and r2.has_position


def test_scale_needs_spread_and_distinct_times():
    est = AlignmentEstimator()
    truth = Sim2(theta=0.2, tx=0.3, ty=0.1, scale=1.25, scale_status="metric")
    refs = [(0.0, 0.0), (0.4, 0.0), (0.4, 0.4), (0.0, 0.4)]
    cs = []
    for k, (x, y) in enumerate(refs):
        mx, my = truth.apply_xy(x, y)
        cs.append(corr(10.0 * k, (x, y, 0.0), (mx, my, 0.2), ids=(k,)))
    r = est.fit(cs)
    assert r.mode == "sim2" and r.sim.scale == pytest.approx(1.25, rel=1e-3)
    # same correspondences at one instant: not enough independent places -> no scale
    same_t = [Correspondence(5.0, c.ref, c.map, c.pos_std_m, c.yaw_std_rad, c.marker_ids) for c in cs]
    assert est.fit(same_t).mode != "sim2"
    # clustered in space: no scale
    tight = [corr(10.0 * k, (0.01 * k, 0, 0), truth.apply_xy(0.01 * k, 0) + (0.2,)) for k in range(5)]
    assert est.fit(tight).mode != "sim2"


def test_ransac_reports_outlier_marker():
    est = AlignmentEstimator()
    cs = [corr(10.0 * k, (0.3 * k, 0.1 * k, 0.0), (0.3 * k + 0.2, 0.1 * k, 0.0), ids=(k % 3,)) for k in range(8)]
    cs.append(corr(100.0, (0.5, 0.5, 0.0), (1.2, 0.5, 0.0), ids=(9,)))  # 50 cm off
    r = est.fit(cs, known_scale=1.0)
    assert 9 in r.outlier_markers and len(r.inliers) == 8


def test_local_outliers_pass_smooth_drift_but_catch_a_jump():
    cs = []
    for k in range(20):  # heading drifts slowly (smooth) -> no outliers
        th = 0.004 * k
        x = 0.05 * k
        cs.append(corr(2.0 * k, (x, 0.0, 0.0), (x * math.cos(th), x * math.sin(th), th), ids=(k % 4,)))
    assert local_outliers(cs, 1.0) == []
    cs[10] = corr(20.0, cs[10].ref, (cs[10].map[0] + 0.3, cs[10].map[1], cs[10].map[2]), ids=(7,))
    assert local_outliers(cs, 1.0) == [10]


# ------------------------------------------------------------------------------------------- pose correction
def _localizer(**kw):
    t = [0.0]
    loc = TagLocalizer("r1", FusionConfig(track="base", known_scale=1.0, **kw), clock=lambda: t[0])
    return loc, t


def test_unlocalized_until_first_fix_and_motion_refused():
    loc, t = _localizer()
    p = loc.pose()
    assert p.status == "unlocalized" and not p.motion_allowed and p.base is None
    loc.on_ref(0.0, (0.0, 0.0, 0.0))
    assert not loc.pose(0.0).motion_allowed


def test_offset_corrected_from_fix_and_propagated_with_slam():
    loc, t = _localizer()
    for k in range(5):
        loc.on_ref(k * 0.2, (0.0, 0.0, 0.0))
    t[0] = 0.8
    assert loc.on_fix(fix(0.8, 0.5, 0.5, 0.0))["result"] == "accepted"
    for k in range(1, 6):  # robot moves 10 cm forward in the ref frame
        loc.on_ref(0.8 + 0.2 * k, (0.02 * k, 0.0, 0.0))
    t[0] = 1.8
    p = loc.pose(1.8)
    assert p.base[0] == pytest.approx(0.6, abs=1e-3) and p.base[1] == pytest.approx(0.5, abs=1e-3)
    assert p.motion_allowed and p.status in ("tag_fix", "tracking")
    assert p.slam_base is not None


def test_uncertainty_grows_without_markers_and_motion_stops():
    loc, t = _localizer(stop_std_m=0.15)
    loc.on_ref(0.0, (0.0, 0.0, 0.0))
    loc.on_fix(fix(0.0, 0.5, 0.5, 0.0))
    stds = []
    for k in range(1, 40):  # 1.95 m driven without a marker
        loc.on_ref(0.5 * k, (0.05 * k, 0.0, 0.0))
        p = loc.pose(0.5 * k)
        stds.append(p.pos_std_m)
    assert all(b >= a for a, b in zip(stds, stds[1:]))
    assert not p.motion_allowed and p.status == "lost" and "safety limit" in p.reason


def test_large_jump_needs_two_markers_to_relocalize():
    loc, t = _localizer()
    loc.on_ref(0.0, (0.0, 0.0, 0.0))
    loc.on_fix(fix(0.0, 0.5, 0.5, 0.0))
    for k in range(1, 5):
        loc.on_ref(0.2 * k, (0.0, 0.0, 0.0))
    # one marker says the robot is 40 cm elsewhere, three times: not enough (single marker could be wrong)
    for k in range(3):
        loc.on_ref(1.0 + k, (0.0, 0.0, 0.0))
        r = loc.on_fix(fix(1.0 + k, 0.9, 0.5, 0.0, ids=(3,)))
        assert r["result"] == "pending"
    assert loc.pose(3.0).base[0] == pytest.approx(0.5, abs=0.01)
    # a second marker confirms -> relocalisation event, replan requested
    loc.on_ref(4.0, (0.0, 0.0, 0.0))
    r = loc.on_fix(fix(4.0, 0.9, 0.5, 0.0, ids=(4,)))
    assert r["result"] == "relocalized"
    assert loc.pose(4.0).base[0] == pytest.approx(0.9, abs=0.01)
    assert any(e["kind"] == "relocalized" and e["replan"] for e in loc.events)


def test_correction_while_moving_is_capped():
    loc, t = _localizer(max_step_m=0.03, jump_gate_m=0.5)
    loc.on_ref(0.0, (0.0, 0.0, 0.0))
    loc.on_fix(fix(0.0, 0.5, 0.5, 0.0, std=0.005))
    for k in range(1, 6):
        loc.on_ref(0.2 * k, (0.02 * k, 0.0, 0.0))  # moving
    before = loc.pose(1.0).base
    loc.on_fix(fix(1.0, 0.70, 0.5, 0.0, std=0.005))  # 10 cm ahead of the prediction, trusted prediction
    after = loc.pose(1.0).base
    assert math.hypot(after[0] - before[0], after[1] - before[1]) <= 0.03 + 1e-6


def test_reference_frame_reset_invalidates_registration():
    loc, t = _localizer()
    loc.on_ref(0.0, (0.0, 0.0, 0.0), key="map#0")
    loc.on_fix(fix(0.0, 0.5, 0.5, 0.0))
    for k in range(1, 4):
        loc.on_ref(0.5 * k, (0.05 * k, 0.0, 0.0), key="map#0")
    loc.on_ref(2.0, (0.3, 0.1, 0.0), key="map#1")  # SLAM map reset: new unrelated frame
    loc.on_ref(2.2, (0.32, 0.1, 0.0), key="map#1")
    p = loc.pose(2.2)
    assert p.status == "lost" and not p.motion_allowed and "reference frame changed" in p.reason
    assert any(e["kind"] == "ref_frame_reset" for e in loc.events)


def test_timestamp_mismatch_no_correspondence_while_moving():
    loc, t = _localizer()
    loc.on_ref(0.0, (0.0, 0.0, 0.0))
    loc.on_ref(1.0, (0.10, 0.0, 0.0))  # moved 10 cm over a 1 s gap (no sample near t = 0.5)
    r = loc.on_fix(fix(0.5, 0.55, 0.5, 0.0))
    assert loc.counts["no_sync"] == 1 and len(loc.corrs) == 0
    loc2, _ = _localizer()
    loc2.on_ref(0.0, (0.0, 0.0, 0.0))
    loc2.on_ref(1.0, (0.0, 0.0, 0.0))  # standing still across the same gap: usable
    loc2.on_fix(fix(0.5, 0.55, 0.5, 0.0))
    assert len(loc2.corrs) == 1


def test_stale_reference_blocks_motion_unless_newer_fix():
    loc, t = _localizer()
    loc.on_ref(0.0, (0.0, 0.0, 0.0))
    loc.on_fix(fix(0.0, 0.5, 0.5, 0.0))
    assert not loc.pose(5.0).motion_allowed  # SLAM silent for 5 s
    loc.on_fix(fix(5.0, 0.52, 0.5, 0.0))      # a marker fix newer than the last SLAM sample
    p = loc.pose(5.1)
    assert p.motion_allowed and p.base[0] == pytest.approx(0.52, abs=0.02)


def test_fix_only_mode_without_slam():
    loc, t = _localizer()
    loc.on_fix(fix(1.0, 0.4, 0.6, 0.5))
    p = loc.pose(1.2)
    assert p.status == "tag_fix" and p.base == pytest.approx((0.4, 0.6, 0.5))


def test_fleet_isolation():
    fleet = FleetLocalization(lambda rid: FusionConfig(track="base", known_scale=1.0))
    fleet.on_ref("r1", 0.0, (0.0, 0.0, 0.0))
    fleet.on_ref("r2", 0.0, (0.0, 0.0, 0.0))
    fleet.on_fix(fix(0.0, 0.3, 0.3, 0.0, rid="r1"))
    fleet.on_fix(fix(0.0, 0.9, 1.5, math.pi, rid="r2"))
    for k in range(1, 4):
        fleet.on_ref("r2", k, (0.0, 0.0, 0.0))
        fleet.on_fix(fix(float(k), 2.0, 2.0, 0.0, ids=(5,), rid="r2"))  # r2's own bad marker sightings
    p1 = fleet.get("r1").pose(0.0)
    assert p1.base == pytest.approx((0.3, 0.3, 0.0))
    assert fleet.get("r1").on_fix(fix(0.0, 0.1, 0.1, 0.0, rid="r2"))["result"] == "rejected"
    assert set(fleet.poses()) == {"r1", "r2"}


# ------------------------------------------------------------------------------------------- navigation bridge
def test_tag_pose_source_contract():
    loc, t = _localizer()
    clock = iter(itertools.count(100))
    src = TagPoseSource(loc, wait_s=0.0, clock=lambda: t[0], sleep=lambda s: None)
    assert src.latest("r1") is None and src.request("r1", "x") is None
    t[0] = 1.0
    loc.on_ref(1.0, (0.0, 0.0, 0.0))
    loc.on_fix(fix(1.0, 0.5, 0.5, 0.2))
    s = src.latest("r1")
    assert s.valid and s.source.startswith("apriltag_fused") and s.x_m == pytest.approx(0.5)
    src.invalidate("r1")  # a motion starts: the old pose is not the pose any more
    assert src.latest("r1") is None
    t[0] = 2.0
    loc.on_ref(2.0, (0.0, 0.0, 0.0))
    assert src.request("r1", "after motion").stamp == 2.0
    assert src.latest("other") is None


def _bp():
    return {"schema_version": "site-blueprint.v1", "blueprint_id": "bp-tag", "map_id": "field-120x180",
            "map_version": 1, "timestamp": "2026-11-26T00:00:00.000Z",
            "coordinate_frame": {"frame_id": "map", "origin": "bottom_left", "x_axis": "right", "y_axis": "up",
                                 "units": "m"},
            "width_m": 1.2, "height_m": 1.8, "zones": [], "materials": [], "obstacles": [],
            "robot_starts": [{"robot_id": "mechdog-01", "x_m": 0.6, "y_m": 0.3, "heading_rad": 1.5708}]}


def test_path_follower_runs_on_corrected_pose_and_stops_without_it():
    """Real PathFollower + simulated robot. The 'SLAM' reference drifts (scale 0.8, offset); marker fixes
    (truth + noise) correct it. The follower only ever sees the corrected pose."""
    from localization.nav.executor import FollowerConfig, PathFollower
    from localization.nav.service import NavigationFoundation
    from localization.nav.sim_robot import SimRobot

    nav = NavigationFoundation()
    grid = nav.build_occupancy_map(nav.load_blueprint(_bp()))
    robot = SimRobot(0.6, 0.3, math.pi / 2, fwd_gain=0.9, turn_gain=0.95)
    t = [1000.0]
    loc = TagLocalizer("r1", FusionConfig(track="base", known_scale=1.0), clock=lambda: t[0])
    rng = np.random.default_rng(0)

    class Camera:  # the next camera frame after a motion: drifting SLAM reference (+ a marker fix when seen)
        def __init__(self, r, markers=True):
            self.r, self.markers = r, markers

        def frame(self):
            t[0] += 0.5
            loc.on_ref(t[0], (0.8 * self.r.x + 0.05, 0.8 * self.r.y - 0.03, self.r.yaw))  # SLAM: scale 0.8, offset
            if self.markers:
                loc.on_fix(fix(t[0], self.r.x + rng.normal(0, 0.01), self.r.y + rng.normal(0, 0.01),
                               self.r.yaw + rng.normal(0, 0.01), ids=(int(t[0]) % 3,), std=0.015))

    class FeedingSource(TagPoseSource):
        def __init__(self, cam):
            super().__init__(loc, wait_s=0.0, clock=lambda: t[0], sleep=lambda s: None)
            self.cam = cam

        def request(self, robot_id, reason):
            self.cam.frame()
            return super().request(robot_id, reason)

    class Act:  # motions take 1 s of the shared clock
        def __init__(self, r):
            self.r = r

        def _t(self, res):
            t[0] += 1.0
            return res

        def move_forward(self, *a):
            return self._t(self.r.move_forward(*a))

        def turn_left(self, d):
            return self._t(self.r.turn_left(d))

        def turn_right(self, d):
            return self._t(self.r.turn_right(d))

        def stop(self):
            return self.r.stop()

        def get_status(self):
            return self.r.get_status()

    res = PathFollower(grid, Act(robot), FeedingSource(Camera(robot)), robot_id="r1",
                       cfg=FollowerConfig(max_steps=40), clock=lambda: t[0]).follow((0.6, 1.2))
    assert res.status == "arrived", res.to_dict()
    assert math.hypot(robot.x - 0.6, robot.y - 1.2) < 0.15  # TRUE pose (simulation) near the goal
    # without markers after the first fix: the uncertainty grows, the pose becomes unusable, the robot stops
    robot2 = SimRobot(0.6, 0.3, math.pi / 2, fwd_gain=0.9, turn_gain=0.95)
    loc.__init__("r1", FusionConfig(track="base", known_scale=1.0, stop_std_m=0.06), clock=lambda: t[0])
    cam2 = Camera(robot2)
    cam2.frame()
    cam2.markers = False
    res2 = PathFollower(grid, Act(robot2), FeedingSource(cam2), robot_id="r1", cfg=FollowerConfig(max_steps=40),
                        clock=lambda: t[0]).follow((0.6, 1.5))
    assert res2.status != "arrived" and "pose" in (res2.reason or "")
    assert robot2.y < 1.2  # stopped well before the goal


def test_publish_fused_into_navigation_foundation():
    from localization.nav.service import NavigationFoundation

    nav = NavigationFoundation()
    nav.build_occupancy_map(nav.load_blueprint(_bp()))
    loc = TagLocalizer("r1", FusionConfig(track="base", known_scale=1.0))
    import time

    now = time.time()
    loc.on_ref(now, (0.0, 0.0, 0.0))
    loc.on_fix(fix(now, 0.4, 0.7, 1.0))
    out = publish_fused(nav, loc)
    assert out["accepted"]
    e = nav.get_robot_pose("r1")
    assert e.source == "apriltag_fused" and e.x == pytest.approx(0.4, abs=1e-3)


def _t1_replay(note):
    """12-01 T1 replay: no reference (SLAM lost), robot stood at x 0.833 (many fixes), then two ~10 cm forward steps
    toward marker 3 measured by the fixes 0.737 and 0.652. Without note_motion the fused pose lagged ~10 cm."""
    from localization.apriltag.fusion import FusionConfig, TagLocalizer
    now = [100.0]
    loc = TagLocalizer("r1", FusionConfig(), clock=lambda: now[0])
    for k in range(40):
        now[0] = 100.0 + 0.25 * k
        loc.on_fix(fix(now[0], 0.833, 0.90, math.pi, ids=(3,), std=0.09, ystd=math.radians(5)))
    out = []
    for x in (0.737, 0.652):
        if note:
            assert loc.note_motion(0.15, math.radians(5))
        for k in range(4):
            now[0] += 0.25
            loc.on_fix(fix(now[0], x, 0.90, math.pi, ids=(3,), std=0.06, ystd=math.radians(4)))
        out.append(loc.pose(now[0]).base[0])
    return out


def test_note_motion_stops_the_fused_pose_lagging_behind_fixes():
    lag = _t1_replay(note=False)
    assert lag[-1] - 0.652 > 0.05                       # the 12-01 bug: stale "stood still" prediction wins
    ok = _t1_replay(note=True)
    assert abs(ok[0] - 0.737) < 0.02 and abs(ok[1] - 0.652) < 0.02


def test_note_motion_makes_the_pose_unusable_until_a_new_fix():
    from localization.apriltag.fusion import FusionConfig, TagLocalizer
    now = [10.0]
    loc = TagLocalizer("r1", FusionConfig(), clock=lambda: now[0])
    loc.on_fix(fix(10.0, 0.5, 0.5, 0.0, std=0.05))
    assert loc.pose(10.1).motion_allowed
    loc.note_motion(0.15, math.radians(5))
    now[0] = 10.5
    p = loc.pose(10.5)
    assert not p.motion_allowed and p.status == "lost"


def test_odometry_reference_keeps_the_pose_without_markers_and_grows_uncertainty():
    """nav/odometry_ref: marker fix -> gyro turn + measured steps keep a map pose (no marker in view); the std grows
    with distance / rotation until the motion limit; a new fix pulls it back."""
    from types import SimpleNamespace
    from localization.apriltag.fusion import FusionConfig, TagLocalizer
    from localization.nav.odometry_ref import OdometryRef
    now = [1000.0]
    clk = lambda: now[0]
    loc = TagLocalizer("r1", FusionConfig(), clock=clk)
    pipe = SimpleNamespace(loc=loc, log=None, ref_source="slam")
    link = SimpleNamespace(tel_listeners=[])
    odo = OdometryRef(pipe, link, clock=clk, period_s=0.0).attach()
    gyro = [37.0]                                         # arbitrary gyro zero

    def tel(dt=0.3):
        now[0] += dt
        odo.on_tel(0, {"yaw_deg": gyro[0]})
    tel()
    loc.on_fix(fix(now[0], 0.73, 0.97, math.pi, ids=(3,), std=0.03, ystd=math.radians(3)))   # facing the left wall
    tel()
    p = loc.pose(now[0])
    assert p.motion_allowed and abs(p.base[0] - 0.73) < 0.01
    # turn left 90 deg (heading pi -> -pi/2, i.e. +90 deg CCW), no marker in view
    gyro[0] += 90.0
    tel()
    odo.on_command("TURN_LEFT", [90.0], SimpleNamespace(status="completed"))
    tel()
    p = loc.pose(now[0])
    assert p.base is not None and abs(math.degrees((p.base[2] + math.pi / 2 + math.pi) % (2 * math.pi) - math.pi)) < 2
    # one forward step of 1.1 s (~9.5 cm) toward -y: still usable (fix 3 cm + 90 deg turn + 9.5 cm)
    odo.on_command("FORWARD", [50, 1100], SimpleNamespace(status="completed"))
    tel()
    p = loc.pose(now[0])
    assert abs(p.base[0] - 0.73) < 0.01 and abs(p.base[1] - (0.97 - 0.0946)) < 0.01
    assert p.motion_allowed and 0.10 < p.pos_std_m < 0.15            # grew with the motion
    odo.on_command("FORWARD", [50, 1100], SimpleNamespace(status="completed"))   # ~19 cm after a 90 deg turn
    tel()
    p = loc.pose(now[0])
    assert p.base is not None and not p.motion_allowed               # measured drift model: beyond the 15 cm limit
    # a new marker fix restores it
    loc.on_fix(fix(now[0], 0.75, 0.50, -math.pi / 2, ids=(0,), std=0.04, ystd=math.radians(3)))
    tel()
    p = loc.pose(now[0])
    assert p.motion_allowed and abs(p.base[1] - 0.50) < 0.03


def test_known_slam_scale_turns_slam_tracking_into_world_pose_after_one_marker_fix():
    """Priority AprilTag -> SLAM: with the scale of the prior SLAM map known (alignment file), ONE marker fix sets
    rotation / translation and the SLAM tracking pose then carries the world pose with no marker in view."""
    from localization.apriltag.fusion import FusionConfig, TagLocalizer
    now = [50.0]
    cfg = FusionConfig(track="base", known_scale=0.5)        # 1 SLAM unit = 0.5 m
    loc = TagLocalizer("r1", cfg, clock=lambda: now[0])
    key = "map.msg#abc#0"
    loc.on_ref(now[0], (2.0, 1.0, 0.3), key)
    loc.on_fix(fix(now[0], 0.73, 0.97, math.pi, ids=(3,), std=0.03, ystd=math.radians(3)))
    # SLAM: 0.4 units straight ahead in its own frame (= 0.2 m), no marker
    for k in range(1, 5):
        now[0] += 0.5
        loc.on_ref(now[0], (2.0 + 0.1 * k * math.cos(0.3), 1.0 + 0.1 * k * math.sin(0.3), 0.3), key)
    p = loc.pose(now[0])
    assert p.status in ("tracking", "uncertain") and p.motion_allowed
    assert abs(p.base[0] - (0.73 - 0.2)) < 0.01 and abs(p.base[1] - 0.97) < 0.01
    # without the scale the same SLAM motion gives no position
    loc2 = TagLocalizer("r2", FusionConfig(track="base"), clock=lambda: now[0])
    loc2.on_ref(now[0] - 2.0, (2.0, 1.0, 0.3), key)
    loc2.on_fix(fix(now[0] - 2.0, 0.73, 0.97, math.pi, ids=(3,), rid="r2"))
    loc2.on_ref(now[0], (2.4 * math.cos(0.0), 1.1, 0.3), key)
    assert loc2.pose(now[0]).base is None

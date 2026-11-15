"""Frontier exploration: safety gate, frontier logic, map rebuild, simulation regression, API refusal of real mode."""

import json
import math

import numpy as np
import pytest

from localization.common import repo_root
from localization.explore.config import ExploreConfig
from localization.explore.controller import ExplorationController, largest_gap
from localization.explore.frontier import evaluate, find_frontiers, traversable
from localization.explore.map import ExplorationMap, Pose2D, RawRange
from localization.explore.robot import DryRunCommandLog, MockRobotAdapter
from localization.explore.sim import PoseEstimate, worlds

REPO = repo_root()


class FakePose:
    def __init__(self, tracking="tracking", scale="metric", sigma=0.01, conf=0.9):
        self.tracking, self.scale, self.sigma, self.conf = tracking, scale, sigma, conf
        self.t = 0.0

    def estimate(self):
        self.t += 1
        if self.tracking != "tracking":
            return PoseEstimate(None, self.tracking, False, self.scale, 0.0)
        return PoseEstimate(Pose2D(self.t, 0.0, 0.0, 0.0, self.sigma, math.radians(1)), "tracking", True, self.scale, self.conf)


def motions(robot):
    return [c for c in robot.commands if c["kind"] in ("turn", "forward")]


def started(robot, pose, cfg=None):
    c = ExplorationController(robot, pose, cfg or ExploreConfig())
    c.do_arm()
    assert c.do_start()
    return c


def test_forward_allowance_keeps_margin_and_overshoot():
    cfg = ExploreConfig()
    s, r, se = cfg.safety, cfg.robot, cfg.sensor
    assert s.forward_allowance(0.10, r, se) == 0.0  # 10 cm echo: no step
    a = s.forward_allowance(0.25, r, se)
    # after the worst-case overshoot the nose keeps >= safety margin + 2 sigma from the echo
    assert 0.25 - a * (1 + r.fwd_overshoot_frac) - r.fwd_overshoot_abs_m >= s.safety_margin_m + 2 * se.range_sigma_m - 1e-9
    assert s.forward_allowance(5.0, r, se) == s.max_step_m


def test_no_motion_without_arm_and_start():
    robot = MockRobotAdapter()
    c = ExplorationController(robot, FakePose())
    assert not c.do_start()  # not armed
    for _ in range(5):
        c.tick()
    assert motions(robot) == []


def test_estop_latches_and_stops():
    robot = MockRobotAdapter()
    c = started(robot, FakePose())
    c.tick()
    c.do_estop()
    n = len(motions(robot))
    for _ in range(5):
        c.tick()
    assert c.state == "estop" and len(motions(robot)) == n
    assert robot.commands[-1]["kind"] == "stop" or any(x["kind"] == "stop" for x in robot.commands)
    assert not c.do_start()  # cannot restart while e-stop is latched


def test_unscaled_pose_blocks_metric_motion():
    robot = MockRobotAdapter()
    c = started(robot, FakePose(scale="unscaled"))
    for _ in range(40):
        c.tick()
    assert motions(robot) == []
    assert any("metre-based motion not allowed" in r for r in c.last_reasons) or "metre" in (c.result or {}).get("reason", "")


def test_lost_tracking_stops_and_fails_without_motion():
    robot = MockRobotAdapter()
    c = started(robot, FakePose(tracking="lost"))
    for _ in range(20):
        c.tick()
    assert motions(robot) == []  # recovery turn is off by default (needs separate approval)
    assert c.state == "failed" and "relocalisation" in c.result["reason"]


def test_link_loss_halts():
    robot = MockRobotAdapter(link_ok=False)
    c = started(robot, FakePose())
    for _ in range(20):
        c.tick()
    assert motions(robot) == [] and c.state == "failed"


def test_init_without_approval_fails_without_motion():
    robot = MockRobotAdapter()
    c = started(robot, FakePose(tracking="initializing"))
    c.tick()
    assert motions(robot) == [] and c.state == "failed" and "not approved" in c.result["reason"]


def test_no_echo_never_creates_free_space():
    cfg = ExploreConfig()
    m = ExplorationMap(cfg)
    p = Pose2D(0, 0, 0, 0)
    for k in range(5):
        m.add_range(RawRange(k, None, False, "no_echo"), p)
    assert (m.classes() == 1).sum() == 0 and m.rejected["no_echo"] == 5


def test_frontier_and_reachability_on_synthetic_grid():
    cfg = ExploreConfig()
    n = int(2 * cfg.half_size_m / cfg.resolution_m)
    c = np.zeros((n, n), np.uint8)
    c[40:80, 40:80] = 1  # free square, unknown around it
    fr = find_frontiers(c, 3)
    assert fr and all(c[y, x] == 1 for f in fr for y, x in f)
    tr = traversable(c, cfg.inflation_m / cfg.resolution_m)
    assert tr[60, 60] and not tr[41, 60]  # border cells are too close to unknown space


class _GridMap:
    """ExplorationMap stand-in with a fixed class grid."""

    def __init__(self, cfg, classes):
        self.cfg = cfg
        self._c = classes
        self.n = classes.shape[0]

    def classes(self):
        return self._c

    cell = ExplorationMap.cell
    centre = ExplorationMap.centre

    def inside(self, iy, ix):
        return 0 <= iy < self.n and 0 <= ix < self.n


def test_unreachable_frontier_is_reported_not_completed():
    cfg = ExploreConfig()
    n = int(2 * cfg.half_size_m / cfg.resolution_m)
    c = np.full((n, n), 2, np.uint8)
    c[50:70, 50:70] = 1  # robot's free room
    c[50:70, 75:90] = 1  # free pocket seen through a wall, unknown beyond
    c[55:65, 90:95] = 0
    ev = evaluate(_GridMap(cfg, c), (0.0, 0.0), cfg, 1.0, [])
    st = {f.status for f in ev["frontiers"]}
    assert "unreachable" in st and ev["status"] == "no_reachable_frontier"


def test_rebuild_moves_old_observations_with_corrected_pose():
    cfg = ExploreConfig()
    m = ExplorationMap(cfg)
    m.add_range(RawRange(1.0, 0.8, True, None), Pose2D(1.0, 0.0, 0.0, 0.0))
    before = m.classes().copy()
    info = m.rebuild(lambda t: Pose2D(t, 0.0, 0.5, 0.0))  # the past pose was 0.5 m to the left
    assert info["poses_changed"] == 1 and info["cells_changed"] > 0
    assert (m.classes() != before).any()


def test_largest_gap():
    hs = [math.radians(d) for d in range(0, 360, 10)]
    assert math.degrees(largest_gap(hs)[1]) == pytest.approx(10, abs=1e-6)
    hs.remove(math.radians(100))
    assert math.degrees(largest_gap(hs)[1]) == pytest.approx(20, abs=1e-6)


def _robot_command_schema() -> dict:
    path = REPO / "contracts/schemas/robot-command.v1.schema.json"
    if not path.is_file():  # Docker build context = services/localization only
        pytest.skip("contracts/schemas not in this build context")
    return json.loads(path.read_text(encoding="utf-8"))


def test_dry_run_messages_match_robot_command_schema():
    jsonschema = pytest.importorskip("jsonschema")
    schema = _robot_command_schema()
    d = DryRunCommandLog(MockRobotAdapter())
    d.turn(0.5)
    d.forward(0.05)
    d.stop()
    for m in d.messages:
        jsonschema.validate(m, schema)


def test_dry_run_messages_have_required_fields():
    schema = _robot_command_schema()
    d = DryRunCommandLog(MockRobotAdapter())
    d.forward(0.05)
    assert set(schema["required"]) <= set(d.messages[0])
    assert d.messages[0]["action"] in schema["properties"]["action"]["enum"]


def test_simulation_regression_no_collision_boxes():
    from localization.explore.evaluate import run

    m = run("boxes_2x2", 2)
    assert m["collisions"] == 0
    assert m["end_state"] in ("completed", "completed_candidate", "blocked", "failed")
    assert m["coverage"] > 0.5


def test_worlds_have_start_clear():
    for name, w in worlds().items():
        from localization.explore.sim import _seg_dist
        x, y, _ = w["start"]
        assert min(_seg_dist(x, y, a, b) for a, b in w["walls"]) > 0.2, name


def test_api_refuses_real_mode():
    from fastapi import FastAPI
    from fastapi.testclient import TestClient

    from localization.explore.api import make_explore_router

    app = FastAPI()
    app.include_router(make_explore_router())
    cl = TestClient(app)
    r = cl.post("/api/explore/session", json={"mode": "real"})
    assert r.status_code == 403 and "not available" in r.json()["detail"]
    r = cl.post("/api/explore/session", json={"mode": "sim", "world": "empty_1x2", "seed": 0, "tick_s": 0})
    assert r.status_code == 200
    assert cl.post("/api/explore/start").status_code == 409  # not armed
    assert cl.post("/api/explore/arm").status_code == 200
    assert cl.post("/api/explore/estop").json()["state"] == "estop"
    assert cl.post("/api/explore/start").status_code == 409

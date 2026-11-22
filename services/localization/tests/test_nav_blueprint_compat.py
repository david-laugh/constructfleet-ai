"""Dashboard blueprint -> Part B navigation (nav/blueprint_compat.py + NavigationFoundation). No broker, no robot.

Fixtures (tests/fixtures/dashboard/) were produced by the TEAM DASHBOARD'S OWN CODE (services/dashboard/dashboard/
maps.py clean_item / validate / to_message) for the real 1.2 m x 1.8 m foam-board field:
    foam-1200x1800.v001.json      saved map document (data/maps/<id>/v001.json layout)
    foam-1200x1800.message.json   what "현재 지도 적용" publishes on dogistics/site/blueprint (timestamp fixed)
test_fixture_matches_current_dashboard_code re-creates the message with the dashboard code of this checkout, so a
dashboard format change shows up here instead of on the field.
"""

import copy
import json
import math
import sys
from pathlib import Path

import pytest

from localization.nav import messages as M
from localization.nav.astar import path_blocked, segments_blocked
from localization.nav.blueprint import BlueprintError, parse_blueprint
from localization.nav.blueprint_compat import (DASHBOARD_FRAME, FORMAT_DASHBOARD_DOC, FORMAT_DASHBOARD_MESSAGE,
                                               FORMAT_PART_B, detect_format, normalize_blueprint, pose_corners)
from localization.nav.dashsim.adapter import dashboard_doc_to_blueprint
from localization.nav.frames import Pose2D
from localization.nav.grid import FREE, INFLATED, OCCUPIED, TURN_RESTRICTED, GridConfig, NavGrid
from localization.nav.localization import MapPoseObservation
from localization.nav.mqtt_node import LoopbackBroker, NavMqttNode
from localization.nav.service import NavigationFoundation

HERE = Path(__file__).resolve().parent
FIX = HERE / "fixtures" / "dashboard"
SVC = HERE.parent
DASHBOARD = SVC.parent / "dashboard"
MAP_ID = "foam-1121090000"
R1, R2 = "mechdog-01", "mechdog-02"


def message() -> dict:
    return json.loads((FIX / "foam-1200x1800.message.json").read_text(encoding="utf-8"))


def document() -> dict:
    return json.loads((FIX / "foam-1200x1800.v001.json").read_text(encoding="utf-8"))


class Clock:
    def __init__(self, t=1_800_000_000.0):
        self.t = t

    def __call__(self):
        return self.t


def accepted(msg=None) -> NavigationFoundation:
    nav = NavigationFoundation()
    st = nav.handle_blueprint(message() if msg is None else msg)
    assert st["status"] == "accepted", st["errors"]
    return nav


def obstacle(bp, oid):
    return next(o for o in bp.obstacles if o.item_id == oid)


def cls(nav, x, y) -> int:
    return nav.grid.class_at(x, y)


def local(x, y, heading_deg, u, v):
    """Point (u along heading, v to the left) of a dashboard pose item -> map."""
    a = math.radians(heading_deg)
    return x + u * math.cos(a) - v * math.sin(a), y + u * math.sin(a) + v * math.cos(a)


# ------------------------------------------------------------------ the fixture is really the dashboard's output
def _dashboard_maps():
    if str(DASHBOARD) not in sys.path:
        sys.path.insert(0, str(DASHBOARD))
    return pytest.importorskip("dashboard.maps")


def test_fixture_matches_current_dashboard_code():
    dm = _dashboard_maps()
    doc = document()
    clean = {**doc, "items": [dm.clean_item(i) for i in doc["items"]]}
    assert clean == doc and dm.validate(doc)["ok"]
    fresh = dm.to_message(MAP_ID, 1, doc)
    want = message()
    fresh.pop("timestamp")
    want.pop("timestamp")
    assert fresh == want


def test_detect_format():
    assert detect_format(message()) == FORMAT_DASHBOARD_MESSAGE
    assert detect_format(document()) == FORMAT_DASHBOARD_DOC
    demo = json.loads((SVC / "config" / "blueprints" / "site-demo.v1.json").read_text(encoding="utf-8"))
    assert detect_format(demo) == FORMAT_PART_B


# ------------------------------------------------------------------ 1. dashboard message accepted (real MQTT path)
def test_dashboard_message_accepted_over_the_nav_mqtt_node():
    """Same code path as `nav serve-mqtt`: retained dogistics/site/blueprint -> status + nav map (loopback bus)."""
    br = LoopbackBroker()
    dash = br.client()
    dash.publish(M.T_BLUEPRINT, json.dumps(message(), ensure_ascii=False), 1, True)  # retained, like the dashboard
    nav = NavigationFoundation()
    node = NavMqttNode(nav, br.client())
    assert node.errors == []
    st = br.messages(M.T_BLUEPRINT_STATUS)[-1]
    assert st["status"] == "accepted" and st["errors"] == []
    assert st["input_format"] == FORMAT_DASHBOARD_MESSAGE
    assert br.retained[M.T_BLUEPRINT_STATUS] and br.retained[M.T_NAV_MAP]
    nm = br.messages(M.T_NAV_MAP)[-1]
    assert (nm["map_id"], nm["map_version"], nm["width"], nm["height"]) == (MAP_ID, 1, 24, 36)


# ------------------------------------------------------------------ 2. map id / version
def test_map_id_and_version_preserved_and_versioning_works():
    nav = accepted()
    bp = nav.blueprint
    assert (bp.map_id, bp.map_version, bp.blueprint_id) == (MAP_ID, 1, f"{MAP_ID}@v1")
    assert bp.input_format == FORMAT_DASHBOARD_MESSAGE
    assert bp.raw["source"]["dashboard_name"] == "폼보드 1.2x1.8"
    # the dashboard "apply" pressed again: same version, new timestamp -> same content, accepted, grid kept
    again = message()
    again["timestamp"] = "2026-11-21T01:00:00.000Z"
    grid = nav.grid
    assert nav.handle_blueprint(again)["status"] == "accepted" and nav.grid is grid
    # a new dashboard version replaces the map; going back to the old version is refused
    v2 = message()
    v2["version"], v2["blueprint_id"] = 2, f"{MAP_ID}@v2"
    v2["obstacles"] = v2["obstacles"][:1]
    assert nav.handle_blueprint(v2)["status"] == "accepted" and nav.blueprint.map_version == 2
    st = nav.handle_blueprint(message())
    assert st["status"] == "rejected" and "older than the current 2" in st["errors"][0] and st["map_version"] == 1
    # same version number, different content -> refused (bump the version)
    v2b = copy.deepcopy(v2)
    v2b["obstacles"] = []
    st = nav.handle_blueprint(v2b)
    assert st["status"] == "rejected" and "reused with different content" in st["errors"][0]


# ------------------------------------------------------------------ 3. 1.2 m x 1.8 m grid
def test_grid_is_24_by_36_cells_at_5_cm():
    nav = accepted()
    g = nav.grid
    assert (nav.blueprint.width_m, nav.blueprint.height_m) == (1.2, 1.8)
    assert (g.nx, g.ny, g.cfg.resolution_m) == (24, 36, 0.05)
    assert sum(g.counts().values()) == 24 * 36
    d = g.to_dict(include_layers=False)
    assert (d["width"], d["height"], d["origin_m"], d["row_order"]) == (24, 36, [0.0, 0.0], "bottom_to_top")
    # the frame is the dashboard's: origin bottom-left, x right, y up -> top-right corner cell is (35, 23)
    assert g.world_to_cell(1.19, 1.79) == (35, 23) and g.world_to_cell(0.01, 0.01) == (0, 0)


# ------------------------------------------------------------------ 4. robot starts
def test_robot_starts_converted():
    nav = accepted()
    s1, s2 = nav.blueprint.start_for(R1), nav.blueprint.start_for(R2)
    assert (s1.x, s1.y, s2.x, s2.y) == (0.3, 0.25, 0.9, 0.25)
    assert s1.yaw == pytest.approx(math.pi / 2, abs=1e-4) and s2.yaw == pytest.approx(math.pi / 2, abs=1e-4)
    for s in (s1, s2):
        assert cls(nav, s.x, s.y) in (FREE, TURN_RESTRICTED)  # a robot can stand (and turn) there


# ------------------------------------------------------------------ 5. static obstacles / materials / zones
def test_static_obstacles_and_materials_occupy_cells_zones_do_not():
    nav = accepted()
    assert cls(nav, 0.6, 0.65) == OCCUPIED  # obstacle-01 rect 0.55..0.65 x 0.6..0.7
    assert cls(nav, 0.6, 1.45) == OCCUPIED  # obstacle-02 circle r 0.05
    assert cls(nav, 0.34, 1.09) == OCCUPIED  # material-01
    kinds = {z.item_id: z.kind for z in nav.blueprint.zones}
    assert kinds == {"work-01": "work_zone", "target-01": "material_target"}
    assert all(not z.blocking for z in nav.blueprint.zones)
    assert cls(nav, 0.75, 1.1) == FREE  # inside the work zone: floor


# ------------------------------------------------------------------ 6. hopper / stockpile
def test_hopper_side_boxes_block_the_passage_between_them_stays_open():
    nav = accepted()
    bp = nav.blueprint
    x, y, hd, W = 0.3, 0.65, 90.0, 0.24
    for side, v in (("left", W / 2 + 0.05), ("right", -(W / 2 + 0.05))):
        o = obstacle(bp, f"hopper-01-box-{side}")
        assert o.blocking and o.kind == "hopper_box"
        assert (o.shape.width, o.shape.height) == pytest.approx((0.2, 0.1))
        assert cls(nav, *local(x, y, hd, 0.0, v)) == OCCUPIED
    # the robot walks through the 0.24 m gap (under the bottle bar): its centre line is traversable
    for u in (-0.1, 0.0, 0.1):
        assert nav.grid.traversable()[nav.grid.world_to_cell(*local(x, y, hd, u, 0.0))]
    st = next(s for s in bp.raw["stations"] if s["station_id"] == "hopper-01")
    assert st["kind"] == "hopper" and st["passage_width_m"] == W
    assert st["footprint_m"] == message()["hoppers"][0]["footprint"]


def test_stockpile_walls_block_opening_and_inside_stay_floor():
    nav = accepted()
    bp = nav.blueprint
    x, y, hd, W = 0.95, 1.55, 180.0, 0.4
    D = 0.75 * W
    parts = {o.item_id: o for o in bp.obstacles if o.kind == "storage_wall"}
    assert set(parts) == {"storage-01-wall-back", "storage-01-wall-left", "storage-01-wall-right"}
    assert cls(nav, *local(x, y, hd, -D / 2 + 0.01, 0.0)) == OCCUPIED  # back wall
    assert cls(nav, *local(x, y, hd, 0.0, W / 2 - 0.01)) == OCCUPIED  # side wall
    assert cls(nav, *local(x, y, hd, 0.0, -(W / 2 - 0.01))) == OCCUPIED  # other side wall
    occ = nav.grid.static
    for u in (-0.05, 0.05, D / 2 - 0.01):  # inside and at the opening: no wall
        assert not occ[nav.grid.world_to_cell(*local(x, y, hd, u, 0.0))]
    st = next(s for s in bp.raw["stations"] if s["station_id"] == "storage-01")
    assert st["opening_width_m"] == W and st["wall_thickness_provenance"] == "assumed"
    # every wall lies inside the dashboard footprint (which the dashboard validated against the field)
    fp = st["footprint_m"]
    xs, ys = [p[0] for p in fp], [p[1] for p in fp]
    for o in parts.values():
        for cx, cy in o.shape.corners():
            assert min(xs) - 1e-3 <= cx <= max(xs) + 1e-3 and min(ys) - 1e-3 <= cy <= max(ys) + 1e-3


# ------------------------------------------------------------------ 7. walls on the field edge
def test_perimeter_wall_on_the_field_edge_is_clipped_not_dropped():
    nav = accepted()
    bp = nav.blueprint
    segs = [o for o in bp.obstacles if o.kind == "wall"]
    assert [o.item_id for o in segs] == [f"wall-01-seg{i}" for i in range(1, 5)]
    assert all(o.blocking and o.shape.type == "polygon" for o in segs)
    for o in segs:  # clipped into the field, still the full inner half of the wall (0.01 m wide)
        x0, y0, x1, y1 = o.shape.bbox()
        assert x0 >= 0 and y0 >= 0 and x1 <= 1.2 and y1 <= 1.8
        assert o.shape.area() == pytest.approx(0.01 * (o.shape.bbox()[2] - x0 if x1 - x0 > y1 - y0 else y1 - y0),
                                               rel=1e-3)
    assert sum("clipped" in w for w in bp.warnings) == 4
    for x, y in ((0.6, 0.004), (0.6, 1.796), (0.004, 0.9), (1.196, 0.9)):
        assert nav.grid.static[nav.grid.world_to_cell(x, y)]


def test_inner_wall_unchanged_and_wall_outside_field_rejected():
    msg = message()
    msg["walls"].append({"wall_id": "wall-02", "name": "칸막이", "points": [[0.6, 1.3], [0.9, 1.3]], "thickness_m": 0.02})
    nav = accepted(msg)
    o = obstacle(nav.blueprint, "wall-02-seg1")
    assert o.shape.type == "rect" and o.shape.width == pytest.approx(0.32) and o.shape.height == pytest.approx(0.02)
    assert cls(nav, 0.75, 1.3) == OCCUPIED
    bad = message()
    bad["walls"][0]["points"][1] = [1.3, 0.0]
    st = NavigationFoundation().handle_blueprint(bad)
    assert st["status"] == "rejected" and any("end point outside the field" in e for e in st["errors"])


def test_field_edge_without_wall_is_still_kept_clear_by_the_grid():
    """No physical wall drawn: the board edge is not an obstacle in the blueprint, but GridConfig keeps robots off it."""
    msg = message()
    msg["walls"] = []
    nav = accepted(msg)
    assert not any(o.kind == "wall" for o in nav.blueprint.obstacles)
    assert not nav.grid.static[nav.grid.world_to_cell(0.6, 0.004)]
    assert nav.grid.cfg.boundary_is_obstacle and cls(nav, 0.6, 0.02) == INFLATED


# ------------------------------------------------------------------ 8. bucket (blade)
def test_bucket_uses_the_dashboard_footprint():
    msg = message()
    nav = accepted(msg)
    b = obstacle(nav.blueprint, "bucket")
    assert b.kind == "bucket" and b.blocking and b.shape.type == "polygon"
    assert [list(p) for p in b.shape.points] == msg["bucket"]["footprint"]
    calc = pose_corners("bucket", 0.9, 0.6, 90, 0.3)  # 0.06 m deep along heading x 0.3 m wide
    assert all(math.dist(p, q) <= 1e-3 for p, q in zip(b.shape.points, calc))
    assert cls(nav, 0.9, 0.6) == OCCUPIED and cls(nav, 0.8, 0.6) == OCCUPIED
    bad = copy.deepcopy(msg)
    bad["bucket"]["footprint"][0][0] += 0.05
    st = NavigationFoundation().handle_blueprint(bad)
    assert st["status"] == "rejected" and any("footprint does not match" in e for e in st["errors"])


def test_saved_document_and_published_message_give_the_same_blueprint():
    a = parse_blueprint(normalize_blueprint(message()).blueprint)
    b = parse_blueprint(dashboard_doc_to_blueprint(document(), map_id=MAP_ID, map_version=1))
    da, db = a.to_dict(), b.to_dict()
    for d in (da, db):
        d.pop("timestamp", None)
        for o in d["obstacles"]:  # the document keeps the bucket's item id and name, the message has neither
            if o["kind"] == "bucket":
                o["obstacle_id"] = o["name"] = "bucket"
    assert da == db


# ------------------------------------------------------------------ 9. invalid blueprints are rejected, not guessed
def _bad(mutate) -> list[str]:
    msg = message()
    mutate(msg)
    nav = NavigationFoundation()
    st = nav.handle_blueprint(msg)
    assert st["status"] == "rejected" and nav.grid is None
    return st["errors"]


@pytest.mark.parametrize("mutate, text", [
    (lambda m: m.pop("version"), "version (dashboard map version) must be an integer >= 1"),
    (lambda m: m.update(version=0), "version (dashboard map version) must be an integer >= 1"),
    (lambda m: m.update(version=True), "version (dashboard map version) must be an integer >= 1"),
    (lambda m: m.update(map_version=1), "mixed blueprint format"),
    (lambda m: m.update(blueprint_id="other@v1"), "does not match map_id/version"),
    (lambda m: m.update(frame="origin top-left, pixels"), "is not the dashboard map frame"),
    (lambda m: m.update(width_m="1.2"), "width_m must be a number"),
    (lambda m: m["zones"][0].update(kind="plaza"), "dashboard zone kind 'plaza'"),
    (lambda m: m["zones"][0].update(polygon=[[0, 0], [1, 1]]), "needs a list of >= 3"),
    (lambda m: m["obstacles"][0].update(shape="blob"), "shape 'blob' must be rect | circle | polygon"),
    (lambda m: m["robot_starts"][0].update(robot_id=""), "robot_id missing"),
    (lambda m: m["robot_starts"][0].update(robot_id="dog-1"), "robot_id must look like mechdog-NN"),
    (lambda m: m["hoppers"][0].pop("width_m"), "width_m must be a number"),
    (lambda m: m["obstacles"][1].update(obstacle_id="obstacle-01"), "duplicate id"),
    (lambda m: m["zones"][0].update(polygon=[[1.0, 1.0], [1.5, 1.0], [1.5, 1.5]]), "outside the field"),
])
def test_invalid_dashboard_blueprint_rejected(mutate, text):
    assert any(text in e for e in _bad(mutate)), text


def test_rejected_blueprint_keeps_the_current_map():
    nav = accepted()
    grid = nav.grid
    bad = message()
    bad["version"] = 2
    bad["blueprint_id"] = f"{MAP_ID}@v2"
    bad["zones"][0]["kind"] = "plaza"
    st = nav.handle_blueprint(bad)
    assert st["status"] == "rejected" and st["map_version"] == 2 and st["input_format"] == FORMAT_DASHBOARD_MESSAGE
    assert nav.grid is grid and nav.blueprint.map_version == 1


def test_document_needs_map_id_and_version_from_its_path():
    with pytest.raises(BlueprintError, match="map_id"):
        normalize_blueprint(document())
    with pytest.raises(BlueprintError, match="only apply to a dashboard map document"):
        normalize_blueprint(message(), map_id="x", map_version=1)


# ------------------------------------------------------------------ 10. Part B blueprints unchanged
def test_part_b_blueprint_regression():
    for p in (SVC / "config" / "blueprints" / "site-demo.v1.json",
              SVC.parents[1] / "contracts" / "examples" / "site-blueprint.v1.example.json"):
        msg = json.loads(p.read_text(encoding="utf-8"))
        n = normalize_blueprint(msg)
        assert n.input_format == FORMAT_PART_B and n.blueprint is msg and n.warnings == []
        nav = NavigationFoundation()
        st = nav.handle_blueprint(msg)
        assert st["status"] == "accepted" and st["input_format"] == FORMAT_PART_B
        assert nav.blueprint.to_dict() == parse_blueprint(msg).to_dict()
        assert (nav.grid.nx, nav.grid.ny) == (60, 60)


def test_part_b_blueprint_errors_unchanged():
    msg = json.loads((SVC / "config" / "blueprints" / "site-demo.v1.json").read_text(encoding="utf-8"))
    msg.pop("map_version")
    st = NavigationFoundation().handle_blueprint(msg)
    assert st["status"] == "rejected" and st["errors"] == ["map_version must be an integer >= 1"]


# ------------------------------------------------------------------ 11/12. A* on the dashboard map
def _blocking_shapes(nav):
    return [o for o in [*nav.blueprint.obstacles, *nav.blueprint.objects] if o.blocking]


def _inside(shape, x, y) -> bool:
    if shape.type == "circle":
        return math.hypot(x - shape.cx, y - shape.cy) <= shape.radius
    pts = shape.corners()
    inside = False
    for i in range(len(pts)):
        (x1, y1), (x2, y2) = pts[i - 1], pts[i]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


def _clearance(shape, x, y) -> float:
    if shape.type == "circle":
        return math.hypot(x - shape.cx, y - shape.cy) - shape.radius
    if _inside(shape, x, y):
        return 0.0
    pts = shape.corners()
    best = math.inf
    for i in range(len(pts)):
        (x1, y1), (x2, y2) = pts[i - 1], pts[i]
        dx, dy = x2 - x1, y2 - y1
        t = max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy)))
        best = min(best, math.hypot(x - x1 - t * dx, y - y1 - t * dy))
    return best


# What the 0.05 m grid planner guarantees for the EXACT footprints: cells within lethal_radius of an obstacle cell are
# not traversable, but a path segment may run anywhere inside a traversable cell -> lethal_radius - half a cell
# diagonal. That is BELOW half the robot width (0.063 m): KNOWN LIMIT of the current planner, reported, not fixed here.
GRID_CLEARANCE_M = GridConfig().lethal_radius_m - GridConfig().resolution_m * math.sqrt(2) / 2


def _check_path(nav, res, need_m=GRID_CLEARANCE_M):
    assert res.ok, res.reason
    assert path_blocked(nav.grid, res.cells) == [] and not segments_blocked(nav.grid, res.waypoints)
    min_clear = math.inf
    for (ax, ay), (bx, by) in zip(res.waypoints, res.waypoints[1:]):
        n = max(2, int(math.dist((ax, ay), (bx, by)) / 0.005) + 1)
        for k in range(n):
            t = k / (n - 1)
            x, y = ax + (bx - ax) * t, ay + (by - ay) * t
            for o in _blocking_shapes(nav):
                assert not _inside(o.shape, x, y), f"path enters {o.item_id} at ({x:.3f}, {y:.3f})"
                min_clear = min(min_clear, _clearance(o.shape, x, y))
    assert min_clear >= need_m, min_clear
    return min_clear


def test_one_robot_astar_on_the_dashboard_map():
    nav = accepted()
    s = nav.blueprint.start_for(R1)
    for goal in ((0.75, 1.1), (0.32, 1.55)):  # work zone, target zone (via the hopper passage / around the material)
        _check_path(nav, nav.grid.plan((s.x, s.y), goal))
    r = nav.grid.plan((s.x, s.y), (0.34, 1.09))  # goal on the material: refused, not "planned through"
    assert not r.ok and r.error_code == "GOAL_BLOCKED"


def test_two_robots_astar_on_the_dashboard_map():
    nav = accepted()
    goals = {R1: (0.32, 1.55), R2: (0.7, 1.55)}
    for rid, goal in goals.items():
        s = nav.blueprint.start_for(rid)
        res = nav.grid.plan((s.x, s.y), goal, start_yaw=s.yaw)
        _check_path(nav, res)
        assert res.map_version["map_version"] == 1 and res.map_version["map_id"] == MAP_ID


def test_known_limit_clearance_can_drop_below_half_the_robot_width():
    """Documents the planner limit above on this map (robot 02 passes the 0.05 m stone at ~5.9 cm < 6.3 cm)."""
    nav = accepted()
    s = nav.blueprint.start_for(R2)
    c = _check_path(nav, nav.grid.plan((s.x, s.y), (0.7, 1.55), start_yaw=s.yaw))
    assert GRID_CLEARANCE_M <= c < GridConfig().robot.width_m / 2


def test_path_never_crosses_a_static_obstacle():
    """A straight line from start to goal would cross the pillar; A* goes around it."""
    nav = accepted()
    start, goal = (0.6, 0.3), (0.6, 0.9)
    assert any(_inside(obstacle(nav.blueprint, "obstacle-01").shape, 0.6, y / 100) for y in range(30, 91))
    res = nav.grid.plan(start, goal)
    _check_path(nav, res)
    assert res.length_m > 0.6 + 1e-6


def test_nav_request_on_the_dashboard_map_is_planned_through_the_service():
    """Part D request -> reachability verdict on the dashboard map (motion execution is still not implemented)."""
    clk = Clock()
    nav = NavigationFoundation(clock=clk)
    assert nav.handle_blueprint(message())["status"] == "accepted"
    nav.update_robot_pose(MapPoseObservation(R1, clk.t, Pose2D(0.3, 0.25, math.pi / 2), MAP_ID, 1,
                                             source="simulated", timestamp_basis="simulated"))
    st = nav.check_navigation(R1, {"request_id": "r1", "goal": {"map_id": MAP_ID, "x_m": 0.75, "y_m": 1.1}})
    assert st["status"] == "planned" and st["map_version"] == 1 and st["execution"] == "not_implemented"
    st = nav.check_navigation(R1, {"request_id": "r2", "goal": {"map_id": "site-demo", "x_m": 0.75, "y_m": 1.1}})
    assert st["status"] == "rejected" and st["error_code"] == "MAP_MISMATCH"


def test_dashboard_frame_string_matches_the_dashboard_code():
    dm = _dashboard_maps()
    assert dm.to_message("x-0000000000", 1, {"name": "n", "width_m": 1.0, "height_m": 1.0, "items": []})["frame"] \
        == DASHBOARD_FRAME

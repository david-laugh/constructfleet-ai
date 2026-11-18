"""Mission maps and goals for navigation simulation / training / evaluation.

A Mission = a site-blueprint.v1 (what the team KNOWS: field size, zones, blueprint obstacles) + hidden obstacles
(truth only: things the blueprint does not show) + start poses + one goal per robot. Goals come from zones
(earthwork entry, material load point, material destination, inspection area, waiting area); the assignment itself
stays Part D's job: here goals are only sampled so the navigation layer can be trained / tested on many of them.

Classification (generate_mission retries until "ok"; the rejects are counted per reason):
    invalid_placement   a start pose collides / has no room to turn / robots too close (place_robots failed)
    unreachable_goal    goal cell not traversable or no A* path start -> goal on the TRUE grid (incl. hidden obstacles)
    too_close           goal nearer than min_start_goal_m to the start (trivial episode)
Seeds: training and evaluation use disjoint seed ranges (TRAIN_SEEDS / EVAL_SEEDS) so a policy is always evaluated
on maps it has not seen.
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from .astar import plan_on_grid
from .blueprint import parse_blueprint
from .grid import FREE as CLS_FREE
from .grid import NavGrid, parse_blueprint_shape
from .multisim import ROBOT_IDS, place_robots
from .observation import GroundTruth

TRAIN_SEEDS = range(0, 1_000_000)
EVAL_SEEDS = range(10_000_000, 10_100_000)  # never used for training
GOAL_KINDS = ("earthwork_entry", "material_load", "material_destination", "inspection", "waiting")
SVC = Path(__file__).resolve().parents[3]


@dataclass
class MissionConfig:
    n_robots: int = 4
    sizes_m: tuple = (2.0, 2.5, 3.0)  # square fields; each <= 3 m (project minimap)
    n_obstacles: tuple = (2, 5)  # blueprint obstacles (inclusive range)
    n_hidden: tuple = (0, 2)  # truth-only obstacles
    rect_side_m: tuple = (0.10, 0.40)
    circle_r_m: tuple = (0.05, 0.12)
    min_start_goal_m: float = 0.6
    min_goal_sep_m: float = 0.35
    # A goal must be this far from walls / obstacles / the field edge: the firmware ultrasonic stop (15 cm + 1.5 cm,
    # measured from the nose 11.85 cm ahead of the centre) keeps the body centre >= ~0.28 m from anything straight
    # ahead, so goals closer than that cannot be reached head-on under the real stop rule.
    goal_clearance_m: float = 0.32
    min_crossings: int = 0  # Scenario B: at least this many robot pairs whose start->goal segments intersect
    max_tries: int = 200

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass
class Mission:
    mission_id: str
    seed: int | None
    blueprint: dict
    hidden: dict  # obstacle_id -> canonical shape dict (truth only)
    starts: dict  # rid -> (x, y, yaw)
    goals: dict  # rid -> {"x_m", "y_m", "kind", "zone_id"}
    report: dict = field(default_factory=dict)

    @property
    def robots(self) -> list[str]:
        return sorted(self.starts)

    def hidden_shapes(self) -> dict:
        return {k: parse_blueprint_shape(v) for k, v in self.hidden.items()}

    def truth(self) -> GroundTruth:
        return GroundTruth(NavGrid(parse_blueprint(self.blueprint)), self.hidden_shapes())

    def to_dict(self) -> dict:
        return {"mission_id": self.mission_id, "seed": self.seed, "blueprint": self.blueprint, "hidden": self.hidden,
                "starts": self.starts, "goals": self.goals, "report": self.report}


def _rect(cx, cy, w, h):
    return {"type": "rect", "cx_m": round(cx, 3), "cy_m": round(cy, 3), "width_m": round(w, 3), "height_m": round(h, 3)}


def _rand_shape(rng, cfg: MissionConfig, size: float) -> dict:
    if rng.random() < 0.6:
        w, h = rng.uniform(*cfg.rect_side_m, size=2)
        return _rect(rng.uniform(0.25, size - 0.25), rng.uniform(0.25, size - 0.25), w, h)
    r = rng.uniform(*cfg.circle_r_m)
    return {"type": "circle", "cx_m": round(rng.uniform(0.25, size - 0.25), 3),
            "cy_m": round(rng.uniform(0.25, size - 0.25), 3), "radius_m": round(r, 3)}


def _zones(rng, size: float) -> list[dict]:
    zs = []
    w = rng.uniform(0.5, 0.9)
    zs.append({"zone_id": "earthwork", "kind": "earthwork",
               "shape": _rect(rng.uniform(w / 2 + 0.1, size - w / 2 - 0.1), rng.uniform(w / 2 + 0.1, size - w / 2 - 0.1), w, w)})
    zs.append({"zone_id": "material-load", "kind": "work_zone", "name": "material load point",
               "shape": _rect(rng.uniform(0.35, size - 0.35), rng.uniform(0.35, size - 0.35), 0.4, 0.4)})
    for i in range(int(rng.integers(1, 4))):
        zs.append({"zone_id": f"target-{i + 1}", "kind": "material_target",
                   "shape": _rect(rng.uniform(0.3, size - 0.3), rng.uniform(0.3, size - 0.3), 0.4, 0.4)})
    zs.append({"zone_id": "inspect", "kind": "work_zone", "name": "inspection area",
               "shape": _rect(rng.uniform(0.35, size - 0.35), rng.uniform(0.35, size - 0.35), 0.5, 0.5)})
    zs.append({"zone_id": "waiting", "kind": "start_area", "name": "waiting area",
               "shape": _rect(size / 2, 0.4, size - 0.6, 0.3)})
    return zs


_KIND_ZONE = {"earthwork_entry": "earthwork", "material_load": "material-load", "material_destination": "target-",
              "inspection": "inspect", "waiting": "waiting"}


def clearance_map(truth: GroundTruth) -> np.ndarray:
    """Distance [m] from each cell centre to the nearest true obstacle / keep-out cell or the field edge."""
    import cv2

    g = truth.base
    hard = truth.occupied | g.keepout
    d = cv2.distanceTransform((~hard).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * g.cfg.resolution_m
    d = np.where(hard.any(), d, np.inf)
    return np.minimum(d, g._edge_distance())


def _goal_point(rng, grid: NavGrid, zone: dict, kind: str, taken: list, clear: np.ndarray | None = None,
                min_clear: float = 0.0) -> tuple[float, float] | None:
    s = parse_blueprint_shape(zone["shape"])
    m = grid.shape_mask(s) & (grid.classes == CLS_FREE)
    if clear is not None:
        m &= clear >= min_clear
    if kind == "earthwork_entry":  # entry point = free cell on the zone border
        import cv2

        inner = cv2.erode(m.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        m = m & ~inner if (m & ~inner).any() else m
    cells = np.argwhere(m)
    rng.shuffle(cells)
    for iy, ix in cells[:200]:
        p = grid.cell_to_world(int(iy), int(ix))
        if all(math.dist(p, q) >= 0.35 for q in taken):
            return p
    return None


def generate_mission(seed: int, cfg: MissionConfig | None = None, robot_ids=ROBOT_IDS) -> Mission:
    cfg = cfg or MissionConfig()
    rng = np.random.default_rng(seed)
    rejects = {"invalid_placement": 0, "unreachable_goal": 0, "too_close": 0, "no_goal_point": 0}
    ids = list(robot_ids[: cfg.n_robots])
    for attempt in range(cfg.max_tries):
        size = float(rng.choice(cfg.sizes_m))
        obstacles = [{"obstacle_id": f"obs-{i + 1}", "kind": "static", "shape": _rand_shape(rng, cfg, size)}
                     for i in range(int(rng.integers(cfg.n_obstacles[0], cfg.n_obstacles[1] + 1)))]
        hidden = {f"hidden-{i + 1}": _rand_shape(rng, cfg, size)
                  for i in range(int(rng.integers(cfg.n_hidden[0], cfg.n_hidden[1] + 1)))}
        bp = {"schema_version": "site-blueprint.v1", "blueprint_id": f"bp-sim-{seed}", "map_id": f"sim-{seed}",
              "map_version": 1, "timestamp": "2026-11-18T00:00:00.000Z",
              "coordinate_frame": {"frame_id": "map", "origin": "bottom_left", "x_axis": "right", "y_axis": "up",
                                   "units": "m"},
              "width_m": size, "height_m": size, "zones": _zones(rng, size), "obstacles": obstacles}
        try:
            truth = GroundTruth(NavGrid(parse_blueprint(bp)), {k: parse_blueprint_shape(v) for k, v in hidden.items()})
            starts = place_robots(truth, ids, seed=int(rng.integers(1 << 30)))
        except ValueError:
            rejects["invalid_placement"] += 1
            continue
        tg = truth.planning_grid()
        clear = clearance_map(truth)
        goals, taken, bad = {}, [], None
        for rid in ids:
            kind = GOAL_KINDS[int(rng.integers(len(GOAL_KINDS)))]
            zs = [z for z in bp["zones"] if z["zone_id"].startswith(_KIND_ZONE[kind])]
            z = zs[int(rng.integers(len(zs)))]
            p = _goal_point(rng, tg, z, kind, taken + [s[:2] for s in starts.values()], clear, cfg.goal_clearance_m)
            if p is None:
                bad = "no_goal_point"
                break
            if math.dist(p, starts[rid][:2]) < cfg.min_start_goal_m:
                bad = "too_close"
                break
            if not plan_on_grid(tg, starts[rid][:2], p).ok:
                bad = "unreachable_goal"
                break
            goals[rid] = {"x_m": round(p[0], 3), "y_m": round(p[1], 3), "kind": kind, "zone_id": z["zone_id"]}
            taken.append(p)
        if not bad and cfg.min_crossings and _crossings(starts, goals) < cfg.min_crossings:
            bad = "too_few_crossings"
        if bad:
            rejects[bad] = rejects.get(bad, 0) + 1
            continue
        bp["robot_starts"] = [{"robot_id": r, "x_m": s[0], "y_m": s[1], "heading_rad": s[2]} for r, s in starts.items()]
        return Mission(f"sim-{seed}", seed, bp, hidden, starts, goals,
                       {"status": "ok", "attempts": attempt + 1, "rejects": rejects, "size_m": size,
                        "n_obstacles": len(obstacles), "n_hidden": len(hidden)})
    raise ValueError(f"no valid mission for seed {seed} after {cfg.max_tries} tries: {rejects}")


def _seg_cross(p1, p2, q1, q2) -> bool:
    def o(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    return (o(p1, p2, q1) * o(p1, p2, q2) < 0) and (o(q1, q2, p1) * o(q1, q2, p2) < 0)


def _crossings(starts: dict, goals: dict) -> int:
    ids = sorted(goals)
    seg = {r: (starts[r][:2], (goals[r]["x_m"], goals[r]["y_m"])) for r in ids}
    return sum(_seg_cross(*seg[a], *seg[b]) for i, a in enumerate(ids) for b in ids[i + 1:])


def demo_mission(n_robots: int = 4) -> Mission:
    """The site-demo blueprint (never used for training) + the hidden box of the 11-18 scenarios."""
    from .scenarios import BOX

    bp = json.loads((SVC / "config" / "blueprints" / "site-demo.v1.json").read_text(encoding="utf-8"))
    starts = {s["robot_id"]: (s["x_m"], s["y_m"], s["heading_rad"]) for s in bp["robot_starts"]}
    goals = {"mechdog-01": (0.5, 2.6, "material_destination", "A"), "mechdog-02": (1.5, 2.6, "material_destination", "B"),
             "mechdog-03": (2.5, 2.6, "material_destination", "C"), "mechdog-04": (1.0, 1.0, "earthwork_entry", "earthwork")}
    ids = sorted(starts)[:n_robots]
    return Mission("site-demo", None, bp, {"box-1": dict(BOX)}, {r: starts[r] for r in ids},
                   {r: {"x_m": goals[r][0], "y_m": goals[r][1], "kind": goals[r][2], "zone_id": goals[r][3]} for r in ids},
                   {"status": "ok", "note": "site-demo blueprint, hand-placed goals"})

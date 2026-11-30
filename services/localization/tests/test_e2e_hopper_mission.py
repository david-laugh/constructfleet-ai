"""Level 3 end-to-end (SIMULATION of motion only), opt-in: needs an isolated MQTT broker.

    DG_E2E_BROKER=127.0.0.1:18832 python -m pytest tests/test_e2e_hopper_mission.py

Real code over a real MQTT broker:
  dashboard contract  site/blueprint (hopper-only map) + site/order start
  coordinator         services/coordinator/sim/process_live.LiveEngine (process_flow FSM incl. P7 hopper states)
  live fleet          localization.nav.live_fleet (SharedWorldModel + WorldModelNode, A*, PathFollower,
                      robot-pose / local-observation / navigation-status, task topic)
Simulated: robot motion + pose (SimRobot / SimPose) and the hopper task RESULT (a fake handler, marked simulated).
Never point this at the robot broker (172.30.1.70:1885): robot names would collide with the real robots.
"""
from __future__ import annotations

import json
import math
import os
import sys
import threading
import time
from pathlib import Path

import pytest

BROKER = os.environ.get("DG_E2E_BROKER")
pytestmark = pytest.mark.skipif(not BROKER, reason="set DG_E2E_BROKER=host:port (isolated broker) to run")
COORD = Path(__file__).resolve().parents[2] / "coordinator" / "sim"


def blueprint(hopper=(1.2, 1.5, 90.0), size=(2.4, 2.0)):
    return {"schema_version": "site-blueprint.v1", "blueprint_id": "e2e-map@v1", "map_id": "e2e-map", "map_version": 1,
            "timestamp": "2026-11-30T00:00:00.000Z", "width_m": size[0], "height_m": size[1],
            "zones": [], "obstacles": [], "materials": [], "storages": [],
            "hoppers": [{"hopper_id": "hopper-01", "name": "호퍼", "x_m": hopper[0], "y_m": hopper[1],
                         "heading_deg": hopper[2], "width_m": 0.38}]}


@pytest.mark.parametrize("bp_kw", [{}, {"hopper": (1.7, 1.9, 180.0), "size": (3.0, 2.7)}],
                         ids=["sample-size-map", "300x270-map"])
def test_hopper_mission_end_to_end(bp_kw):
    host, port = BROKER.split(":")
    port = int(port)
    assert port != 1885, "never the robot broker"
    sys.path.insert(0, str(COORD))
    import process_flow as pf
    from process_live import LiveEngine, LiveLink

    from localization.nav import messages as M
    from localization.nav.live_fleet import LiveFleet
    from localization.nav.mqtt_node import PahoTransport
    from tests_support_live import SimPose, TrailSim

    bp = blueprint(**bp_kw)
    W, H = bp["width_m"], bp["height_m"]
    starts = {"mechdog-01": (0.4, 0.4, math.pi / 2), "mechdog-02": (W - 0.4, 0.4, math.pi / 2)}
    sims = {rid: TrailSim(*p, fwd_gain=1.0, turn_gain=1.0) for rid, p in starts.items()}
    tasks = []

    def fake_hopper(robot, task, progress, abort):
        progress(phase="STAGING_APPROACH")
        tasks.append((robot.robot_id, task))
        return {"status": "done", "actuation": "unverified", "simulated": True}

    tag = f"{time.time_ns() % 10**8}"
    parts = {rid: {"actuator": sims[rid], "poses": SimPose(sims[rid], time.time),
                   "sonar_reader": lambda: None, "task_handlers": {"hopper": fake_hopper}} for rid in starts}
    fleet = LiveFleet.build(lambda cid: PahoTransport(host, port, client_id=f"{cid}-{tag}"), parts)
    ops = PahoTransport(host, port, client_id=f"e2e-ops-{tag}")
    ops.publish(M.T_BLUEPRINT, json.dumps(bp), 1, True)
    time.sleep(0.5)
    for r in fleet.robots.values():
        r.publish_pose()
    link = LiveLink(host, port, list(starts), client_id=f"e2e-coord-{tag}")
    old_field = pf.FIELD_M
    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 5 and not all(link.fresh(r) for r in starts):
            for r in fleet.robots.values():
                r.publish_pose()
            time.sleep(0.2)
        assert all(link.fresh(r) for r in starts), "coordinator does not see the robots' poses"
        eng = LiveEngine("normal", 1, verbose=False, fleet=link, wait_orders=True)
        out = {}
        th = threading.Thread(target=lambda: out.update(eng.run()), daemon=True)
        th.start()
        time.sleep(1.0)
        ops.publish("dogistics/site/order", json.dumps({"schema_version": "site-order.v1", "order": "start",
                                                        "source": "test", "blueprint_id": bp["blueprint_id"]}), 1)
        th.join(timeout=180)
        assert not th.is_alive(), f"mission did not finish (state {eng.state})"
        assert out["status"] == "done", (out["status"], out["end_state"], out.get("warnings"), eng.nav_log)
        for s in ("P7-01", "P7-02", "P7-03", "P7-04", "P7-05", "P6-02b"):
            assert s in eng.visits, s
        assert "P2-02" not in eng.visits                            # hopper-only mission: no earthwork
        arrived = {d["robot"]: d["status"] for d in eng.nav_log if d["state"] == "P7-03"}
        assert set(arrived.values()) == {"arrived"}, eng.nav_log
        h = pf.hopper_site({"x": bp["hoppers"][0]["x_m"], "y": bp["hoppers"][0]["y_m"],
                            "heading_deg": bp["hoppers"][0]["heading_deg"]})
        lab = tasks[0][0]
        sp = tasks[0][1]["spotter_id"]
        assert lab != sp
        assert math.hypot(sims[lab].x - h["staging"][0], sims[lab].y - h["staging"][1]) <= 0.15
        assert math.hypot(sims[sp].x - h["spotter"][0], sims[sp].y - h["spotter"][1]) <= 0.15
        # shared world model received both robots' real-contract observations
        for rid in starts:
            assert fleet.world.robots[rid].observations_accepted > 0
    finally:
        pf.FIELD_M = old_field
        link.c.loop_stop()
        link.c.disconnect()
        ops.publish(M.T_BLUEPRINT, b"", 1, True)

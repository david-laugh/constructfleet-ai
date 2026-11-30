"""Distributed release, in-process end to end: real AI gateway (FastAPI/uvicorn) <-WSS-> real Bridge uplink
(websockets), fake camera relay, fake robot link, in-memory MQTT buses. Nothing here can reach a real robot."""
import asyncio
import json
import socket
import threading
import time
from types import SimpleNamespace

import pytest
import requests

pytest.importorskip("websockets")
import uvicorn  # noqa: E402

from localization.remote.actuator import RemoteActuator  # noqa: E402
from localization.remote.gateway import Gateway, create_app  # noqa: E402
from localization.remote.protocol import iso, topic_match  # noqa: E402
from localization.remote.uplink import Uplink  # noqa: E402

JPEG = b"\xff\xd8" + b"JPEG-PAYLOAD-" * 50 + b"\xff\xd9"


class Bus:
    """In-memory broker client: subscriptions by MQTT pattern; publish() records and loops back to itself."""

    def __init__(self):
        self.on_message, self.subs, self.sent = None, [], []

    def subscribe(self, topic, qos=0):
        self.subs.append(topic)

    def publish(self, topic, payload, qos=0, retain=False):
        self.sent.append((topic, payload if isinstance(payload, str) else payload.decode()))

    def inject(self, topic, payload, retain=False):
        if self.on_message and any(topic_match(s, topic) for s in self.subs):
            self.on_message(topic, payload.encode() if isinstance(payload, str) else payload, retain)


class SpyLink:
    def __init__(self):
        self.calls = []

    def move_forward(self, s, ms):
        self.calls.append(("F", ms))
        return SimpleNamespace(status="completed", reason="done", yaw_deg=0.0)

    def move_backward(self, s, ms):
        self.calls.append(("B", ms))
        return SimpleNamespace(status="completed", reason="done")

    def turn_left(self, d):
        self.calls.append(("L", d))
        return SimpleNamespace(status="completed", reason="target", yaw_deg=d)

    def turn_right(self, d):
        self.calls.append(("R", d))
        return SimpleNamespace(status="completed", reason="target", yaw_deg=-d)

    def stop(self):
        self.calls.append(("STOP",))
        return True


def _port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def fake_camera(url, stop):
    while not stop.is_set():
        yield JPEG, time.time()
        time.sleep(0.1)


@pytest.fixture(scope="module")
def link():
    port = _port()
    ai_bus, site_bus = Bus(), Bus()
    gw = Gateway("test-token", ai_bus, "constructfleet-demo-site-v1", 3, proposal_timeout_s=5.0)
    srv = uvicorn.Server(uvicorn.Config(create_app(gw), host="127.0.0.1", port=port, log_level="error"))
    threading.Thread(target=srv.run, daemon=True).start()
    for _ in range(100):
        if srv.started:
            break
        time.sleep(0.05)
    spy = {"mechdog-01": SpyLink(), "mechdog-02": SpyLink()}
    up = Uplink(f"ws://127.0.0.1:{port}/bridge", "test-token", ["mechdog-01", "mechdog-02"], "http://relay",
                site_bus, "constructfleet-demo-site-v1", 3, lambda r: spy[r], camera_reader=fake_camera)
    th = threading.Thread(target=lambda: asyncio.run(up.run()), daemon=True)
    th.start()
    for _ in range(100):
        if up.connected and gw.ws is not None:
            break
        time.sleep(0.05)
    assert up.connected
    yield SimpleNamespace(gw=gw, up=up, ai=ai_bus, site=site_bus, spy=spy, base=f"http://127.0.0.1:{port}")
    up.stop_evt.set()
    srv.should_exit = True


def _wait(cond, s=3.0):
    t = time.time() + s
    while time.time() < t:
        if cond():
            return True
        time.sleep(0.05)
    return False


def test_camera_frames_reach_the_ai_side_unchanged(link):
    assert _wait(lambda: link.gw.cams.get("mechdog-01") and link.gw.cams["mechdog-01"].frames >= 3)
    st = requests.get(link.base + "/status", timeout=3).json()
    assert st["cameras"]["mechdog-01"]["state"] == "connected" and st["bridge"]["connected"]
    with requests.get(link.base + "/mechdog-01/stream", stream=True, timeout=5) as r:
        buf = b""
        for chunk in r.iter_content(4096):
            buf += chunk
            if buf.count(b"\xff\xd9") >= 1:
                break
    i, j = buf.find(b"\xff\xd8"), buf.find(b"\xff\xd9")
    assert buf[i:j + 2] == JPEG                                   # byte-identical: no re-encoding on the way


def test_topic_relay_whitelist_and_no_remote_motion_commands(link):
    link.site.inject("dogistics/robots/mechdog-01/telemetry", json.dumps({"sonar_cm": 41.0}))
    assert _wait(lambda: ("dogistics/robots/mechdog-01/telemetry", json.dumps({"sonar_cm": 41.0})) in link.ai.sent)
    link.ai.inject("dogistics/robots/mechdog-01/command", json.dumps({"action": "FORWARD", "parameters": {}}))
    link.ai.inject("dogistics/robots/mechdog-01/command", json.dumps({"action": "EMERGENCY_STOP"}))
    assert _wait(lambda: any(t.endswith("/command") and "EMERGENCY_STOP" in p for t, p in link.site.sent))
    assert not any(t.endswith("/command") and '"FORWARD"' in p for t, p in link.site.sent)   # motion never relayed


def _pose(x=0.82, y=0.86, std=0.04):
    return json.dumps({"schema_version": "robot-pose.v1", "robot_id": "mechdog-01", "timestamp": iso(),
                       "x_m": x, "y_m": y, "heading_rad": 3.08, "uncertainty": {"position_std_m": std},
                       "localization_status": "localized", "tracking_status": "tracking"})


def test_proposal_through_the_gate_and_back(link):
    link.ai.inject("dogistics/mission/state", json.dumps({"stage": "NAVIGATING"}))
    link.ai.inject("dogistics/robots/mechdog-01/pose", _pose())
    assert _wait(lambda: link.up.gate.fsm_state == "NAVIGATING" and link.up.gate.robots["mechdog-01"].pose_valid)
    sample = SimpleNamespace(x_m=0.82, y_m=0.86, yaw_rad=3.08, stamp=time.time())
    act = RemoteActuator(link.base, "mechdog-01", pose_fn=lambda: sample, fsm_fn=lambda: "NAVIGATING",
                         map_id="constructfleet-demo-site-v1", map_version=3)
    r = act.move_forward(50, 1100)
    assert r.status == "completed" and link.spy["mechdog-01"].calls[-1] == ("F", 1100)
    assert act.last["rtt_s"] < 3.0
    # a proposal computed for another FSM state is refused at the Bridge: the robot gets nothing
    n = len(link.spy["mechdog-01"].calls)
    bad = RemoteActuator(link.base, "mechdog-01", pose_fn=lambda: sample, fsm_fn=lambda: "P7-04",
                         map_id="constructfleet-demo-site-v1", map_version=3)
    r = bad.turn_left(30)
    assert r.status == "rejected" and "FSM state mismatch" in r.reason and len(link.spy["mechdog-01"].calls) == n
    # wrong map version -> refused
    r = RemoteActuator(link.base, "mechdog-01", pose_fn=lambda: sample, fsm_fn=lambda: "NAVIGATING",
                       map_id="constructfleet-demo-site-v1", map_version=2).turn_left(15)
    assert r.status == "rejected" and "map mismatch" in r.reason
    # robot 2 has no pose at the Bridge -> refused
    r = RemoteActuator(link.base, "mechdog-02", pose_fn=lambda: sample, fsm_fn=lambda: "NAVIGATING",
                       map_id="constructfleet-demo-site-v1", map_version=3).move_forward(50, 1100)
    assert r.status == "rejected" and link.spy["mechdog-02"].calls == []


def test_link_loss_stops_robots_that_moved(link):
    link.up.on_link_lost("test")
    assert link.spy["mechdog-01"].calls[-1] == ("STOP",)          # moved in the previous test
    assert link.spy["mechdog-02"].calls == []                     # never moved: nothing sent
    m = link.up.metrics()
    assert m["counts"]["accepted"] >= 1 and m["counts"]["rejected"] >= 3 and m["rtt_ms"]["n"] >= 0

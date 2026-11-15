"""가짜 perception (차기 시험용): 공이 멀리서 점점 다가옴(로봇이 forward 하면 가까워짐).
로봇이 run_preset_action(차기)을 받으면 공이 다시 멀리 (화면 위쪽, 약간 옆) 로 간다.
사용: python -I fake_perception_kick.py <port> <seconds>
"""
import json
import random
import sys
import time
from datetime import datetime, timezone

import paho.mqtt.client as mqtt

port, SECS = int(sys.argv[1]), float(sys.argv[2])
robot = "mechdog-01"
random.seed(1)
state = {"dist": 1.0, "cx": 100.0}   # dist 1 = 멀리, 0 = 코 앞


def now():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def on_cmd(c, u, m):
    cmd = json.loads(m.payload)
    act = cmd.get("action")
    if act == "move":
        state["dist"] = max(0.0, state["dist"] - cmd["parameters"]["distance_m"] * 0.8)
    elif act == "turn":   # 왼쪽 회전 → 공이 화면 오른쪽으로
        state["cx"] += cmd["parameters"]["angle_rad"] * 57.3 * 4
    elif act == "run_preset_action":
        state["dist"], state["cx"] = 1.0, random.choice([90.0, 230.0])
        print("kick -> ball far, cx", state["cx"], flush=True)


c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="fake-perception-kick")
c.on_message = on_cmd
c.connect("127.0.0.1", port)
c.subscribe(f"dogistics/v1/robots/{robot}/command", 1)
c.loop_start()
time.sleep(1.5)
i, t_end = 0, time.time() + SECS
while time.time() < t_end:
    recv = now()
    time.sleep(0.07)
    done = now()
    fid = f"{robot}-frame-{i:06d}"
    d = state["dist"]
    w = 25 + 60 * (1 - d)
    bottom = 120 + 125 * (1 - d)          # d=0 → 245/240 (화면 아래 닿음)
    if random.random() > 0.08:            # 8% 놓침
        det = {"schema_version": "object-detection.v1", "detection_id": f"det-{fid}-0", "robot_id": robot,
               "frame_id": fid, "timestamp": recv, "timestamp_source": "server_receive", "object_class": "ball",
               "bounding_box": {"x_px": state["cx"] - w / 2, "y_px": max(0, bottom - w), "width_px": w,
                                "height_px": min(w, 240 - max(0, bottom - w))},
               "image_size": {"width_px": 320, "height_px": 240}, "confidence": 0.8, "map_position": None,
               "detector_id": "fake"}
        c.publish(f"dogistics/v1/robots/{robot}/detections", json.dumps(det), qos=1)
    c.publish("dogistics/v1/metrics/pipeline-timing", json.dumps({
        "schema_version": "pipeline-timing.v1", "trace_id": f"s-{fid}", "session_id": "s", "robot_id": robot,
        "frame_id": fid, "command_id": None, "capture_timestamp": None, "receive_timestamp": recv,
        "perception_completed_timestamp": done, "decision_completed_timestamp": None,
        "command_sent_timestamp": None, "robot_response_timestamp": None, "robot_response_kind": None,
        "end_to_end_latency_ms": None}), qos=0)
    i += 1
    time.sleep(0.03)
c.loop_stop()
print("fake perception done", i)

"""가짜 perception: ball_bench.py --mqtt-host 와 같은 형식으로 10 fps 발행.
공이 화면 왼쪽에서 시작 → 가운데로 → 점점 커지며 화면 아래로 내려옴. 중간에 몇 프레임 공 없음.
사용: python -I fake_perception.py <port> [frames]
"""
import json
import sys
import time
from datetime import datetime, timezone

import paho.mqtt.client as mqtt

port = int(sys.argv[1])
N = int(sys.argv[2]) if len(sys.argv) > 2 else 80
robot = "mechdog-01"


def now():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="fake-perception")
c.connect("127.0.0.1", port)
c.loop_start()
time.sleep(1.5)  # coordinator 가 구독할 시간
for i in range(N):
    recv = now()
    time.sleep(0.07)  # 인식 시간 흉내
    done = now()
    fid = f"{robot}-frame-{i:06d}"
    p = i / N
    if not (20 <= i < 23):  # 3 프레임 공 없음
        w = 30 + 60 * p
        cx = 60 + 100 * min(1, p * 3)          # 왼쪽 → 가운데
        bottom = 140 + 105 * p                  # 점점 아래로
        d = {"schema_version": "object-detection.v1", "detection_id": f"det-{fid}-0", "robot_id": robot,
             "frame_id": fid, "timestamp": recv, "timestamp_source": "server_receive", "object_class": "ball",
             "bounding_box": {"x_px": cx - w / 2, "y_px": max(0, bottom - w), "width_px": w, "height_px": w},
             "image_size": {"width_px": 320, "height_px": 240}, "confidence": 0.8, "map_position": None,
             "detector_id": "fake"}
        c.publish(f"dogistics/v1/robots/{robot}/detections", json.dumps(d), qos=1)
    c.publish("dogistics/v1/metrics/pipeline-timing", json.dumps({
        "schema_version": "pipeline-timing.v1", "trace_id": f"s-{fid}", "session_id": "s", "robot_id": robot,
        "frame_id": fid, "command_id": None, "capture_timestamp": None, "receive_timestamp": recv,
        "perception_completed_timestamp": done, "decision_completed_timestamp": None,
        "command_sent_timestamp": None, "robot_response_timestamp": None, "robot_response_kind": None,
        "end_to_end_latency_ms": None}), qos=0)
    time.sleep(0.03)
time.sleep(0.5)
c.loop_stop()
print("fake perception done", N)

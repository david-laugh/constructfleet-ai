"""P0-1 공(ball) 검출 성능 측정 도구.

MechDog 비전 모듈(ESP32-S3 CameraWebServer)의 MJPEG 영상을 PC 에서 받아 공을 검출하고,
조건(거리·가림·조명)별 검출률을 기록한다. 카메라 펌웨어와 `/control` 엔드포인트는 건드리지 않는다.

검출기(--detector):
  yolo  : 사전학습 YOLO26n (COCO 'sports ball'). 학습 없이 바로 사용, 색·크기 무관 (기본값).
  color : HSV 색상 기준선. 모델 없이 바로 쓸 수 있다 (비교 기준).
  onnx  : Edge Impulse FOMO 모델(.onnx, Dashboard 에서 다운로드). Windows 에서 동작.
  eim   : Edge Impulse Linux 실행 파일(.eim). Linux/WSL/Docker 전용, 모델 종류 무관.

사용 예:
  # 1) 데이터 수집 (Edge Impulse 학습용 프레임 저장, 검출 없음)
  python ball_bench.py capture --frames 200 --out data/vision/dataset

  # 2) 측정 세션 1회 = 한 조건 (예: 거리 1.0 m, 가림 0 %, 공 있음). 기본 검출기 = 사전학습 YOLO26n
  python ball_bench.py run --session d100-o0 --distance-m 1.0 --occlusion 0 --frames 100 --show

  # 공 없는 장면에서 오검출 확인
  python ball_bench.py run --session empty --no-ball --frames 100

  # 3) 세션 전체 요약 (보고서에 붙일 Markdown 표)
  python ball_bench.py summary --out data/vision
"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np
import requests

DEFAULT_URL = "http://192.168.5.1:81/stream"


# ---------------------------------------------------------------- 영상 수신

def iter_mjpeg(url: str, timeout: float = 5.0):
    """MJPEG 스트림에서 (receive_utc, jpeg_bytes) 를 순서대로 돌려준다. 파일/폴더 경로도 받는다."""
    path = Path(url)
    if path.exists():
        files = sorted(path.glob("*.jpg")) if path.is_dir() else [path]
        for f in files:
            yield utc_now(), f.read_bytes()
        return
    with requests.get(url, stream=True, timeout=timeout) as r:
        r.raise_for_status()
        buf = b""
        for chunk in r.iter_content(chunk_size=4096):
            buf += chunk
            while True:
                a = buf.find(b"\xff\xd8")
                b = buf.find(b"\xff\xd9", a + 2)
                if a < 0 or b < 0:
                    break
                yield utc_now(), buf[a:b + 2]
                buf = buf[b + 2:]
            if len(buf) > 4 * 1024 * 1024:
                buf = b""


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


# ---------------------------------------------------------------- 검출기
# 모든 검출기는 BGR 이미지를 받아 [(x, y, w, h, confidence), ...] (원본 픽셀 좌표) 를 돌려준다.

class ColorDetector:
    """HSV 범위 + 원형도. 공 색상이 정해지면 --hsv 로 범위를 바꾼다 (기본: 빨강 계열)."""

    def __init__(self, hsv: str | None, min_area: int = 30):
        if hsv:
            v = [int(x) for x in hsv.split(",")]
            self.ranges = [(np.array(v[:3]), np.array(v[3:]))]
        else:  # 빨강은 Hue 가 0 근처와 180 근처로 나뉜다
            self.ranges = [(np.array([0, 120, 70]), np.array([10, 255, 255])),
                           (np.array([170, 120, 70]), np.array([180, 255, 255]))]
        self.min_area = min_area

    def __call__(self, img):
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = sum(cv2.inRange(hsv, lo, hi) for lo, hi in self.ranges).clip(0, 255).astype(np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        out = []
        for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
            area = cv2.contourArea(c)
            if area < self.min_area:
                continue
            perim = cv2.arcLength(c, True)
            circularity = 4 * np.pi * area / (perim * perim) if perim else 0
            x, y, w, h = cv2.boundingRect(c)
            out.append((x, y, w, h, round(float(min(1.0, circularity)), 3)))
        return [d for d in out if d[4] >= 0.5]


class FomoOnnxDetector:
    """Edge Impulse FOMO (.onnx). 출력 = [1, H/8, W/8, 1+클래스] 확률 격자, 0번은 배경."""

    def __init__(self, model: str, threshold: float, class_index: int = 1):
        import onnxruntime as ort
        self.sess = ort.InferenceSession(model, providers=["CPUExecutionProvider"])
        inp = self.sess.get_inputs()[0]
        self.input_name = inp.name
        shape = inp.shape  # NHWC: [1, H, W, C] 또는 NCHW: [1, C, H, W]
        self.nchw = shape[1] in (1, 3)
        self.h, self.w, self.c = (shape[2], shape[3], shape[1]) if self.nchw else (shape[1], shape[2], shape[3])
        self.threshold = threshold
        self.class_index = class_index

    def __call__(self, img):
        H, W = img.shape[:2]
        x = cv2.resize(img, (self.w, self.h))  # Edge Impulse 기본 resize 모드(squash)와 같다
        x = cv2.cvtColor(x, cv2.COLOR_BGR2GRAY)[..., None] if self.c == 1 else cv2.cvtColor(x, cv2.COLOR_BGR2RGB)
        x = x.astype(np.float32)[None] / 255.0
        if self.nchw:
            x = x.transpose(0, 3, 1, 2)
        grid = self.sess.run(None, {self.input_name: x})[0][0]  # [gh, gw, classes]
        if grid.shape[0] in (2, 3, 4) and grid.shape[-1] > 4:  # 채널 우선 출력이면 뒤로 돌린다
            grid = grid.transpose(1, 2, 0)
        prob = grid[..., self.class_index]
        mask = (prob >= self.threshold).astype(np.uint8)
        gh, gw = prob.shape
        sx, sy = W / gw, H / gh
        out = []
        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        for i in range(1, n):  # 붙어 있는 셀은 공 하나로 합친다
            x0, y0, w, h, _ = stats[i]
            conf = float(prob[labels == i].max())
            out.append((int(x0 * sx), int(y0 * sy), int(w * sx), int(h * sy), round(conf, 3)))
        return out


class EimDetector:
    """Edge Impulse Linux runner (.eim). `pip install edge_impulse_linux` 필요, Windows 미지원."""

    def __init__(self, model: str, threshold: float):
        from edge_impulse_linux.image import ImageImpulseRunner
        self.runner = ImageImpulseRunner(str(Path(model).resolve()))
        self.runner.init()
        self.threshold = threshold

    def __call__(self, img):
        H, W = img.shape[:2]
        rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        features, cropped = self.runner.get_features_from_image_auto_studio_settings(rgb)
        res = self.runner.classify(features)["result"]
        ch, cw = cropped.shape[:2]
        sx, sy = W / cw, H / ch
        return [(int(b["x"] * sx), int(b["y"] * sy), int(b["width"] * sx), int(b["height"] * sy),
                 round(float(b["value"]), 3))
                for b in res.get("bounding_boxes", []) if b["value"] >= self.threshold]


class YoloDetector:
    """사전학습 Ultralytics YOLO (.pt 또는 export 한 .onnx). 추가 학습 없이 바로 쓴다.

    COCO 32번 'sports ball' 은 색·크기가 아니라 모양(둥근 윤곽·질감) 특징으로 학습된 클래스라
    공 색상이 정해지지 않아도 된다. `pip install ultralytics` 필요.
    """

    def __init__(self, model: str, threshold: float, classes: str, imgsz: int):
        from ultralytics import YOLO
        self.model = YOLO(model, task="detect")
        self.classes = [int(c) for c in classes.split(",")]
        self.threshold = threshold
        self.imgsz = imgsz
        self(np.zeros((240, 320, 3), np.uint8))  # 첫 추론(수 초)이 처리 지연 통계에 섞이지 않게 미리 실행

    def __call__(self, img):
        # agnostic_nms: 같은 공에 'sports ball' 과 'orange' 박스가 겹쳐 나오면 하나로 합친다
        r = self.model(img, conf=self.threshold, classes=self.classes, imgsz=self.imgsz,
                       agnostic_nms=True, verbose=False)[0]
        out = []
        for (x1, y1, x2, y2), conf in zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist()):
            out.append((int(x1), int(y1), int(x2 - x1), int(y2 - y1), round(conf, 3)))
        return out


def make_detector(args):
    if args.detector == "color":
        return ColorDetector(args.hsv)
    if args.detector == "yolo":
        return YoloDetector(args.model, args.threshold, args.classes, args.imgsz)
    if args.detector == "onnx":
        return FomoOnnxDetector(args.model, args.threshold)
    return EimDetector(args.model, args.threshold)


# ---------------------------------------------------------------- 명령

def cmd_capture(args):
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    n = 0
    for _, jpg in iter_mjpeg(args.url):
        n += 1
        if n % args.every:
            continue
        (out / f"{args.prefix}-{int(time.time() * 1000)}.jpg").write_bytes(jpg)
        print(f"\rsaved {n // args.every}/{args.frames}", end="")
        if n // args.every >= args.frames:
            break
    print(f"\n-> {out}")


class MqttPublisher:
    """검출 결과를 MQTT 로 보낸다 (blueprints/current/interfaces.md §4).

    - 공 1개마다 ObjectDetection → `{prefix}/robots/{robot_id}/detections` (QoS 1)
    - 프레임마다 PipelineTiming(수신·인식 완료 시각) → `{prefix}/metrics/pipeline-timing` (QoS 0)
      공이 없는 프레임도 보내므로, 받는 쪽은 "이 프레임은 처리했고 공 없음"을 알 수 있다.
    """

    def __init__(self, args):
        try:
            import paho.mqtt.client as mqtt
        except ImportError:
            sys.exit("paho-mqtt 가 필요합니다:  pip install paho-mqtt")
        self.t_det = f"{args.mqtt_prefix}/robots/{args.robot_id}/detections"
        self.t_timing = f"{args.mqtt_prefix}/metrics/pipeline-timing"
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                                  client_id=f"perception-{args.robot_id}-{int(time.time())}")
        if args.mqtt_user:
            self.client.username_pw_set(args.mqtt_user, args.mqtt_pass)
        try:
            self.client.connect(args.mqtt_host, args.mqtt_port, keepalive=30)
        except OSError as e:
            sys.exit(f"MQTT 브로커 {args.mqtt_host}:{args.mqtt_port} 연결 실패: {e}")
        self.client.loop_start()
        print(f"MQTT -> {args.mqtt_host}:{args.mqtt_port}  {self.t_det} , {self.t_timing}")

    def publish(self, detections: list[dict], timing: dict):
        for d in detections:
            self.client.publish(self.t_det, json.dumps(d), qos=1)
        self.client.publish(self.t_timing, json.dumps(timing), qos=0)

    def close(self):
        time.sleep(0.2)  # QoS 1 전송 마무리
        self.client.loop_stop()
        self.client.disconnect()


def cmd_run(args):
    detect = make_detector(args)
    mqtt_pub = MqttPublisher(args) if args.mqtt_host else None
    sess_dir = Path(args.out) / args.session
    (sess_dir / "samples").mkdir(parents=True, exist_ok=True)
    conditions = {"ball_present": not args.no_ball, "ball_count": 0 if args.no_ball else args.balls,
                  "distance_m": args.distance_m,
                  "occlusion_pct": args.occlusion, "lighting": args.lighting,
                  "ball_color": args.ball_color, "obstacle": args.obstacle,
                  "robot_state": args.robot_state, "detector": args.detector,
                  "model": Path(args.model).name if args.detector != "color" else None}
    metrics_f = open(sess_dir / "vision-metrics.jsonl", "w", encoding="utf-8")
    det_f = open(sess_dir / "object-detection.jsonl", "w", encoding="utf-8")
    t_first = None
    for i, (recv, jpg) in enumerate(iter_mjpeg(args.url)):
        if 0 < args.frames <= i:
            break
        t_first = t_first or time.perf_counter()
        t0 = time.perf_counter()
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            continue
        dets = detect(img)
        done = utc_now()
        proc_ms = round((time.perf_counter() - t0) * 1000, 2)
        H, W = img.shape[:2]
        frame_id = f"{args.robot_id}-frame-{i:06d}"
        metrics_f.write(json.dumps({
            "schema_version": "vision-metrics.v1", "session_id": args.session, "robot_id": args.robot_id,
            "frame_id": frame_id, "capture_timestamp": None, "receive_timestamp": recv,
            "frame_width": W, "frame_height": H, "processing_latency_ms": proc_ms,
            "detection_count": len(dets), "dropped_frame_count": None,
            "transport_latency_ms": None, "clock_offset_uncertainty_ms": None,
            "conditions": conditions}, ensure_ascii=False) + "\n")
        det_msgs = [{
            "schema_version": "object-detection.v1", "detection_id": f"det-{args.session}-{frame_id}-{k}",
            "robot_id": args.robot_id, "frame_id": frame_id, "timestamp": recv,
            "timestamp_source": "server_receive", "object_class": "ball",
            "bounding_box": {"x_px": x, "y_px": y, "width_px": w, "height_px": h},
            "image_size": {"width_px": W, "height_px": H}, "confidence": conf,
            "map_position": None, "detector_id": args.detector} for k, (x, y, w, h, conf) in enumerate(dets)]
        for d in det_msgs:
            det_f.write(json.dumps(d) + "\n")
        if mqtt_pub:
            mqtt_pub.publish(det_msgs, {
                "schema_version": "pipeline-timing.v1", "trace_id": f"{args.session}-{frame_id}",
                "session_id": args.session, "robot_id": args.robot_id, "frame_id": frame_id,
                "command_id": None, "capture_timestamp": None, "receive_timestamp": recv,
                "perception_completed_timestamp": done, "decision_completed_timestamp": None,
                "command_sent_timestamp": None, "robot_response_timestamp": None,
                "robot_response_kind": None, "end_to_end_latency_ms": None,
                "stage_quality": {"capture": "unmeasured", "receive": "measured", "perception": "measured",
                                  "decision": "unmeasured", "command_sent": "unmeasured",
                                  "robot_response": "unmeasured"},
                "clock_offset_uncertainty_ms": None})
        if i % args.sample_every == 0:
            vis = img.copy()
            for x, y, w, h, conf in dets:
                cv2.rectangle(vis, (x, y), (x + w, y + h), (0, 255, 0), 1)
                cv2.putText(vis, f"{conf:.2f}", (x, max(10, y - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 0), 1)
            cv2.imwrite(str(sess_dir / "samples" / f"{i:06d}.jpg"), vis)
        if args.show:
            cv2.imshow("ball_bench", vis if i % args.sample_every == 0 else img)
            if cv2.waitKey(1) == 27:
                break
        print(f"\r{i + 1}/{args.frames or '∞'} det={len(dets)} {proc_ms} ms", end="")
    if mqtt_pub:
        mqtt_pub.close()
    metrics_f.close()
    det_f.close()
    elapsed = time.perf_counter() - t_first if t_first else 0
    s = summarize_session(sess_dir)
    s["receive_fps"] = round(s["frames"] / elapsed, 2) if elapsed else None
    (sess_dir / "summary.json").write_text(json.dumps(s, ensure_ascii=False, indent=2), encoding="utf-8")
    print("\n" + json.dumps(s, ensure_ascii=False, indent=2))


def summarize_session(sess_dir: Path) -> dict:
    rows = [json.loads(l) for l in open(sess_dir / "vision-metrics.jsonl", encoding="utf-8")]
    confs = [json.loads(l)["confidence"] for l in open(sess_dir / "object-detection.jsonl", encoding="utf-8")]
    cond = rows[0]["conditions"] if rows else {}
    hit = sum(1 for r in rows if r["detection_count"] > 0)
    lat = sorted(r["processing_latency_ms"] for r in rows)
    n = len(rows)
    k = cond.get("ball_count") or 1
    return {
        "session": sess_dir.name, "frames": n, **cond,
        # 공이 있으면 검출률(recall 근사), 없으면 오검출률(false positive rate)
        "detection_rate" if cond.get("ball_present", True) else "false_positive_rate":
            round(hit / n, 3) if n else None,
        # 공 여러 개를 놓았을 때: 프레임마다 min(검출 수, 공 수) / 공 수 의 평균
        "ball_recall": round(sum(min(r["detection_count"], k) for r in rows) / (k * n), 3)
            if n and cond.get("ball_present", True) else None,
        "multi_detection_frames": sum(1 for r in rows if r["detection_count"] > 1),
        "mean_confidence": round(statistics.mean(confs), 3) if confs else None,
        "proc_ms_p50": lat[n // 2] if n else None,
        "proc_ms_p95": lat[min(n - 1, int(n * 0.95))] if n else None,
    }


def cmd_summary(args):
    sessions = sorted(p for p in Path(args.out).iterdir() if (p / "vision-metrics.jsonl").exists())
    rows = []
    for p in sessions:
        s = summarize_session(p)
        old = p / "summary.json"
        if old.exists():
            s["receive_fps"] = json.loads(old.read_text(encoding="utf-8")).get("receive_fps")
        rows.append(s)
    print("| 세션 | 공 수 | 거리 (m) | 가림 (%) | 로봇 | 프레임 | 프레임 검출률 / 오검출률 | 공별 검출률 | 평균 conf | 처리 p50/p95 (ms) | 수신 fps |")
    print("|---|---|---|---|---|---|---|---|---|---|---|")
    for s in rows:
        rate = s.get("detection_rate", s.get("false_positive_rate"))
        present = s.get("ball_present", True)
        print(f"| {s['session']} | {(s.get('ball_count') or 1) if present else 0} | {s.get('distance_m')} | "
              f"{s.get('occlusion_pct')} | {s.get('robot_state')} | {s['frames']} | "
              f"{rate}{'' if present else ' (FP)'} | {s.get('ball_recall')} | {s['mean_confidence']} | "
              f"{s['proc_ms_p50']} / {s['proc_ms_p95']} | {s.get('receive_fps')} |")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    c = sub.add_parser("capture", help="학습용 프레임 저장")
    c.add_argument("--url", default=DEFAULT_URL)
    c.add_argument("--out", default="data/vision/dataset")
    c.add_argument("--frames", type=int, default=200)
    c.add_argument("--every", type=int, default=3, help="N 프레임마다 1장 저장 (비슷한 사진 줄이기)")
    c.add_argument("--prefix", default="ball")
    c.set_defaults(func=cmd_capture)

    r = sub.add_parser("run", help="조건 하나에 대한 측정 세션")
    r.add_argument("--url", default=DEFAULT_URL, help="MJPEG URL, 또는 jpg 폴더/파일 (오프라인 재평가)")
    r.add_argument("--detector", choices=["yolo", "color", "onnx", "eim"], default="yolo")
    r.add_argument("--model", default="yolo26n.pt")
    r.add_argument("--threshold", type=float, default=0.25)
    r.add_argument("--classes", default="32", help="yolo: 검출할 COCO 클래스 (32 = sports ball)")
    r.add_argument("--imgsz", type=int, default=320, help="yolo: 추론 크기 (카메라가 320x240)")
    r.add_argument("--hsv", help="color 검출기 범위 'hmin,smin,vmin,hmax,smax,vmax'")
    r.add_argument("--session", required=True)
    r.add_argument("--robot-id", default="mechdog-02")
    r.add_argument("--frames", type=int, default=100, help="0 = ESC 를 누를 때까지 계속")
    r.add_argument("--no-ball", action="store_true", help="공 없는 장면 (오검출 측정)")
    r.add_argument("--distance-m", type=float)
    r.add_argument("--occlusion", type=int, default=0, help="가림 비율 %% (0/25/50/75)")
    r.add_argument("--obstacle", help="앞 물체 설명 (예: box-30cm-front)")
    r.add_argument("--lighting", default="indoor_fluorescent")
    r.add_argument("--ball-color")
    r.add_argument("--balls", type=int, default=1, help="화면에 놓은 공 수 (공별 검출률 계산)")
    r.add_argument("--robot-state", default="standing", choices=["standing", "walking", "turning"])
    r.add_argument("--sample-every", type=int, default=10)
    r.add_argument("--show", action="store_true")
    r.add_argument("--out", default="data/vision")
    r.add_argument("--mqtt-host", help="지정하면 검출 결과를 MQTT 로 보낸다 (예: 127.0.0.1)")
    r.add_argument("--mqtt-port", type=int, default=1883)
    r.add_argument("--mqtt-prefix", default="dogistics/v1")
    r.add_argument("--mqtt-user")
    r.add_argument("--mqtt-pass")
    r.set_defaults(func=cmd_run)

    s = sub.add_parser("summary", help="세션 요약표 (Markdown)")
    s.add_argument("--out", default="data/vision")
    s.set_defaults(func=cmd_summary)

    args = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")  # Windows 콘솔에서 한글 표가 깨지지 않게
    args.func(args)


if __name__ == "__main__":
    main()

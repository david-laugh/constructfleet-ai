"""Edge Impulse 에서 학습한 FOMO 모델을 PC 에서 돌려 3클래스를 표시한다.

로봇 카메라 영상(또는 jpg 폴더·웹캠)을 받아 ball / container / doll 위치를 화면에 그린다.
Windows 에서는 .eim 이 안 돌아가므로 Edge Impulse Dashboard 의 "TensorFlow Lite (float32)" 를 받아
`pip install ai-edge-litert` 로 돌린다 (.onnx 도 가능).

  # 1) 로봇 없이 찍어 둔 사진으로 먼저 확인 (인터넷 그대로)
  python services/perception/src/fomo_live.py --model model.tflite --source data/vision/dataset/raw/mix-near
  # 2) 로봇 카메라에 적용 (카메라 AP 로 바꿨다가 끝나면 원래 Wi-Fi 로 돌아옴)
  python services/perception/src/fomo_live.py --model model.tflite --source robot

창: q = 그만, SPACE = 일시정지(사진 폴더일 때 다음 장), s = 현재 화면 저장.
FOMO 는 물체의 '중심'을 찾는 모델이라 박스 대신 중심점 + 대략 크기로 그린다.
"""
from __future__ import annotations

import argparse
import os
import sys
import tempfile
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from ball_bench import DEFAULT_URL  # noqa: E402
from dataset_tool import frames  # noqa: E402

COLORS = {"ball": (0, 200, 0), "container": (0, 160, 255), "doll": (255, 0, 200)}


class Fomo:
    """출력 = [1, H/8, W/8, 1+클래스] 확률 격자 (0번 = 배경). 클래스 순서는 Edge Impulse 라벨 알파벳순."""

    def __init__(self, model: str, labels: list[str], threshold: float, resize: str):
        if model.endswith(".tflite"):  # Dashboard 의 "TensorFlow Lite (float32)" — pip install ai-edge-litert
            from ai_edge_litert.interpreter import Interpreter
            self.tfl = Interpreter(model_path=model)
            self.tfl.allocate_tensors()
            d = self.tfl.get_input_details()[0]
            self.in_idx, self.out_idx = d["index"], self.tfl.get_output_details()[0]["index"]
            s = list(d["shape"])
        else:
            import onnxruntime as ort
            self.tfl = None
            self.sess = ort.InferenceSession(model, providers=["CPUExecutionProvider"])
            inp = self.sess.get_inputs()[0]
            self.name = inp.name
            s = inp.shape
        self.nchw = s[1] in (1, 3)
        self.h, self.w, self.c = (s[2], s[3], s[1]) if self.nchw else (s[1], s[2], s[3])
        self.labels, self.threshold, self.resize = labels, threshold, resize

    def prep(self, img):
        """Edge Impulse Image 블록과 같은 방식으로 크기를 맞춘다. (scale, pad_x, pad_y) 도 돌려준다."""
        H, W = img.shape[:2]
        if self.resize == "squash":
            return cv2.resize(img, (self.w, self.h)), (self.w / W, self.h / H), 0, 0
        s = (min if self.resize == "fit-long" else max)(self.w / W, self.h / H)
        nw, nh = round(W * s), round(H * s)
        r = cv2.resize(img, (nw, nh))
        if self.resize == "fit-long":  # 남는 곳은 검게 채움
            canvas = np.zeros((self.h, self.w, 3), np.uint8)
            px, py = (self.w - nw) // 2, (self.h - nh) // 2
            canvas[py:py + nh, px:px + nw] = r
            return canvas, (s, s), px, py
        px, py = (nw - self.w) // 2, (nh - self.h) // 2  # fit-short: 가운데를 잘라냄
        return r[py:py + self.h, px:px + self.w], (s, s), -px, -py

    def __call__(self, img):
        x, (sx, sy), px, py = self.prep(img)
        x = cv2.cvtColor(x, cv2.COLOR_BGR2GRAY)[..., None] if self.c == 1 else cv2.cvtColor(x, cv2.COLOR_BGR2RGB)
        x = x.astype(np.float32)[None] / 255.0
        if self.nchw:
            x = x.transpose(0, 3, 1, 2)
        if self.tfl is not None:
            self.tfl.set_tensor(self.in_idx, x)
            self.tfl.invoke()
            grid = self.tfl.get_tensor(self.out_idx)[0]
        else:
            grid = self.sess.run(None, {self.name: x})[0][0]
        k = len(self.labels) + 1
        if grid.shape[-1] != k and grid.shape[0] == k:  # 채널 우선 출력이면 뒤로 돌린다
            grid = grid.transpose(1, 2, 0)
        gh, gw = grid.shape[:2]
        cw, ch = self.w / gw, self.h / gh
        out = []
        for ci, name in enumerate(self.labels, start=1):
            prob = grid[..., ci]
            n, lab, stats, _ = cv2.connectedComponentsWithStats((prob >= self.threshold).astype(np.uint8), connectivity=8)
            for i in range(1, n):
                x0, y0, w, h, _ = stats[i]
                conf = float(prob[lab == i].max())
                # 모델 입력 좌표 → 원본 좌표
                bx, by = (x0 * cw - px) / sx, (y0 * ch - py) / sy
                out.append((int(bx), int(by), int(w * cw / sx), int(h * ch / sy), name, round(conf, 2)))
        return out


def draw(img, dets):
    for x, y, w, h, name, conf in dets:
        c = COLORS.get(name, (255, 255, 255))
        cv2.rectangle(img, (x, y), (x + w, y + h), c, 2)
        cv2.circle(img, (x + w // 2, y + h // 2), 3, c, -1)
        cv2.putText(img, f"{name} {conf:.2f}", (x, max(10, y - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, c, 1)
    counts = {k: sum(d[4] == k for d in dets) for k in COLORS}
    cv2.putText(img, "  ".join(f"{k}:{v}" for k, v in counts.items()), (4, img.shape[0] - 6),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)


def run(args, fomo, source):
    out = Path(args.out)
    is_folder = Path(source).is_dir()
    paused, n, t0, total = False, 0, time.time(), {k: 0 for k in COLORS}
    it = frames(source)
    img = None
    while True:
        if not paused or img is None:
            img = next(it, None)
            if img is None:
                break
            n += 1
            dets = fomo(img)
            for d in dets:
                total[d[4]] += 1
        vis = cv2.resize(img, None, fx=args.zoom, fy=args.zoom)
        draw(vis, [(int(x * args.zoom), int(y * args.zoom), int(w * args.zoom), int(h * args.zoom), nm, c)
                   for x, y, w, h, nm, c in dets])
        cv2.imshow("fomo", vis)
        k = cv2.waitKey(0 if is_folder else 1) & 0xFF
        if k == ord("q"):
            break
        if k == ord("s"):
            out.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(out / f"fomo-{int(time.time() * 1000)}.jpg"), vis)
        if k == ord(" ") and not is_folder:
            paused = not paused
    cv2.destroyAllWindows()
    dt = time.time() - t0
    print(f"\n{n} 장 처리, {n / dt:.1f} fps" if dt > 0 else "")
    print("검출 누적:", total)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", required=True, help="Edge Impulse 에서 받은 FOMO .tflite (float32) 또는 .onnx")
    ap.add_argument("--source", default="robot", help="robot / MJPEG URL / jpg 폴더 / 웹캠 번호")
    ap.add_argument("--labels", default="ball,container,doll", help="Edge Impulse 라벨 순서 (알파벳순)")
    ap.add_argument("--threshold", type=float, default=0.5)
    ap.add_argument("--resize", choices=["fit-long", "fit-short", "squash"], default="fit-long",
                    help="Edge Impulse Create impulse 의 Resize mode 와 같게")
    ap.add_argument("--zoom", type=float, default=2.0, help="창 확대 배율")
    ap.add_argument("--out", default="data/vision/fomo")
    args = ap.parse_args()
    fomo = Fomo(args.model, args.labels.split(","), args.threshold, args.resize)
    print(f"모델 입력 {fomo.w}x{fomo.h}x{fomo.c}, 클래스 {fomo.labels}")

    if args.source != "robot":
        return run(args, fomo, args.source)

    from cam_session import CAM_SSID, PROFILE, connect, current_ssid, netsh
    home = current_ssid()
    if home != CAM_SSID:
        with tempfile.NamedTemporaryFile("w", suffix=".xml", delete=False, encoding="utf-8") as f:
            f.write(PROFILE)
        netsh(f'add profile filename="{f.name}" user=current')
        os.unlink(f.name)
    try:
        if home != CAM_SSID:
            print(f"{home} -> {CAM_SSID} 접속 중 (끝날 때까지 인터넷 끊김)")
            if not connect(CAM_SSID, 25):
                sys.exit("카메라 AP 접속 실패: 로봇 전원과 비전 모듈을 확인하세요")
            time.sleep(4)
        run(args, fomo, DEFAULT_URL)
    finally:
        if home and home != CAM_SSID:
            ok = connect(home, 40)
            print(f"\n{home} 복귀 {'완료' if ok else '실패 — 작업 표시줄에서 직접 연결하세요'}")


if __name__ == "__main__":
    main()

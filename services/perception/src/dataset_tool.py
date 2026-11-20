"""3클래스(ball · doll · container) 학습 데이터 도구.

  check    : 사전학습 모델이 물체를 무엇으로 보는지 실시간 확인 (노트북 웹캠 0 또는 로봇 카메라)
  collect  : 로봇 카메라 AP 에 한 번 접속해 촬영 계획(장면)대로 사진을 모은다
  prelabel : 모은 사진에 자동 라벨 초안 → Edge Impulse 업로드 폴더 + YOLO 학습 폴더 + 확인용 미리보기
  stats    : 라벨 파일의 클래스별·장면별 개수

  python services/perception/src/dataset_tool.py check --source 0 --all
  python services/perception/src/dataset_tool.py collect
  python services/perception/src/dataset_tool.py prelabel
  python services/perception/src/dataset_tool.py stats
"""

from __future__ import annotations

import argparse
import json
import os
import random
import shutil
import sys
import tempfile
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from ball_bench import DEFAULT_URL, iter_mjpeg  # noqa: E402

CLASSES = ["ball", "doll", "container"]
COLORS = {"ball": (0, 200, 0), "doll": (255, 0, 200), "container": (0, 160, 255)}
# COCO 클래스 → 우리 클래스 (자동 라벨 초안용). 반찬통은 COCO 에 없어서 비슷한 이름을 쓴다 → check --all 로 확인 후 --map 으로 조정
DEFAULT_MAP = "ball=32,47,49;doll=77;container=45,41"  # 32 sports ball, 47 apple, 49 orange / 77 teddy bear / 45 bowl, 41 cup

# 촬영 계획: (장면 이름, 안내). 장면마다 --per-scene 장. 물체를 조금씩 돌리거나 옮기면서 찍으면 좋다.
SCENES = [
    ("ball-d030", "공 3개 (파랑·빨강·초록) 를 렌즈에서 30 cm 에"),
    ("ball-d060", "공 3개를 60 cm 에, 서로 간격·순서 바꾸며"),
    ("ball-d090", "공 3개를 90 cm 에"),
    ("ball-d120", "공 3개를 120 cm 에"),
    ("doll-d030", "인형들을 30 cm 에 (앞·옆·뒤 방향 섞어서)"),
    ("doll-d060", "인형들을 60 cm 에, 눕히거나 돌려가며"),
    ("doll-d090", "인형들을 90 cm 에"),
    ("doll-d120", "인형들을 120 cm 에"),
    ("cont-d030", "반찬통을 30 cm 에 (뚜껑 위·옆이 보이게 돌려가며)"),
    ("cont-d060", "반찬통을 60 cm 에"),
    ("cont-d090", "반찬통을 90 cm 에"),
    ("cont-d120", "반찬통을 120 cm 에"),
    ("mix-near", "공·인형·반찬통을 섞어서 40–60 cm 에"),
    ("mix-far", "공·인형·반찬통을 섞어서 80–120 cm 에"),
    ("mix-overlap", "물체끼리 일부 겹치게 (앞 물체가 뒤 물체를 25–50 % 가림)"),
    ("mix-side", "물체를 화면 가장자리·구석에"),
    ("mix-half", "물체가 화면 밖으로 반쯤 잘려 보이게 (왼쪽·오른쪽·아래 가장자리)"),
    ("light-dim", "조명을 어둡게 하거나 그림자 지게 해서 섞어 놓기"),
    ("bg-white", "뒤에 A4 용지 등을 세워 흰 벽 배경을 만들고 섞어 놓기"),
    ("bg-other", "다른 바닥·벽 배경에서 섞어 놓기"),
    ("empty", "물체 없이 바닥·벽만 (오검출 줄이는 사진)"),
    ("distractor", "비슷하지만 아닌 물건 (컵·병·신발 등) 만"),
]


def parse_map(s: str) -> dict[int, str]:
    out = {}
    for part in s.split(";"):
        name, _, ids = part.partition("=")
        for i in ids.split(","):
            if i.strip():
                out[int(i)] = name.strip()
    return out


def frames(source: str):
    """웹캠 번호('0') 또는 MJPEG URL / jpg 폴더에서 BGR 프레임을 돌려준다."""
    if source.isdigit():
        cap = cv2.VideoCapture(int(source))
        while True:
            ok, img = cap.read()
            if not ok:
                break
            yield img
        cap.release()
        return
    if Path(source).exists():
        for _, jpg in iter_mjpeg(source):
            img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            if img is not None:
                yield img
        return
    # 카메라 스트림은 가끔 끊긴다 (ESP32 가 연결을 리셋) → 다시 붙는다
    fails = 0
    while fails < 10:
        try:
            for _, jpg in iter_mjpeg(source):
                fails = 0
                img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                if img is not None:
                    yield img
        except Exception as e:  # requests 연결 오류
            fails += 1
            print(f"  스트림 재연결 {fails}/10 ({type(e).__name__})")
            time.sleep(1)


def load_model(path: str):
    from ultralytics import YOLO  # yolo26n.pt 가 없으면 처음 한 번 내려받는다 (인터넷 필요)
    return YOLO(path, task="detect")


def detect(model, img, cmap: dict[int, str] | None, conf: float, imgsz: int):
    """[(x, y, w, h, 우리 클래스 또는 COCO 이름, conf)]. cmap=None 이면 COCO 80 클래스 전부."""
    r = model(img, conf=conf, imgsz=imgsz, classes=None if cmap is None else list(cmap), verbose=False)[0]
    out = []
    for (x1, y1, x2, y2), c, k in zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist(), r.boxes.cls.tolist()):
        name = model.names[int(k)] if cmap is None else cmap[int(k)]
        out.append((int(x1), int(y1), int(x2 - x1), int(y2 - y1), name, round(c, 2)))
    return out


def draw(img, boxes):
    for x, y, w, h, name, c in boxes:
        col = COLORS.get(name, (200, 200, 200))
        cv2.rectangle(img, (x, y), (x + w, y + h), col, 2)
        cv2.putText(img, f"{name} {c:.2f}", (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
    return img


# ---------------------------------------------------------------- check

def cmd_check(args):
    model = load_model(args.model)
    cmap = None if args.all else parse_map(args.map)
    print("창을 클릭한 뒤 q = 종료, c = 지금 화면 저장")
    for img in frames(args.source):
        boxes = detect(model, img, cmap, args.conf, args.imgsz)
        vis = draw(img.copy(), boxes)
        cv2.imshow("check (q quit, c save)", vis)
        k = cv2.waitKey(1) & 0xFF
        if k == ord("q"):
            break
        if k == ord("c"):
            Path(args.out).mkdir(parents=True, exist_ok=True)
            p = Path(args.out) / f"check-{int(time.time() * 1000)}.jpg"
            cv2.imwrite(str(p), img)
            print("saved", p, [(b[4], b[5]) for b in boxes])
    cv2.destroyAllWindows()


# ---------------------------------------------------------------- collect

def cmd_collect(args):
    from cam_session import CAM_SSID, PROFILE, connect, current_ssid, netsh

    scenes = [s for s in SCENES if not args.only or s[0] in args.only or s[0].split("-")[0] in args.only]
    out = Path(args.out)
    home = current_ssid() if args.url == DEFAULT_URL else CAM_SSID
    if home != CAM_SSID:
        with tempfile.NamedTemporaryFile("w", suffix=".xml", delete=False, encoding="utf-8") as f:
            f.write(PROFILE)
        netsh(f'add profile filename="{f.name}" user=current')
        os.unlink(f.name)
    saved: dict[str, int] = {}
    try:
        if home != CAM_SSID:
            print(f"{home} -> {CAM_SSID} 접속 중 (수집이 끝날 때까지 인터넷 끊김)")
            if not connect(CAM_SSID, 25):
                sys.exit("카메라 AP 접속 실패: 로봇 전원과 비전 모듈을 확인하세요")
            time.sleep(3)
        print("창을 클릭한 뒤  SPACE = 이 장면 촬영 시작,  n = 건너뛰기,  q = 그만")
        it = frames(args.url)
        i, shooting, got, n, shown, last = 0, False, 0, 0, -1, 0.0
        while i < len(scenes):
            name, guide = scenes[i]
            if shown != i:  # 장면이 바뀌면 한 번 안내
                print(f"\n[{i + 1}/{len(scenes)}] {name}: {guide}  → 준비되면 SPACE")
                shown = i
            img = next(it, None)
            if img is None:
                print("영상이 끊겼습니다")
                break
            if shooting:
                n += 1
                if n % args.every == 0:
                    d = out / name
                    d.mkdir(parents=True, exist_ok=True)
                    cv2.imwrite(str(d / f"{name}-{int(time.time() * 1000)}.jpg"), img)
                    got += 1
                if got >= args.per_scene:
                    saved[name] = saved.get(name, 0) + got
                    print(f"  {name}: {got}장 저장")
                    i, shooting = i + 1, False
                    continue
            vis = img.copy()
            if args.manual:
                msg = f"[{i + 1}/{len(scenes)}] {name}  {got}/{args.per_scene}  SPACE=shot n=next q=quit"
            else:
                msg = f"[{i + 1}/{len(scenes)}] {name}" + (f"  REC {got}/{args.per_scene}" if shooting else "  SPACE=start n=skip q=quit")
            cv2.putText(vis, msg, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255) if shooting else (0, 255, 255), 1)
            cv2.imshow("collect", vis)
            k = cv2.waitKey(1) & 0xFF
            if k == ord("q"):
                break
            if args.manual and k == ord(" ") and time.time() - last > 0.5:  # 한 번 누를 때 1장
                last = time.time()
                d = out / name
                d.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(d / f"{name}-{int(last * 1000)}.jpg"), img)
                got += 1
                print(f"  찰칵 {got}/{args.per_scene} — 물체를 옮기거나 돌린 뒤 다시 SPACE")
                if got >= args.per_scene:
                    saved[name] = saved.get(name, 0) + got
                    print(f"  {name}: {got}장 저장")
                    i, got = i + 1, 0
            elif not shooting and k == ord(" "):
                print("  촬영 중… 물체를 조금씩 돌리거나 옮기세요")
                shooting, got, n = True, 0, 0
            elif not shooting and k == ord("n"):
                if got:
                    saved[name] = saved.get(name, 0) + got
                i, got = i + 1, 0
    finally:
        cv2.destroyAllWindows()
        if home and home != CAM_SSID:
            ok = connect(home, 40)
            print(f"\n{home} 복귀 {'완료' if ok else '실패 — 작업 표시줄에서 직접 연결하세요'}")
    print(f"\n저장: {sum(saved.values())}장 → {out}")
    for k, v in saved.items():
        print(f"  {k}: {v}")


# ---------------------------------------------------------------- prelabel

def cmd_prelabel(args):
    src, out = Path(args.src), Path(args.out)
    files = sorted(p for p in src.rglob("*.jpg"))
    if not files:
        sys.exit(f"사진이 없습니다: {src}")
    model = load_model(args.model)
    cmap = parse_map(args.map)
    if out.exists():
        shutil.rmtree(out)
    for d in ("edgeimpulse", "preview", "yolo/images/train", "yolo/images/val", "yolo/labels/train", "yolo/labels/val"):
        (out / d).mkdir(parents=True)
    random.seed(0)
    labels, counts, empty = {}, {c: 0 for c in CLASSES}, 0
    for f in files:
        # collect 사진은 이미 '장면-시각.jpg'. 다른 데서 가져온 사진만 폴더(장면) 이름을 앞에 붙인다
        name = f.name if f.parent == src or f.stem.startswith(f.parent.name + "-") else f"{f.parent.name}-{f.stem}.jpg"
        img = cv2.imread(str(f))
        if img is None:
            continue
        H, W = img.shape[:2]
        boxes = detect(model, img, cmap, args.conf, args.imgsz)
        shutil.copy(f, out / "edgeimpulse" / name)
        labels[name] = [{"label": b[4], "x": b[0], "y": b[1], "width": b[2], "height": b[3]} for b in boxes]
        split = "val" if random.random() < args.val else "train"
        shutil.copy(f, out / "yolo/images" / split / name)
        (out / "yolo/labels" / split / name.replace(".jpg", ".txt")).write_text("".join(
            f"{CLASSES.index(b[4])} {(b[0] + b[2] / 2) / W:.5f} {(b[1] + b[3] / 2) / H:.5f} {b[2] / W:.5f} {b[3] / H:.5f}\n"
            for b in boxes), encoding="utf-8")
        cv2.imwrite(str(out / "preview" / name), draw(img.copy(), boxes))
        for b in boxes:
            counts[b[4]] += 1
        empty += not boxes
    (out / "edgeimpulse/bounding_boxes.labels").write_text(json.dumps(
        {"version": 1, "type": "bounding-box-labels", "boundingBoxes": labels}, indent=1, ensure_ascii=False), encoding="utf-8")
    (out / "yolo/data.yaml").write_text(
        f"path: {(out / 'yolo').resolve().as_posix()}\ntrain: images/train\nval: images/val\n"
        f"names:\n" + "".join(f"  {i}: {c}\n" for i, c in enumerate(CLASSES)), encoding="utf-8")
    print(f"사진 {len(labels)}장, 박스 {counts}, 박스 없는 사진 {empty}장")
    print(f"→ {out}/preview 에서 틀린 박스를 확인하고, Edge Impulse 에 {out}/edgeimpulse 폴더를 올린 뒤 Labeling queue 에서 고친다")


# ---------------------------------------------------------------- stats

def cmd_stats(args):
    p = Path(args.labels)
    data = json.loads(p.read_text(encoding="utf-8"))["boundingBoxes"]
    scenes: dict[str, dict[str, int]] = {}
    for name, boxes in data.items():
        scene = name.rsplit("-", 1)[0]
        s = scenes.setdefault(scene, {"사진": 0, **{c: 0 for c in CLASSES}})
        s["사진"] += 1
        for b in boxes:
            s[b["label"]] = s.get(b["label"], 0) + 1
    cols = ["사진", *CLASSES]
    print("| 장면 | " + " | ".join(cols) + " |\n|---|" + "---|" * len(cols))
    for k, s in sorted(scenes.items()):
        print(f"| {k} | " + " | ".join(str(s.get(c, 0)) for c in cols) + " |")
    tot = {c: sum(s.get(c, 0) for s in scenes.values()) for c in cols}
    print("| **합계** | " + " | ".join(str(tot[c]) for c in cols) + " |")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    model_default = "yolo26n.pt"

    c = sub.add_parser("check", help="사전학습 모델이 물체를 무엇으로 보는지 실시간 확인")
    c.add_argument("--source", default="0", help="웹캠 번호(0) 또는 MJPEG URL")
    c.add_argument("--model", default=model_default)
    c.add_argument("--map", default=DEFAULT_MAP)
    c.add_argument("--all", action="store_true", help="COCO 80 클래스 전부 표시 (반찬통이 무엇으로 잡히는지 볼 때)")
    c.add_argument("--conf", type=float, default=0.2)
    c.add_argument("--imgsz", type=int, default=320)
    c.add_argument("--out", default="data/vision/check")
    c.set_defaults(func=cmd_check)

    k = sub.add_parser("collect", help="로봇 카메라로 촬영 계획대로 사진 수집")
    k.add_argument("--url", default=DEFAULT_URL)
    k.add_argument("--only", nargs="*", help="장면 이름 또는 그룹 (ball doll cont mix light bg empty distractor)")
    k.add_argument("--per-scene", type=int, default=15)
    k.add_argument("--every", type=int, default=4, help="N 프레임마다 1장 (약 10 fps 기준 0.4초)")
    k.add_argument("--out", default="data/vision/dataset/raw")
    k.add_argument("--manual", action="store_true", help="SPACE 한 번 = 1장 (물체를 옮겨 가며 직접 찍기)")
    k.set_defaults(func=cmd_collect)

    p = sub.add_parser("prelabel", help="자동 라벨 초안 → Edge Impulse / YOLO 폴더")
    p.add_argument("--src", default="data/vision/dataset/raw")
    p.add_argument("--out", default="data/vision/dataset/labeled")
    p.add_argument("--model", default=model_default)
    p.add_argument("--map", default=DEFAULT_MAP)
    p.add_argument("--conf", type=float, default=0.2)
    p.add_argument("--imgsz", type=int, default=320)
    p.add_argument("--val", type=float, default=0.2, help="YOLO 검증셋 비율")
    p.set_defaults(func=cmd_prelabel)

    s = sub.add_parser("stats", help="클래스별·장면별 라벨 개수")
    s.add_argument("--labels", default="data/vision/dataset/labeled/edgeimpulse/bounding_boxes.labels")
    s.set_defaults(func=cmd_stats)

    args = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")
    args.func(args)


if __name__ == "__main__":
    main()

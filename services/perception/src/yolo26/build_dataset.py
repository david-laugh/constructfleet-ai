"""ei-dataset -> YOLO 데이터셋 (전처리 1가지 적용, blade 제외 6클래스 — DG_WITH_BLADE=1 이면 blade 포함 7클래스).

    python services/perception/src/yolo26/build_dataset.py --method "Original" [--synthetic] [--val 0.15]
    -> data/vision/yolo-ds/<tag>/{images,labels}/{train,val,test}, data.yaml, split.json

- 사진은 320x240 으로 맞춤 (휴대폰 640x480 은 줄이고 박스도 같이)
- val : Edge Impulse Training 의 실제 사진에서 무작위 15% (seed 0 — 전처리가 달라도 같은 사진)
- test: Edge Impulse Test 의 실제 사진만 (합성 제외)
- 합성 사진(--synthetic)은 train 에만. 끈(disabled) 사진은 쓰지 않음
- 박스가 없는 사진은 '빈 배경' 으로 넣음 (오탐 줄이기). blade 만 있는 사진도 배경이 됨
"""
from __future__ import annotations

import argparse
import json
import random
import re
import sys
from collections import Counter
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).parent))
from common import CLASSES, CLS_TAG, DS_DIR, EI_DIR  # noqa: E402
from prep16 import METHODS  # noqa: E402


def tag_of(method: str, synthetic: bool) -> str:
    return re.sub(r"[^a-z0-9]+", "-", method.lower()).strip("-") + ("_syn" if synthetic else "") + CLS_TAG


def build(method: str = "Original", synthetic: bool = False, val_ratio: float = 0.15) -> Path:
    meta = json.loads((EI_DIR / "meta.json").read_text(encoding="utf-8"))
    use = {k: v for k, v in meta.items() if not v["disabled"]}
    train_real = sorted(k for k, v in use.items() if v["split"] == "train" and v["kind"] == "real")
    val = set(random.Random(0).sample(train_real, round(len(train_real) * val_ratio)))
    split = {}
    for k, v in use.items():
        if v["split"] == "test":
            if v["kind"] == "real":
                split[k] = "test"
        elif v["kind"] == "real":
            split[k] = "val" if k in val else "train"
        elif synthetic:
            split[k] = "train"
    tag = tag_of(method, synthetic)
    root = DS_DIR / tag
    fn = METHODS[method]
    boxes_n = Counter()
    for k, s in split.items():
        img = cv2.imread(str(EI_DIR / "img" / f"{k}.jpg"))
        if img is None:
            continue
        sc = 320 / img.shape[1]
        if img.shape[1] != 320:
            img = cv2.resize(img, (320, round(img.shape[0] * sc)), interpolation=cv2.INTER_AREA)
        H, W = img.shape[:2]
        (root / "images" / s).mkdir(parents=True, exist_ok=True)
        (root / "labels" / s).mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(root / "images" / s / f"{k}.jpg"), fn(img), [cv2.IMWRITE_JPEG_QUALITY, 95])
        lines = []
        for b in use[k]["boxes"]:
            if b["label"] not in CLASSES:
                continue
            x, y, w, h = b["x"] * sc, b["y"] * sc, b["width"] * sc, b["height"] * sc
            x0, y0, x1, y1 = max(0, x), max(0, y), min(W, x + w), min(H, y + h)
            if x1 - x0 < 2 or y1 - y0 < 2:
                continue
            lines.append(f"{CLASSES.index(b['label'])} {(x0 + x1) / 2 / W:.6f} {(y0 + y1) / 2 / H:.6f} "
                         f"{(x1 - x0) / W:.6f} {(y1 - y0) / H:.6f}")
            boxes_n[(s, b["label"])] += 1
        (root / "labels" / s / f"{k}.txt").write_text("\n".join(lines), encoding="utf-8")
    (root / "data.yaml").write_text(
        f"path: {root.as_posix()}\ntrain: images/train\nval: images/val\ntest: images/test\n"
        f"names: {dict(enumerate(CLASSES))}\n", encoding="utf-8")
    (root / "split.json").write_text(json.dumps({"method": method, "synthetic": synthetic, "split": split}),
                                     encoding="utf-8")
    print(tag, dict(Counter(split.values())), sorted(boxes_n.items()))
    return root


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--method", default="Original", choices=list(METHODS))
    ap.add_argument("--synthetic", action="store_true")
    ap.add_argument("--val", type=float, default=0.15)
    a = ap.parse_args()
    build(a.method, a.synthetic, a.val)

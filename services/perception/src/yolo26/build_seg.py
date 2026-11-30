"""박스 데이터셋 -> 세그멘테이션 데이터셋. 박스를 SAM 2.1 에 프롬프트로 넣어 물체 윤곽(폴리곤)을 만든다.

    python services/perception/src/yolo26/build_seg.py --tag original [--sam sam2.1_b.pt]
    -> data/vision/yolo-ds/<tag>_seg/{images,labels}/{train,val,test}, data.yaml, seg_stats.json

- 사진·분할(train/val/test)은 박스 데이터셋과 같다 (build_dataset.py 를 먼저 실행)
- 물체마다 SAM 마스크에서 가장 큰 윤곽 1개를 폴리곤으로 쓴다. 마스크가 박스의 5% 미만이면 박스 사각형을 그대로 쓴다
- 마스크는 박스 밖으로 나가지 않게 박스로 자른다
- 자동 라벨이므로 사람 검토 전까지는 초안이다
"""
from __future__ import annotations

import argparse
import json
import shutil
import sys
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from common import CLASSES, DS_DIR  # noqa: E402


def polygon(mask: np.ndarray, box: tuple[int, int, int, int]) -> list[tuple[float, float]] | None:
    x0, y0, x1, y1 = box
    clip = np.zeros_like(mask)
    clip[y0:y1, x0:x1] = mask[y0:y1, x0:x1]
    if clip.sum() < 0.05 * max(1, (x1 - x0) * (y1 - y0)):
        return None
    cs, _ = cv2.findContours(clip.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    c = max(cs, key=cv2.contourArea)
    c = cv2.approxPolyDP(c, 1.0, True)
    return [tuple(p[0]) for p in c] if len(c) >= 3 else None


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="original")
    ap.add_argument("--sam", default="sam2.1_b.pt")
    a = ap.parse_args()
    from ultralytics import SAM
    sam = SAM(a.sam)
    src, dst = DS_DIR / a.tag, DS_DIR / f"{a.tag}_seg"
    shutil.rmtree(dst, ignore_errors=True)
    st = Counter()
    for split in ("train", "val", "test"):
        (dst / "images" / split).mkdir(parents=True)
        (dst / "labels" / split).mkdir(parents=True)
        for img_p in sorted((src / "images" / split).glob("*.jpg")):
            shutil.copy2(img_p, dst / "images" / split / img_p.name)
            im = cv2.imread(str(img_p))
            H, W = im.shape[:2]
            rows = [l.split() for l in (src / "labels" / split / (img_p.stem + ".txt")).read_text(encoding="utf-8").splitlines()]
            boxes = []
            for c, x, y, w, h in rows:
                x, y, w, h = float(x) * W, float(y) * H, float(w) * W, float(h) * H
                boxes.append((int(c), (max(0, int(x - w / 2)), max(0, int(y - h / 2)), min(W, int(round(x + w / 2))), min(H, int(round(y + h / 2))))))
            out = []
            if boxes:
                res = sam(im, bboxes=[list(b) for _, b in boxes], verbose=False)[0]
                masks = res.masks.data.cpu().numpy() if res.masks is not None else []
                for i, (c, b) in enumerate(boxes):
                    m = None
                    if i < len(masks):
                        m = cv2.resize(masks[i].astype(np.uint8), (W, H), interpolation=cv2.INTER_NEAREST)
                    poly = polygon(m, b) if m is not None else None
                    if poly is None:
                        x0, y0, x1, y1 = b
                        poly = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
                        st[("box_fallback", CLASSES[c])] += 1
                    else:
                        st[("sam", CLASSES[c])] += 1
                    out.append(f"{c} " + " ".join(f"{px / W:.5f} {py / H:.5f}" for px, py in poly))
            (dst / "labels" / split / (img_p.stem + ".txt")).write_text("\n".join(out), encoding="utf-8")
    (dst / "data.yaml").write_text(
        f"path: {dst.as_posix()}\ntrain: images/train\nval: images/val\ntest: images/test\n"
        f"names: {dict(enumerate(CLASSES))}\n", encoding="utf-8")
    (dst / "seg_stats.json").write_text(json.dumps({f"{k[0]}:{k[1]}": v for k, v in st.items()}, indent=1), encoding="utf-8")
    print(dst.name, dict(st))


if __name__ == "__main__":
    main()

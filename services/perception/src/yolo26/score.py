"""학습한 YOLO 모델 채점 — FOMO 채점과 같은 기준.
예측 박스의 중심이 같은 클래스 정답 박스 안이면 TP (정답 하나당 한 번), 나머지는 FP, 못 찾은 정답은 FN.

    python services/perception/src/yolo26/score.py <best.pt> <dataset tag> [--conf 0.5] [--split test] [--imgsz 320]
"""
from __future__ import annotations

import argparse
import json
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from common import CLASSES, DS_DIR, f1  # noqa: E402


def score(weights: str, tag: str, conf: float = 0.25, imgsz: int = 320, split: str = "test", model=None) -> dict:
    from ultralytics import YOLO
    m = model or YOLO(weights)
    root = DS_DIR / tag
    tp, fp, fn = Counter(), Counter(), Counter()
    for img in sorted((root / "images" / split).glob("*.jpg")):
        gts = []
        for line in (root / "labels" / split / (img.stem + ".txt")).read_text(encoding="utf-8").splitlines():
            v = line.split()
            if len(v) == 5:
                c, x, y, w, h = int(v[0]), *map(float, v[1:])
            else:  # 세그멘테이션 폴리곤 -> 감싸는 박스
                xs, ys = list(map(float, v[1::2])), list(map(float, v[2::2]))
                c, x, y = int(v[0]), (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
                w, h = max(xs) - min(xs), max(ys) - min(ys)
            gts.append((c, x, y, w, h))
        r = m.predict(str(img), imgsz=imgsz, conf=conf, verbose=False)[0]
        used = set()
        for (cx, cy, _, _), c in zip(r.boxes.xywhn.tolist(), r.boxes.cls.tolist()):
            c = int(c)
            hit = next((j for j, g in enumerate(gts) if j not in used and g[0] == c
                        and abs(cx - g[1]) <= g[3] / 2 and abs(cy - g[2]) <= g[4] / 2), None)
            if hit is None:
                fp[c] += 1
            else:
                used.add(hit)
                tp[c] += 1
        for j, g in enumerate(gts):
            if j not in used:
                fn[g[0]] += 1
    out = {CLASSES[c]: dict(zip(("f1", "precision", "recall"), f1(tp[c], fp[c], fn[c])), tp=tp[c], fp=fp[c], fn=fn[c])
           for c in range(len(CLASSES))}
    T, P, N = sum(tp.values()), sum(fp.values()), sum(fn.values())
    out["all"] = dict(zip(("f1", "precision", "recall"), f1(T, P, N)), tp=T, fp=P, fn=N)
    present = [c for c in CLASSES if out[c]["tp"] + out[c]["fn"]]  # 정답이 있는 클래스만 평균
    out["macro_f1"] = round(sum(out[c]["f1"] for c in present) / max(1, len(present)), 3)
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("weights")
    ap.add_argument("tag")
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--split", default="test", choices=["train", "val", "test"])
    ap.add_argument("--imgsz", type=int, default=320)
    a = ap.parse_args()
    print(json.dumps(score(a.weights, a.tag, a.conf, a.imgsz, a.split), indent=1))

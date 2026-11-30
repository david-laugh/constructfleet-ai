"""16가지 전처리 비교 — blade 제외 6클래스 (ball doll robot material cone box), 분석용 20% 실제 사진.

    python services/perception/src/yolo26/prep_study.py
    -> data/vision/prep-study/{grid_<cls>.jpg, results.json, results.md}

1) 4x4 그리드: 클래스별 대표 사진 1장 x 16 전처리 (정답 박스는 얇게 표시)
2) 특징점: ORB 특징점이 물체 박스 안에 몇 개 잡히는지 (클래스별), 전체 특징점 중 물체 위 비율
3) ML 평가: 박스 crop + 배경 crop -> HOG + HSV 색 히스토그램 -> SVM,
   사진 단위 5-fold 교차검증 (같은 사진의 crop 이 train/test 에 섞이지 않게) -> 클래스별 F1
   + Original 대비 macro F1 차이의 부트스트랩 95% 신뢰구간 (같은 crop 끼리 짝지어 비교)

분석용 사진 목록: ei-dataset/analysis_20pct.json (없으면 Training 실제 사진의 20% 를 seed 0 으로 뽑아 저장)
"""
import json
import random
import sys
import time
from collections import Counter
from pathlib import Path

import cv2
import numpy as np
from sklearn.metrics import f1_score
from sklearn.model_selection import StratifiedGroupKFold
from sklearn.pipeline import make_pipeline
from sklearn.preprocessing import StandardScaler
from sklearn.svm import SVC

sys.path.insert(0, str(Path(__file__).parent))
from common import CLASSES, EI_DIR as SRC, STUDY_DIR as OUT  # noqa: E402
from prep16 import METHODS, PARAMS  # noqa: E402

OUT.mkdir(parents=True, exist_ok=True)
ALL = CLASSES + ["background"]
COL = {"ball": (0, 165, 255), "doll": (255, 0, 255), "robot": (0, 255, 0), "material": (255, 255, 0),
       "cone": (0, 0, 255), "box": (255, 0, 0)}

meta_all = json.loads((SRC / "meta.json").read_text(encoding="utf-8"))
_ids_p = SRC / "analysis_20pct.json"
if not _ids_p.exists():
    _pool = sorted(k for k, v in meta_all.items() if v["split"] == "train" and v["kind"] == "real" and not v["disabled"])
    _ids_p.write_text(json.dumps(random.Random(0).sample(_pool, round(len(_pool) * 0.2))), encoding="utf-8")
ids = [str(i) for i in json.loads(_ids_p.read_text(encoding="utf-8"))]
meta, imgs = {}, {}
for sid in ids:
    m = dict(meta_all[sid]); im = cv2.imread(str(SRC / "img" / f"{sid}.jpg"))
    if im is None or m["disabled"]:
        continue
    if im.shape[1] != 320:
        s = 320 / im.shape[1]
        im = cv2.resize(im, (320, round(im.shape[0] * s)), interpolation=cv2.INTER_AREA)
        m["boxes"] = [dict(b, x=round(b["x"] * s), y=round(b["y"] * s), width=round(b["width"] * s),
                           height=round(b["height"] * s)) for b in m["boxes"]]
    meta[sid], imgs[sid] = m, im
print("images", len(imgs), "objects", dict(Counter(b["label"] for m in meta.values() for b in m["boxes"])), flush=True)


# ---------------------------------------------------------------- 1) grids
def pick_rep(cls):
    best = None
    for sid, m in meta.items():
        bs = [b for b in m["boxes"] if b["label"] == cls]
        if not bs:
            continue
        a = max(b["width"] * b["height"] for b in bs) / (imgs[sid].shape[0] * imgs[sid].shape[1])
        score = abs(a - 0.15) + 0.05 * (len(m["boxes"]) - 1)  # 적당한 크기 + 다른 물체 적은 사진
        if best is None or score < best[0]:
            best = (score, sid)
    return best[1]


reps = {}
for cls in CLASSES:
    sid = pick_rep(cls); reps[cls] = meta[sid]["name"]
    tiles = []
    for name, fn in METHODS.items():
        t = fn(imgs[sid].copy())
        if t.ndim == 2:
            t = cv2.cvtColor(t, cv2.COLOR_GRAY2BGR)
        t = cv2.resize(t, (320, 240))
        for b in meta[sid]["boxes"]:
            if b["label"] == cls:
                cv2.rectangle(t, (b["x"], b["y"]), (b["x"] + b["width"], b["y"] + b["height"]), COL[cls], 1)
        cv2.rectangle(t, (0, 0), (320, 18), (0, 0, 0), -1)
        cv2.putText(t, name, (4, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        tiles.append(t)
    grid = np.vstack([np.hstack(tiles[r * 4:(r + 1) * 4]) for r in range(4)])
    head = np.zeros((30, grid.shape[1], 3), np.uint8)
    cv2.putText(head, f"class: {cls}", (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    cv2.imwrite(str(OUT / f"grid_{cls}.jpg"), np.vstack([head, grid]), [cv2.IMWRITE_JPEG_QUALITY, 88])
print("grids done", reps, flush=True)


# ---------------------------------------------------------------- crops (same windows for every method)
def crops_of(sid):
    out = []; H, W = imgs[sid].shape[:2]; boxes = meta[sid]["boxes"]
    for b in boxes:
        if b["label"] not in CLASSES or b["width"] < 6 or b["height"] < 6:
            continue
        p = 0.1
        x0, y0 = max(0, int(b["x"] - p * b["width"])), max(0, int(b["y"] - p * b["height"]))
        x1, y1 = min(W, int(b["x"] + (1 + p) * b["width"])), min(H, int(b["y"] + (1 + p) * b["height"]))
        out.append((b["label"], (x0, y0, x1, y1)))
    r = random.Random(int(sid) & 0xffff)
    for _ in range(2):  # 어떤 박스(blade 포함)와도 겹치지 않는 배경 창
        for _try in range(40):
            w, h = r.randint(30, 120), r.randint(30, 90)
            x0, y0 = r.randint(0, W - w), r.randint(0, H - h)
            if all(x0 + w < b["x"] or b["x"] + b["width"] < x0 or y0 + h < b["y"] or b["y"] + b["height"] < y0 for b in boxes):
                out.append(("background", (x0, y0, x0 + w, y0 + h))); break
    return out


CROPS = {sid: crops_of(sid) for sid in imgs}
Y = np.array([lab for sid in imgs for lab, _ in CROPS[sid]])
G = np.array([int(sid) for sid in imgs for _ in CROPS[sid]])
print("crops", dict(Counter(Y.tolist())), flush=True)


def hog_compute(g):
    """HOG 64x64, 8x8 cell, 9 bin, 2x2 block L2 (OpenCV 5 에 HOGDescriptor 없음)."""
    g = g.astype(np.float32)
    gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=1); gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=1)
    mag = np.sqrt(gx * gx + gy * gy); b = np.minimum(((np.degrees(np.arctan2(gy, gx)) % 180.0) / 20.0).astype(int), 8)
    cells = np.zeros((8, 8, 9), np.float32)
    for cy in range(8):
        for cx in range(8):
            sl = (slice(cy * 8, cy * 8 + 8), slice(cx * 8, cx * 8 + 8))
            cells[cy, cx] = np.bincount(b[sl].ravel(), mag[sl].ravel(), minlength=9)
    blocks = [cells[y:y + 2, x:x + 2].ravel() for y in range(7) for x in range(7)]
    return np.concatenate([v / np.sqrt((v * v).sum() + 1e-6) for v in blocks])


def feat(patch):
    p = cv2.resize(patch, (64, 64), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(p, cv2.COLOR_BGR2HSV)
    ch = cv2.calcHist([hsv], [0, 1], None, [12, 4], [0, 180, 0, 256]).ravel(); ch = ch / max(1.0, ch.sum())
    return np.concatenate([hog_compute(cv2.cvtColor(p, cv2.COLOR_BGR2GRAY)), ch * 4])


orb = cv2.ORB_create(nfeatures=500, fastThreshold=10)
folds = list(StratifiedGroupKFold(n_splits=5, shuffle=True, random_state=0).split(np.zeros(len(Y)), Y, G))
results = {"images": len(imgs), "representative": reps, "crops": dict(Counter(Y.tolist())), "methods": {}}
preds = {}
for name, fn in METHODS.items():
    t0 = time.time(); kp_in = kp_all = 0; kp_cls, n_cls = Counter(), Counter(); X = []; ms = 0.0
    for sid, im in imgs.items():
        a = time.perf_counter(); pim = fn(im); ms += time.perf_counter() - a
        if pim.ndim == 2:
            pim = cv2.cvtColor(pim, cv2.COLOR_GRAY2BGR)
        kps = orb.detect(cv2.cvtColor(pim, cv2.COLOR_BGR2GRAY), None); kp_all += len(kps)
        for b in meta[sid]["boxes"]:
            if b["label"] in CLASSES:
                k = sum(1 for kp in kps if b["x"] <= kp.pt[0] <= b["x"] + b["width"] and b["y"] <= kp.pt[1] <= b["y"] + b["height"])
                kp_cls[b["label"]] += k; n_cls[b["label"]] += 1; kp_in += k
        X += [feat(pim[y0:y1, x0:x1]) for _, (x0, y0, x1, y1) in CROPS[sid]]
    X = np.array(X); pred = np.empty(len(Y), dtype=object)
    for tr, te in folds:
        clf = make_pipeline(StandardScaler(), SVC(kernel="rbf", C=10, gamma="scale", class_weight="balanced"))
        clf.fit(X[tr], Y[tr]); pred[te] = clf.predict(X[te])
    pred = pred.astype(str); preds[name] = pred
    per = f1_score(Y, pred, labels=ALL, average=None, zero_division=0)
    macro = f1_score(Y, pred, labels=CLASSES, average="macro", zero_division=0)
    results["methods"][name] = {
        "params": PARAMS.get(name, ""),
        "f1": {c: round(float(v), 3) for c, v in zip(ALL, per)},
        "macro_f1": round(float(macro), 3),
        "kp_per_object": {c: round(kp_cls[c] / max(1, n_cls[c]), 1) for c in CLASSES},
        "kp_on_objects_ratio": round(kp_in / max(1, kp_all), 3),
        "ms_per_img": round(1000 * ms / len(imgs), 2), "sec": round(time.time() - t0, 1)}
    print(f"{name:26} macroF1 {macro:.3f} | " + " ".join(f"{c} {v:.2f}" for c, v in zip(ALL, per))
          + f" | kp-on-obj {kp_in / max(1, kp_all):.2f} | {1000 * ms / len(imgs):.1f} ms", flush=True)

# 부트스트랩: Original 대비 macro F1 차이 (같은 crop 재표집, 1000회)
br = np.random.default_rng(0); idx = [br.integers(0, len(Y), len(Y)) for _ in range(1000)]
pb = preds["Original"]
for name, r in results["methods"].items():
    pm = preds[name]
    d = [f1_score(Y[i], pm[i], labels=CLASSES, average="macro", zero_division=0)
         - f1_score(Y[i], pb[i], labels=CLASSES, average="macro", zero_division=0) for i in idx]
    r["delta_vs_original"] = round(r["macro_f1"] - results["methods"]["Original"]["macro_f1"], 3)
    r["delta_ci95"] = [round(float(np.percentile(d, 2.5)), 3), round(float(np.percentile(d, 97.5)), 3)]
(OUT / "results.json").write_text(json.dumps(results, indent=1, ensure_ascii=False), encoding="utf-8")

rank = sorted(results["methods"].items(), key=lambda kv: -kv[1]["macro_f1"])
md = ["| 순위 | 전처리 | macro F1 | Original 대비 (95% CI) | " + " | ".join(CLASSES) + " | 물체 위 특징점 비율 | ms/장 |",
      "|---|---|---|---|" + "---|" * len(CLASSES) + "---|---|"]
for i, (n, r) in enumerate(rank, 1):
    lo, hi = r["delta_ci95"]
    md.append(f"| {i} | {n} | {r['macro_f1']:.3f} | {r['delta_vs_original']:+.3f} ({lo:+.3f}~{hi:+.3f}) | "
              + " | ".join(f"{r['f1'][c]:.2f}" for c in CLASSES) + f" | {r['kp_on_objects_ratio']:.2f} | {r['ms_per_img']} |")
(OUT / "results.md").write_text("\n".join(md), encoding="utf-8")
print("\n".join(md))

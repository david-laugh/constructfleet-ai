"""16가지 전처리 비교 — 학습 실제 사진 200장 (blade 포함 7클래스) + 4x4 그래프 시각화.

    python services/perception/src/yolo26/prep_study_200.py

결과: data/vision/prep-study/200/
  fig1_f1_4x4.png        전처리 16개 x 클래스별 F1 막대 (회색 눈금 = Original)
  fig2_rank.png          Original 대비 macro F1 차이 + 95% 신뢰구간 (순위)
  fig3_hist_4x4.png      전처리 16개 x 밝기 히스토그램 (200장 평균) — 사진이 어떻게 바뀌는지
  fig4_kp_4x4.png        전처리 16개 x 클래스별 물체 하나당 ORB 특징점 수
  grid_<cls>.jpg         클래스별 대표 사진 1장 x 16 전처리 (4x4 사진)
  results.json / results.md
"""
import json, random, sys, time
from collections import Counter
from pathlib import Path

import cv2
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from sklearn.metrics import f1_score
from sklearn.model_selection import StratifiedGroupKFold
from sklearn.pipeline import make_pipeline
from sklearn.preprocessing import StandardScaler
from sklearn.svm import SVC

sys.path.insert(0, str(Path(__file__).parent))
from common import EI_DIR as SRC, STUDY_DIR  # noqa: E402
from prep16 import METHODS  # noqa: E402

OUT = STUDY_DIR / "200"; OUT.mkdir(parents=True, exist_ok=True)
CLASSES = ["ball", "doll", "robot", "material", "cone", "box", "blade"]
CLS6 = CLASSES[:6]
ALL = CLASSES + ["background"]
N = 200
plt.rcParams["font.family"] = "Malgun Gothic"; plt.rcParams["axes.unicode_minus"] = False
INK, INK2, GRID, BLUE, REF = "#1f1f1f", "#6b6b6b", "#e6e6e6", "#257de0", "#9c9c9c"

meta_all = json.loads((SRC / "meta.json").read_text(encoding="utf-8"))
pool = sorted(k for k, v in meta_all.items() if v["split"] == "train" and v["kind"] == "real" and not v["disabled"]
              and any(b["label"] in CLASSES for b in v["boxes"]))
ids = random.Random(0).sample(pool, N)
(OUT / "ids.json").write_text(json.dumps(ids), encoding="utf-8")
meta, imgs = {}, {}
for sid in ids:
    m = dict(meta_all[sid]); im = cv2.imread(str(SRC / "img" / f"{sid}.jpg"))
    if im.shape[1] != 320:
        s = 320 / im.shape[1]
        im = cv2.resize(im, (320, round(im.shape[0] * s)), interpolation=cv2.INTER_AREA)
        m["boxes"] = [dict(b, x=round(b["x"] * s), y=round(b["y"] * s), width=round(b["width"] * s),
                           height=round(b["height"] * s)) for b in m["boxes"]]
    meta[sid], imgs[sid] = m, im
n_obj = Counter(b["label"] for m in meta.values() for b in m["boxes"] if b["label"] in CLASSES)
print("images", len(imgs), "pool", len(pool), "objects", dict(n_obj), flush=True)

# ---------------- 4x4 photo grids
COLB = {"ball": (0, 165, 255), "doll": (255, 0, 255), "robot": (0, 255, 0), "material": (255, 255, 0),
        "cone": (0, 0, 255), "box": (255, 0, 0), "blade": (0, 255, 255)}
reps = {}
for cls in CLASSES:
    best = None
    for sid, m in meta.items():
        bs = [b for b in m["boxes"] if b["label"] == cls]
        if bs:
            a = max(b["width"] * b["height"] for b in bs) / (320 * 240)
            sc = abs(a - 0.15) + 0.05 * (len(m["boxes"]) - 1)
            if best is None or sc < best[0]:
                best = (sc, sid)
    sid = best[1]; reps[cls] = meta[sid]["name"]; tiles = []
    for name, fn in METHODS.items():
        t = cv2.resize(fn(imgs[sid].copy()), (320, 240))
        for b in meta[sid]["boxes"]:
            if b["label"] == cls:
                cv2.rectangle(t, (b["x"], b["y"]), (b["x"] + b["width"], b["y"] + b["height"]), COLB[cls], 1)
        cv2.rectangle(t, (0, 0), (320, 18), (0, 0, 0), -1)
        cv2.putText(t, name, (4, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        tiles.append(t)
    g = np.vstack([np.hstack(tiles[r * 4:(r + 1) * 4]) for r in range(4)])
    h = np.zeros((30, g.shape[1], 3), np.uint8)
    cv2.putText(h, f"class: {cls}", (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    cv2.imwrite(str(OUT / f"grid_{cls}.jpg"), np.vstack([h, g]), [cv2.IMWRITE_JPEG_QUALITY, 88])
print("photo grids done", flush=True)


# ---------------- crops / features
def crops_of(sid):
    out = []; boxes = meta[sid]["boxes"]; H, W = imgs[sid].shape[:2]
    for b in boxes:
        if b["label"] not in CLASSES or b["width"] < 6 or b["height"] < 6:
            continue
        p = 0.1
        out.append((b["label"], (max(0, int(b["x"] - p * b["width"])), max(0, int(b["y"] - p * b["height"])),
                                 min(W, int(b["x"] + (1 + p) * b["width"])), min(H, int(b["y"] + (1 + p) * b["height"])))))
    r = random.Random(int(sid) & 0xffff)
    for _ in range(2):
        for _t in range(40):
            w, h = r.randint(30, 120), r.randint(30, 90); x0, y0 = r.randint(0, W - w), r.randint(0, H - h)
            if all(x0 + w < b["x"] or b["x"] + b["width"] < x0 or y0 + h < b["y"] or b["y"] + b["height"] < y0 for b in boxes):
                out.append(("background", (x0, y0, x0 + w, y0 + h))); break
    return out


CROPS = {sid: crops_of(sid) for sid in imgs}
Y = np.array([l for sid in imgs for l, _ in CROPS[sid]]); G = np.array([int(sid) for sid in imgs for _ in CROPS[sid]])


def hog(g):
    g = g.astype(np.float32)
    gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=1); gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=1)
    mag = np.sqrt(gx * gx + gy * gy); b = np.minimum(((np.degrees(np.arctan2(gy, gx)) % 180) / 20).astype(int), 8)
    cells = np.zeros((8, 8, 9), np.float32)
    for cy in range(8):
        for cx in range(8):
            sl = (slice(cy * 8, cy * 8 + 8), slice(cx * 8, cx * 8 + 8))
            cells[cy, cx] = np.bincount(b[sl].ravel(), mag[sl].ravel(), minlength=9)
    return np.concatenate([(v := cells[y:y + 2, x:x + 2].ravel()) / np.sqrt((v * v).sum() + 1e-6) for y in range(7) for x in range(7)])


def feat(p):
    p = cv2.resize(p, (64, 64), interpolation=cv2.INTER_AREA)
    ch = cv2.calcHist([cv2.cvtColor(p, cv2.COLOR_BGR2HSV)], [0, 1], None, [12, 4], [0, 180, 0, 256]).ravel()
    return np.concatenate([hog(cv2.cvtColor(p, cv2.COLOR_BGR2GRAY)), ch / max(1.0, ch.sum()) * 4])


orb = cv2.ORB_create(nfeatures=500, fastThreshold=10)
folds = list(StratifiedGroupKFold(n_splits=5, shuffle=True, random_state=0).split(np.zeros(len(Y)), Y, G))
res, preds, hists = {}, {}, {}
for name, fn in METHODS.items():
    X = []; kp_cls = Counter(); kp_in = kp_all = 0; hist = np.zeros(256); ms = 0.0
    for sid, im in imgs.items():
        a = time.perf_counter(); pim = fn(im); ms += time.perf_counter() - a
        g = cv2.cvtColor(pim, cv2.COLOR_BGR2GRAY); hist += np.bincount(g.ravel(), minlength=256)
        kps = orb.detect(g, None); kp_all += len(kps)
        for b in meta[sid]["boxes"]:
            if b["label"] in CLASSES:
                k = sum(1 for kp in kps if b["x"] <= kp.pt[0] <= b["x"] + b["width"] and b["y"] <= kp.pt[1] <= b["y"] + b["height"])
                kp_cls[b["label"]] += k; kp_in += k
        X += [feat(pim[y0:y1, x0:x1]) for _, (x0, y0, x1, y1) in CROPS[sid]]
    X = np.array(X); pr = np.empty(len(Y), dtype=object)
    for tr, te in folds:
        clf = make_pipeline(StandardScaler(), SVC(kernel="rbf", C=10, gamma="scale", class_weight="balanced"))
        clf.fit(X[tr], Y[tr]); pr[te] = clf.predict(X[te])
    pr = pr.astype(str); preds[name] = pr; hists[name] = hist / hist.sum()
    per = f1_score(Y, pr, labels=ALL, average=None, zero_division=0)
    res[name] = {"f1": {c: round(float(v), 3) for c, v in zip(ALL, per)},
                 "macro7": round(float(f1_score(Y, pr, labels=CLASSES, average="macro", zero_division=0)), 3),
                 "macro6": round(float(f1_score(Y, pr, labels=CLS6, average="macro", zero_division=0)), 3),
                 "kp_per_object": {c: round(kp_cls[c] / max(1, n_obj[c]), 1) for c in CLASSES},
                 "kp_on_objects_ratio": round(kp_in / max(1, kp_all), 3), "ms": round(1000 * ms / len(imgs), 2)}
    print(f"{name:26} macro7 {res[name]['macro7']:.3f} macro6 {res[name]['macro6']:.3f} kp {res[name]['kp_on_objects_ratio']:.2f}", flush=True)

br = np.random.default_rng(0); idx = [br.integers(0, len(Y), len(Y)) for _ in range(1000)]
for name in res:
    d = [f1_score(Y[i], preds[name][i], labels=CLASSES, average="macro", zero_division=0)
         - f1_score(Y[i], preds["Original"][i], labels=CLASSES, average="macro", zero_division=0) for i in idx]
    res[name]["delta"] = round(res[name]["macro7"] - res["Original"]["macro7"], 3)
    res[name]["ci"] = [round(float(np.percentile(d, 2.5)), 3), round(float(np.percentile(d, 97.5)), 3)]
(OUT / "results.json").write_text(json.dumps({"images": len(imgs), "objects": n_obj, "crops": dict(Counter(Y.tolist())),
                                              "representative": reps, "methods": res}, indent=1, ensure_ascii=False), encoding="utf-8")

order = sorted(res, key=lambda n: -res[n]["macro7"])


def verdict(n):
    lo, hi = res[n]["ci"]
    return "기준" if n == "Original" else ("확실히 나쁨" if hi < 0 else ("확실히 좋음" if lo > 0 else "차이 없음"))


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=INK2, labelsize=8, length=0)


# ---------------- fig1: per-class F1 4x4
fig, axs = plt.subplots(4, 4, figsize=(16, 15), sharex=True, sharey=True)
yy = np.arange(len(CLASSES))[::-1]
for ax, n in zip(axs.ravel(), order):
    v = [res[n]["f1"][c] for c in CLASSES]; o = [res["Original"]["f1"][c] for c in CLASSES]
    ax.barh(yy, v, height=0.62, color=BLUE, zorder=2)
    ax.scatter(o, yy, marker="|", s=260, color=REF, linewidths=2, zorder=3)
    for y_, x_ in zip(yy, v):
        ax.text(x_ + 0.01, y_, f"{x_:.2f}", va="center", fontsize=7.5, color=INK2)
    ax.set_yticks(yy, CLASSES); ax.set_xlim(0, 1.12); ax.grid(axis="x", color=GRID, zorder=0); style(ax)
    lo, hi = res[n]["ci"]
    ax.set_title(f"{order.index(n) + 1}. {n}\nmacro F1 {res[n]['macro7']:.3f}  ({res[n]['delta']:+.3f}, {verdict(n)})",
                 fontsize=10, color=INK, loc="left", fontweight="bold" if n == order[0] or n == "Original" else "normal")
fig.suptitle(f"전처리 16가지 × 클래스별 F1 (SVM, 사진 {len(imgs)}장, 5-fold)   파란 막대 = 해당 전처리, 회색 눈금 = Original",
             fontsize=14, color=INK, x=0.01, ha="left")
fig.tight_layout(rect=(0, 0, 1, 0.97)); fig.savefig(OUT / "fig1_f1_4x4.png", dpi=110); plt.close(fig)

# ---------------- fig2: rank with CI
fig, ax = plt.subplots(figsize=(10, 7))
yy = np.arange(len(order))[::-1]
for y_, n in zip(yy, order):
    lo, hi = res[n]["ci"]; c = REF if verdict(n) in ("차이 없음", "기준") else ("#ec4647" if hi < 0 else "#008a17")
    ax.plot([lo, hi], [y_, y_], color=c, lw=2, solid_capstyle="round"); ax.scatter([res[n]["delta"]], [y_], s=60, color=c, zorder=3)
    ax.text(0.105, y_, f"{res[n]['macro7']:.3f}  {verdict(n)}", va="center", fontsize=9, color=INK2)
ax.axvline(0, color=INK2, lw=1); ax.set_yticks(yy, order); ax.set_xlim(-0.16, 0.16); style(ax)
ax.grid(axis="x", color=GRID); ax.set_xlabel("Original 대비 macro F1 차이 (점 = 값, 선 = 95% 신뢰구간)", color=INK2)
ax.set_title("전처리 순위 — 선이 0을 넘지 않으면 '확실히' 다름", loc="left", color=INK, fontsize=13)
fig.tight_layout(); fig.savefig(OUT / "fig2_rank.png", dpi=120); plt.close(fig)

# ---------------- fig3: brightness histogram 4x4
fig, axs = plt.subplots(4, 4, figsize=(16, 12), sharex=True)
for ax, n in zip(axs.ravel(), order):
    ax.fill_between(np.arange(256), hists["Original"], color=REF, alpha=0.35, lw=0, label="Original")
    ax.plot(np.arange(256), hists[n], color=BLUE, lw=1.6, label=n)
    top = 1.25 * max(hists["Original"][3:253].max(), hists[n][3:253].max())
    ax.set_ylim(0, top)
    edge = [f"{k} {100 * hists[n][b].sum():.0f}%" for k, b in (("검정", slice(0, 3)), ("흰색", slice(253, 256))) if hists[n][b].sum() > 0.05]
    ax.set_title(n + ("   (" + ", ".join(edge) + " — 축 밖)" if edge else ""), fontsize=10, color=INK, loc="left")
    ax.set_yticks([]); style(ax); ax.set_xlim(0, 255)
fig.suptitle("전처리 16가지 × 밝기 분포 (200장 평균)   파란 선 = 전처리 후, 회색 면 = Original", fontsize=14, color=INK, x=0.01, ha="left")
fig.supxlabel("밝기 (0 = 검정, 255 = 흰색)", color=INK2)
fig.tight_layout(rect=(0, 0, 1, 0.96)); fig.savefig(OUT / "fig3_hist_4x4.png", dpi=110); plt.close(fig)

# ---------------- fig4: keypoints per object 4x4
mx = max(max(res[n]["kp_per_object"].values()) for n in order)
fig, axs = plt.subplots(4, 4, figsize=(16, 15), sharex=True, sharey=True)
yy = np.arange(len(CLASSES))[::-1]
for ax, n in zip(axs.ravel(), order):
    v = [res[n]["kp_per_object"][c] for c in CLASSES]; o = [res["Original"]["kp_per_object"][c] for c in CLASSES]
    ax.barh(yy, v, height=0.62, color=BLUE, zorder=2)
    ax.scatter(o, yy, marker="|", s=260, color=REF, linewidths=2, zorder=3)
    ax.set_yticks(yy, CLASSES); ax.set_xlim(0, mx * 1.1); ax.grid(axis="x", color=GRID, zorder=0); style(ax)
    ax.set_title(f"{n}\n물체 위 특징점 비율 {res[n]['kp_on_objects_ratio']:.2f}", fontsize=10, color=INK, loc="left")
fig.suptitle("전처리 16가지 × 물체 하나당 ORB 특징점 수   파란 막대 = 해당 전처리, 회색 눈금 = Original", fontsize=14, color=INK, x=0.01, ha="left")
fig.tight_layout(rect=(0, 0, 1, 0.97)); fig.savefig(OUT / "fig4_kp_4x4.png", dpi=110); plt.close(fig)

md = ["| 순위 | 전처리 | macro F1 (7) | macro F1 (6, blade 제외) | Original 대비 (95% CI) | 판정 | " + " | ".join(CLASSES) + " | 물체 위 특징점 | ms/장 |",
      "|---|---|---|---|---|---|" + "---|" * len(CLASSES) + "---|---|"]
for i, n in enumerate(order, 1):
    r = res[n]; md.append(f"| {i} | {n} | {r['macro7']:.3f} | {r['macro6']:.3f} | {r['delta']:+.3f} ({r['ci'][0]:+.3f}~{r['ci'][1]:+.3f}) | {verdict(n)} | "
                          + " | ".join(f"{r['f1'][c]:.2f}" for c in CLASSES) + f" | {r['kp_on_objects_ratio']:.2f} | {r['ms']} |")
(OUT / "results.md").write_text("\n".join(md), encoding="utf-8"); print("\n".join(md))

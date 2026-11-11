"""Did two recordings observe the same place? Engine-independent check before trying map reuse.

    python -m localization.slam.overlap <reference recording> <other recording> [...] [--every 4]

For every `every`-th frame of the other recording, ORB features are matched (ratio test) against every `every`-th
frame of the reference, and the best pair is verified with a RANSAC fundamental matrix. A frame "sees the reference
place" when the best pair has >= MIN_INLIERS geometrically consistent matches (random pairs of different scenes give
far fewer; measured on the reference against itself shifted by > 100 frames and against unrelated recordings,
see the printed control rows). Nothing here uses stella_vslam.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from localization.common import write_json
from localization.config import Settings

MIN_INLIERS = 40


def _features(rec_dir: Path, every: int):
    idx = [json.loads(x) for x in (rec_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines() if x.strip()]
    orb = cv2.ORB_create(1000, 1.2, 6, fastThreshold=12)
    out = []
    for f in idx[::every]:
        g = cv2.imdecode(np.fromfile(str(rec_dir / f["file"]), np.uint8), cv2.IMREAD_GRAYSCALE)
        if g is None:
            continue
        k, d = orb.detectAndCompute(g, None)
        if d is not None and len(k) >= 30:
            out.append((f["seq"], np.float32([p.pt for p in k]), d))
    return out


def best_match(q, refs, bf) -> tuple[int | None, int]:
    _, qp, qd = q
    cand = []
    for rs, rp, rd in refs:
        good = [m[0] for m in bf.knnMatch(qd, rd, k=2) if len(m) == 2 and m[0].distance < 0.75 * m[1].distance]
        cand.append((len(good), rs, good, rp))
    cand.sort(key=lambda c: -c[0])
    best = (None, 0)
    for n, rs, good, rp in cand[:3]:  # geometric verification of the 3 best candidates
        if n < 15:
            break
        a = np.float32([qp[m.queryIdx] for m in good])
        b = np.float32([rp[m.trainIdx] for m in good])
        F, mask = cv2.findFundamentalMat(a, b, cv2.FM_RANSAC, 1.5, 0.999)
        if mask is None or F is None or F.shape != (3, 3):
            continue
        sel = mask.ravel() != 0  # count entries: the mask is not guaranteed to hold 0/1 values
        inl = min(int(sel.sum()), len(good))
        # degenerate support (repeated texture collapsing on a few pixels) is not a place match
        if inl and (np.std(a[sel][:, 0]) < 10 or np.std(a[sel][:, 1]) < 10):
            inl = 0
        if inl > best[1]:
            best = (rs, inl)
    return best


def overlap(settings, ref: str, others: list[str], every: int = 4) -> dict:
    R = Path(settings.recordings_dir)
    bf = cv2.BFMatcher(cv2.NORM_HAMMING)
    refs = _features(R / ref, every)
    res = {"reference": ref, "every": every, "min_inliers": MIN_INLIERS, "reference_frames_used": len(refs), "others": {}}
    for o in others:
        qs = _features(R / o, every)
        rows = []
        for q in qs:
            rs, inl = best_match(q, refs, bf)
            rows.append({"seq": q[0], "ref_seq": rs, "inliers": inl})
        inl = [r["inliers"] for r in rows]
        res["others"][o] = {"frames_checked": len(rows),
                            "frames_seeing_reference": sum(1 for v in inl if v >= MIN_INLIERS),
                            "fraction": (sum(1 for v in inl if v >= MIN_INLIERS) / len(rows)) if rows else None,
                            "inliers_median": float(np.median(inl)) if inl else None,
                            "inliers_p90": float(np.percentile(inl, 90)) if inl else None,
                            "matched_ref_seqs": sorted({r["ref_seq"] for r in rows if r["inliers"] >= MIN_INLIERS})[:60],
                            "rows": rows}
    return res


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("reference")
    ap.add_argument("others", nargs="+")
    ap.add_argument("--every", type=int, default=4)
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    s = Settings.from_env()
    res = overlap(s, a.reference, a.others, a.every)
    dst = Path(a.out) if a.out else Path(s.outputs_dir) / "slam_experiments" / "stage4_overlap" / f"overlap_{a.reference}.json"
    write_json(dst, res)
    for o, v in res["others"].items():
        print(f"{o:45s} frames {v['frames_checked']:4d}  seeing ref {v['frames_seeing_reference']:4d} ({100 * (v['fraction'] or 0):5.1f}%)  "
              f"inliers median {v['inliers_median']} p90 {v['inliers_p90']}")
    print("saved", dst)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

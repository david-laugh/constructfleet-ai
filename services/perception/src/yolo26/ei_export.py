"""Edge Impulse 프로젝트의 사진과 박스를 PC 로 내려받는다 (읽기 전용 — 프로젝트를 바꾸지 않는다).
다시 실행하면 새 사진만 받고 라벨(meta.json)은 최신으로 덮어쓴다.

    python services/perception/src/yolo26/ei_export.py
    -> data/vision/ei-dataset/{img/<id>.jpg, meta.json}

meta[id] = {name, split: train|test, kind: real|synthetic, disabled, boxes: [{label, x, y, width, height}]}
합성 사진 = 파일 이름이 sd_ / aug_ 로 시작 (Stable Diffusion img2img, 2026-11-20·27)
"""
from __future__ import annotations

import json
import sys
import urllib.request
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from common import EI_BASE, EI_DIR, EI_PROJECT, ei_get, ei_key  # noqa: E402


def main() -> None:
    (EI_DIR / "img").mkdir(parents=True, exist_ok=True)
    meta, new = {}, 0
    for cat, split in (("training", "train"), ("testing", "test")):
        off = 0
        while True:
            r = ei_get(f"/api/{EI_PROJECT}/raw-data?category={cat}&limit=500&offset={off}")
            if "samples" not in r:
                raise SystemExit(f"API error: {r.get('error')}")
            for s in r["samples"]:
                p = EI_DIR / "img" / f"{s['id']}.jpg"
                if not p.exists():
                    q = urllib.request.Request(f"{EI_BASE}/api/{EI_PROJECT}/raw-data/{s['id']}/image",
                                               headers={"x-api-key": ei_key()})
                    p.write_bytes(urllib.request.urlopen(q, timeout=60).read())
                    new += 1
                n = s["filename"]
                meta[str(s["id"])] = {"name": n, "split": split, "disabled": bool(s["isDisabled"]),
                                      "kind": "synthetic" if n.startswith(("sd_", "aug_")) else "real",
                                      "boxes": s["boundingBoxes"]}
            if len(r["samples"]) < 500:
                break
            off += 500
    (EI_DIR / "meta.json").write_text(json.dumps(meta, ensure_ascii=False), encoding="utf-8")
    c = Counter((v["split"], v["kind"], "off" if v["disabled"] else "on") for v in meta.values())
    print("downloaded new", new, "| total", len(meta))
    for k, v in sorted(c.items()):
        print(" ", k, v)
    print("boxes (enabled)", dict(Counter(b["label"] for v in meta.values() if not v["disabled"] for b in v["boxes"])))


if __name__ == "__main__":
    main()

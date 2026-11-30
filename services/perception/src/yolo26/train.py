"""YOLO26n 학습 (GPU) -> 검증(val) 사진으로 기준값(conf) 선택 -> 시험(test) 사진 채점.
기준값은 시험 사진이 아니라 검증 사진으로 고른다 (시험 점수가 부풀지 않게).

    python services/perception/src/yolo26/train.py --method "Original" [--imgsz 320] [--epochs 100] [--seed 0] [--synthetic]
    -> data/vision/yolo-runs/<name>/weights/best.pt, data/vision/yolo-runs/summary.json 에 결과 추가

필요: CUDA 용 PyTorch + ultralytics>=8.4 (README 참고). 사전학습 가중치 yolo26n.pt 는 처음 실행할 때 자동으로 받는다.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from build_dataset import build, tag_of  # noqa: E402
from common import CLASSES, DS_DIR, RUNS_DIR  # noqa: E402
from prep16 import METHODS  # noqa: E402
from score import score  # noqa: E402

CONFS = (0.25, 0.3, 0.35, 0.4, 0.45, 0.5, 0.55, 0.6, 0.65)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--method", default="Original", choices=list(METHODS))
    ap.add_argument("--synthetic", action="store_true")
    ap.add_argument("--imgsz", type=int, default=320)
    ap.add_argument("--epochs", type=int, default=100)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--weights", default="yolo26n.pt")
    ap.add_argument("--name", help="결과 폴더 이름 (기본: <데이터셋>_<imgsz>_e<epochs>_s<seed>)")
    ap.add_argument("--rebuild", action="store_true", help="데이터셋을 다시 만든다 (라벨이 바뀌었을 때)")
    a = ap.parse_args()

    tag = tag_of(a.method, a.synthetic)
    if a.rebuild or not (DS_DIR / tag / "data.yaml").exists():
        build(a.method, a.synthetic)
    name = a.name or f"{tag}_{a.imgsz}_e{a.epochs}_s{a.seed}"

    from ultralytics import YOLO
    t0 = time.time()
    YOLO(a.weights).train(data=str(DS_DIR / tag / "data.yaml"), epochs=a.epochs, imgsz=a.imgsz,
                          batch=32 if a.imgsz <= 480 else 16, device=0, workers=0, seed=a.seed, patience=30,
                          project=str(RUNS_DIR), name=name, exist_ok=True, verbose=False, plots=False)
    model = YOLO(str(RUNS_DIR / name / "weights" / "best.pt"))
    val = {c: score("", tag, c, a.imgsz, "val", model)["all"]["f1"] for c in CONFS}
    conf = max(val, key=val.get)
    test = score("", tag, conf, a.imgsz, "test", model)

    summ_p = RUNS_DIR / "summary.json"
    summ = json.loads(summ_p.read_text(encoding="utf-8")) if summ_p.exists() else {}
    summ[name] = {"method": a.method, "synthetic": a.synthetic, "imgsz": a.imgsz, "epochs": a.epochs, "seed": a.seed,
                  "minutes": round((time.time() - t0) / 60, 1), "val_f1_by_conf": val, "conf": conf, "test": test}
    summ_p.write_text(json.dumps(summ, indent=1), encoding="utf-8")
    print(f"== {name}: conf {conf} (val F1 {val[conf]}) | test F1 {test['all']['f1']} "
          f"(P {test['all']['precision']} R {test['all']['recall']}) | "
          + " ".join(f"{c} {test[c]['f1']}" for c in CLASSES))


if __name__ == "__main__":
    main()

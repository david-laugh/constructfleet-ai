"""YOLO 학습 (GPU, 박스 검출 또는 세그멘테이션) -> 검증(val) 사진으로 기준값(conf) 선택 -> 시험(test) 사진 채점.
기준값은 시험 사진이 아니라 검증 사진으로 고른다 (시험 점수가 부풀지 않게).

    python services/perception/src/yolo26/train.py --method "Original" [--weights yolo11n.pt] [--seg] [--imgsz 320] [--epochs 100] [--seed 0] [--synthetic]
    --seg : 세그멘테이션 (build_seg.py 로 만든 <tag>_seg 데이터셋, 가중치는 yolo11n-seg.pt / yolo26n-seg.pt)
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
    ap.add_argument("--weights", default="yolo26n.pt", help="yolo26n.pt, yolo11n.pt, yolo26n-seg.pt, yolo11n-seg.pt")
    ap.add_argument("--seg", action="store_true", help="세그멘테이션 데이터셋(<tag>_seg) 사용")
    ap.add_argument("--name", help="결과 폴더 이름 (기본: <가중치>_<데이터셋>_<imgsz>_e<epochs>_s<seed>)")
    ap.add_argument("--rebuild", action="store_true", help="데이터셋을 다시 만든다 (라벨이 바뀌었을 때)")
    ap.add_argument("--score-only", action="store_true", help="이미 학습한 best.pt 를 채점만 한다")
    a = ap.parse_args()

    tag = base = tag_of(a.method, a.synthetic)
    if a.rebuild or not (DS_DIR / tag / "data.yaml").exists():
        build(a.method, a.synthetic)
    if a.seg:
        tag += "_seg"
        if not (DS_DIR / tag / "data.yaml").exists():
            raise SystemExit(f"{tag} 없음: build_seg.py 를 먼저 실행")
    name = a.name or f"{Path(a.weights).stem}_{tag}_{a.imgsz}_e{a.epochs}_s{a.seed}"

    from ultralytics import YOLO
    t0 = time.time()
    if not a.score_only:
        YOLO(a.weights).train(data=str(DS_DIR / tag / "data.yaml"), epochs=a.epochs, imgsz=a.imgsz,
                              batch=32 if a.imgsz <= 480 else 16, device=0, workers=0, seed=a.seed, patience=30,
                              project=str(RUNS_DIR), name=name, exist_ok=True, verbose=False, plots=False)
    model = YOLO(str(RUNS_DIR / name / "weights" / "best.pt"))
    # 채점은 사람이 그린 박스(박스 데이터셋) 기준 — 세그멘테이션도 같은 정답으로 비교
    val = {c: score("", base, c, a.imgsz, "val", model)["all"]["f1"] for c in CONFS}
    conf = max(val, key=val.get)
    test = score("", base, conf, a.imgsz, "test", model)
    mv = model.val(data=str(DS_DIR / tag / "data.yaml"), split="test", imgsz=a.imgsz, device=0, verbose=False, plots=False)
    maps = {"box_map50": round(float(mv.box.map50), 3), "box_map50_95": round(float(mv.box.map), 3)}
    if a.seg:
        maps.update(mask_map50=round(float(mv.seg.map50), 3), mask_map50_95=round(float(mv.seg.map), 3))

    summ_p = RUNS_DIR / "summary.json"
    summ = json.loads(summ_p.read_text(encoding="utf-8")) if summ_p.exists() else {}
    summ[name] = {"weights": a.weights, "seg": a.seg, "method": a.method, "synthetic": a.synthetic, "imgsz": a.imgsz, "epochs": a.epochs, "seed": a.seed,
                  "minutes": round((time.time() - t0) / 60, 1), "val_f1_by_conf": val, "conf": conf, "test": test, "test_map": maps}
    summ_p.write_text(json.dumps(summ, indent=1), encoding="utf-8")
    print(f"== {name}: conf {conf} (val F1 {val[conf]}) | test F1 {test['all']['f1']} "
          f"(P {test['all']['precision']} R {test['all']['recall']}) | "
          + " ".join(f"{c} {test[c]['f1']}" for c in CLASSES) + f" | {maps}")


if __name__ == "__main__":
    main()

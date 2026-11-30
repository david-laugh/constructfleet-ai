# yolo26 — 16가지 전처리 비교 + YOLO26n 학습 (6클래스)

Edge Impulse 프로젝트(1164947)의 라벨을 PC로 받아서 아래 순서로 진행한다.

1. 16가지 전처리를 비교한다.
2. YOLO26n을 GPU로 학습한다.
3. 실제 시험 사진으로 채점한다.

blade는 제외하고 `ball doll robot material cone box` 6클래스만 쓴다.

결과와 판단 근거는 [`docs/reports/member-03/2026-11-30-prep16-and-yolo26n-training.md`](../../../../docs/reports/member-03/2026-11-30-prep16-and-yolo26n-training.md)에 있다.

| 파일 | 하는 일 |
|---|---|
| `common.py` | 경로, 클래스, Edge Impulse API(읽기 전용), F1 계산 |
| `ei_export.py` | Edge Impulse 사진과 박스를 `data/vision/ei-dataset/`로 받는다. 다시 실행하면 새 사진만 받는다 |
| `prep16.py` | 16가지 전처리 함수와 파라미터 |
| `prep_study.py` | 분석용 20% 사진으로 4×4 그리드, ORB 특징점, SVM 클래스별 F1, 부트스트랩 신뢰구간을 낸다 |
| `build_dataset.py` | 전처리 1가지를 적용해 YOLO 데이터셋을 만든다 (val은 Training 실제 사진의 15%, test는 Test 실제 사진) |
| `train.py` | YOLO26n을 GPU로 학습하고, val로 기준값(conf)을 고른 뒤 test로 채점한다 |
| `score.py` | 채점: 예측 중심이 같은 클래스 정답 박스 안이면 TP (FOMO 채점과 같은 기준) |

## 준비 (Windows, RTX 3050에서 확인)

```powershell
python -m venv $HOME\yolo-gpu-venv
& $HOME\yolo-gpu-venv\Scripts\python.exe -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128
& $HOME\yolo-gpu-venv\Scripts\python.exe -m pip install ultralytics scikit-learn opencv-python
```

- 확인한 버전: Python 3.14.8, torch 2.11.0+cu128, ultralytics 8.4.175, scikit-learn 1.9.1, OpenCV 5.1.
- OpenCV 5에는 `HOGDescriptor`가 없어서 HOG는 numpy로 직접 계산한다.
- Edge Impulse API key는 `data/secrets/edge_impulse.key`에 둔다. 이 경로는 Git에 올라가지 않는다.
- 데이터 위치를 바꾸려면 환경변수 `DG_VISION_DIR`를 지정한다. 기본값은 `data/vision`이다.

## 실행

```powershell
$py = "$HOME\yolo-gpu-venv\Scripts\python.exe"
& $py services/perception/src/yolo26/ei_export.py                       # 1. 라벨 받기 (Edge Impulse 는 바꾸지 않음)
& $py services/perception/src/yolo26/prep_study.py                      # 2. 16가지 전처리 비교 (약 5분, CPU)
& $py services/perception/src/yolo26/train.py --method Original --rebuild  # 3. 학습 + 채점 (100 epoch 약 20분)
```

- 학습 결과는 `data/vision/yolo-runs/<이름>/weights/best.pt`에 저장된다.
- 요약은 `data/vision/yolo-runs/summary.json`에 저장된다.
- 실제로 쓸 때는 `summary.json`의 `conf` 값(검증 사진으로 고른 기준값)을 그대로 쓴다.

> 로봇 카메라 사진과 그리드 이미지는 촬영 장소가 보이므로 Git에 올리지 않는다.

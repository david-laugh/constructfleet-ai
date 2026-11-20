# 3클래스 학습 데이터 수집 가이드

객체 인식 대상: `ball` (잔재, 공 3개) · `doll` (작업자·장애물, 인형) · `container` (자재, 반찬통).
로봇 카메라(320×240) 사진으로 학습한다. 도구: `src/dataset_tool.py`.

```text
① check (PC 웹캠)  →  ② collect (로봇 카메라)  →  ③ prelabel (자동 라벨 초안)
     →  ④ 라벨 확인·수정  →  ⑤ 학습 (Edge Impulse 또는 YOLO)  →  ⑥ 성능 평가
```

## ① 사전 확인 — 로봇 없이 PC 웹캠으로

사전학습 모델(COCO)이 우리 물체를 무엇으로 보는지 확인한다. 자동 라벨이 얼마나 맞을지 미리 알 수 있다.

```bash
python services/perception/src/dataset_tool.py check --source 0 --all   # COCO 80 클래스 전부 표시
python services/perception/src/dataset_tool.py check --source 0         # 우리 3클래스로 바꿔서 표시
```

- 공 → `sports ball` / `apple` / `orange`, 인형 → `teddy bear`, 반찬통 → `bowl` / `cup` 으로 잡히면 자동 라벨이 붙는다.
- 반찬통이 다른 이름(예: `book`, `cake`)으로 잡히면 그 COCO 번호를 `--map` 에 넣는다.
  예: `--map "ball=32,47,49;doll=77;container=45,41,73"`
- 아예 안 잡히는 물체는 ④ 에서 직접 그린다.

## ② 로봇 카메라로 수집

```bash
python services/perception/src/dataset_tool.py collect --manual --per-scene 8             # 추천: SPACE 1번 = 1장
python services/perception/src/dataset_tool.py collect --manual --only bg-white mix-half # 일부 장면만
```

카메라 AP 에 한 번 접속하고, 끝나면 원래 Wi-Fi 로 돌아온다. 창에 실시간 화면이 보인다.
`--manual`: **SPACE** = 1장 찍기 (물체를 옮기거나 돌린 뒤 다시 SPACE), **n** = 다음 장면, **q** = 그만.
`--manual` 없이: SPACE 를 누르면 그 장면을 연속으로 찍는데, 간격이 짧아 비슷한 사진이 되기 쉽다.
카메라 영상이 잠깐 끊기면 자동으로 다시 연결한다 (최대 10회).

| 그룹 | 장면 | 목적 |
|---|---|---|
| `ball` / `doll` / `cont` | 클래스별 30 / 60 / 90 / 120 cm | 거리마다 크기가 달라도 찾도록 |
| `mix` | 섞어 놓기 (가까이·멀리), 겹치기, 화면 가장자리, 반만 보이게(`mix-half`) | 여러 물체 동시 검출, 가림·잘림 |
| `light` / `bg` | 어두운 조명·그림자, 흰 벽(`bg-white`, A4 용지 세우기), 다른 배경 | 환경 변화에 강하게 |
| `empty` / `distractor` | 빈 바닥, 비슷한 다른 물건 | 오검출 줄이기 |

팁
- 같은 장면에서 비슷한 사진만 많으면 효과가 적다. 위치·방향·순서를 계속 바꾼다.
- 클래스마다 박스가 **최소 100개** 이상 되도록 한다 (공 3개가 한 사진에 있으면 박스 3개).
- 측정용(성능 평가) 사진은 학습 사진과 따로 다른 날·다른 배치로 찍는다.

## ③ 자동 라벨 초안

```bash
python services/perception/src/dataset_tool.py prelabel
python services/perception/src/dataset_tool.py stats      # 장면별·클래스별 박스 수
```

`data/vision/dataset/labeled/` 에 만들어진다.

| 폴더 | 용도 |
|---|---|
| `edgeimpulse/` | 사진 + `bounding_boxes.labels` → Edge Impulse 에 그대로 업로드 |
| `yolo/` | `data.yaml` + images/labels (train 80 % / val 20 %) → PC 에서 YOLO 미세조정 |
| `preview/` | 박스를 그린 확인용 사진 |

## ④ 라벨 확인·수정

- `preview/` 를 훑어보고 빠진 박스·틀린 박스가 있는 사진을 적어 둔다.
- Edge Impulse: Data acquisition → Upload data → `edgeimpulse/` 폴더 전체 선택 → Labeling queue 에서 고친다.
- 박스는 물체에 딱 맞게, 가려진 물체는 보이는 부분만 그린다.

## ⑤ 학습 — 두 가지 방법

| | A. Edge Impulse (팀 기본) | B. YOLO 미세조정 (PC) |
|---|---|---|
| 방법 | Impulse: Image 320×320 → Object detection (YOLO-Pro 또는 FOMO) | `yolo train model=yolo26n.pt data=data/vision/dataset/labeled/yolo/data.yaml imgsz=320 epochs=80` |
| 장점 | 웹에서 라벨 수정·학습·배포 한 번에, ESP32 배포 가능 | 현재 `ball_bench.py` 그대로 사용, 박스 정확도 높음 |
| 결과 | `.eim` / `.onnx` → `ball_bench.py --detector eim` / `onnx` | `runs/detect/train/weights/best.pt` → `ball_bench.py --model best.pt --classes 0,1,2` |

두 결과를 같은 평가 사진으로 비교해 정한다.

## ⑥ 성능 평가

학습에 쓰지 않은 사진·현장에서 `measure_series.py` / `ball_bench.py run` 으로 측정하고 `docs/benchmarks/vision-performance.md` §8 에 기록한다.
목표 (초안): 90 cm 이내 클래스별 검출률 ≥ 90 %, 빈 바닥 오검출 ≤ 5 %, 클래스 혼동 ≤ 5 %.

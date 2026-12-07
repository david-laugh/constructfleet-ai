# 작업 보고서 — 2026-12-01 blade 포함 7클래스 YOLO 학습

| 항목 | 내용 |
|---|---|
| 작성자 | 이수민 (Member 03) |
| 요청 | 팀장님 요청: blade를 넣어서 다시 학습한다 |
| 비교 대상 | [2026-12-01-yolo11n-yolo26n-box-and-seg.md](2026-12-01-yolo11n-yolo26n-box-and-seg.md) — blade를 뺀 6클래스 결과 |
| 코드 | [`services/perception/src/yolo26/`](../../../services/perception/src/yolo26/README.md). 환경변수 `DG_WITH_BLADE=1`을 주면 7클래스로 학습한다 |
| 비고 | 모델 파일(.pt)은 저장소에 올리지 않고 Google Drive로 공유한다. 사진과 라벨도 올리지 않았다 |

## 요약

- **blade를 넣어도 4개 모델 모두 시험 F1이 0.93을 넘었다** (0.957~0.964).
- **6클래스와 비교하면 차이가 0.001~0.007이다.** seed만 바꿔도 생기는 흔들림(약 ±0.008)보다 작아서, blade를 넣어도 다른 클래스 성능이 떨어지지 않는다고 볼 수 있다.
- **blade는 거의 다 맞힌다.** 박스 모델 2개는 시험 사진의 blade 46개를 모두 맞혔다. 놓침과 오탐이 모두 0개다.

## 1. 조건 (6클래스 학습과 같음)

6클래스 학습과 **사진, 분할, 설정이 모두 같다.** 바뀐 건 blade 박스를 라벨에 넣은 것 하나뿐이다.
- 학습 직전에 Edge Impulse를 다시 확인했고, 6클래스 학습 이후 바뀐 라벨은 0개였다.
- 6클래스 학습 때 blade만 있던 사진은 '빈 배경'으로 들어갔다. 이번에는 그 사진들이 blade 정답으로 들어갔다.

| 항목 | 값 |
|---|---|
| 클래스 | ball, doll, robot, material, cone, box, **blade** |
| 데이터셋 | `parkyeoreum-project-1-export.zip` (Edge Impulse에서 내보낸 파일, 사진 2,401장). 실제 사진 1,645장만 썼다. 끈 사진 71장(11-18 첫 촬영)과 합성 사진 685장은 쓰지 않았다 |
| 사진 | 학습 1,124 / 검증 198 / 시험 323 (Edge Impulse Training 1,322장을 seed 0으로 나눠 15 %를 검증으로, Testing 323장을 시험으로) |
| 박스 | 3,530개: ball 1,207 · cone 597 · doll 513 · material 435 · box 343 · blade 228 · robot 207 (시험 정답 676개) |
| blade 박스 | 학습 157 / 검증 25 / 시험 46 |
| 세그멘테이션 라벨 | SAM 2.1로 자동 생성. 물체 3,530개 모두 변환했고 실패는 0개였다 (blade 228개 포함). 사람 검토 전이다 |
| 환경 | PyTorch 2.7.1 + CUDA 12.8, Ultralytics 8.4.223, RTX 3050 |
| 학습 | imgsz 320, 100 epoch, batch 32, seed 0. 시간은 박스 모델이 약 12분, 세그멘테이션 모델이 15~22분 |
| 채점 | 이전과 같다. 기준값(conf)은 검증 사진으로 고르고, 시험 사진에서 '예측 중심이 정답 박스 안에 있는가'로 F1을 계산한다 |

## 2. 결과

| 모델 | conf | **시험 F1 (7클래스)** | 6클래스 때 | 맞힘 / 오탐 / 놓침 | blade (맞힘 / 오탐 / 놓침) | mask mAP50 |
|---|---|---|---|---|---|---|
| YOLO11n (박스) | 0.50 | 0.962 | 0.966 | 646 / 21 / 30 | **46 / 0 / 0** | — |
| **YOLO26n (박스)** | 0.40 | **0.964** | 0.965 | 651 / 24 / 25 | **46 / 0 / 0** | — |
| YOLO11n-seg | 0.45 | 0.957 | 0.958 | 652 / 35 / 24 | 43 / 2 / 3 | 0.939 |
| YOLO26n-seg | 0.40 | 0.957 | 0.964 | 658 / 41 / 18 | 45 / 1 / 1 | **0.947** |

클래스별 F1:

| 모델 | ball | doll | robot | material | cone | box | blade |
|---|---|---|---|---|---|---|---|
| YOLO11n | 0.97 | 0.91 | 0.99 | 0.96 | 0.94 | 0.99 | 1.00 |
| YOLO26n | 0.98 | 0.93 | 1.00 | 0.94 | 0.94 | 0.99 | 1.00 |
| YOLO11n-seg | 0.98 | 0.93 | 0.99 | 0.92 | 0.96 | 0.96 | 0.95 |
| YOLO26n-seg | 0.97 | 0.94 | 1.00 | 0.92 | 0.94 | 0.97 | 0.98 |

- 예전(11/27, FOMO)에는 blade와 robot이 많이 헷갈렸다. 이번에는 robot이 0.99~1.00이고 blade도 0.95~1.00이라서 **서로 헷갈리지 않는다**.
- 7클래스에서 가장 낮은 클래스는 doll(0.91~0.94)과 material(0.92~0.96)이다.

## 3. 공유한 모델 파일 (Google Drive)

| zip | 안에 든 것 |
|---|---|
| `yolo-6class-models.zip` | blade를 뺀 6클래스 모델 4개와 README.txt (클래스 번호, 권장 conf, F1) |
| `yolo-7class-models.zip` | blade를 넣은 7클래스 모델 4개와 README.txt |

모델을 쓸 때는 README.txt에 적힌 **권장 conf**를 써야 한다. 기본값 0.25로 쓰면 오탐이 늘어난다.

## 4. 코드 변경

- `common.py`: 환경변수 `DG_WITH_BLADE=1`이면 클래스 목록에 blade를 추가한다(7클래스). 데이터셋 이름과 결과 이름에는 `_blade`가 붙어서 6클래스 결과와 섞이지 않는다.
- `build_dataset.py`: 데이터셋 이름에 `_blade`를 붙인다.

```powershell
$env:DG_WITH_BLADE = "1"
& $py services/perception/src/yolo26/build_dataset.py --method Original
& $py services/perception/src/yolo26/build_seg.py --tag original_blade
& $py services/perception/src/yolo26/train.py --weights yolo26n.pt
& $py services/perception/src/yolo26/train.py --weights yolo26n-seg.pt --seg
```

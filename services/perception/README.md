# perception

> **상태: 미구현.** 컨테이너는 대기 명령만 실행하는 개발용 빈 컨테이너다. 검출 모델·라이브러리는 설치되어 있지 않다.

| 항목 | 내용 |
|---|---|
| 주관 | Member 02 |
| 초기 검증 | P0-1 MechDog Vision 성능 (주관), P0-3 Perception Latency (협력) |
| 장기 기능 영역 | Object Perception — Detection, Tracking, Multi-Robot Object Observation, Object Localization |
| Compose 서비스 | `perception` (`backend` 네트워크) |

## 책임

- 카메라 영상 수신 및 처리
- 공(ball) 및 필요한 객체 검출
- 검출 결과를 픽셀 좌표 기준 `ObjectDetection` 으로 생성 (지도 좌표 변환은 선택)

## Input / Output

| 방향 | Message | 상대 |
|---|---|---|
| In | 카메라 프레임 (영상 인터페이스, 방식 TBD) | MechDog / robot-gateway 중계 |
| Out | `ObjectDetection` | world-model |
| Out (실험) | `VisionMetrics`, `PipelineTiming` (receive / perception_completed) | 실험 기록 |

영상은 MQTT 로 받지 않는다. 직접 수신으로 결정되면 `compose.yaml` 에서 `robot-lan` 네트워크를 추가한다.

## 초기 검증 작업 (P0-1)

측정 계획: [`docs/benchmarks/vision-performance.md`](../../docs/benchmarks/vision-performance.md)

- [x] 카메라 모듈·스트리밍 방식 확인 (2026-11-11)
- [ ] 해상도별 수신 FPS, 전송 지연, 프레임 손실 측정
- [ ] 공 색상·크기·거리·조명·가림 조건별 검출 가능성 확인 (1차: 20·50 cm, 2026-11-11)
- [x] 검출 결과의 `ObjectDetection` 표현 가능성 확인 (`ball_bench.py` 출력)
- [ ] 영상 인터페이스 사양을 `blueprints/current/interfaces.md` §5 에 반영 (P0-4 담당자에게 공유)

## 디렉터리

```text
perception/
├── Dockerfile         # 잠정 base: python:3.12-slim, CMD = sleep infinity
├── README.md
├── model-pipeline.md  # 사전학습 모델 → MechDog 적용 → Edge Impulse 업로드 절차
├── requirements.txt   # ball_bench.py 의존성
└── src/
    ├── ball_bench.py      # P0-1 공 검출 성능 측정, MQTT 검출 결과 전송
    ├── cam_session.py     # 카메라 AP 자동 접속 → ball_bench → 원래 Wi-Fi 복귀
    └── measure_series.py  # 거리·가림·보행·공 없음 조건을 안내하며 연속 측정
```

## MQTT 출력

`--mqtt-host` 를 주면 `dogistics/v1/robots/{robot_id}/detections` (ObjectDetection, 공마다) 와
`dogistics/v1/metrics/pipeline-timing` (PipelineTiming, 프레임마다) 을 보낸다. 자세한 내용: [`model-pipeline.md`](model-pipeline.md) ⑦

## P0-1 측정 도구 `src/ball_bench.py`

전체 절차는 [`model-pipeline.md`](model-pipeline.md) 를 본다.
PC 를 카메라 AP(`HW_ESP32S3CAM`)에 연결하고 `http://192.168.5.1:81/stream` 을 받는다.
카메라 펌웨어와 `/control` 은 바꾸지 않는다. 결과는 `data/vision/<세션>/` 에 저장된다 (`data/` 는 Git 제외).

```bash
pip install -r services/perception/requirements.txt

# 조건 1개 = 세션 1개 (vision-metrics.v1 / object-detection.v1 JSONL + 샘플 이미지). 기본 = 사전학습 YOLO26n
python services/perception/src/ball_bench.py run --session d100-o0 --distance-m 1.0 --occlusion 0 --show
python services/perception/src/ball_bench.py run --session empty --no-ball

# 전체 세션 Markdown 요약표
python services/perception/src/ball_bench.py summary

# (미세조정이 필요할 때) MechDog 카메라 사진 수집
python services/perception/src/ball_bench.py capture --frames 200
```

| 검출기 | 모델 | 실행 환경 |
|---|---|---|
| `yolo` (기본) | 사전학습 YOLO26n `.pt` 또는 export 한 `.onnx`, COCO `sports ball` | Windows 포함 |
| `color` | 없음 (HSV 기준선, `--hsv` 로 색 범위 지정) | 어디서나 |
| `onnx` | Edge Impulse FOMO `.onnx` (Dashboard → Download block output) | Windows 포함 |
| `eim` | Edge Impulse `.eim` (Deployment → Linux x86_64) | Linux / WSL / Docker |

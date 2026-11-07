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

- [ ] 카메라 모듈·스트리밍 방식 확인
- [ ] 해상도별 수신 FPS, 전송 지연, 프레임 손실 측정
- [ ] 공 색상·크기·거리·조명·가림 조건별 검출 가능성 확인
- [ ] 검출 결과의 `ObjectDetection` 표현 가능성 확인
- [ ] 영상 인터페이스 사양을 `blueprints/current/interfaces.md` §5 에 반영 (P0-4 담당자에게 공유)

## 디렉터리

```text
perception/
├── Dockerfile   # 잠정 base: python:3.12-slim, CMD = sleep infinity
├── README.md
└── src/
```

# Initial Validation Plan — 초기 기술 검증 (P0)

| 항목 | 내용 |
|---|---|
| 상태 | Draft |
| 범위 | 아래 네 가지 기술 검증만 우선 수행. 협동 탐색·운송 알고리즘은 이번 범위가 아님 |
| 측정 기록 | [`docs/benchmarks/`](../../docs/benchmarks/) |

검증은 별도의 임시 애플리케이션이 아니라 **정식 서비스 모듈 내부**에서 수행하며, 결과는 해당 모듈의 실제 기능으로 확장된다.

## 1. 검증 항목

| ID | 항목 | 목적 | 담당 모듈 | 주관 | 산출물 | 측정 문서 |
|---|---|---|---|---|---|---|
| P0-1 | MechDog Vision 성능 | 실제 카메라 영상의 품질과 객체 인식 가능성 확인 | `perception`, `robot-gateway` | Member 02 | 카메라 성능 측정 기준, `ObjectDetection` / `VisionMetrics` 계약 | [vision-performance.md](../../docs/benchmarks/vision-performance.md) |
| P0-2 | 이동·회전 가능 범위 | 제한된 공간에서의 이동 능력과 물리적 한계 확인 | `robot-gateway`, `firmware/mechdog` | Member 01 | 이동 제약 조건, 지원 명령 목록, `RobotCommand` action 확정, `MotionMetrics` | [motion-capability.md](../../docs/benchmarks/motion-capability.md) |
| P0-3 | 인식–판단–제어 주기 | 영상 인식부터 행동 실행까지 지연·안정성 측정 | `robot-gateway`, `perception`, `coordinator` | Member 04 | E2E 측정 계획, `PipelineTiming` 기록 규격 | [control-timing.md](../../docs/benchmarks/control-timing.md) |
| P0-4 | 로봇 현재 위치 추정 | VO / Visual SLAM 기반 위치·방향 추정 가능성 검증 | `localization` | Member 03 | `RobotPose` 계약, Localization 평가 기준, 기술 후보 비교 | [localization-accuracy.md](../../docs/benchmarks/localization-accuracy.md) |

## 2. 상호 의존성

```text
                 P0-1 Vision  (stream method, resolution, FPS, latency)
                   |                         |
                   | video interface         | frame receive time
                   v                         v
          P0-4 Localization            P0-3 Control Timing
          (VO / Visual SLAM)           (Capture -> Execution latency)
                   ^                         ^
                   | commanded vs measured   | command sent / response time
                   | motion                  |
                 P0-2 Motion  (supported commands, motion error, response reporting)
```

| 의존 관계 | 설명 |
|---|---|
| P0-1 → P0-4 | Localization 은 Vision 담당자가 확인한 영상 수신 방식·해상도·FPS 를 사용한다 |
| P0-1 → P0-3 | 파이프라인의 Capture / Reception 단계 시각은 영상 인터페이스에서 얻는다 |
| P0-2 → P0-3 | 명령 송신·응답 시각과 펌웨어 응답 보고 가능 여부는 Gateway 담당자가 제공한다 |
| P0-2 → P0-4 | 명령한 이동량·회전량과 실측값을 VO 추정 결과 비교 기준으로 사용할 수 있다 |
| 공통 | `robot_id`, 타임스탬프(UTC), 단위(SI) 규칙은 [`contracts/README.md`](../../contracts/README.md) 를 따른다 |

**선행 공통 작업**: MechDog 통신 방식과 카메라 스트리밍 방식 확인 (Member 01 + Member 02).
이 정보가 확인되기 전까지 다른 검증은 측정 절차·기록 형식 준비까지만 진행한다.

## 3. 장기 기능과의 연결

| 현재 검증 | 확장되는 장기 기능 |
|---|---|
| P0-1 Vision | Object Perception — Object Detection, Tracking, Multi-Robot Object Observation, Object Localization |
| P0-2 Movement | Robot Motion & Navigation — Motion Control, Path Following, Obstacle Avoidance, Navigation Constraints, Transport Manipulation |
| P0-3 Timing | Real-Time Control Pipeline |
| P0-4 Localization | Multi-Robot Localization & Shared Mapping |

## 4. 범위 밖 (이번 단계에서 하지 않음)

- 다중 로봇 작업 할당 알고리즘, 경로 계획, 협동 운송 로직
- world-model 의 실제 관측 통합 로직
- 합격 기준 수치 확정 — 실제 MechDog 성능, 미로 크기, 통로 폭 확인 후 결정 (모든 기준은 현재 `TBD`)

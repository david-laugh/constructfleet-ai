# localization

> **상태: 미구현.** 컨테이너는 대기 명령만 실행하는 개발용 빈 컨테이너다. VO/SLAM 라이브러리는 설치되어 있지 않다.

| 항목 | 내용 |
|---|---|
| 주관 | Member 03 |
| 초기 검증 | P0-4 로봇 현재 위치 추정 — Visual Odometry / Visual SLAM (주관, 최우선) |
| 장기 기능 영역 | Multi-Robot Localization & Shared Mapping |
| Compose 서비스 | `localization` (`backend` 네트워크) |

## 책임

- Visual Odometry / Visual SLAM 기반 로봇별 위치·방향 추정
- 카메라 보정, 단안 스케일 보정
- 로봇별 추정 결과를 공유 지도 좌표계(`map_id`)로 정렬
- 위치 추정 신뢰도·추적 상태 관리 (`tracking_status`, `uncertainty`)

VO/SLAM 검증은 별도 실험 폴더가 아니라 이 모듈 안에서 진행하며, 검증 결과가 곧 이 서비스의 구현으로 이어진다.

## Input / Output

| 방향 | Message | 상대 |
|---|---|---|
| In | 카메라 프레임 (영상 인터페이스 — P0-1 결과 사용) | MechDog / robot-gateway 중계 |
| In (선택) | `RobotTelemetry`, `CommandResult` (이동 명령 정보) | robot-gateway |
| Out | `RobotPose` | world-model, coordinator |
| Out (실험) | `LocalizationMetrics` | 실험 기록 |

## 초기 검증 작업 (P0-4)

측정 계획 및 기술 후보: [`docs/benchmarks/localization-accuracy.md`](../../docs/benchmarks/localization-accuracy.md)

- [ ] 카메라 보정 절차 수립
- [ ] 직진·회전 구간 VO 이동량·방향 추정 가능성
- [ ] Visual SLAM 후보 적용 가능성 (ORB-SLAM3 등 — 최종 채택 아님)
- [ ] Drift, Loop closure, Relocalization 평가
- [ ] 보행 흔들림·반복 벽 구조 영향 평가
- [ ] 단안 스케일 보정 방법 비교
- [ ] 공통 지도 좌표계 정렬 방법 제안 → `RobotPose` 계약 검토

## 디렉터리

```text
localization/
├── Dockerfile   # 잠정 base: python:3.12-slim, CMD = sleep infinity
├── README.md
└── src/
```

ORB-SLAM3 등 C++ 기반 솔루션을 채택할 경우 Base image 를 변경해야 한다.

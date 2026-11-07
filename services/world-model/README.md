# world-model

> **상태: 미구현.** 컨테이너는 대기 명령만 실행하는 개발용 빈 컨테이너다.
> 초기 검증(P0) 범위에는 포함되지 않으며, 향후 통합을 위한 구조만 유지한다.

| 항목 | 내용 |
|---|---|
| 주관 | 미정 (P0 이후 배정) |
| 초기 검증 | 없음 |
| 장기 기능 영역 | Shared World Model, Multi-Robot Localization & Shared Mapping |
| Compose 서비스 | `world-model` (`backend` 네트워크) |

## 책임

- 로봇별 상태 관리 (위치, 동작 상태, 현재 작업)
- 공(운송물) 위치와 수량 관리
- 공유 지도 및 탐색 영역 관리
- 여러 로봇의 중복 객체 관측 통합
- `WorldState` 스냅샷 제공

## Input / Output

| 방향 | Message | 상대 |
|---|---|---|
| In | `RobotTelemetry`, `CommandResult` | robot-gateway |
| In | `RobotPose` | localization |
| In | `ObjectDetection` | perception |
| In | `TaskAssignment` | coordinator |
| Out | `WorldState` | coordinator |

## 향후 작업

- [ ] 중복 관측 통합 기준 (거리·시간 임계값) 정의
- [ ] 탐색 영역 표현 방식 (다각형 / 격자) 결정
- [ ] `WorldState` 발행 주기 결정

## 디렉터리

```text
world-model/
├── Dockerfile   # 잠정 base: python:3.12-slim, CMD = sleep infinity
├── README.md
└── src/
```

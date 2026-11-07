# coordinator

> **상태: 미구현.** 컨테이너는 대기 명령만 실행하는 개발용 빈 컨테이너다. 작업 할당·경로 계획 알고리즘은 없다.

| 항목 | 내용 |
|---|---|
| 주관 | Member 04 (`contracts/`, `infra/` 및 시스템 통합 포함) |
| 초기 검증 | P0-3 인식–판단–제어 주기 (주관) — Decision 단계 처리 시간과 제어 흐름 설계 |
| 장기 기능 영역 | Real-Time Control Pipeline, Multi-Robot Task Allocation, Exploration & Transport Planning |
| Compose 서비스 | `coordinator` (`backend` 네트워크) |

## 책임

- 탐색 구역 할당
- 물체 회수 및 운송 임무 배정
- 협동 관측 지원 작업 생성
- 경로 계획과 작업 상태 관리
- 작업(`TaskAssignment`)을 제어 명령(`RobotCommand`)으로 분해
- 로봇에 고정 역할을 두지 않고 상황에 따라 작업 유형을 동적으로 할당

## Input / Output

| 방향 | Message | 상대 |
|---|---|---|
| In | `WorldState` | world-model |
| In | `CommandResult` | robot-gateway |
| In | `RobotPose` | localization |
| Out | `TaskAssignment` | world-model |
| Out | `RobotCommand` | robot-gateway |
| Out (실험) | `PipelineTiming` (decision_completed) | 실험 기록 |

## 초기 검증 작업 (P0-3)

측정 계획: [`docs/benchmarks/control-timing.md`](../../docs/benchmarks/control-timing.md)

- [ ] 파이프라인 단계 정의와 `trace_id` 전파 규칙 확정
- [ ] 단계별 시각 수집 방법 정리 (perception / gateway 담당자와 합의)
- [ ] 시계 동기화 방법 및 오차 기록 방법 결정
- [ ] 명령 누락·중복·중첩 검출 방법 (`sequence`, `CommandResult`)
- [ ] 제어 주기·`ttl_ms` 기준 제안

## 통합 담당 (Member 04)

- `contracts/` 스키마 변경 리뷰 및 일관성 유지
- `compose.yaml`, `infra/mqtt` 관리
- `tests/contract`, `tests/integration` 구성 (향후)

## 디렉터리

```text
coordinator/
├── Dockerfile   # 잠정 base: python:3.12-slim, CMD = sleep infinity
├── README.md
└── src/
```

# ADR-0001: 중앙 제어 서버 + 로봇 실행 계층 2단 구조

| 항목 | 내용 |
|---|---|
| 상태 | Accepted (초기 합의, 검증 결과에 따라 재검토) |
| 날짜 | 2026-11-07 |
| 관련 문서 | [architecture.md](../current/architecture.md), [interfaces.md](../current/interfaces.md) |

## Context

- 4대의 Hiwonder MechDog 이 제한된 실내 공간을 협동 탐색하고 운송물을 목적지로 옮겨야 한다.
- MechDog 의 온보드 연산 자원은 제한적이며, 카메라 스트리밍·통신 방식은 아직 검증 전이다.
- 4명의 개발자가 서로 다른 기능 영역을 병렬로 개발하고 이후 통합해야 한다.
- 로봇별로 탐색·관측·운반·지원 역할이 상황에 따라 바뀌어야 한다.

## Decision

1. 시스템을 **Upper Layer (외부 PC 의 중앙 제어 서버)** 와 **Lower Layer (MechDog 로봇 실행 계층)** 로 나눈다.
2. 중앙 서버는 기능별 서비스 — `robot-gateway`, `perception`, `localization`, `world-model`, `coordinator` — 와 메시지 브로커 `mqtt` 로 구성하고, Docker Compose 로 실행한다.
3. VO/Visual SLAM 과 Vision 처리는 우선 **중앙 PC** 에서 수행한다.
4. 로봇과의 통신은 **robot-gateway 만** 담당한다. 다른 서비스는 로봇 프로토콜에 의존하지 않는다.
5. 서비스 간 메시지는 [`contracts/`](../../contracts/) 의 버전된 JSON Schema 로 정의한다. 영상은 MQTT 로 전송하지 않는다.
6. 작업 명령(`TaskAssignment`)과 제어 명령(`RobotCommand`)을 분리하고, 제어 명령에는 만료시간(`ttl_ms`)을 둔다.
7. 로봇에 고정 역할을 부여하지 않고 coordinator 가 작업 유형을 동적으로 할당한다.
8. 저장소는 Monorepo 로 운영한다.

## Consequences

**장점**
- 로봇 연산 제약과 무관하게 무거운 알고리즘을 개발·교체할 수 있다.
- 서비스 경계가 담당자 경계와 일치해 병렬 개발이 쉽다.
- 계약 기반이므로 실제 로봇 없이도 메시지 수준에서 모듈을 개발할 수 있다.

**단점 / 리스크**
- 영상 전송 지연과 Wi-Fi 품질이 인식·위치 추정·제어 성능의 병목이 될 수 있다 (P0-1, P0-3 에서 확인).
- 중앙 서버가 단일 장애점이 된다 → 로봇 측 로컬 안전 정지가 필요하다.
- 서로 다른 장치의 시계를 비교해야 하므로 지연 측정에 시간 동기화 오차가 포함된다.

## Revisit when

- P0-1/P0-3 결과 영상 전송 지연이 제어에 허용되지 않는 수준으로 확인될 때
- MechDog 이 온보드에서 의미 있는 Vision 처리를 할 수 있다고 확인될 때
- 통신 방식이 서비스 분리 구조와 맞지 않는 것으로 확인될 때

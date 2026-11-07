# Milestones

| 항목 | 내용 |
|---|---|
| 상태 | Draft — 일정(날짜)은 팀 회의에서 확정 후 기입 |

| ID | Milestone | 주요 내용 | 완료 조건 | 목표 일자 | 상태 |
|---|---|---|---|---|---|
| M0 | Repository Bootstrap | Monorepo 구조, Docker 개발 환경, 데이터 계약 초안, 문서 템플릿 | `docker compose up` 으로 6개 컨테이너 기동, 계약 초안 합의 | TBD | Done (초안) |
| M1 | 하드웨어 인터페이스 확인 | MechDog 통신 방식, 카메라 스트리밍 방식, SDK 명령 범위 확인 | 로봇 1대에 대해 명령 송신·상태 수신·영상 수신 경로 확인 및 문서화 | TBD | Not started |
| M2 | 초기 기술 검증 (P0-1 ~ P0-4) | Vision, Motion, Control Timing, Localization 측정 | 4개 benchmark 문서에 측정 결과 기록, 합격 기준 확정 | TBD | Not started |
| M3 | 단일 로봇 파이프라인 | 1대 로봇의 인식→판단→제어 루프, 위치 추정 연동 | 단일 로봇이 공을 인식하고 접근 명령을 실행 | TBD | Not started |
| M4 | 다중 로봇 상태 공유 | world-model 통합, 공유 지도 좌표 정렬 | 2대 이상 로봇의 위치·검출 결과가 하나의 `WorldState` 로 통합 | TBD | Not started |
| M5 | 협동 탐색 | 탐색 구역 할당, 탐색 진행 관리 | 4대가 구역을 나누어 탐색하고 운송물을 지도에 등록 | TBD | Not started |
| M6 | 협동 운송 | 운송 임무 할당, 관측 지원, 목적지 이동 | 대표 시나리오 ([transport.md](../../docs/scenarios/transport.md)) 시연 | TBD | Not started |

## 변경 규칙

- 일정·범위 변경은 [`blueprints/daily/`](../daily/) 에 기록한다.
- 범위가 크게 바뀌면 ADR 을 추가한다.

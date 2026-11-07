# Architecture — Dogistics System

| 항목 | 내용 |
|---|---|
| 상태 | Draft (초기 합의안) |
| 결정 기록 | [ADR-0001](../decisions/ADR-0001-system-architecture.md) |
| 관련 문서 | [interfaces.md](interfaces.md), [initial-validation-plan.md](initial-validation-plan.md), [milestones.md](milestones.md) |

## 1. 시스템 정의

**Dogistics — Multi-MechDog Cooperative Exploration and Transport System**

4대의 Hiwonder MechDog 이 제한된 실내 공간을 분산 탐색하고, 발견한 운송물의 위치와 수량을 공유하며,
공동 작업 계획을 통해 물체를 지정된 공간 밖의 목적지로 운송하는 다중 로봇 협동 시스템.

## 2. 계층 구조

```text
[ Upper Layer ]  Central Control Server  (external PC, Docker Compose)

    perception      localization      world-model      coordinator
        ^                ^                 ^  |              |
        | video          | video           |  +- WorldState ->+
        |                |                 |                 | RobotCommand / TaskAssignment
        |                |        ---------+------ mqtt (Mosquitto, internal) ------
        |                |                                   |
        +----------------+-------------- robot-gateway <-----+
                                              |
                                              |  local network (protocol TBD)
                                              v
[ Lower Layer ]  MechDog Robot Layer  (x4)
    camera/sensor capture | SDK gait & actions | status report | command receive | local safety stop
```

### Upper Layer — Central Control Server

| Service | 책임 |
|---|---|
| `robot-gateway` | MechDog 연결 및 개별 제어, 로봇별 명령 변환, 상태·응답 수집, 제어 주기·통신 지연 측정, 명령 만료(ttl) 처리 |
| `perception` | 카메라 영상 처리, 공 및 필요한 객체 검출, 검출 결과 생성 |
| `localization` | Visual Odometry / Visual SLAM, 로봇별 위치·방향 추정, 좌표계 정렬, 추정 신뢰도 관리 |
| `world-model` | 로봇별 상태, 공 위치·수량, 공유 지도·탐색 영역, 중복 객체 관측 통합 |
| `coordinator` | 탐색 구역 할당, 회수·운송 임무 배정, 협동 관측 지원 작업 생성, 경로 계획, 작업 상태 관리 |
| `mqtt` | 서비스 간 상태·제어 메시지 전달 (Mosquitto, 내부 네트워크 전용) |

### Lower Layer — MechDog Robot Layer

| 책임 | 상태 |
|---|---|
| 카메라·센서 데이터 수집 | 장착 사양·스트리밍 방식 미확인 |
| 기존 SDK 기반 보행·동작 실행 | SDK 지원 명령 범위 미확인 (P0-2) |
| 현재 동작 상태 보고 | 보고 가능 항목 미확인 |
| 중앙 서버 명령 수신 | 통신 방식 미확인 |
| 통신 장애·위험 시 로컬 안전 정지 | 펌웨어 구현 가능성 확인 필요 |

## 3. 아키텍처 원칙

1. **의사결정과 구동 제어의 분리** — 판단(coordinator)은 중앙에서, 보행·동작 실행은 로봇 SDK 가 담당한다. 둘은 `RobotCommand` 계약으로만 연결된다.
2. **무거운 연산은 중앙 PC** — MechDog 의 연산 자원 제약을 고려해 VO/SLAM 및 Vision 연산은 우선 중앙 PC 에서 수행한다.
3. **로봇별 독립 관측·실행** — 각 로봇의 관측·명령 흐름은 `robot_id` 로 분리되며, 한 로봇의 장애가 다른 로봇의 흐름을 막지 않도록 한다.
4. **중앙 통합과 공동 할당** — world-model 이 관측을 통합하고 coordinator 가 공동 작업을 할당한다.
5. **고정 역할 없음** — 로봇은 상황에 따라 탐색·관측·운반·지원 작업을 동적으로 할당받는다 (`TaskAssignment.task_type`).
6. **안전 우선** — 명령은 `ttl_ms` 로 만료되며, 통신 단절 시 로봇은 로컬에서 정지해야 한다.
7. **계약 우선 개발** — 모듈 간 연동은 [`contracts/`](../../contracts/) 의 스키마를 기준으로 하며, 계약 변경은 blueprint 와 함께 수정한다.

## 4. 배포 구성 (개발 환경)

| 항목 | 내용 |
|---|---|
| 실행 단위 | Docker Compose (`compose.yaml`) |
| 네트워크 | `backend` (internal, 모든 서비스) / `robot-lan` (robot-gateway 전용, 로봇 LAN 출구) |
| 외부 포트 | 기본 없음 |
| GPU | 기본 미사용. 필요 시 override 로 추가 |

자세한 내용은 [`docs/guides/docker.md`](../../docs/guides/docker.md) 참고.

## 5. 장기 기능 영역과 현재 검증 범위

| 장기 기능 영역 | 현재 초기 검증 (P0) | 담당 모듈 |
|---|---|---|
| Object Perception | P0-1 MechDog Vision 성능 | perception, robot-gateway |
| Robot Motion & Navigation | P0-2 이동·회전 가능 범위 | robot-gateway, firmware/mechdog |
| Real-Time Control Pipeline | P0-3 인식–판단–제어 주기 | robot-gateway, perception, coordinator |
| Multi-Robot Localization & Shared Mapping | P0-4 VO / Visual SLAM 위치 추정 | localization |
| Shared World Model / Task Allocation | (P0 이후) | world-model, coordinator |

## 6. 미확정 사항

- MechDog 통신 방식, 카메라 스트리밍 방식, SDK 명령 범위
- 영상 수신 경로 (서비스 직접 수신 vs gateway 중계)
- 중앙 PC 사양 (GPU 유무)
- 공유 지도 기준 좌표 설정 방법

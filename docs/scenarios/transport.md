# Scenario — 협동 탐색 및 운송

> **4대의 MechDog 이 제한된 공간을 협동 탐색하고, 발견한 운송물을 공유 지도에 등록한 뒤,
> 공동으로 운송 임무를 수행해 지정된 목적지로 이동시키는 서비스.**

이 문서는 목표 시나리오를 정의한다. 아래 단계는 **아직 구현되지 않았다.**

## 1. 환경 가정 (확정 필요)

| 항목 | 값 |
|---|---|
| 공간 형태 | 제한된 실내 공간 (미로형 통로 포함 가능) |
| 공간 크기 / 통로 폭 | TBD |
| 운송물 | 공(ball) — 색상·크기·개수 TBD |
| 목적지 | 지정된 공간 밖의 영역 (`destination_zones`) |
| 로봇 | Hiwonder MechDog x4 (`mechdog-01` ~ `mechdog-04`) |
| 중앙 제어 | 외부 PC, 동일 로컬 네트워크 |

## 2. 단계별 흐름

| 단계 | 내용 | 주요 서비스 | 주요 메시지 |
|---|---|---|---|
| 0. 초기화 | 로봇 연결 확인, 시작 위치를 공유 지도 좌표에 정렬 | robot-gateway, localization | RobotTelemetry, RobotPose |
| 1. 탐색 구역 할당 | 공간을 구역으로 나누어 로봇에 할당 | coordinator, world-model | WorldState, TaskAssignment(`explore`) |
| 2. 분산 탐색 | 각 로봇이 구역을 이동하며 위치를 추정하고 영상을 수집 | robot-gateway, localization, perception | RobotCommand, RobotPose |
| 3. 운송물 발견·등록 | 검출 결과를 지도 좌표로 변환, 중복 관측 통합, 수량 갱신 | perception, world-model | ObjectDetection, WorldState |
| 4. 운송 임무 계획 | 운송 대상·담당 로봇·지원 로봇 선정 | coordinator | TaskAssignment(`approach`, `transport`, `support`) |
| 5. 협동 운송 | 운반 로봇이 물체를 이동, 지원 로봇이 관측 정보를 제공 | coordinator, robot-gateway, perception | RobotCommand, CommandResult, ObjectDetection |
| 6. 목적지 도착 확인 | 목적지 영역 진입 확인, 상태 `delivered` | world-model | WorldState |
| 7. 반복 / 종료 | 남은 운송물이 없으면 복귀 | coordinator | TaskAssignment(`return`) |

## 3. 예외 상황

| 상황 | 기대 동작 (설계 방향) |
|---|---|
| 로봇 통신 단절 | 로봇 로컬 정지, world-model 에서 `disconnected`, 작업 재할당 |
| 위치 추적 실패 (`lost`) | 해당 로봇 이동 중단 또는 relocalization 시도, 타 로봇 관측 지원 요청 |
| 명령 만료 (`expired`) | 실행하지 않음, coordinator 가 최신 상태로 재판단 |
| 운송물 시야 소실 | 상태 `lost` 후 재탐색 또는 관측 지원 작업 생성 |

## 4. 운송 방식

MechDog 이 물체를 어떻게 이동시킬지(밀기, 집기, 몸체로 유도 등)는 **P0-2 이동·조작 가능 범위 확인 후 결정**한다.

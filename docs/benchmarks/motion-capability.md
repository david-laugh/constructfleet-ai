# P0-2 — MechDog 이동·회전 가능 범위

| 항목 | 내용 |
|---|---|
| 담당 모듈 | `services/robot-gateway`, `firmware/mechdog` |
| 주관 | Member 01 |
| 기록 스키마 | [`metrics/motion-metrics.v1`](../../contracts/schemas/metrics/motion-metrics.v1.schema.json), [`robot-command.v1`](../../contracts/schemas/robot-command.v1.schema.json), [`command-result.v1`](../../contracts/schemas/command-result.v1.schema.json) |
| 상태 | 계획 수립 |

## 1. 검증 목적

제한된 공간(미로형 통로 포함)에서 MechDog 의 이동 능력과 물리적 한계를 확인하고,
중앙 서버가 사용할 **지원 명령 목록**과 **이동 제약 조건**을 확정한다.

## 2. 검증 대상 및 하드웨어 조건

| 항목 | 값 |
|---|---|
| 로봇 | Hiwonder MechDog (대상 개체: mechdog-01 ~ 04) |
| 펌웨어 / SDK 버전 | **미확인** |
| 명령 송신 방식 | **미확인** (SDK API, Wi-Fi, BLE, Serial 등) |
| SDK 제공 동작 (전진/후진/회전/자세/내장 동작) | **미확인** |
| 상태 보고 가능 항목 (동작 상태, 배터리, 완료 신호) | **미확인** |
| 배터리 상태 | 실험마다 기록 |

## 3. 검증 환경

- 평탄한 실내 바닥 (재질 기록)
- 바닥 격자(예: 테이프 마커) 또는 상부 카메라로 실측
- 통로 폭을 바꿀 수 있는 가벽/박스 (폭 값은 실제 미로 설계 확인 후 결정)

## 4. 실험 절차

1. **명령 인터페이스 확인**: SDK/펌웨어가 제공하는 이동 명령과 파라미터(거리·속도·시간·보 수)를 정리한다.
2. **전진·후진**: 요청 거리/시간별로 반복 실행하고 실제 변위(dx, dy)와 방향 변화를 측정한다.
3. **좌·우 회전, 제자리 회전**: 요청 각도별 실제 회전량과 위치 이탈을 측정한다.
4. **좁은 통로 방향 전환**: 통로 폭을 줄여가며 180° 방향 전환 가능 여부를 기록한다.
5. **벽·장애물 근접 이동**: 벽과의 최소 안전 거리, 접촉 시 거동을 기록한다.
6. **반복 안정성**: 동일 명령 N회 연속 실행 시 오차 누적과 실패율을 기록한다.
7. **정지·명령 전환**: 이동 중 `stop` / 다른 명령 수신 시 반응 시간과 거동을 기록한다.
8. **물체 접근·조작 범위**: 공에 접근해 밀기/유도할 수 있는 자세·거리를 확인한다.
9. **통신 단절 시 거동**: 연결이 끊겼을 때 로봇이 정지하는지 확인한다 (로컬 안전 정지 요구사항).

## 5. 측정 데이터

| 측정 항목 | 단위 | 기록 필드 |
|---|---|---|
| 요청 파라미터 | m, rad, s | `requested_parameters` |
| 실측 변위 | m | `measured_displacement.dx_m/dy_m` |
| 실측 방향 변화 | rad | `measured_heading_change` |
| 실행 시간 | ms | `execution_duration_ms` |
| 완료 상태 | enum | `completion_status` |
| 측정 방법·불확실성 | — | `measurement_method`, `measurement_uncertainty` |
| 환경 | — | `environment` (바닥, 통로 폭) |
| 명령 응답 | — | `CommandResult.status`, `timestamp_source` |

## 6. 성공·실패 판단 기준

| 기준 | 합격 값 |
|---|---|
| 직진 거리 오차 | TBD |
| 회전 각도 오차 | TBD |
| 방향 전환 가능한 최소 통로 폭 | TBD (미로 통로 폭 확정 후) |
| 반복 실행 성공률 | TBD |
| 정지 명령 반응 시간 | TBD |

수치는 실제 측정과 미로 설계 확인 후 확정한다.

## 7. 기술적 제약 및 리스크

- SDK 가 거리/각도 지정 명령을 제공하지 않고 속도·시간 기반만 제공할 수 있다 → `RobotCommand.action` 어휘 수정 필요.
- 실행 완료 신호를 보고하지 못하면 `execution_duration_ms` 는 외부 관측으로만 측정 가능하다.
- 보행 특성상 직진 시 측면 드리프트가 발생할 수 있다.
- 배터리 잔량에 따라 보행 성능이 달라질 수 있다.
- 물체 조작(운송) 방식이 하드웨어상 제한적일 수 있다.

## 8. 실험 결과 기록란

| 날짜 | 세션 ID | 로봇 | 명령 | 요청값 | 실측 변위 | 실측 방향 | 반복 수 | 성공률 | 기록자 | 보고서 링크 |
|---|---|---|---|---|---|---|---|---|---|---|
| | | | | | | | | | | |

### 확인된 지원 명령 목록

| SDK 동작 / API | 파라미터 | `RobotCommand.action` 매핑 | 비고 |
|---|---|---|---|
| | | | |

## 9. 추후 실제 기능 개발과의 연결성

| 검증 결과 | 연결되는 기능 |
|---|---|
| 지원 명령 목록 | robot-gateway 명령 변환기, `RobotCommand.action` 확정 |
| 이동·회전 오차 | Motion Control 보정, localization 의 이동량 prior |
| 최소 통로 폭·회전 반경 | Navigation Constraints, coordinator 경로 계획 |
| 벽 근접 한계 | Obstacle Avoidance 안전 거리 |
| 정지·전환 반응 | Path Following, 안전 정지 설계 |
| 물체 접근·조작 범위 | Transport Manipulation |

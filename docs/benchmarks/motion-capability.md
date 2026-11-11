# P0-2 — MechDog 이동·회전 가능 범위

| 항목 | 내용 |
|---|---|
| 담당 모듈 | `services/robot-gateway`, `firmware/mechdog` |
| 주관 | Member 01 |
| 기록 스키마 | [`metrics/motion-metrics.v1`](../../contracts/schemas/metrics/motion-metrics.v1.schema.json), [`robot-command.v1`](../../contracts/schemas/robot-command.v1.schema.json), [`command-result.v1`](../../contracts/schemas/command-result.v1.schema.json) |
| 상태 | Step 7–12 완료: 규격, 직진/후진, 회전, 반응 지연, 게이트웨이 v0.1, 명령 대비 오차 (2026-11-10) |
| 요약 (팀 공유용) | [MechDog 능력 명세표 v0.1](mechdog-capability-spec.md) (2026-11-11) |

## 1. 검증 목적

제한된 공간(미로형 통로 포함)에서 MechDog 의 이동 능력과 물리적 한계를 확인하고,
중앙 서버가 사용할 **지원 명령 목록**과 **이동 제약 조건**을 확정한다.

## 2. 검증 대상 및 하드웨어 조건

| 항목 | 값 |
|---|---|
| 로봇 | Hiwonder MechDog (대상 개체: mechdog-01 ~ 04) |
| 펌웨어 / SDK 버전 | MicroPython (Hiwonder 펌웨어, `HW_MechDog`) — 버전 문자열 미확인 |
| 명령 송신 방식 | v0.1: USB 시리얼 (gateway ↔ `gw_robot.py`). Wi-Fi(`network`) 사용 가능, 미구현 |
| SDK 제공 동작 (전진/후진/회전/자세/내장 동작) | `move(step, turn)` 속도 명령, `set_default_pose`, `transform`, Action Group 15개 ([sdk/README](../../firmware/mechdog/sdk/README.md)) |
| 상태 보고 가능 항목 (동작 상태, 배터리, 완료 신호) | 배터리 mV, IMU yaw(적분)·roll/pitch, 초음파 cm, 완료 신호는 gateway 가 생성 (`gw_robot.py` 보고) |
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
| 2026-11-09 | s8-fwd50-2s | mechdog-01 | `move(50,0)` | 2 s | 18.5 cm (±0.1) | −3.5° | 3 | 3/3 | 이성민 | [보고서](../reports/member-01/2026-11-09-p0-2-speed-and-turn.md) |
| 2026-11-09 | s8-fwd50-4s | mechdog-01 | `move(50,0)` | 4 s | 36.7 cm (±0.6), 옆 −3.7 cm | +0.4° | 3 | 3/3 | 이성민 | [보고서](../reports/member-01/2026-11-09-p0-2-speed-and-turn.md) |
| 2026-11-09 | s8-fwd100-2s | mechdog-01 | `move(100,0)` | 2 s | 34.8 cm (±0.2), 옆 −4.8 cm | +3.5° | 3 | 3/3 | 이성민 | [보고서](../reports/member-01/2026-11-09-p0-2-speed-and-turn.md) |
| 2026-11-09 | s8-fwd100-4s | mechdog-01 | `move(100,0)` | 4 s | 66.1 cm (±3.1), 옆 −6.5 cm | +5.8° (최대 +11.6°) | 3 | 3/3 | 이성민 | [보고서](../reports/member-01/2026-11-09-p0-2-speed-and-turn.md) |
| 2026-11-09 | s8-back50-2s | mechdog-01 | `move(-50,0)` | 2 s | 14.7 cm, 옆 −6.0 cm | −13.1° | 3 | 3/3 | 이성민 | [보고서](../reports/member-01/2026-11-09-p0-2-speed-and-turn.md) |
| 2026-11-09 | s8-back50-4s | mechdog-01 | `move(-50,0)` | 4 s | 28.3 cm (±0.2), 옆 −2.9 cm | +2.9° | 3 | 3/3 | 이성민 | [보고서](../reports/member-01/2026-11-09-p0-2-speed-and-turn.md) |
| 2026-11-09 | s8-back100-2s | mechdog-01 | `move(-100,0)` | 2 s | 30.3 cm, 옆 −1.7 cm | −10.3° | 3 | 3/3 | 이성민 | [보고서](../reports/member-01/2026-11-09-p0-2-speed-and-turn.md) |
| 2026-11-09 | s8-back100-4s | mechdog-01 | `move(-100,0)` | 4 s | 54.7 cm, 옆 −12.5 cm | **−45.5°** (−28 ~ −57°) | 3 | 1/3 (2회 50° 이상 회전) | 이성민 | [보고서](../reports/member-01/2026-11-09-p0-2-speed-and-turn.md) |
| 2026-11-09 | s8-left30-2s | mechdog-01 | `move(0,30)` | 2 s | 관찰상 제자리 | +23.4° | 3 | 3/3 | 이성민 | [보고서](../reports/member-01/2026-11-09-p0-2-speed-and-turn.md) |
| 2026-11-09 | s8-left30-4s | mechdog-01 | `move(0,30)` | 4 s | 관찰상 제자리 | +45.5° | 2 (1회 제외: 기록 정지로 7.1 s 실행) | 2/2 | 이성민 | [보고서](../reports/member-01/2026-11-09-p0-2-speed-and-turn.md) |
| 2026-11-09 | s8-right30-2s | mechdog-01 | `move(0,-30)` | 2 s | 왼쪽으로 밀림 (관찰) | −16.4° | 3 | 3/3 | 이성민 | [보고서](../reports/member-01/2026-11-09-p0-2-speed-and-turn.md) |
| 2026-11-09 | s8-right30-4s(-drift) | mechdog-01 | `move(0,-30)` | 4 s | **몸 중심 왼쪽 13~15 cm** | −36.7° / −34.7° (재측정) | 3 + 3 | 측정 3/3, 제자리 회전 0/3 | 이성민 | [보고서](../reports/member-01/2026-11-09-p0-2-speed-and-turn.md) |
| 2026-11-10 | s12-forward30 | mechdog-01 | gateway `forward(30 cm)` | 0.30 m | 30.1 cm (±0.2), 옆 −2.9 cm | +2.8° | 3 | 3/3 | 이성민 | [보고서](../reports/member-01/2026-11-10-p0-2-gateway-and-error.md) |
| 2026-11-10 | s12-forward100 | mechdog-01 | gateway `forward(100 cm)` | 1.00 m | 107.4 cm (106.3–109.0), 옆 −15.9 cm | +3.9° | 3 | 3/3 (거리 +7%) | 이성민 | [보고서](../reports/member-01/2026-11-10-p0-2-gateway-and-error.md) |
| 2026-11-10 | s12-turn+90 | mechdog-01 | gateway `turn(+90°)` | 1.571 rad | 거의 제자리 (관찰) | +90.9° (89.5–92.0) | 3 | 3/3 | 이성민 | [보고서](../reports/member-01/2026-11-10-p0-2-gateway-and-error.md) |
| 2026-11-10 | s12-turn-90 | mechdog-01 | gateway `turn(−90°)` | −1.571 rad | **왼쪽 약 27 cm** (관찰) | −89.8° (89.7–90.0) | 3 | 각도 3/3, 위치 0/3 | 이성민 | [보고서](../reports/member-01/2026-11-10-p0-2-gateway-and-error.md) |

- 실측 변위: 줄자 (0 m 선 → 같은 발, 두 발 평균). 옆 밀림은 로봇 기준 왼쪽 −. 실측 방향: 로봇 IMU gyro z 적분 yaw, 반시계(좌) +.
- 전진 옆 밀림은 출발 자세 보정(두 뒷발을 선에 나란히 맞춰 몸이 오른쪽 2.8° 틀어짐) 후 값.
- 배터리: 전진 7.1–7.5 V, 후진 7.7–8.1 V, 회전 8.0–8.5 V.
- 보정표: [`firmware/mechdog/config/calibration.json`](../../firmware/mechdog/config/calibration.json)

### 반응 지연 (Step 10, 로봇 내부, 2026-11-09)

| 항목 | 값 | 비고 |
|---|---|---|
| `move()` 호출 반환 | 0–1 ms | 비차단 |
| 출발 지연 (명령 → 움직임 시작) | 약 80 ms (76–118) | step 50 / 100 동일, IMU 10 ms 간격 판정 |
| 정지 반응 (정지 명령 → 기본 자세 복귀 동작) | 0–50 ms | 순간 흔들림 약 250 °/s |
| 정지 후 안정 | 약 0.5 s (0.36–0.56) | 이후 yaw 읽기·다음 명령 권장 |
| PC 경유 왕복 (gateway ↔ 로봇 USB 시리얼, `ping` 30회) | 중앙값 85 ms (67–104) | 2026-11-10. PC 명령 → 움직임 시작 약 0.12 s 추정 |

### 로봇 규격 (Step 7, 기본 서기 자세 `set_default_pose()`)

| 항목 | 값 | 출처 | 비고 |
|---|---|---|---|
| 길이 × 폭 × 높이 | 214 × 126 × 138 mm | 공식 제품 페이지 (전원 ON 서기 자세) | 비전 카메라 미포함 추정. 실측 확인 대기 |
| 무게 | 약 560 g | 공식 제품 페이지 | 카메라 포함 무게 실측 대기 |
| 전체 길이 (비전 카메라 정면으로 세운 상태) | 약 237 mm (공식 214 mm + 카메라 돌출 약 23 mm) | 실측 2026-11-08 | 카메라는 앞쪽으로만 돌출 |
| 최대 높이 (비전 카메라 세운 상태) | 약 150 mm | 실측 2026-11-08 | |
| 몸 바닥 ~ 지면 높이 | 약 72 mm | 실측 2026-11-08 (추정치) | 턱 넘기 한계 기준 |
| 카메라 렌즈 높이 (렌즈 정면 수직) | 126 ~ 133 mm, 중심 약 130 mm | 실측 2026-11-08 | 렌즈 지름 약 7 mm. P0-1 · P0-4 전달 |
| 카메라 렌즈 앞뒤 위치 (몸 중심 기준) | — | 미측정 | |
| 카메라 해상도 | 320 × 240 | 공식 제품 페이지 | |
| 배터리 | 7.4 V 1500 mAh 5C 리튬 (완충 실측 8.54 V) | 공식 / 실측 2026-11-08 | |
| 서보 | HPS-0618SG 코어리스 × 8 (8 DOF) | 공식 제품 페이지 | |
| 제자리 회전 지름 (이론, 카메라 포함) | 2 × √(130² + 63²) ≈ 289 mm | 계산 | 몸 중심 기준 회전 가정: 앞쪽 끝까지 107 + 23 = 130 mm, 반폭 63 mm. 좌회전은 관찰상 제자리. **우회전은 4 s(약 35°)마다 몸 중심이 왼쪽으로 13~15 cm 밀림** (Step 9 실측) → 우회전 90° 시 약 30 cm 밀림 예상 |

### 확인된 지원 명령 목록

| SDK 동작 / API | 파라미터 | `RobotCommand.action` 매핑 | 비고 |
|---|---|---|---|
| `move(step, 0)` 전진 | step 50 → 9.1 cm/s, 100 → 15.6 cm/s | `move(distance_m)` → 시간 = 거리 / 속도 | 거리 지정 API 없음. 4 s 마다 왼쪽으로 4~7 cm 밀림 |
| `move(step, 0)` 후진 | step −50 → 6.8 cm/s, −100 → 약 12 cm/s | `move(distance_m < 0)` | −100 은 오른쪽으로 크게 회전 (4 s 에 최대 57°) → −50 권장, 짧게 |
| `move(0, turn)` 제자리 회전 | turn +30 → 좌 11.0 °/s, −30 → 우 10.1 °/s | `turn(angle_rad)` → 시간 = 각도 / 회전 속도, 또는 IMU yaw 피드백 | 우회전은 몸이 왼쪽으로 밀림. 좌회전 위주 경로 또는 보정 필요 |
| `move(0, 0)` | — | `stop` | 정지 후 미끄러짐 회전 대부분 ±2° (최대 5°) |
| `set_default_pose()` | — | (초기화) | 부팅 시 자동 실행 안 됨 |

## 9. 추후 실제 기능 개발과의 연결성

| 검증 결과 | 연결되는 기능 |
|---|---|
| 지원 명령 목록 | robot-gateway 명령 변환기, `RobotCommand.action` 확정 |
| 이동·회전 오차 | Motion Control 보정, localization 의 이동량 prior |
| 최소 통로 폭·회전 반경 | Navigation Constraints, coordinator 경로 계획 |
| 벽 근접 한계 | Obstacle Avoidance 안전 거리 |
| 정지·전환 반응 | Path Following, 안전 정지 설계 |
| 물체 접근·조작 범위 | Transport Manipulation |

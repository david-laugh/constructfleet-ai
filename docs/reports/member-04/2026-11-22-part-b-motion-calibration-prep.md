# 작업 보고서 — 2026-11-22 (Part B: MechDog Motion Calibration M0–M2 실험 준비)

| 항목 | 내용 |
|---|---|
| 작성자 | 이규혁 (Part B — Exploration & Navigation) |
| 담당 모듈 | `services/localization/src/localization/motioncal/` (신규), `tests/test_motioncal.py` (신규) |
| 작업 날짜 | 2026-11-22 |
| 브랜치 | `feature/part-b-motion-calibration` (2단계 `feature/part-b-footprint-safety` @ `efc93c8` 위) |
| 근거 | 3-A-1 MechDog Motion Calibration Audit (대화 보고, 읽기 전용) |

> **이번 작업에서 로봇은 움직이지 않았다.** MQTT 명령도 보내지 않았고 펌웨어도 바꾸지 않았다.
> 실측값은 아직 **하나도 없다.** 이 문서는 실험 절차와 기록·분석 도구만 다룬다.

## 1. 실험 환경 확인 (코드 재확인 결과)

| 확인 항목 | 명령 | 근거 코드 |
|---|---|---|
| 연결 (USB → Wi-Fi·MQTT) | `python -m localization.robot mqtt-setup [--host <PC IP>]`. 로봇이 서 있는 상태에서 실행해야 한다. 시작할 때 자이로 보정을 한다. | `robot/__main__.py` `mqtt-setup`, `robot/bridge.py:423-454` |
| 펌웨어 버전 | `python -m localization.robot --mqtt status` → `version` (dgbridge), `node_version` (dgmqtt) | `mqtt_link.py` `get_status` ← retained `status` (`dgmqtt.py:321-335`) |
| 배터리 | 같은 `status`의 `battery_mv` | telemetry `battery_mv` (`dgmqtt.py:343, 357`) |
| Heading Hold | **켜짐(펌웨어 기본값)**. 로봇은 이 값을 보고하지 않는다. `mqtt-setup`은 설정값을 넘기지 않으므로 MQTT 운용 중에는 끌 방법이 없다. | `dgbridge.py:60`, `bridge.py:444-447` |
| 초음파 | `python -m localization.robot --mqtt sonar -n 10` | `mqtt_link.get_ultrasonic_distance` (서로 다른 telemetry 표본 10개의 중앙값) |
| STOP / E-STOP / 해제 | `--mqtt stop`, `--mqtt estop`, `--mqtt clear`. `clear`는 근접 잠금도 함께 푼다. | `mqtt_link.py` `stop/emergency_stop/clear_estop`, `dgbridge.py:536-556` |
| 자이로 재보정 | `--mqtt calib` (로봇 정지 상태, 1.5 s) | `mqtt_link.calibrate_gyro`, `dgmqtt.py:300-302` |
| 명령 결과 | 이동 명령의 출력(JSON)에 `status`, `reason`, `run_ms`, `yaw_deg`, `sonar_cm_before`, `sonar_cm_after`가 나온다. 모든 호출은 `data/outputs/robot_bridge/<날짜>.jsonl`에 남는다. | `robot/__main__.py` `_log` |

**Audit 명령 예시 검증**
- 다음 명령의 인자는 현재 CLI와 일치한다.
  - `--mqtt forward --step 50 --ms N --confirm-motion`
  - `--mqtt turn --deg ±N --confirm-motion`
  - `--mqtt status | sonar -n 10 | stop | estop | clear | calib`
- `forward`와 `turn`은 `--confirm-motion`이 없으면 거부된다.
- **후진 CLI는 없다.** 이것도 Audit 내용과 같다.
- **변경 사항:** M1·M2의 시간은 Audit 초안의 1070 ms / 2160 ms에서 **1100 ms / 2200 ms**로 바꿨다. Part B의 FORWARD_10CM / FORWARD_20CM 동작과 같은 값(거리 ÷ 9.1 cm/s, `RobotSpec.fwd_speed_mps`)을 써서, 측정 결과를 그대로 시뮬레이션 동작과 비교하기 위해서다.

**펌웨어 제한 (dgbridge 0.4.0)**
- FORWARD는 step 10–80, 100–3000 ms만 받는다.
- 초음파 값이 다음 중 하나면 전진을 거부한다: 무효, 의심값, 또는 16.5 cm 미만.
- 계획한 시간을 끝까지 걸으려면 초음파 값이 `16.5 + 15 × 초` cm 이상이어야 한다. 1100 ms는 33.0 cm, 2200 ms는 49.5 cm다. 부족하면 `stopped/budget`로 일찍 멈춘다.
- 근접 잠금은 30 cm 미만에서 걸린다.

## 2. 도구 — `python -m localization.motioncal`

| 파일 | 내용 |
|---|---|
| `motioncal/schema.py` | CSV 컬럼, 실험 표(M1/M2), 펌웨어 제한 사본, 시작 프레임 계산 `start_frame_motion` |
| `motioncal/runner.py` | `preflight`(읽기 전용 사전 점검), `run_trial`(1회 실행, `go` 입력 필요), `m0_check` |
| `motioncal/analyze.py` | 통계와 누락 항목 계산. 실측 행이 없으면 숫자를 만들지 않는다. |
| `motioncal/__main__.py` | `plan`, `init`, `sample`, `m0`, `run`, `measure`, `show`, `analyze` |

**이동 명령 안전장치**
- 로봇을 움직이는 것은 `run` 하나뿐이다. 내부에서 기존 `MechDogMqttLink.move_forward`를 호출한다. 새로운 명령 형식은 만들지 않았다.
- `run`은 `--confirm-motion`이 없으면 연결도 하지 않고 거부한다.
- 매 회차마다 사전 점검을 통과해야 하고, 운영자가 `go`를 입력해야 명령을 보낸다.
- **사전 점검 항목 (하나라도 실패하면 보내지 않음)**
  - 로봇 상태가 idle이고 자이로가 ready
  - E-STOP 래치 없음, 근접 잠금 없음
  - 배터리 ≥ 7.0 V
  - 초음파: 유효하고, 단일 반사이고, 보정 범위(10–76.2 cm) 안
  - 초음파 ≥ 펌웨어 예산 + 3 cm (M1 36.0 cm, M2 52.5 cm)
  - 이동 후에도 근접 잠금 거리(30 cm)를 넘지 않음
- 실행 중 Ctrl-C를 누르면 STOP을 보내고, 그 회차를 `interrupted`로 기록한다.
- 펌웨어 안전 기능은 아무것도 끄지 않는다.
- 테스트는 가짜 링크만 쓴다. 테스트 중에 실제 `MechDogMqttLink`를 만들면 오류가 나도록 막아 두었다.

**SAMPLE 데이터 구분**
- `sample`은 파일 이름이 `SAMPLE_`로 시작해야만 만든다. 모든 행이 `data_kind=SAMPLE`이고, 메모에 "SAMPLE - invented example, NOT a measurement"가 적힌다.
- `analyze`는 SAMPLE 행을 기본으로 제외한다. `--include-sample`을 주면 포함하되 "NOT measurements" 경고를 붙인다.
- `init`은 이름에 SAMPLE이 들어간 파일을 거부하고, 기존 파일을 덮어쓰지 않는다.

## 3. CSV 스키마 (`motioncal-v1`)

**좌표 규칙 (시작 프레임 = 각 회차 시작 자세)**
- 원점은 몸통 마커 F(앞)와 R(뒤)의 중점이다. F와 R은 몸 길이 중앙에서 같은 거리에 붙인다.
- +u는 초기 진행 방향, +v는 왼쪽이다.
- yaw는 **반시계(좌회전) 방향이 +**다. 펌웨어 `yaw_deg`, 지도 좌표와 같은 부호다.

| 묶음 | 컬럼 |
|---|---|
| 식별 | `data_kind` (REAL/SAMPLE), `schema`, `session_id`, `timestamp`, `robot_id`, `firmware_version`, `battery_voltage`, `surface_type`, `heading_hold`, `heading_hold_source`, `experiment`, `trial_id`, `operator`, `usb_cable` |
| 명령 | `command_type`, `command_payload` (실제로 보낸 action·parameters·max_duration_ms·command_id), `step_mm`, `duration_ms`, `target_distance_m`, `target_angle_deg` |
| **로봇 보고값** | `command_result`, `result_reason`, `run_ms`, `plan_ms`, `budget_ms`, `execution_time_s` (= run_ms, 로봇 측), `pc_wall_s`, `sonar_cm_pre` (도구 사전 측정), `sonar_cm_before`, `sonar_cm_after`, **`imu_yaw_deg`** |
| **외부 실측값 (운영자 입력)** | `marker_sep_m`, `front_du_m`, `front_v_m`, `rear_du_m`, `rear_v_m`, `actual_forward_m`, `actual_lateral_m`, `actual_yaw_deg`, `stopping_distance_m`, `sonar_tape_cm` |
| 상태 | `measurement_status` (PENDING / MEASURED / INVALID / INFO), `notes` |

**계산식**
- `actual_forward = (front_du + rear_du) / 2`
- `actual_lateral = (front_v + rear_v) / 2`
- `actual_yaw = atan2(front_v − rear_v, marker_sep + front_du − rear_du)`

**IMU 값의 취급**
- IMU 값은 `imu_yaw_deg`에만 기록한다. 외부 실측 컬럼은 `measure` 명령으로만 채워진다.
- 분석은 외부 실측 yaw와 IMU yaw를 따로 내고, 둘의 차이도 따로 계산한다.

**측면 드리프트 계산**
- 드리프트(m/m)는 **|외부 yaw| < 5°인 회차만** `lateral / forward`로 계산한다.
- yaw가 크면 끝점의 측면 위치에 회전 성분이 섞여, 단순한 비율이 드리프트를 나타내지 못한다. 이런 회차는 제외하고 제외한 수를 함께 보고한다.

## 4. 실험장 배치

```
 y (cm)
 180 ┌────────────────────────┐
     │                        │
 ~122│        ███ 반사판       │  ← 코 끝에서 70 cm 앞, 진행 방향에 수직
     │         |              │
     │         | 중앙선 테이프 x = 60
  52 │        ▲ 코 끝          │
  40 │       [R·F] 몸 중심 (60, 40), 방향 +y
     │         |              │
   0 └────────────────────────┘
     0        60             120 x (cm)
```

**반사판**
- 평평한 판지(20 × 20 cm 이상)를 진행 방향에 수직으로 세운다.
- 70 cm 거리를 쓰는 이유:
  - 보정 범위(76.2 cm) 안이어서 `sonar_invalid`가 나지 않는다.
  - M2 예산(52.5 cm)을 충족한다.
  - 20 cm를 간 뒤에도 약 50 cm가 남아 근접 잠금(30 cm)이 걸리지 않는다.

**경계 여유**
- 좌우 경계까지 각 약 53 cm다.
- 뒤쪽 경계는 몸 중심에서 40 cm다. 후진 시험(M7)은 이번 범위가 아니다.
- 회전 시험(M3–M6)도 이번 범위가 아니다. 나중에 할 때는 (60, 90)에서 한다.

**몸통 마커와 바닥 표시**
1. 몸통 윗면 중심선 위에 F(앞)와 R(뒤) 마커를 붙인다. 몸 길이 중앙(앞뒤 각 약 11.85 cm 지점)에서 같은 거리에 둔다. 예: 중앙 ±8 cm → 간격 16 cm.
2. F–R 간격을 자로 재서 `init --marker-sep-cm`에 넣는다.
3. 시작 자세에서 직각자를 바닥에 세워 F와 R의 수직 아래 점을 중앙선 위에 맞춘다. 그 두 점(F0, R0)을 연필이나 작은 테이프로 표시한다.
4. 회차가 끝나면 같은 방법으로 F1과 R1을 표시하고 다음 네 값을 잰다.
   - `front_du`: F0에서 중앙선을 따라 F1의 수선 발까지의 거리. 앞쪽이 +.
   - `front_v`: F1에서 중앙선까지의 수직 거리. 왼쪽이 +.
   - `rear_du`, `rear_v`: R에 대해 같은 방법으로 잰다.
   - 단위는 cm이고 0.1 cm까지 읽는다(강철자).

## 5. 실제 실험 순서 (운영자 입력 명령)

모든 명령은 PowerShell에서 `cd services/localization; $env:PYTHONPATH="src"`를 실행한 뒤 입력한다. 이하 `R=python -m localization.robot`, `MC=python -m localization.motioncal`이다.

### 5.0 사전 준비 (로봇 정지 상태)
1. 브로커를 확인한다.
   - `ipconfig`로 PC의 LAN IP를 확인한다.
   - `docker ps`로 `dogistics-mqtt-1`이 떠 있는지 확인한다.
   - 브로커가 없으면 `$env:MQTT_LAN_BIND="<IP>"; docker compose -f compose.yaml -f infra/mqtt/compose.robot-lan.yaml up -d mqtt`(저장소 최상위에서 실행)로 띄운다.
2. 펌웨어를 다시 구웠다면, 움직이기 전에 서보 오프셋이 0으로 지워지지 않았는지 확인한다(11-11 사례).
3. 로봇을 바닥에 세우고 USB를 연결한 뒤 `R mqtt-setup`을 실행한다. 로봇은 `DGMQTT READY`가 나올 때까지 움직이지 않게 둔다(자이로 보정).
4. USB를 뺀다. 빼지 않으면 `init --usb-cable yes`로 기록한다.
5. 세션을 만든다.
   - `MC init --marker-sep-cm 16.0 --operator 이규혁 --surface foamboard`
   - `data/outputs/motion_calibration/<시각>-mechdog-01-foamboard.csv`와 `.session.json`이 생긴다. 이하 `<CSV>`라고 쓴다.
6. `MC plan`으로 명령, 시간, 필요한 반사판 거리를 확인한다.

### 5.1 M0 — MQTT·상태·초음파·정지 수단
1. 비상 정지 수단을 준비한다.
   - 두 번째 터미널에 `R --mqtt estop`을 입력해 두고 Enter만 누르면 되게 한다.
   - 한 사람은 로봇 전원 스위치 옆에서 대기한다.
2. 로봇을 시작 자세에 놓고 반사판까지 거리를 줄자로 잰다. 기준은 **초음파 센서 앞면**이다.
3. `MC m0 --csv <CSV> --tape-cm <줄자 cm> --check-stop`
   - 점검 항목: 상태 메시지, 펌웨어(0.4.0/0.2.2), 배터리 ≥ 7.0 V, 자이로 ready, E-STOP 없음, 근접 잠금 없음, 초음파 10회(유효·단일 반사·보정 범위), 초음파와 줄자 차이 ≤ 2 cm.
   - `--check-stop`을 주면 정지 상태의 로봇에 STOP → EMERGENCY_STOP(telemetry `estop=1` 확인) → CLEAR_ESTOP(`estop=0` 확인)을 차례로 보낸다. 이동 명령은 보내지 않는다.
   - 결과는 M0-01 행(`measurement_status=INFO`)으로 CSV에 남는다.
4. FAIL이 하나라도 있으면 M1로 넘어가지 않는다.
   - 초음파 차이가 크면 반사판이 진행 방향에 수직인지, 다른 반사원이 없는지 확인한다.

### 5.2 M1 — 전진 10 cm (10회)

매 회차 다음 순서를 따른다.

1. 로봇을 F0·R0에 맞춰 놓고 2 s 정지시킨다.
2. `MC run M1 --csv <CSV> --confirm-motion`
   - 사전 점검 결과를 보고, 문제가 없으면 `go`를 입력한다. `go` 외의 입력은 취소다.
   - 실제 명령은 `FORWARD step_mm=50 duration_ms=1100`이다. 결과와 IMU yaw가 출력되고, PENDING 행이 기록된다.
3. 로봇이 멈춘 뒤 F1·R1을 표시하고 네 값을 잰다.
4. `MC measure --csv <CSV> --trial-id M1-01 --front-du-cm 10.4 --front-v-cm -0.3 --rear-du-cm 10.2 --rear-v-cm -0.1`
   - 숫자는 예시다. 출력된 전진·측면·yaw 값을 눈으로 확인한다.
   - 잘못 넣었으면 `--overwrite`를 붙여 다시 넣는다.
5. 회차가 무효면(손으로 건드림, 케이블에 끌림 등) `MC measure --csv <CSV> --trial-id M1-0N --invalid "<이유>"`로 표시한다.

### 5.3 M2 — 전진 20 cm (10회)
- M1과 같은 절차에 `MC run M2 --csv <CSV> --confirm-motion`(2200 ms)을 쓴다.
- 반사판은 코 끝에서 70 cm를 유지한다. 사전 점검이 52.5 cm 이상을 요구한다.

### 5.4 회차 중 이상 상황

| 상황 | 의미 | 조치 |
|---|---|---|
| 사전 점검 FAIL `reflector far enough` | 반사판이 가깝다 | 반사판 위치를 다시 맞춘다 |
| `stopped/budget` | 예산 부족으로 일찍 멈춤 | 그대로 측정해서 기록한다(비정상 종료로 집계됨). 반사판 거리를 확인한다 |
| `rejected/sonar_invalid` / `sonar_suspect` | 반사가 불안정하다 | 반사판 각도와 주변 물체를 확인한다 |
| 근접 잠금 (`near lock` FAIL) | 30 cm 미만이 한 번 잡혔다 | 앞이 비었는지 사람이 확인한 뒤 `R --mqtt clear` |
| `lost/no_ack`, `pc_wait_timeout` | 통신 문제 (도구가 STOP을 보냄) | 브로커와 Wi-Fi를 확인한다. 측정은 하되 `--note`에 남긴다 |
| 로봇이 경계 쪽으로 감 | — | 두 번째 터미널의 `estop`을 Enter, 또는 전원을 끈다 |

### 5.5 정리와 분석
- `MC show --csv <CSV>`: 회차별 상태를 보여 준다. 아직 측정하지 않은 PENDING 회차와 누락 항목이 표시된다.
- `MC analyze --csv <CSV> --json <CSV 이름>.analysis.json`이 계산하는 항목:
  - 전진 거리의 평균, 표준편차, 최소, 최대
  - 목표 대비 오차(cm, %)
  - 측면 이동의 분포
  - 드리프트(m/m)의 분포. |yaw| ≥ 5°인 회차는 제외하고 제외 수를 보고한다.
  - 외부 yaw, IMU yaw, 그리고 둘의 차이
  - 비정상 종료 수와 사유, 측정 누락 항목
- 정상 종료(`completed/done`)이면서 MEASURED인 회차만 통계에 들어간다. 이런 회차가 없으면 숫자를 내지 않는다.

## 6. 검증

| 항목 | 결과 |
|---|---|
| `tests/test_motioncal.py` | 20개 통과. 다음을 확인한다. <br>• 실험 시간이 Part B 동작 및 펌웨어 제한과 일치 <br>• 좌표 부호 <br>• `--confirm-motion` 없으면 거부, `go`가 아니면 미전송 <br>• 사전 점검 7가지 위험 조건에서 미전송 <br>• IMU 값이 외부 컬럼에 들어가지 않음 <br>• 통계 계산, 비정상 종료·드리프트 제외 처리 <br>• 데이터가 없으면 숫자를 내지 않음 <br>• SAMPLE 구분, 덮어쓰기 방지 <br>• M0 정지 확인 순서 |
| 기존 테스트 전체 (`services/localization/tests`) | 368개 통과 (신규 20개 포함), 실패 0 |
| 다른 팀원 파일 | 변경 없음. 변경한 곳은 `services/localization/`(신규 패키지·테스트·README §27)과 이 문서뿐이다 |

## 7. 남은 사항
- M3–M9는 이번 범위가 아니다.
- M9(Heading Hold OFF)는 여전히 MQTT 경로에서 실행할 수 없다(`mqtt-setup`에 설정값 전달 기능이 없음).
- 측정 결과를 시뮬레이션에 반영하는 작업(Real-Calibrated Profile)은 M2 결과가 나온 뒤에 한다. Baseline은 바꾸지 않는다.
- 측정 정밀도: 직각자로 바닥에 투영할 때 약 ±3 mm의 오차가 생길 수 있다. 0.05 m/m 판정(20 cm당 1 cm)에는 충분하다.

# 2026-11-23 MechDog Arduino 운영 브리지 전환 + A* 실물 경로 추종 연결 (1~4단계)

작성자: 이규혁

> 상태 (11-23):
> - 코드 작성, 빌드, 정적·로직 테스트까지 했다.
> - **실물 업로드, 보행, 경로 추종은 하지 않았다.** 사용자가 승인하고 직접 실행할 차례다(README 10-5).
> - 실제 보행은 Hiwonder Arduino 라이브러리를 받기 전에는 할 수 없다.
> - 실제 위치(Pose)는 운영자가 직접 재서 입력하는 방식만 있다.

## 0. 요약

| 항목 | 결과 | 판정 |
|---|---|---|
| Arduino 운영 브리지 0.4.0-a4 | `dgbridge 0.4.0` 상태 기계와 `dgmqtt 0.2.2` 명령 계약을 C++로 이식했다. core 2.0.17 컴파일 경고 0, flash 924 KB (70%) | 구현, 실물 미검증 |
| 보행 제어 | 보행 백엔드를 분리했다. 기본은 DRY(서보 신호 없음)이고, Hiwonder 백엔드는 라이브러리가 필요하다 | **미검증 — 라이브러리 없음** |
| 서보 오프셋 | 백업값은 있다. 공식 Arduino 복원 절차(`offset_setting.ino`)를 쓰려면 라이브러리가 필요하다 | **미완료** |
| PC 설정 도구 | `robot.arduino_setup` (`secrets-h`, `session`) | 구현, 테스트 통과 |
| Pose 인터페이스 | `nav/pose_source.py`: 수동 실측, LocalizationManager 래퍼 | 구현. 실시간 Pose 생산자는 **없음** |
| A* 경로 추종기 | `nav/executor.py`: Turn → 짧은 Forward → 실측 Pose 재확인. footprint 계획, 재계획, 불일치 검출 | 구현, **모의 로봇으로만 시험** |
| 실물 시험 CLI | `python -m localization.nav.follow` (`--sim` 리허설, `--pose-source manual --confirm-motion`) | 구현 |
| 테스트 | Arduino 정적 15, localization 신규 39(+ 기존 전체) 통과. 보드 위 selftest 31 케이스는 사용자 실행 대기 | 5장 |

## 1. 기존 코드 분석 (1단계)

### 1-1. Arduino 0.3.0-a3 구조 (분석 시점)

- NET 태스크(코어 0, prio 3), 가상 20 ms Control Tick(코어 1, prio 10), 센서 태스크(코어 1, prio 5)로 이루어져 있었다.
- esp-mqtt가 자체 태스크에서 연결·재연결을 맡았다.
- 제어 → NET 전달은 seqlock 1칸이었다.
- **명령 구독, 서보, 실제 제어기는 없었다.**
  - Control Tick은 합성 yaw를 쓰는 측정용이었다.
  - 토픽은 진단용 `dogistics/diag/arduino/...`였고, payload에 `synthetic:true`가 붙었다.
- 이번 작업 전 상태는 로컬 태그 `arduino-bridge-a3-0.3.0`(ce03583)으로 남겼다.
- 11-23 재업로드 확인: 0.3.0-a3, IMU 0x6A CTRL1 0x40, 초음파 145회 실패 0, Tick 최대 20.108 ms, publish 실패 0.

### 1-2. MQTT 계약

- 실제 계약은 `dgmqtt.py`와 `mqtt_link.py`다.
- `contracts/schemas/robot-command.v1`과 `command-result.v1`은 소문자 `move/turn`, `distance_m`을 쓰는 초안이다. 어떤 코드도 쓰지 않는다. **불일치 — 계약 정리 제안 대상이고, 이번에 수정하지 않았다.**
- 0.4.0-a4는 dgmqtt 형식(대문자 action, `step_mm`/`duration_ms`/`angle_deg`)을 그대로 따른다.
- 검증 순서와 거부 사유 문자열도 같다(README 10-1).

### 1-3. Part B 내비게이션 현황 (이번 작업 전)

| 항목 | 수준 |
|---|---|
| A*, 공유 월드 모델, blueprint 호환, footprint 안전 | 시뮬레이션만 |
| MQTT 로봇 클라이언트 `mqtt_link.py` | MicroPython 펌웨어 기준으로 연결 가능. Arduino 연결은 0.4.0-a4로 가능해짐 (미검증) |
| motioncal M0~M2 | 도구만 있고 실측 데이터는 0 |
| 실제 Localization / SLAM | **실시간 실행 경로 없음.** stella_vslam 녹화 재생만 있다. 지도 정렬·축척은 미검증(11-17 보고서) |
| 실물 경로 추종기 | **없었음** (`check_navigation`이 `execution="not_implemented"`) |

### 1-4. 보행 라이브러리 조사

**확인된 것** (Hiwonder wiki §5):
- Arduino 라이브러리 `MechDog_Arduino.zip`이 있다(`HW_MechDog.h`, `mech_base_types.h`).
- 사용법은 `MechDog mechdog; mechdog.MechDog_init(); mechdog.move(step, turn)`이다.
- `move` 인자의 의미는 MicroPython과 같다: step ±100 mm, turn ±30°, + = 좌.
- Arduino 업로드는 저장된 서보 보정값을 지운다. 복원은 `offset_setting.ino`의 9원소 배열로 한다.

**미확인**:
- 서보 구동 방식(PWM 핀, 버스, 보조 MCU)
- `move`가 블로킹인지
- 라이브러리가 I2C나 IMU(MPU6050 드라이버)를 쓰면서 우리 QMI8658 코드와 충돌하는지
- 오프셋 저장 위치

라이브러리는 Google Drive로만 배포되고 소스가 공개돼 있지 않다. 이 PC에도 없다.

**결정**: 추측으로 서보 프로토콜이나 GPIO를 구현하지 않았다. 대신 다음처럼 만들었다.
- 백엔드 인터페이스 `dg_gait`을 두고, 기본값은 DRY로 했다.
- `DGA_GAIT_HIWONDER`는 wiki에서 확인된 두 호출만 쓴다.
- 라이브러리가 없으면 빌드가 `#error`로 멈춘다.

## 2. Arduino 운영 브리지 0.4.0-a4 (2단계)

구조와 태스크 표는 README 1장, 이식 체크리스트는 README 10-1에 있다. 핵심 설계는 다음과 같다.

- **`RobotCore`**: `dgbridge.loop_once`와 그 요청 API를 순수 C++ 클래스로 옮겼다.
  - 시간, 센서, 보행 출력은 주입받는다. 그래서 실제 제어 태스크와 보드 위 selftest가 같은 코드를 쓴다.
  - 정적 테스트가 `CoreCfg`의 안전 파라미터 21개가 `dgbridge.CFG` 값과 같은지 검사한다.
  - 그 21개: 정지선 15 cm, 여유 1.5 cm, v_max 15 cm/s, near 30 cm, jump 10 cm, heartbeat 1.5 s, 전진 3 s, 후진 1 s, 회전 90°/9 s, step 10~80 mm, hold kp 2.0 ±15 / 60 ms, 초음파 보정 a·b와 유효 범위, stale 400 ms, settle 600 ms.
- **STOP 우선**: STOP과 E-STOP은 JSON을 해석한 직후, 세션 검사 전에 처리한다.
  - `gait_stop_now()`를 부르면 보행 태스크가 5 ms 안에 `move(0,0)`을 적용한다.
  - 일반 요청 큐는 거치지 않는다.
  - 같은 Tick에 heading hold가 오래된 값을 보내도 `stop_inflight` 플래그 때문에 `(0,0)`으로 바뀐다.
- **보행 라이브러리 격리**: 라이브러리 호출은 보행 태스크에서만 한다. 호출이 블로킹이어도 제어 Tick과 안전 판단은 멈추지 않는다.
  - **정지가 실제로 얼마나 늦게 적용되는지는 라이브러리 호출 시간에 달려 있다.** 미측정이다.
  - 1초 상태 줄의 `gait=` 필드(최대 호출 시간, 최대 적용 지연)로 P4에서 측정한다.
- **센서 주기**: 이동 중에는 dgbridge와 같다. 자이로는 매 20 ms(yaw 적분, 0 < dt < 0.5 s), 초음파는 100 ms, 가속도는 200 ms.
  - 대기 중에는 A-3에서 검증한 5 Hz로 읽는다.
  - **주기를 올린 상태의 MQTT·Tick 안정성은 다시 측정하지 않았다**(P4에서 상태 줄로 확인).
- **초음파 값**:
  - 센서 태스크는 원시값만 낸다.
  - 보정 `(raw − 5.21)/0.9438`과 유효 범위 3~400은 `RobotCore`에서 한 번만 적용한다.
  - A-3 telemetry의 `sonar_cm`은 원시값이었다. 0.4.0-a4의 `sonar_cm`은 보정값이고, `sonar_raw`가 원시값이다.
- **배터리**: 측정 핀이 미확인이라 `battery_mv: null`로 보낸다. 임의 값을 넣지 않았다.

## 3. PC 연결 (3단계)

- **`robot/arduino_setup.py`**
  - `secrets-h`: `data/secrets/wifi.json`과 `mqtt.json`으로 `secrets.h`를 만든다. 비밀값은 출력하지 않고, 파일은 git에서 제외돼 있다.
  - `session`: USB로 세션을 넣고 확인을 받은 뒤 `mqtt_session.json`을 쓴다.
  - 그래서 기존 `robot --mqtt ...`, motioncal, `nav.follow`를 수정 없이 쓸 수 있다.
- **`nav/pose_source.py`**
  - `PoseSample`: map 좌표계, yaw는 CCW 라디안이다.
  - `check_pose`: 없는 Pose, 무효 Pose, 오래된 Pose, 마지막 동작보다 이전에 잰 Pose를 거부한다.
  - `ManualPoseSource`: 운영자가 실측해 입력한다. 다음 동작 전까지만 유효하다.
  - `LocManagerPoseSource`: 기본적으로 LOCALIZED만 받는다.
  - **명령 적분(Dead Reckoning)과 IMU yaw는 Pose로 쓰지 않는다.**
- **`nav/executor.py` `PathFollower`**: 동작마다 실측 Pose를 다시 받아 판단한다.
  - 계획: `plan_footprint_safe`(237×126 mm 몸체 sweep). 출발점·목표가 팽창 칸에 걸리면 기존 컨트롤러처럼 0.2 m 안의 통과 가능 칸으로 맞춘다.
  - 한 번에 하나만 명령한다. 회전은 30° 이하이고, 로봇 IMU가 멈춘다. 전진은 FORWARD_10/20CM(motioncal M1·M2 설정, **명목값, 미보정**)이다.
  - 실측 Pose로 판정하는 것:
    - 도착 (목표 0.12 m 안)
    - 경로 이탈 (0.10 m 초과 → 재계획)
    - 진전 없음 (3회 → blocked)
    - 과다 이동 (명목의 2배 + 5 cm 초과 → 실패)
    - 회전 불일치 (60° 초과 → 실패)
    - 몸체가 장애물이나 경계와 겹침 (→ 실패)
    - 제자리 회전 공간 부족 (→ 실패)
  - 로봇 결과 처리:
    - `rejected` 중 `estop`, `not_calibrated`, `session` → 실패
    - `rejected` 중 `obstacle` → 재계획, `sonar_*` → blocked
    - `stopped` 중 `budget`, `obstacle` → 재계획
    - `stopped` 중 `stop`, `link_timeout`, `timeout` → 실패
    - `lost` → 실패
    - 실패로 끝나는 모든 경로에서 STOP을 보낸다.
  - 이벤트 상태는 `planned`, `moving`, `arrived`, `blocked`, `failed`(navigation-status.v1 상태값)다.
- **`nav/follow.py` CLI**
  - 사전 점검: telemetry 신선도, ready, estop, 초음파 유효. **`gait:"dry"`이면 거부한다.**
  - `--confirm-motion`과 `go` 입력이 있어야 움직인다. Ctrl-C를 누르면 STOP을 보낸다.
  - 결과 JSON에 명령, 로봇 결과, 실측 Pose를 모두 남긴다.
- **`nav/sim_robot.py`**: 모의 로봇과 모의 Pose다. 테스트와 `--sim` 리허설 전용이고, 실물 성능을 뜻하지 않는다.

### 3-1. 계약 차이 (보고만 하고 수정하지 않음)

1. **목표 허용 오차**: Part B는 0.12 m(EnvConfig, FootprintConfig)를 쓰고, Part D 시뮬레이션(`process_flow.py`)은 0.10 m를 쓴다.
   - 제안: 한 값으로 맞춘다. 요청에 `tolerance_m`를 넣는 방안(11-20 §4.3)이나 0.10 m로 통일하는 방안이다.
   - 이번 추종기는 0.12 m를 쓴다(`FollowerConfig.goal_tolerance_m`).
2. **`NAV_ERRORS`에 실행 오류가 없다**(정지, 링크 손실, 불일치). 이번에는 `error_code=None`과 `reason` 문자열로 보낸다. 오류 코드 추가를 Part D와 협의해야 한다.
3. **명령 dialect**: `contracts/` 초안은 소문자를 쓰고, 실제 펌웨어는 대문자를 쓴다(1-2).
4. **footprint 계획 성공률**: foam 1200×1800 지도 2개에서는 출발 칸이 막히거나 경로가 없어서, 이번 추종기 리허설도 계획 단계에서 실패했다.
   - 이것은 11-21 보고서의 기존 한계(성공률 0.34)와 같은 원인이다.
   - 실제 현장 지도로 다시 확인해야 한다.

## 4. 남은 일과 막힌 조건

| 조건 | 막는 단계 | 필요한 것 |
|---|---|---|
| Hiwonder `MechDog_Arduino` 라이브러리 | P3 이후 전부 | 사용자가 zip을 받는다. 헤더를 읽어 10-3 항목을 확인한다 |
| 서보 오프셋 복원·검증 | P3 이후 | 라이브러리의 `offset_setting.ino`와 백업값 |
| 실시간 Pose 공급원 (카메라·마커·SLAM) | 자동 경로 추종 | 미구현. 지금은 수동 실측만 가능 |
| motioncal M1·M2 실측 | 전진 명목값 교체 | P6 |
| 높인 센서 주기에서 통신·Tick 재측정 | 운영 판정 | P4 이후 상태 줄로 확인 |
| 보드 위 selftest | 로직의 실기 검증 | P0에서 사용자가 실행 |
| watchdog (제어 태스크 정지 감시) | 운영 안전 보강 | 미구현 |

## 5. 검증 (실제 실행한 것만)

- **Arduino 빌드**: arduino-cli, core 2.0.17, `--warnings all`. 경고 0, flash 923,989 B (70%), RAM 50,548 B (15%).
- **Arduino 정적 테스트**: `pytest firmware/mechdog/arduino_bridge/tools/tests` 15 passed.
  - CoreCfg와 dgbridge CFG 일치
  - 명령 이름이 dgmqtt, mqtt_link와 일치
  - PC가 읽는 telemetry 키
  - 제어 태스크·코어에 블로킹 호출 없음
  - STOP이 검증보다 먼저 처리됨
  - 센서 버스
  - 비밀정보 없음
- **localization 신규 테스트**: `test_nav_executor.py` 20, `test_arduino_setup.py` 11, `test_wifi_diag_m3.py` 8, 모두 통과.
  - 모의 로봇·모의 Pose를 쓴 **로직 시험**이다.
- **localization 전체 테스트**: 결과는 6장에 적는다.
- **하지 않은 것**:
  - 보드 위 selftest 실행
  - 0.4.0-a4 업로드
  - MQTT 실연결
  - 보행, 회전, 경로 추종

## 6. 전체 테스트 결과

- `services/localization` 전체 실행: **413 passed**, 경고 1건(기존 경고), 217.7 s.
  - 이번 작업 전에는 382개였다. 늘어난 31개는 `test_nav_executor.py` 20개와 `test_arduino_setup.py` 11개다.
- Arduino 도구 테스트: 15 passed.

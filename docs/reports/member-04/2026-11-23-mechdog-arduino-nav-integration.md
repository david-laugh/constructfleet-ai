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

## 7. 실물 P0~P2 (11-23, 0.4.0-a4 DRY 빌드, 서보 신호 없음)

사용자가 IDE에서 업로드했다. 시험 브로커 172.30.1.89:1885(익명)를 썼고, 로봇은 엎드린 자세였다. 로그 위치는 `firmware/mechdog/arduino_bridge/logs/`(git 제외)다.

### P0 — 부팅, 세션, selftest, PC 연결

- **세션 설정**: `arduino_setup session` → robot NVS에 `16e96fc8a835`를 저장했다. 재부팅 뒤에도 `DGA EV session loaded=...`로 유지됐다.
- **selftest** (`P0_a4_selftest.log`): **31/31 PASS**, 123 ms.
  - 시험이 도는 동안에도 20 ms Tick 최대값은 20.005 ms였다.
- **상태 줄**:
  - Tick 50/s, 최대 20.0~20.1 ms, 누락 0
  - telemetry 5 Hz, publish 약 1.8 ms, 실패 0
  - IMU·초음파 대기 5 Hz, 오류 0
  - `rdy=1`, bias −0.02~−0.08 dps
  - 첫 Wi-Fi 시도 1회 실패 뒤 연결(`wf=1`, A-3 때와 같음)
- **PC `robot --mqtt status`**: telemetry 필드를 그대로 읽었다(ready, mode, yaw, 초음파, boot_id). PING 왕복은 172 ms였다.
- **발견 1 — 이전 부팅의 LWT가 online status를 덮어씀**
  - 리셋 뒤 브로커의 retained status가 이전 boot_id의 `offline`으로 남아 있었다.
  - 원인: 죽은 세션의 LWT는 keepalive가 만료된 뒤(약 7.5 s) 발행되므로, 새 부팅의 online보다 늦게 도착한다.
  - 수정(04e48f3): 연결 10 s 뒤 한 번 더, 이후 30 s마다 status를 다시 보낸다. **업로드 전이라 실물 미확인.**
- **발견 2 — near lock이 걸려 있었음**
  - 초음파가 49 cm와 22.6 cm를 번갈아 읽어 near lock이 1이었다. 전방 반사가 섞인 것으로 보인다.
  - 그래서 FORWARD가 `sonar_suspect`로 거부됐다. 의도한 안전 동작이다.

### P1·P2 — 명령 계약 (`tools/dga_contract.py`, DRY에서만 실행됨)

- **17/17 PASS** (`P1P2_contract.json`). 처음 실행했을 때 18번째 항목은 시험 설계 오류였다(아래).

| 항목 | 결과 |
|---|---|
| EMERGENCY_STOP | completed. telemetry `estop=1, operator` |
| 래치 중 TURN | rejected `estop_latched` |
| CLEAR_ESTOP, STOP | completed. estop 0으로 돌아감 |
| 같은 command_id 두 번 | 한 번만 응답(pong) |
| 다른 session / boot | rejected `session` |
| robot_t_ms 5 s 지남 | rejected `stale` |
| TURN 120° / BACKWARD 1500 ms / step 5 mm / 알 수 없는 action | `angle_out_of_range` / `ms_out_of_range` / `step_out_of_range` / `unknown_action` |
| FORWARD (near lock 상태) | rejected `sonar_suspect` |
| TURN 실행 중 STOP | accepted → state=turn → stopped `stop` (DRY: 서보 없음) |
| 같은 sequence 재사용 | rejected `old_sequence` |
| retained 명령 | 재접속할 때 받은 retained PING은 실행되지 않았다(결과 없음, `bad` +1) |

**retained 명령 시험 방법**
- 처음 시험에서는 이미 구독 중인 로봇에 retained PING을 보냈더니 실행됐다. 이것은 펌웨어 문제가 아니다.
- MQTT는 이미 구독 중인 클라이언트에게 retain 표시 없이 전달하고, retain 표시는 (재)구독할 때만 붙인다.
- 그래서 다음 순서로 다시 시험했다.
  1. retained 명령을 브로커에 남긴다.
  2. 시리얼 `reboot` → 새 부팅 `a1934c`로 재접속한다.
  3. 브로커가 보낸 retained 명령이 무시되는지 본다.
  4. 확인한 뒤 브로커의 retained 메시지를 지웠다.

**미시험**: Wi-Fi 끊김 → `link_lost` 래치, heartbeat 끊김으로 이동 중 정지(selftest에서는 PASS), 오프라인 중 결과가 재접속 뒤 다시 보내지는지.

## 8. 실물 P3~P4 (11-23, 0.4.0-a4 HIWONDER 빌드, 처음으로 서보 사용)

조건:
- 사용자가 `config.h`를 `DGA_GAIT_HIWONDER`로 바꿔 로컬에서 빌드·업로드했다. 저장소 기본값은 DRY 그대로다.
- `MechDog_Arduino` 라이브러리는 IDE에 설치돼 있다.
- 책상 위, 앞쪽 50 cm 이상 확보, 배터리 사용, USB 분리(분리해도 리셋되지 않음: boot_id `b488e8` 유지).
- 시험 브로커를 썼다.

### P3 — 오프셋 복원과 기본 자세

- 시리얼 `offsets set -2,9,-59,20,-14,5,58,2,-45` → `gait on` → 로봇이 일어섰다.
- **사용자 육안 확인: 좌우 대칭이고 자세 변화 없음.** 그래서 MicroPython→Arduino 오프셋 순서 변환([서보1..8, 조향] → [조향, 서보1..8])은 맞는 것으로 본다.
- 선 자세에서 roll −0.5°, pitch −1.8°였다(정지 시).
- **자이로 bias 주의**
  - 부팅 때 보정은 엎드린 자세나 손에 잡힌 상태에서 이뤄져, 선 뒤 잔차가 +4.5 dps 남았다.
  - 보정 중에 로봇이 흔들린 1회는 오히려 −4.4 dps가 됐다.
  - 선 상태에서 아무도 건드리지 않고 다시 보정하자 평균 −0.46/−0.14 dps, sd 0.4~0.8로 맞았다.
  - **절차: `gait on` → 손을 뗀다 → `robot --mqtt calib` → 그다음 이동.**
- 재부팅 뒤 retained status가 `online`으로 유지됐다. LWT 경쟁 수정(04e48f3)이 실물에서 동작함을 확인했다.

### P4 — 짧은 전진과 STOP (MQTT `robot --mqtt forward`, 실측은 사용자 줄자, 앞발 기준)

| 시험 | 명령 | 로봇 결과 | 실측 이동 | 로봇 yaw | 사용자 관찰 |
|---|---|---|---|---|---|
| P4-1 | step 50, 500 ms | completed/done, run 500 ms | **5.5 cm** | −4.1° | — |
| P4-2 | step 50, 1100 ms | completed/done, run 1100 ms | **10.9~11 cm** | −3.8° | 오른쪽으로 약 4° 돎 (IMU와 일치) |
| P4-3 | step 50, 2000 ms, accepted 0.5 s 뒤 STOP | stopped/stop, **run 580 ms** | **4.2 cm** | −2.1° | — |

**해석** (각 1회 측정):
- **속도**: step 50에서 약 10~11 cm/s다(1.1 s → 11 cm). MicroPython 기록(9.8~12.5 cm/s)과 같은 범위다.
  - Arduino `move(50, 0)` 배율 1.0은 현재로서 타당하다.
  - motioncal M1 설정(step 50, 1100 ms ≈ 10 cm)도 실측과 맞는다.
  - 짧은 걸음일수록 처음 가속하는 구간 때문에 평균 속도가 낮다(0.58 s → 4.2 cm).
- **STOP**:
  - PC가 STOP을 보낸 뒤 로봇이 정지를 처리하기까지 약 50~100 ms였다(PC 기준: STOP 응답 110 ms, 실행 시간 580 ms − 전송 시점 500 ms 기준).
  - 정지한 뒤 더 미끄러지지 않았다(4.2 cm < 0.58 s 예상 6 cm).
- **방향 쏠림**: 전진할 때마다 오른쪽으로 2~4°씩 돈다. 방향 유지(kp 2.0)가 있어도 남는다. 조향 오프셋(현재 −2) 조정 후보다.
  - **정정 (11-24, §9)**: 이 시험 때 펌웨어가 자이로를 2배로 읽었다. 표의 로봇 yaw는 실제의 약 2배이므로 실제 쏠림은 1~2°로 본다(사용자 눈대중 약 4°와는 차이가 있다). 방향 유지 역시 2배 값으로 동작했다.
- **초음파**: 걷는 동안 반사 대상이 바뀌어 정지 뒤 값이 ±20~37 cm씩 달라졌다. 이동 거리 추정에 쓸 수 없다. 정지선 판단은 걸으면서 매번 다시 읽는다.
- **미측정**: 옆으로 밀린 거리, 반복 편차(각 조건 1회), 바닥 재질의 영향, 배터리 전압(측정 핀 미확인).

## 9. 실물 P5 — 제자리 회전과 자이로 배율 오류 (11-24, HIWONDER 빌드)

실측은 사용자가 눈으로 잰 몸통 방향 변화다(각 1회, ±5° 정도의 오차로 본다). 명령은 MQTT `robot --mqtt turn`, 시작 전마다 `calib`(선 자세, 손 대지 않음).

### 9-1. 수정 전 (boot c24cde, `GYR_LSB_PER_DPS = 64`)

| 시험 | 로봇 결과 | 동작 시간 | 로봇 yaw | 실측 | 실측/yaw |
|---|---|---|---|---|---|
| 왼쪽 15° | completed/target | 840 ms | +14.0° | 약 6° | 0.43 |
| 왼쪽 30° | completed/target | 1800 ms | +30.5° | 약 13° | 0.43 |

- 차이가 일정한 각도가 아니라 일정한 **비율**이었다. 보행 중 몸통 흔들림이 원인이면 차이는 각도로 일정해야 하므로 배율 문제로 보았다.
- **손 회전 확인**(명령 없음): 선 로봇을 손으로 왼쪽 90° 돌리는 동안 텔레메트리 `gyro_z_dps`(5 Hz)를 PC에서 적분 → **155°**(1.72배). 5 Hz 표본이고 회전이 약 20 s 동안 흔들리며 이루어져 정밀하지 않지만, 2배 쪽을 가리킨다.
- **원인**: 공장 설정 CTRL3 = `0x43`의 gFS 비트(6:4) = 100은 QMI8658 표에서 ±256 dps = 128 LSB/dps다. 0.4.0-a4는 ±512 dps(64 LSB/dps)로 나눠 각속도를 2배로 읽었다. 공장 MicroPython 드라이버는 손 90° → 95.6°로 맞았으므로(SDK README) Arduino 이식 때 생긴 오류다. 데이터시트 원문으로는 다시 확인하지 않았다.

### 9-2. 수정 후 (boot 426c2b, `GYR_LSB_PER_DPS = 128`)

| 시험 | 로봇 결과 | 동작 시간 | 로봇 yaw | 실측 | 실측 − yaw |
|---|---|---|---|---|---|
| 왼쪽 15° | completed/target | 1560 ms | +14.7° | +18.5° | +3.8° |
| 왼쪽 30° | completed/target | 3400 ms | +29.0° | +25° | −4.0° |
| 오른쪽 15° | completed/target | 1420 ms | −14.9° | −16° | 1.1° 더 돎 |
| 오른쪽 30° | completed/target | 2800 ms | −30.4° | −44° | 13.6° 더 돎 |

**해석**:
- 동작 시간이 약 2배(840 → 1560 ms, 1800 → 3400 ms)가 되어 수정이 반영됐다. 4회 합계는 로봇 89.0° 대 실측 103.5°(1.16배)로, 수정 전 0.43배에서 1에 가까워졌다.
- 회당 오차는 −4° ~ +14°다. 오른쪽 30°의 +13.6°는 다른 세 번보다 크다(측정 오차, 정지 후 미끄러짐, 다리 미끄러짐 중 무엇인지 미확인).
- 자이로 기준 회전 속도: 왼쪽 약 9°/s, 오른쪽 약 11°/s. 오른쪽이 약 20% 빠르고, 전진 시 오른쪽 쏠림과 같은 방향이다.
- PathFollower는 회전 뒤 실제 Pose를 다시 읽고 고치므로 회당 ±15° 오차는 경로 추종을 막지 않는다. 다만 Pose 없이 회전 명령만으로 방향을 맞출 수는 없다.
- **미측정**: 같은 조건 반복 편차, 각도기 등 정밀 실측, 90° 등 큰 각도, 회전 중 위치 이동.

### 9-3. 정밀 재측정 (boot 426c2b, 같은 날 이어서)

사용자가 기준선을 두고 몸통 방향 변화를 직접 쟀다(사진 방식은 번거로워 쓰지 않았다). 시작 전 `calib` bias −0.014.

| 회차 | 명령 | 동작 시간 | 로봇 yaw | 실측 | 차이 |
|---|---|---|---|---|---|
| 1 | 왼쪽 15° | 1860 ms | +14.4° | +15° | 0.6° |
| 2 | 오른쪽 15° | 1700 ms | −13.6° | −14° | 0.4° |
| 3 | 왼쪽 30° | 3560 ms | +28.7° | +29° | 0.3° |
| 4 | 오른쪽 30° | 3320 ms | −28.6° | −29° | 0.4° |

**해석**:
- 4회 모두 로봇 yaw와 실측이 **1° 안**으로 맞았다. 자이로 배율 128 LSB/dps가 맞다고 판단한다.
- 9-2의 −4° ~ +14° 오차(특히 오른쪽 30°의 44°)는 다시 나오지 않았다. 9-2는 기준선 없는 눈대중이었으므로 측정 오차가 컸던 것으로 본다. 다만 9-2 오른쪽 30°의 원인은 확정하지 못했다.
- 로봇은 목표보다 0.3~1.4° 덜 돈다(앞당김 2° 뒤 관성). 실제 방향은 로봇이 보고한 yaw와 맞으므로 PC는 `yaw_deg`를 실제 회전량으로 쓸 수 있다.
- 왼쪽·오른쪽 회전 속도 차이는 이번에 작았다(15°: 1860 / 1700 ms, 30°: 3560 / 3320 ms, 오른쪽이 5~10% 빠름).
- 계획한 12회 중 4회만 했다(사용자가 1° 이내로 충분하다고 판단해 중단). 반복 편차는 조건마다 1회씩만 있다.

## 10. 실물 경로 추종 — 추정 위치 기반 (11-24, HIWONDER 빌드)

**중요**: 이 절의 "도착"은 모두 **추정 위치** 기준이다. 중간 위치는 사람이 재지 않았다(사용자 요청). 위치는 시작 자세(사람이 재거나 대강 알려 줌) + 로봇 자이로 회전각 + 전진 시간 × 속도로 계산하고, 일부 실행에서는 정면 초음파로 벽까지 거리를 비교해 고쳤다. **SLAM·카메라 위치 추정은 쓰지 않았다.** 실제 도착 여부는 끝 위치를 사람이 한 번 잰 값으로만 판단한다.

### 10-1. 도구와 지도

- `services/localization/src/localization/nav/open_loop.py` (`python -m localization.nav.open_loop`): PathFollower + 추정 위치(`dead_reckoning_unverified`) + 선택적 초음파 벽 보정 + 실시간 브라우저 화면(`http://127.0.0.1:8097`, 이 PC만). `pose_source.py`가 추정 위치를 일반 위치 공급원에서 일부러 빼 둔 원칙은 그대로이며, 이 도구는 이름과 결과에 그 사실을 표시하는 별도 실험 도구다.
- 추정 규칙: 회전 = 로봇 자이로(§9-3, 실측과 1° 이내), 전진 = 동작 시간 × **0.085 m/s**(첫 실행 0.10 m/s가 10.5 cm 과대 → 실측 55.5 cm / 6.6 s로 수정).
- 초음파 벽 보정: 방향이 벽 법선 ±20° 안일 때만, 정면 거리 + 10 cm(몸통 중심→센서)로 그 축 위치를 0.7배 보정, 오차 30 cm 초과는 버린다. 지도 경계가 실제 벽이어야 한다.
- `FollowerConfig.turn_overlap_ok_m` 추가(기본 0 = 기존과 같음). 시작 x를 모를 때 사용자 승인으로 3 cm까지 회전 궤적이 벽과 겹치는 것을 허용했다.
- 지도: `config/blueprints/open-100x150.v1.json`(장애물 없음), `open-100x184.v1.json`(위쪽 벽이 약 184 cm: (50,30)에서 위쪽 143.8 cm, (88,167)에서 아래쪽 156.3 cm로 일치).

### 10-2. 펌웨어 변경 (사용자 결정)

| 버전 | 변경 | 이유 (실물) |
|---|---|---|
| 0.4.1-a4 | near lock 삭제 (텔레메트리 `near_lock`은 0 고정) | 손으로 옮기다 30 cm 안을 본 뒤 잠금이 남아 전진이 거절됨 |
| 0.4.2-a4 | jump check(`sonar_suspect`, 걷는 중 거리 증가) 삭제 | 빈 바닥에서 걷는 동안 초음파가 50~65 cm(바닥 반사)를 읽어 22 cm 전진이 0.5~1.5 s에 반복 정지. 60 cm 아래로만 판단하게 한 0.4.1도 같은 현상 |

- 남은 정지 조건: 15 cm 정지선(매 판독), 초음파 무응답·오래된 값, 거리 예산, heartbeat 1.5 s, STOP/E-STOP, 명령 시간 제한.
- selftest는 31개(jump 2건 → "거리 증가 무시" 1건). **0.4.2-a4의 실물 selftest 결과는 받지 못했다**(업로드·`gait on`은 확인, 텔레메트리 fw 0.4.2-a4).
- 걷는 중 초음파 기록(68개): 앞이 140 cm 비어 있어도 50~64 cm가 10회, 최솟값 50 cm, 30 cm 미만 0회. 15 cm 정지선이 바닥 반사로 걸린 적은 없다.

### 10-3. 실행 결과

| # | 경로 | 위치 추정 | 로봇 동작 | 추정 끝 | **실측 끝** | 판정 |
|---|---|---|---|---|---|---|
| 1 | (50,30,90°) → (50,100) | v 0.10 | 22 cm 전진 5회 모두 `sonar_suspect`로 조기 정지(0.4.0) + 10 cm | (49.4, 96.0) | (48.5, 85.5) | 실제 미도착(15 cm). 속도 과대 |
| 2 | 같음 (0.4.1) | v 0.085 | 전진 4회(2회 조기 정지) → 자체 판단 좌 19° → 10 cm | (51.2, 96.5) | **(50, 97)** | **실제 도착 3 cm**, 추정 오차 1.3 cm |
| 3 | (50,100,102°) → (75,125) | v 0.085 | 우 28.4° + 우 28.1° → 22 cm → 10 cm | (68.7, 118.3) | (71, 107) | 실제 미도착(18 cm). 회전 중 몸 밀림·시작 y 3 cm 차로 추정 |
| 4 | 우측 상단 모서리(대강 (88,167,270°)) → A (66,89) → B (25,89) | v 0.085 + **초음파 보정** + 회전 겹침 3 cm 허용 | 모서리 직진 22 cm → A: 우 16° + 22 cm×3 → B: 우 30°×2 + 22 cm×2 + 거리 예산 정지 | A (69.3, 96.7) / B (36.9, 89.8) | 측정 안 함 | 추정상 A 8.4 cm, B 11.9 cm 도착 |

- #4의 시작 자세: y는 아래쪽 벽까지 초음파 156.3 cm + 10 cm, x는 "우측 상단 모서리"라는 말로 88을 가정(측정 아님). 처음에는 x 88에서 오른쪽 벽까지 12 cm < 회전 반경 13.5 cm라 추종기가 회전을 거부했다(`turn_in_place_unsafe_here`).
- #4의 초음파 보정 8회 중 7회는 오차 5 cm 이내였다. B 쪽으로 돈 직후 왼쪽 벽 거리가 예상보다 18.9 cm 멀어 x를 69 → 82로 고쳤고, 추종기가 경로를 다시 계획했다. 가정한 시작 x나 회전 중 밀림의 오차를 초음파가 잡은 것으로 본다(실측으로 확인하지 않음).
- #4 B는 왼쪽 벽에서 25 cm라 벽을 보고 서면 정지선에 거의 닿는다. 마지막 전진은 거리 예산으로 끝났다. 목표는 벽에서 30 cm 이상 떨어뜨려야 한다.

**해석**:
- 직선 경로는 추정만으로 실측 1.3 cm까지 맞았다(#2, 1회).
- 회전이 들어가면 추정이 크게 틀어진다(#3, 11 cm). 제자리 회전이 몸통 중심을 옮기는데 추정은 그것을 0으로 본다.
- 벽이 있는 곳에서는 정면 초음파로 한 축씩 고칠 수 있다(#4). 하지만 벽을 비스듬히 보면(±20° 밖) 고칠 수 없고, 벽이 아닌 물체도 벽으로 착각한다.
- 아무 데나 둔 로봇의 초기 위치는 초음파 하나로 정할 수 없다(정면 거리 하나뿐). 이번에는 사용자가 대강 알려 준 위치로 시작했다.

### 10-4. 다음 (사용자 지정)

단안 카메라 + 초음파로 위치를 추정하고 이동한다. 확인된 출발 조건(11-24): SLAM 엔진 이미지 `dogistics-slam-engine:dev`와 Docker는 있다. 카메라(`192.168.5.1`)는 PC에서 응답이 없었다(PC는 로봇망 172.30.1.x만). 이 시험 공간의 사전 지도, SLAM 지도 ↔ 바닥 좌표 정렬(E5, 미검증), SLAM 위치 → PathFollower 실시간 연결은 아직 없다.


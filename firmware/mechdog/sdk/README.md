# MechDog SDK 사용 방법 정리

> **상태: 공식 예제 분석 + 실기 확인 1차 (2026-11-07, 정지 상태 확인만).**
> "실기" 열이 ✅ 인 항목만 로봇에서 직접 확인한 것이다. 나머지는 예제 코드 기준 추정.

| 항목 | 내용 | 실기 |
|---|---|---|
| 작성 | Member 01 (P0-2) | |
| 출처 | [공식 문서](https://docs.hiwonder.com/projects/MechDog/en/latest/), 공식 Python 예제 24개, 로봇 기본 `main.py` | |
| 펌웨어 | **MicroPython v1.21.0-dirty (2024-12-17), machine = `MechDog with ESP32`** | ✅ |
| 로봇 기본 파일 | `boot.py`(내용 없음), `main.py` = **스마트폰 앱 BLE 제어 프로그램** (`Hiwonder_BLE`, 이름 `MechDog_XX`) | ✅ |
| 연결 | USB 시리얼 CH340 (PC 에서 COM5), 115200bps REPL | ✅ |
| 개발 도구 | `mpremote` v1.29.0 — **반드시 `resume` 사용** (아래 7절) | ✅ |
| 벤더 예제 코드 | 라이선스 미확인 → 저장소에 포함하지 않음 | |

## 1. 기본 사용

```python
import Hiwonder, Hiwonder_IIC, time
from HW_MechDog import MechDog
mechdog = MechDog()          # 생성 시 "robot_instance: ..." 출력
```

## 2. 이동·자세 API

`MechDog` 실제 API 목록 (✅ `dir()` 확인):
`move`, `set_default_pose`, `set_gait_params`, `set_pose`, `transform`, `pose`, `run_status`,
`action_run`, `stop_action`, `wait_action_over`, `action_is_over`, `homeostasis`, `read_homeostasis_status`,
`set_servo`, `read_servo`, `read_all_servo`, `leg_set_ik`, `read_offset`, `read_all_offset`, `set_offset`,
`read_angleoffset`, `set_angleoffset`, `save_offset`

| API | 설명 | 근거 | 실기 |
|---|---|---|---|
| `move(step, turn)` | step: 보폭 [mm] (음수=후진), turn: 회전 [deg] (+=좌회전). **속도 명령**: 다음 `move()` 전까지 계속 보행 | 모든 이동 예제 | |
| `move(0, 0)` / `move(1, 0)` | 정지 / 제자리 걸음 | 예제 | |
| step 범위 | 문서 ±100이지만 **200 까지 오류 없이 받고 서보 움직임 폭도 계속 커짐** (받침대 위, 폭 합계 50:1977 → 100:2342 → 150:2887 → 200:3486). 후진 −150 까지 동일 | t03 | ✅ (지면 보폭은 미측정) |
| turn 범위 | 문서 ±30이지만 **60 까지 좌우 다리 폭 차이가 계속 커짐** → 30 에서 잘리지 않음 | t03 | ✅ (실제 회전량은 미측정) |
| `move(0, 30)`, `move(1, 30)` | **다리가 움직이고 좌우 폭 차이 발생** → 제자리 회전 후보 | t03 | ✅ (지면 동작 미확인) |
| `move()` 반복 호출 | 50 / 100 / 200 / 500ms 간격으로 같은 명령을 계속 보내도 서보 폭 동일(1984) → **걸음이 끊기지 않음** | t03 | ✅ |
| 반환값 | `move`, `set_default_pose` 모두 `True` 반환 | t03 | ✅ |
| `set_default_pose(duration=ms)` | 기본 자세. `duration` 키워드 인자 지원 | 기본 main.py | |
| `set_gait_params(lift_ms, down_ms, height_mm)` | 걸음새. 예: `(150,500,40)`, `(100,300,20)` | 예제 | |
| `transform([x,y,z],[roll,pitch,yaw],ms)` | 현재 자세 기준 상대 이동·기울기. 기본 main.py 는 높이를 **−25 ~ +15mm**, 기울기 ±17° 로 제한. 전진 시 x+10, 후진 시 x−10 무게중심 이동 | 기본 main.py | |
| `set_pose([x,y,z],[roll,pitch,yaw],ms)` | 자세 절대값 지정 | 예제 | |
| `pose`, `run_status` | **문서에 없음.** 현재 자세 / 동작 상태로 추정 → 확인 필요 | dir() | ✅ 존재 |
| `homeostasis(bool)`, `read_homeostasis_status()` | IMU 자세 균형 유지 | 예제 | |
| `action_run(name)` | Action Group 실행. 사용자 동작은 `action_run("번호")` | 예제 | |
| `action_is_over()`, `wait_action_over()`, `stop_action()` | **문서에 없음.** 동작 완료 확인·대기·중단 → `CommandResult` 완료 신호로 활용 가능 | dir() | ✅ 존재 |
| `set_servo(id, pulse, ms)`, `read_servo`, `read_all_servo` | 개별 서보 쓰기/읽기 | 예제, dir() | |

**거리·각도 지정 명령은 없다.** `RobotCommand.move(distance_m)` / `turn(angle_rad)` 는 gateway(또는 로봇 측 코드)에서
`move(step, turn)` + 실행 시간(보정표) 또는 IMU 피드백으로 변환해야 한다.

## 3. 내장 Action Group (15개)

| # | 이름 | # | 이름 | # | 이름 |
|---|---|---|---|---|---|
| 1 | `left_foot_kick` | 6 | `stand_two_legs` | 11 | `stretch_oneself` |
| 2 | `right_foot_kick` | 7 | `handshake` | 12 | `pee` |
| 3 | `stand_four_legs` | 8 | `scrape_a_bow` | 13 | `press_up` |
| 4 | `sit_dowm` (원문 철자) | 9 | `nodding_motion` | 14 | `rotation_pitch` |
| 5 | `go_prone` | 10 | `boxing` | 15 | `rotation_roll` |

기본 `main.py` 의 대기 시간: kick 3s, stand_two_legs·handshake·scrape_a_bow 4s, 나머지 2s (실측 아님).

## 4. 센서 API

| API | 반환 (실측 예) | 해석 | 실기 |
|---|---|---|---|
| `Hiwonder.Battery_power()` | `8000` | **mV** (8.0V, 2셀) | ✅ |
| `Hiwonder_IIC.I2CSonar(IIC(1)).getDistance()` | `51.2` (책상 위, 안정적) | **cm** 추정 (기본 main.py 가 ×10 해서 mm, 5000mm 상한) | ✅ 값 / 단위 미검증 |
| `Hiwonder_IIC.QMI8658(IIC(1))` | — | **IMU 는 QMI8658** (문서의 MPU6050 아님) | ✅ |
| `.read_angle()` | `[0.27, 0.41]` | **[roll, pitch] 만. yaw 없음** | ✅ |
| `.read_gyro_data()` | `[-0.02, -0.12, -0.22]` | 각속도 x, y, **z [deg/s]**. **z 가 yaw 축, 좌회전(+)**. z 적분으로 yaw 계산 (손 90° 회전 → 95.6°) | ✅ |
| `.read_accel_data()` | `[0.44, 0.52, 9.82]` | m/s² | ✅ |
| `.roll`, `.pitch`, `.yaw` | float 속성 (함수 아님) | 갱신 조건 확인 필요 | ✅ 존재 |
| `Hiwonder_IIC.MPU()` | — | 인자 없이 생성. `read_angle/read_gyro_data/read_accel_data` 동일 제공 (호환용으로 추정) | ✅ |
| `Hiwonder_IIC.ESP32S3Cam(IIC(2))` | — | 비전 모듈. P0-1 과 공동 확인 | |

## 5. 통신

| 방식 | 상태 | 실기 |
|---|---|---|
| USB 시리얼 (REPL) | 동작 | ✅ |
| **Wi-Fi** | `import network` 가능, `WLAN(STA_IF)` 존재 → **Wi-Fi 사용 가능**. AP 접속 테스트는 미실시 | ✅ 모듈 |
| BLE | 기본 `main.py` 가 사용 (`Hiwonder_BLE`, `CMD|...|$`) | ✅ 코드 |
| UART | 공식 Slave 예제 (9600bps, `CMD|...|$`) | |

`Hiwonder.startMain()` 으로 명령 수신 / 동작 실행 / 센서 읽기를 3개 작업으로 동시 실행하는 구조가 기본 패턴이다.

## 6. 실기 확인 목록

- [x] IMU 종류와 yaw 제공 여부 → QMI8658, yaw 없음, gyro z 제공
- [x] `import network` → 가능
- [x] SDK 실제 API 목록 → 2절
- [x] 배터리 단위 → mV
- [x] gyro z 단위 → **deg/s**, z 축 = yaw, 좌회전 + (손 회전 테스트, 2026-11-07)
- [ ] 정지 bias 가 상황에 따라 0.06 ~ 5.5 deg/s 로 달라짐 → 명령 직전마다 bias 재측정 필요. 서보 진동 영향 확인
- [ ] 초음파 단위 검증 (자로 잰 거리와 비교)
- [x] step/turn 범위 밖 값 처리, `move()` 반복 호출 주기 → step 200, turn 60 까지 수용, 반복 호출 50ms 도 문제없음
- [ ] Action Group 실행 시간, `action_is_over()` 동작 (`RUN_ACTIONS`)
- [ ] `pose`, `run_status` 의미
- [ ] Wi-Fi AP 접속, PC ↔ 로봇 TCP/UDP 왕복 시간
- [ ] 통신 단절 시 로컬 정지 (명령 타임아웃 구현)

## 7. 주의

- **전원 순서: 스위치 ON → USB 연결. 끌 때는 USB 분리 → 스위치 OFF.** USB 를 꽂은 채 스위치를 껐다 켜면 배터리 전압이 3.9V 로 읽히며 경고음이 울리고, 이후 `MechDog()` 사용 시 USB 통신이 끊겼다 (2026-11-07).
- **`mpremote` 는 `resume` 을 붙여 실행한다** (`mpremote connect COM5 resume run x.py`). soft reset 시 펌웨어가 `Guru Meditation Error (LoadProhibited)` 로 크래시 후 재부팅된다.
- 기본 `main.py`(BLE 앱 제어)가 돌고 있으면 mpremote 연결이 실패할 수 있다 → REPL 에서 Ctrl+C 로 멈춘 뒤 사용.
- 로봇 원본 `main.py`, `boot.py` 는 PC 에 백업했다 (저장소에는 커밋하지 않음). 덮어쓰기 전 백업 필수.
- 메인보드에 Arduino/ESP-IDF 펌웨어를 올리면 Hiwonder 펌웨어와 `HW_MechDog` 모듈이 지워진다.

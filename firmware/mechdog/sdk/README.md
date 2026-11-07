# MechDog SDK 사용 방법 정리

> **상태: 공식 문서 + 공식 Python 예제 코드 분석 결과 (실기 미확인).**
> "실기 확인" 열이 비어 있는 항목은 로봇에서 직접 확인하기 전까지 추정으로 취급한다.

| 항목 | 내용 |
|---|---|
| 작성 | Member 01 (P0-2) |
| 출처 | [공식 문서](https://docs.hiwonder.com/projects/MechDog/en/latest/), [공식 Python 예제 zip](https://docs.hiwonder.com/projects/MechDog/en/latest/docs/resources_download.html) (예제 24개) |
| 펌웨어 | Hiwonder MicroPython 펌웨어 (ESP32). 버전 미확인 |
| 개발 도구 | `mpremote` (MicroPython 공식 CLI). 공식 Hiwonder Python Editor 대신 사용, 동작 여부 실기 미확인 |
| 벤더 예제 코드 | 라이선스 미확인 → 저장소에 포함하지 않음 |

## 1. 기본 사용

```python
import Hiwonder, Hiwonder_IIC, time
from HW_MechDog import MechDog
mechdog = MechDog()
```

## 2. 이동·자세 API

| API | 설명 | 예제 근거 | 실기 확인 |
|---|---|---|---|
| `move(step, turn)` | step: 보폭 [mm] (음수=후진), turn: 회전 [deg] (+=좌회전). **속도 명령**: 다음 `move()` 호출 전까지 계속 보행 | 모든 이동 예제 | |
| `move(0, 0)` | 정지 | 모든 예제 | |
| `move(1, 0)` | 제자리 걸음 | `march_on_the_spot.py` | |
| step 범위 | 문서 ±100. 예제에서 **120** 사용 → 상한 미확인 | LEGO 예제 4개 | |
| turn 범위 | ±30 | `wheel.py`, Slave 예제 | |
| `set_default_pose()` | 기본 서기 자세 | 다수 | |
| `set_gait_params(lift_ms, down_ms, height_mm)` | 걸음새. 예: `(150,500,40)`, `(100,300,20)` | `change_gait_parameter.py` | |
| `transform([x,y,z],[roll,pitch,yaw],ms)` | 현재 자세 기준 상대 이동·기울기. z: +20/−30mm 사용 | `change_body_height.py`, `change_Pitch_Roll.py` | |
| `set_pose([x,y,z],[roll,pitch,yaw],ms)` | 자세 절대값 지정 | LEGO 예제 | |
| `homeostasis(bool)`, `read_homeostasis_status()` | IMU 자세 균형 유지 | `homeostasis.py` | |
| `action_run(name)` | 내장 Action Group 실행. 사용자 동작은 `action_run("번호")` | `ActionRun.py`, Slave 예제 | |
| `set_servo(id, pulse, ms)` | 개별 서보 (예제는 9·10번 꼬리·팔만 사용, 펄스 약 450~1980) | LEGO 예제 | |

**거리·각도 지정 명령은 없다.** `RobotCommand.move(distance_m)` / `turn(angle_rad)` 는 gateway 에서
`move(step, turn)` + 실행 시간(보정표 기반)으로 변환해야 한다.

## 3. 내장 Action Group (15개)

| # | 이름 | # | 이름 | # | 이름 |
|---|---|---|---|---|---|
| 1 | `left_foot_kick` | 6 | `stand_two_legs` | 11 | `stretch_oneself` |
| 2 | `right_foot_kick` | 7 | `handshake` | 12 | `pee` |
| 3 | `stand_four_legs` | 8 | `scrape_a_bow` | 13 | `press_up` |
| 4 | `sit_dowm` (원문 철자) | 9 | `nodding_motion` | 14 | `rotation_pitch` |
| 5 | `go_prone` | 10 | `boxing` | 15 | `rotation_roll` |

출처: `05 Serial Port Communication Course/MechDog Slave Device Programs/main.py`. 실행 시간과 종료 후 자세는 실기 확인 필요.

## 4. 센서 API

| API | 반환 | 실기 확인 필요 |
|---|---|---|
| `Hiwonder_IIC.I2CSonar(IIC(1)).getDistance()` | 거리 (cm 추정) | 단위, 범위, 주기 |
| `Hiwonder_IIC.MPU(IIC(1)).read_angle()` | 예제는 [0],[1] 만 사용 (roll/pitch 추정) | **yaw 제공 여부** |
| `Hiwonder.Battery_power()` | 배터리 전압 | 단위 |
| `Hiwonder_IIC.ESP32S3Cam(IIC(2))` | 비전 모듈 (I2C 2번). `color_follow()` 등 | P0-1 과 공동 확인 |

## 5. 외부 명령 수신 (공식 예제)

`MechDog Slave Device Programs`: UART 9600bps, `CMD|번호|값|$` 형식.
`Hiwonder.startMain()` 으로 명령 수신 / 동작 실행 / 센서 읽기를 3개 작업으로 동시 실행한다.

| 명령 | 의미 |
|---|---|
| `CMD|3|n|$` | 미리 정한 9가지 이동 (0=정지, 1~5=좌회전~우회전·직진, 6~8=후진 계열) |
| `CMD|2|1|n|$` | 내장 Action Group n번 |
| `CMD|5|$` | IMU 각도 → `CMD|5|a0|a1|$` |
| `CMD|6|$` | 배터리 |
| `CMD|4|1|$` | 초음파 거리 [mm] |

## 6. 실기 확인 목록 (P0-2 Step 5)

- [ ] `read_angle()` 반환값 개수, yaw 제공 여부 → `turn` 구현 방식 결정
- [ ] `import network` 가능 여부 → gateway ↔ 로봇 Wi-Fi 연결 가능성
- [ ] step/turn 범위 밖 값 처리 (clamp / 무시 / 오류)
- [ ] `move()` 반복 호출 주기별 보행 연속성
- [ ] Action Group 실행 시간, 실행 완료 확인 방법
- [ ] 센서 단위 (`getDistance`, `Battery_power`)
- [ ] `transform` 누적 여부
- [ ] 통신 단절 시 로컬 정지 구현 가능성 (명령 수신 타임아웃)

## 7. 주의

- 메인보드에 Arduino/ESP-IDF 펌웨어를 올리면 Hiwonder 펌웨어와 `HW_MechDog` 모듈이 지워진다.
- 로봇 내부 원본 `main.py` 는 덮어쓰기 전에 백업한다 (저장소에는 커밋하지 않음).

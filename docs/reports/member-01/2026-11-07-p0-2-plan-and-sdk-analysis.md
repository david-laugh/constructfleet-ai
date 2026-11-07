# 작업 보고서 — 2026-11-07

| 항목 | 내용 |
|---|---|
| 작성자 | 이성민 (Sungmin Lee, Member 01) |
| 담당 모듈 | `services/robot-gateway`, `firmware/mechdog` |
| 작업 날짜 | 2026-11-07 |
| 관련 검증 항목 | P0-2 이동·회전 가능 범위 |
| 관련 Commit / PR | 브랜치 `dogistics-mechdog-delivery/sungmin-lee` |

## 작업 목적

P0-2 측정을 시작하기 전에 MechDog SDK 가 제공하는 이동·회전 명령과 Action Group 을 파악하고,
11일(수) 회의까지의 측정 계획을 세운다.

## 수행 내용

- 공식 문서와 공식 Python 예제 코드 24개를 분석해 SDK 사용법을 정리했다 → [`firmware/mechdog/sdk/README.md`](../../../firmware/mechdog/sdk/README.md)
- 개발 환경: `mpremote` v1.29.0 설치 (PC Python 3.14). 공식 Hiwonder Python Editor 는 서명 없는 실행 파일이라 사용하지 않음
- `firmware/mechdog/` 에 README 의 예정 구조(`sdk/`, `config/`, `src/`)를 생성
- 측정 계획 수립 (아래 "11일까지 계획")
- 로봇 원본 `main.py`(BLE 앱 제어), `boot.py` PC 백업 후 SDK 실기 확인 1차 (`firmware/mechdog/src/t01_sdk_check.py`)
- 측정용 로거 작성: `firmware/mechdog/src/logger.py` — 명령, gyro z, 적분 yaw, roll/pitch, 초음파, 배터리를 `/logs/<session>.csv` 에 기록 (케이블 없이 측정용). PC 에서 센서 모의로 동작 확인, **로봇 실기 미확인**
- yaw 적분 정지 테스트: 20초 동안 −0.32. 배터리 부족 경고음(7.66V)으로 중단 → 충전(8.28V) 후 손 회전 테스트 완료: **gyro z 단위 deg/s, IMU 로 turn 피드백 가능**

### 주요 확인 사항 (예제 코드 기준, 실기 미확인)

| 항목 | 내용 | 영향 |
|---|---|---|
| `move(step, turn)` 은 **속도 명령** | 다음 호출 전까지 계속 보행. 거리·각도 지정 명령 없음 | `RobotCommand.move(distance_m)` / `turn(angle_rad)` 는 gateway 에서 시간 기반 + 보정표로 변환 필요 |
| step 범위 | 문서 ±100mm, 예제에서 120 사용 | 실제 상한 확인 필요 |
| turn 범위 | ±30° (+좌회전) | 제자리 회전 방법은 실험으로 확인 |
| Action Group | 내장 15개 + 사용자 동작(`action_run("번호")`) | `run_preset_action.preset_name` 후보 |
| IMU | `read_angle()` 값 2개만 사용 (roll/pitch 추정) | yaw 가 없으면 `turn` 의 폐루프 제어 불가 |
| 외부 명령 | UART 9600bps `CMD|...|$` 공식 예제 존재 | gateway ↔ 로봇 프로토콜 후보 |
| 비전 모듈 | ESP32-S3 가 I2C 2번 버스로 메인보드에 연결 | P0-1 영상 수신 경로 확인에 공유 |

### 11일까지 계획

| 일차 | 작업 | 예상 시간 |
|---|---|---|
| 1일차 | 로봇 연결·백업, SDK 실기 확인(yaw, Wi-Fi, 파라미터 범위), 무선 측정용 로거, 로봇 규격 측정 | 약 8시간 |
| 2일차 | 전진·후진 속도(step별), 보행 회전·제자리 회전, 정지·반응 지연 | 약 8시간 |
| 3일차 | gateway 최소 버전(`move`/`turn`/`stop`), 명령 대비 오차 측정, `motion-capability.md` 결과 기록, PR | 약 8.5시간 |

이후: 좁은 통로 방향 전환, 벽 근접, 통신 단절 시 정지, 반복 횟수 보충.

## 실험 결과

### SDK 실기 확인 1차 (로봇 정지 상태, USB 연결)

| 항목 | 조건 | 결과 | 비고 |
|---|---|---|---|
| 연결 | USB, CH340 | COM5, REPL 정상 | `mpremote` 는 `resume` 필수 (soft reset 시 펌웨어 크래시) |
| 펌웨어 | `sys.implementation` | MicroPython v1.21.0-dirty (2024-12-17) | |
| 기본 프로그램 | 로봇 `main.py` 백업 | 스마트폰 앱 BLE 제어 프로그램 | PC 에 백업, 미커밋 |
| Wi-Fi | `import network` | **가능** (`WLAN STA_IF` 존재) | AP 접속 미실시 |
| IMU | `Hiwonder_IIC` 확인 | **QMI8658** (문서의 MPU6050 아님) | |
| yaw | `read_angle()` | **[roll, pitch] 만 반환, yaw 없음** | gyro z 로 적분 가능 |
| gyro | 정지 상태 12초 | z 잡음 약 ±0.5 | |
| **yaw 손 회전** | 손으로 좌 90° → 우 90° 복귀, LED 신호, bias 3초 보정 | **좌 90° → 적분 95.6°**, 복귀 후 7.9° | **단위 deg/s, z 축 = yaw, 좌회전 + 확인**. 오차에는 손 회전 부정확성 포함 |
| yaw 정지 드리프트 | 좌회전 후 정지 10초 | 92.4° → 95.6° (약 0.3°/s) | 이번 bias 5.55 deg/s 로 이전(0.06)보다 큼. 서보 진동 추정 → 명령마다 bias 재측정 |
| 배터리 | `Battery_power()` | 8000 | mV 로 판단 (8.0V) |
| 초음파 | 책상 위 10회 | 51.1~51.2 | cm 추정, 자로 검증 필요 |
| SDK API | `dir(MechDog)` | 23개. 문서에 없는 `action_is_over`, `wait_action_over`, `stop_action`, `run_status`, `pose` 등 | 완료 신호로 활용 가능 |

### 로거 실기 확인 (`t02_logger_check.py`, 정지 5초)

| 항목 | 결과 | 비고 |
|---|---|---|
| 기록 | 90행 / 5.0초, `/logs/logger-check.csv` 5.2KB → PC 로 가져오기 성공 | 플래시 여유 약 2MB |
| 기록 간격 | 평균 57.5ms (목표 50ms, 최소 25 / 최대 92ms) | 측정 용도로 충분 |
| yaw 드리프트 | 5초 동안 0.015° (bias 0.069 deg/s) | 이번에는 bias 가 작음 |
| 초음파 | 42.6~42.8cm, **가끔 6142.3 (측정 실패 값)** | logger 에서 500cm 초과 값은 빈 값으로 처리하도록 수정 |
| 배터리 | 8136~8356mV 사이에서 흔들림 (약 ±100mV) | 분석 시 평균값 사용 |

### move() 범위·반복 주기 (`t03_move_range.py`, 받침대 위, 각 3초)

서보 8개의 위치 변화 폭(최대−최소) 합계로 비교. 지면 보폭·회전량은 아님.

| 명령 | 서보 폭 합계 | | 명령 | 서보 폭 합계 |
|---|---|---|---|---|
| move(50,0) | 1977 | | move(-50,0) | 2121 |
| move(100,0) | 2342 | | move(-100,0) | 2513 |
| move(120,0) | 2551 | | move(-150,0) | 2872 |
| move(150,0) | 2887 | | move(0,30) | 1880 |
| move(200,0) | 3486 | | move(1,30) | 1867 |

- step: **200 까지 계속 커짐 → 문서 범위(±100)에서 잘리지 않음**. 지면에서 실제 보폭·안정성은 Step 8 에서 확인
- turn: 20 → 60 으로 갈수록 좌우 다리 폭 차이가 커짐 → **30 에서 잘리지 않음**
- `move(0,30)`, `move(1,30)`: 다리가 움직이며 좌우 차이 발생 → **제자리 회전 후보**
- 반복 호출: 50/100/200/500ms 모두 폭 1984 로 `move(50,0)` 단독(1977)과 같음 → **명령을 자주 보내도 걸음이 끊기지 않음** (P0-3 에 공유)
- 원본 로그: `data/motion/2026-11-07/move-range-1.csv` (1570행, Git 제외)

정리: [`firmware/mechdog/sdk/README.md`](../../../firmware/mechdog/sdk/README.md)

## 문제 및 원인

| 문제 | 원인 (확인 / 추정 구분) | 조치 |
|---|---|---|
| mpremote soft reset 시 펌웨어 크래시 | 확인: Guru Meditation (LoadProhibited) | `resume` 으로 실행 |
| 테스트 반복 시 `can't create thread`, 보드 무응답 | 추정: 원본 main.py(BLE 앱 제어)의 백그라운드 스레드 + `QMI8658()` 객체가 실행마다 누적 | 로거는 공유 IMU `MPU()` 사용. 로봇 `main.py` 를 개발용(`main_dev.py`, 아무것도 실행 안 함)으로 교체, 원본은 PC 백업 |
| resume 실행 시 수정한 `logger.py` 가 반영 안 됨 | 확인: MicroPython 모듈 캐시 | 테스트 스크립트에서 `sys.modules.pop("logger")` |
| 깨끗한 부팅 후 `MechDog()` 생성 직후 USB REPL 무응답 (다리는 힘이 들어가고 미세 떨림) | 추정: MechDog 초기화가 시리얼/전원에 영향 | 다음에 REPL 로 한 줄씩 확인. 안 되면 케이블 없이 실행 후 로그 회수 방식으로 측정 |
| 부저 경고음이 계속 울림 | 확인: USB 를 꽂은 채 스위치를 껐다 켜면 배터리가 3.92V 로 읽혀 배터리 부족 경고 발생. 스위치 ON → USB 연결 순서로 하면 8.22V 정상 | 전원 순서 규칙 정함. 부저 음량 500 → 250 |
| (위) `MechDog()` 후 USB 무응답 | 추정: 위 전원 순서 문제. 올바른 순서로 켠 뒤에는 `MechDog()`, `move()` 모두 정상 | 해결 |
| 상품 페이지(hiwonder.com) 접근 불가 | 확인: HTTP 429 | 공식 문서 사이트로 대체 |
| 거리·각도 지정 이동 API 없음 | 추정: 예제·문서에 없음 | 보정표 기반 변환으로 설계, 실기 확인 후 확정 |
| 3.5일 안에 전체 계획(약 46시간) 수행 불가 | 확인 | 반복 횟수 축소, 좁은 통로·방지턱은 이후로 |

## 다음 작업

- [ ] 로봇 사용 일정 확인 (P0-1 과 카메라 장착 로봇 공유 여부)
- [ ] gateway ↔ coordinator 인터페이스는 `RobotCommand` 스키마 기준으로 P0-3 담당자와 확인
- [ ] 로봇 연결, 원본 `main.py` 백업, SDK 실기 확인 (`sdk/README.md` 6절)
- [ ] P0-3 담당자에게 명령 송신·응답 시각 제공 방법 공유

# 작업 보고서 — 2026-11-07

| 항목 | 내용 |
|---|---|
| 작성자 | 이성민 (Sungmin Lee, Member 01) |
| 담당 모듈 | `services/robot-gateway`, `firmware/mechdog` |
| 작업 날짜 | 2026-11-07 |
| 관련 검증 항목 | P0-2 이동·회전 가능 범위 |
| 관련 Commit / PR | 브랜치 `dogistics-mechdog-delivery/sungmin-lee` (PR 전) |

## 요약

- **SDK 확인(Step 5) 완료.** 공식 예제 분석 후 로봇 실기로 확인했다.
- 핵심 결과
  - `move(step, turn)` 은 **속도 명령**이다 (거리·각도 지정 API 없음).
  - 받침대 위에서 **step 200, turn 60 까지 잘리지 않았다** (문서 범위는 ±100 / ±30).
  - `move(0,30)` 으로 다리가 움직인다 → **제자리 회전 후보**.
  - IMU 는 **QMI8658** 이고 yaw 를 직접 주지 않지만, **gyro z(deg/s) 적분으로 yaw 측정이 가능**하다 (손 90° → 95.6°).
  - `move()` 를 50ms 마다 다시 보내도 걸음이 끊기지 않는다.
  - Wi-Fi(`network`) 모듈을 사용할 수 있다.
- 측정용 로거와 테스트 스크립트를 만들고 로봇에서 동작을 확인했다.
- 실기 중 문제(펌웨어 크래시, 스레드 누적, 전원 순서)의 원인을 찾아 작업 방식을 정했다.

## 작업 목적

P0-2 측정을 시작하기 전에 MechDog SDK 가 제공하는 이동·회전 명령과 Action Group 을 실기로 확인하고,
측정 도구(로거)와 11일(수) 회의까지의 측정 계획을 준비한다.

## 수행 내용

| 작업 | 결과물 |
|---|---|
| 공식 문서, 공식 Python 예제 24개, 로봇 기본 `main.py` 분석 | [`firmware/mechdog/sdk/README.md`](../../../firmware/mechdog/sdk/README.md) |
| 개발 환경: `mpremote` v1.29.0 (PC Python 3.14), USB 시리얼 COM5 | 공식 Hiwonder Editor 는 서명 없는 실행 파일이라 미사용 |
| 로봇 원본 `main.py`(스마트폰 앱 BLE 제어), `boot.py` PC 백업 | 저장소에는 미커밋 |
| SDK 실기 확인 스크립트 | `firmware/mechdog/src/t01_sdk_check.py` |
| 측정용 로거 (명령, gyro z, 적분 yaw, roll/pitch, 초음파, 배터리 → `/logs/<session>.csv`) | `firmware/mechdog/src/logger.py`, `t02_logger_check.py` |
| `move()` 범위·반복 주기 테스트 (받침대 위) | `firmware/mechdog/src/t03_move_range.py` |
| 개발용 `main.py` (부팅 시 아무것도 실행하지 않음, 부저 음량 50%) | `firmware/mechdog/src/main_dev.py` → 로봇 `:main.py` 로 설치 |
| `firmware/mechdog/` 예정 구조 생성 (`sdk/`, `config/`, `src/`) | |

## 실험 결과

### 1. SDK·하드웨어 확인 (로봇 정지 상태)

| 항목 | 조건 | 결과 | 비고 |
|---|---|---|---|
| 펌웨어 | `sys.implementation` | MicroPython v1.21.0-dirty (2024-12-17) | |
| Wi-Fi | `import network` | **가능** (`WLAN STA_IF` 존재) | AP 접속은 미실시 |
| SDK API | `dir(MechDog)` | 23개. 문서에 없는 `action_is_over`, `wait_action_over`, `stop_action`, `run_status`, `pose`, `read_all_servo` 등 | 완료 신호·서보 상태 확인에 활용 가능 |
| IMU | `Hiwonder_IIC` | **QMI8658** (문서의 MPU6050 아님) | 공유 객체는 `Hiwonder_IIC.MPU()` 로 접근 |
| yaw | `read_angle()` | **[roll, pitch] 만 반환** | gyro z 적분으로 대체 |
| 배터리 | `Battery_power()` | 8000~8300 (mV), 측정값 흔들림 약 ±100mV | 충전 직후 8.28V |
| 초음파 | 책상 위 | 42.7 / 51.2 (cm 추정), 가끔 **6142.3 (측정 실패 값)** | 로거에서 500cm 초과 값은 제외. 단위는 자로 검증 필요 |

### 2. yaw 측정 (IMU gyro z 적분)

| 조건 | 결과 | 비고 |
|---|---|---|
| 손으로 좌 90° 회전 (bias 3초 보정 후) | **+95.6°** | **단위 deg/s, z 축 = yaw, 좌회전 + 확인**. 손 회전 오차 포함 |
| 이어서 우 90° 원위치 | 95.6° → 7.9° | 손 회전 오차 포함 |
| 정지 20초 (원본 main.py 실행 중) | −0.32° | |
| 정지 5초 (로거) | 0.015° | bias 0.069 deg/s |
| 정지 10초 (서보 진동 추정 상황) | 약 3° (0.3°/s) | 이때 bias 5.55 deg/s → **회전 명령 직전마다 bias 재측정 필요** |

→ `turn(deg)` 는 IMU 피드백(목표 각도 도달 시 정지)으로 구현 가능. 실제 회전 오차는 지면 측정(Step 9)에서 확인.

### 3. 로거 동작 (`t02_logger_check.py`, 정지 5초)

| 항목 | 결과 |
|---|---|
| 기록 | 90행 / 5.0초, 5.2KB → PC 로 가져오기 성공 |
| 기록 간격 | 평균 57.5ms (목표 50ms, 최소 25 / 최대 92ms) |
| 저장 공간 | 플래시 여유 약 2MB (약 30분 기록 가능) |

### 4. move() 범위·반복 주기 (`t03_move_range.py`, 받침대 위, 각 3초)

서보 8개의 위치 변화 폭(최대−최소) 합계로 비교했다. **지면 보폭·회전량은 아님.**

| 명령 | 서보 폭 합계 | | 명령 | 서보 폭 합계 |
|---|---|---|---|---|
| move(50,0) | 1977 | | move(-50,0) | 2121 |
| move(100,0) | 2342 | | move(-100,0) | 2513 |
| move(120,0) | 2551 | | move(-150,0) | 2872 |
| move(150,0) | 2887 | | move(0,30) | 1880 |
| move(200,0) | 3486 | | move(1,30) | 1867 |

- step: **200 까지 계속 커짐 → 문서 범위(±100)에서 잘리지 않음**
- turn: 20 → 60 으로 갈수록 좌우 다리 폭 차이가 커짐 → **30 에서 잘리지 않음**
- `move(0,30)`, `move(1,30)`: 다리가 움직이며 좌우 차이 발생 → **제자리 회전 후보**
- 반복 호출: 50 / 100 / 200 / 500ms 간격 모두 폭 1984 로 단독 `move(50,0)`(1977)과 같음 → **명령을 자주 보내도 걸음이 끊기지 않음** (P0-3 에 공유할 내용)
- 모든 명령이 오류 없이 `True` 반환
- 원본 로그: `data/motion/2026-11-07/move-range-1.csv` (1570행, Git 제외)

### 미측정

지면 보행 속도, 실제 보폭, 회전 정확도, 반응 지연, Action Group 실행 시간, 좁은 통로 — Step 7 이후 진행.

## 문제 및 원인

| 문제 | 원인 (확인 / 추정 구분) | 조치 |
|---|---|---|
| mpremote 실행 시 펌웨어 크래시 후 재부팅 | 확인: soft reset 에서 Guru Meditation (LoadProhibited) | 항상 `mpremote ... resume run` 으로 실행 |
| 테스트 반복 시 `can't create thread`, 보드 무응답 | 추정: 원본 `main.py`(BLE 앱 제어)의 백그라운드 스레드와 `QMI8658()` 객체가 실행마다 누적 | 로거는 공유 IMU `MPU()` 사용. 로봇 `main.py` 를 개발용(`main_dev.py`)으로 교체 (원본은 PC 백업) |
| 수정한 `logger.py` 가 반영 안 됨 | 확인: resume 실행 시 MicroPython 모듈 캐시 유지 | 테스트 스크립트에서 `sys.modules.pop("logger")` |
| 경고음이 계속 울리고, `MechDog()` 이후 USB 통신 끊김 | 확인: **USB 를 꽂은 채 스위치를 껐다 켜면** 배터리가 3.92V 로 읽혀 배터리 부족 경고 발생. **스위치 ON → USB 연결** 순서로 켜면 8.22V 정상, `MechDog()`·`move()` 모두 정상 | 전원 순서 규칙: 켤 때 스위치 ON → USB, 끌 때 USB 분리 → 스위치 OFF. 부저 음량 500 → 250 |
| 배터리 소모 | 확인: 약 1시간 작업 후 8.0V → 7.66V 에서 경고음 | 측정 시 로거로 전압 기록, 하한 전압 정하기 |
| 상품 페이지(hiwonder.com) 접근 불가 | 확인: HTTP 429 | 공식 문서 사이트로 대체 |
| 3.5일 안에 전체 계획(약 46시간) 수행 불가 | 확인 | 반복 횟수 축소, 좁은 통로·방지턱은 11일 이후로 |

## 작업 방법 (다음 작업 시 참고)

```bash
# 전원: 스위치 ON → USB 연결 (끌 때는 USB 분리 → 스위치 OFF)
cd firmware/mechdog/src
python -m mpremote connect COM5 resume cp logger.py :logger.py     # 로거를 수정했을 때만
python -m mpremote connect COM5 resume run <테스트>.py              # 반드시 resume
python -m mpremote connect COM5 resume cp :logs/<파일>.csv ../../../data/motion/<날짜>/
# 원본 앱 제어 프로그램 복원: resume cp <백업>/main.py :main.py
```

## 다음 작업

- [ ] 실험장 준비: 2m 직선 트랙(0 / 0.5 / 1.5 / 2m 표시), 10cm 격자, 위에서 찍는 스마트폰 거치대, 로봇 등 스티커 2개
- [ ] Step 7 로봇 규격 측정 (길이·폭·높이, 무게, 몸 바닥 높이, 카메라 렌즈 위치)
- [ ] Step 8 지면 직진·후진 속도 (step 20 / 50 / 80 / 100, −50 / −100, 각 3회) → 보정표
- [ ] Step 9 회전: 보행 회전, 제자리 회전 후보 `move(0,30)` / `move(1,30)` / 3점 회전
- [ ] Step 10 반응 지연 (명령 → 움직임, 정지 → 멈춤, 미끄러짐 거리)
- [ ] 배터리 측정 하한 전압 정하기
- [ ] P0-3 담당자에게 공유: `move()` 반복 호출 50ms 도 문제없음, 명령 반환값 `True`, 완료 확인 함수(`action_is_over`) 존재
- [ ] P0-1 담당자에게 공유: 비전 모듈은 I2C 2번 버스로 메인보드에 연결, Wi-Fi 모듈 사용 가능

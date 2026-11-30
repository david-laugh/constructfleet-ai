# 2026-11-27 Dogistics 전체 WBS 및 구현 현황 감사

작성자: 이규혁

> 기준: HEAD `c219d8f` (= `origin/release`, PR #46 merge), 브랜치 `feature/part-b-apriltag-map-localization`
> 방식: Read-Only 감사. 코드·펌웨어·Broker·로봇은 건드리지 않았고, 하드웨어가 필요 없는 자동 테스트만 실행했다.
> 범위: **구현·연동 기준 WBS.** 각 항목은 "기능이 구현·연결되어 있는가"로 판정했다.

---

## 0. 통합 현황 요약

| 항목 | 값 |
|---|---|
| 전체 WBS 항목 | **229** |
| ✅ 완료 | **127** |
| 🟡 부분 완료 | **61** |
| ⬜ 미구현 | **39** |
| ❓ 확인 불가 | **2** |
| 전체 진행률 | **69%** (완료 1점 + 부분 완료 0.5점) ÷ 적용 항목 |
| 참고: 완료율 | 55% (완료 항목만) |
| 미완료 100개 중 🔧통합 작업 | **33개** (각 파트 기능은 있으나 파트 사이 연결·수정이 남은 항목) |
| P0 미완료 | **8개 묶음** (§5) |

**주의**
- 이 진행률은 WBS 항목 완료율이며 개발 공수 완료율이 아니다. 부분 완료 0.5점은 일괄 가정값이다.
- ✅ 127개에는 CODE·UNIT·SIM 수준 완료가 많이 섞여 있다 (MARL 8개, Coordinator 9개, AprilTag 융합·재추정 등).

**현재 가장 큰 통합 차단 요인**
1. 최종 시연 시나리오가 저장소 안에서 하나로 확정되지 않았다.
2. Navigation 실행 결과가 MQTT로 나가지 않고, 운영 Coordinator가 없다. 그래서 Dashboard → Coordinator → Navigation → 로봇 → Dashboard 흐름이 이어지지 않는다.
3. 위치 추정에 기능 결함이 있다 (SLAM 대부분 Lost, 단일 마커 점프를 걸러내지 못하는 게이트).

---

## 1. WBS 조정 내역

1. **시나리오 전제**: 11-15 이후 프로젝트는 "축소 건설현장 협동 공정 P0–P6"이다.
   - 로봇별 블레이드로 잔재(ball)를 미는 토공 (11-18 팀장 결정)
   - 스포터·레이버러 자재 이송 (P4–P5)
   - 호퍼 적재 → Stockpile 하역 (Part A, 11-20·11-22)
   - 루트 `README.md`, `docs/scenarios/transport.md`, `blueprints/current/milestones.md`는 아직 "공 협동 운송"이다.
2. **변경**

| 구분 | 항목 |
|---|---|
| ✂️ 삭제 | 근접 잠금 (0.4.1-a4에서 설계상 제거, 텔레메트리 `near_lock` 0 고정, `dg_core.h:36-37`) |
| 🔁 재정의 | 05.10 "SLAM 지도 시각화" → "Nav map·공유 지도·경로 시각화" |
| 🔁 재정의 | 13.04 "Near Lock 해제 정책" → "초음파 무효값·지연값 처리" |
| ➕ 추가 | 01.11, 03.18, 03.19, 03.20, 05.17, 07.20, 07.21, 08.17, 08.18, 10.18, 12.13, 15.09, 16.14 |
| 범위 제외 | 300×270cm 미션맵 확장 |

---

## 2. 조사 방법과 자동 테스트 결과

### 2-1. Git 상태

| 항목 | 내용 |
|---|---|
| 현재 브랜치 | `feature/part-b-apriltag-map-localization` |
| HEAD | `c219d8f` = `origin/release` (차이 0) |
| 로컬 `release` | 초기 커밋 4개에 멈춰 있음 (원격 기준으로 판단) |
| 미커밋 변경 | `firmware/mechdog/arduino_bridge/dg_arduino_bridge/config.h` (보행 백엔드 DRY → HIWONDER) |
| 아직 merge 안 된 원격 브랜치 | `origin/docs/member-02-2026-11-27-labels` (450장 라벨링 완료 보고서 1건) |
| 그 밖의 원격 기능 브랜치 | 모두 release에 merge됨 (`feat/blade-earthwork` 포함) |

### 2-2. 자동 테스트 (2026-11-27 직접 실행)

| 대상 | 결과 | 비고 |
|---|---|---|
| localization (`pytest`) | **496 passed** (4분 6초) | — |
| dashboard (`pytest tests`) | 19 passed / **1 failed** | `test_gemini_selected_and_parsed`. 빌려 쓴 venv에 `google-genai` 미설치. 환경 문제 |
| firmware tools (`pytest tests`) | 15 passed / **1 failed** | `test_defaults_match_production_micropython_bridge`. 원인은 미커밋 로컬 `config.h`(HIWONDER), HEAD 기본값은 DRY |
| contracts (`validate_contracts.py`) | 확인 불가 | 로컬에 `rfc3339-validator` 없음 (CI에는 설치됨) |

### 2-3. 범례

- 상태: ✅ 완료 · 🟡 부분 완료 · ⬜ 미구현 · ❓ 확인 불가
- 🔧통합: 각 파트 기능은 있으나, 남은 일이 파트 사이 연결·수정인 항목
- 검증 수준: C=CODE · U=UNIT · S=SIM · I=INTEGRATION · H=HARDWARE에서 동작 확인 · DOC=문서만

---

## 3. WBS 체크리스트

### WBS 01. 프로젝트 관리 및 요구사항 정의

- [ ] 01.01 프로젝트 최종 목표·요구사항 — 🟡 DOC
  - 근거: 11-15 파트별 계획서(건설현장), `README.md`(공 운송)
  - 미완료: 두 목표가 공존
- [ ] 01.02 기업 요구사항과 기능 매핑 — ❓
  - 저장소에 기업 요구사항 문서가 없음
- [ ] 01.03 단일·다중 로봇 목표 구분 — 🟡 DOC
  - 근거: `blueprints/current/milestones.md` M3~M6 (구 시나리오 기준)
- [ ] 01.04 최종 시연 시나리오·성공 조건 확정 — 🟡 DOC
  - 근거: `docs/reports/member-03/2026-11-15-process-state-machine.md` (P0–P6)
  - 미완료: 수치 임시값, 11-22 이후 시연 정의 문서 없음
- [x] 01.05 Part A~D 역할과 책임 — ✅ DOC
  - 근거: 11-15 파트별 계획서, 상태 머신 문서 데이터 담당 표
- [ ] 01.06 전체 아키텍처 문서화 — 🟡 DOC
  - 근거: `blueprints/current/architecture.md`, ADR-0001 (11-07)
  - 미완료: nav·world model이 `services/localization` 안에 있고 `coordinator`·`world-model` 서비스는 비어 있는 현재 구조와 다름
- [ ] 01.07 팀 간 인터페이스·의존성 — 🟡 DOC
  - 근거: `blueprints/current/interfaces.md` §4.1–4.3
  - 미완료: `dogistics/v1/...` 표와 브리지 형식 혼재
- [x] 01.08 Git Branch·Release·PR 체계 — ✅
  - 근거: release 브랜치, PR #1~#46, `.github/CODEOWNERS`, `.github/workflows/ci-cd.yml`
- [ ] 01.09 통합 테스트 일정·담당 — 🟡 DOC
  - 근거: `docs/reports/member-04/2026-11-20-part-b-1128-real-test-prep.md`
  - 미완료: 12-01 계획 문서 없음
- [ ] 01.10 최종 결과물·평가 지표 — 🟡 DOC
  - 근거: Part C F1 목표 0.87
  - 미완료: `docs/benchmarks/localization-accuracy.md` 기준 TBD
- [ ] ➕01.11 시나리오 문서 일원화 — ⬜
  - 필요: README, `transport.md`, milestones를 건설현장 공정 기준으로 갱신

### WBS 02. 시스템 아키텍처 및 공통 인터페이스

- [ ] 02.01 Part A~D 데이터 흐름 — 🟡 DOC
  - 근거: `interfaces.md` §1 (구 서비스 구조), 상태 머신 문서 데이터 출처 표
- [ ] 02.02 MQTT Topic 체계 — 🟡 C 🔧통합
  - 근거: 11-15 브리지 형식(`dogistics/robots/<id>/...`) 결정
  - 미완료: `services/dashboard/dashboard/scenario.py`, `services/coordinator/sim/fake_perception.py:40`, `services/coordinator/src/control_timing.py:1100`이 아직 `dogistics/v1/...`
- [x] 02.03 Robot ID·다중 로봇 식별 — ✅ C/H
  - 근거: `mechdog-01..04`, `config.h:33`, `infra/mqtt/acl.robot-lan`의 `%u`
- [ ] 02.04 JSON Payload 계약 — 🟡 C/U 🔧통합
  - 근거: `contracts/schemas/` 12개
  - 미완료: `nav-map`, `blueprint-status`, `site-order`, `process/state` 미등록
- [x] 02.05 명령·결과 메시지 구조 — ✅ C/U/H
  - 근거: `robot-command.v1`, `command-result.v1`, 펌웨어 계약 시험 17/17
- [x] 02.06 공통 좌표계·단위 — ✅ C/U
  - 근거: 원점 왼쪽 아래, x 오른쪽, y 위쪽, m (`services/dashboard/dashboard/maps.py:10`, `nav/blueprint_compat.py`, `markers/marker_layout.yaml`)
- [ ] 02.07 Timestamp·시간 동기 — 🟡 C
  - 미완료: 카메라 `capture_timestamp` None (`services/perception/src/ball_bench.py:277-288`), 동기화 정책 없음
- [x] 02.08 Session·Sequence·TTL — ✅ C/H
  - 근거: `dg_cmdcheck.cpp:36-57` session·boot, dedup 8개, TTL 1000ms, retained 무시
- [ ] 02.09 상태 이벤트·오류 코드 표준화 — 🟡 C
  - 미완료: 펌웨어 reject 코드와 nav status enum(`nav/messages.py:50`)이 따로 있음
- [ ] 02.10 메시지 계약 호환성 검증 — 🟡 U/I 🔧통합
  - 근거: CI 스키마 검증, `tests/test_nav_blueprint_compat.py`
  - 미완료: nav/request ↔ coordinator 계약 테스트 없음

### WBS 03. MechDog 하드웨어 및 Arduino Firmware

현재 펌웨어 0.4.3-a4 (`config.h:10`). 실물 적용은 mechdog-01 1대.

- [ ] 03.01 하드웨어 구성 파악 — 🟡 H
  - 근거: ESP32-D0WD, QMI8658 0x6A, 초음파 0x77, I2C SDA22/SCL23, PWM 10채널 (`arduino_bridge/README.md`)
  - 미완료: 배터리 측정 핀 미확인
- [x] 03.02 Arduino 개발 환경·빌드 — ✅ C/H
  - 근거: README §3, core 2.0.17, 경고 0
- [ ] 03.03 펌웨어 백업·복구 — 🟡 DOC
  - 근거: esptool 절차 (README:87-101)
  - 미완료: 4MB 전체 백업을 실제로 떠 두지 않음, 공장 이미지 `.bin`이 저장소에 없음
- [x] 03.04 서보 Offset 백업·복원 — ✅ H (01호기)
  - 근거: `services/localization/data/robot_backup/mechdog-01_factory/calibration_readout_2026-11-11.json`, NVS 저장 (`dg_servo.cpp:94-112`)
- [x] 03.05 Boot·초기화 — ✅ H
  - 근거: `dg_arduino_bridge.ino:35-51`, selftest 31/31
- [x] 03.06 IMU 드라이버 — ✅ H
  - 근거: `dg_sensor.cpp`, 자이로 배율 64→128 LSB/dps 수정
- [x] 03.07 초음파 드라이버 — ✅ H
  - 근거: `dg_sensor.cpp` (raw 전송, 보정은 PC)
- [ ] 03.08 배터리·전원 모니터링 — ⬜
  - 근거: `dg_net.cpp:65-66` `battery_mv:null`
- [x] 03.09 센서 샘플링 주기 제어 — ✅ C
  - 근거: 동작 중 자이로 20ms·초음파 100ms, idle 200ms (`config.h:86-90`)
- [x] 03.10 실제 서보·보행 드라이버 — ✅ H
  - 근거: HIWONDER 백엔드 (`quad_kinematics` + `dg_servo`)
  - 비고: HEAD 기본값은 DRY, 로컬만 HIWONDER (미커밋)
- [x] 03.11 FORWARD / BACKWARD — ✅ C/H
  - 근거: `dg_cmd.cpp:177-178`, 전진 실물 동작, 후진은 1회 1000ms 이하 제한으로 구현
- [x] 03.12 TURN_LEFT / TURN_RIGHT — ✅ H
  - 근거: 자이로 기반, 목표 2° 전 정지, 9초 제한
- [x] 03.13 Heading Hold — ✅ C
  - 근거: Kp 2.0, ±15 제한 (`dg_core.cpp:340-345`)
- [x] 03.14 STOP / E-STOP — ✅ H
  - 근거: MQTT 태스크 fast path (`dg_control.cpp:39,86-103`), E-STOP latch·CLEAR
- [x] 03.15 초음파 기반 전방 안전 정지 — ✅ C/H
  - 근거: 15cm 정지선, 없음·stale(400ms) 거부, 거리 예산 (`dg_core.h:28,33`, `dg_core.cpp:104-105,244,333-339`)
- [x] 03.16 통신 상실 시 자동 안전 정지 — ✅ C/U
  - 근거: heartbeat 1.5초 (`dg_core.h:14`, `dg_core.cpp:296,322`), Wi-Fi·MQTT 끊김 시 `link_lost` latch, selftest
- [x] 03.17 FreeRTOS 태스크 분리 — ✅ H
  - 근거: CONTROL/GAIT/SENSOR core1, NET core0 (`config.h:22-94`)
- [ ] ➕03.18 2~4호기 펌웨어 적용·offset 백업·selftest — ⬜
- [ ] ➕03.19 시나리오 동작 명령 (엎드림·기립·뒷다리 하역·블레이드 밀기용 PUSH_STEP/DOCK) — ⬜
  - 근거: 현재 명령은 FORWARD·BACKWARD·TURN·CALIBRATE·STOP·EMERGENCY_STOP·CLEAR_ESTOP·GAIT_ON·PING 계열, 16.5cm 이내 전진 거부. 11-22 호퍼 시험은 개인 UDP 펌웨어 사용
- [ ] ➕03.20 제어 태스크 Watchdog·이벤트 로그 — ⬜
  - 근거: README에 미구현으로 명시

### WBS 04. MQTT 통신 및 네트워크 인프라

- [x] 04.01 MQTT Broker 구축 — ✅ I/H
  - 근거: 개발용 `compose.yaml` + `infra/mqtt/mosquitto.conf`, robot-lan 인증 overlay, 1885 시험 broker
- [x] 04.02 Wi-Fi 연결·재연결 — ✅ H
  - 근거: backoff 3~30초
- [x] 04.03 MQTT 연결·재연결 — ✅ H
- [x] 04.04 Robot Telemetry 발행 — ✅ H
- [x] 04.05 IMU·초음파 실제 데이터 전송 — ✅ H
- [x] 04.06 Robot Command 수신 — ✅ H
  - 근거: 계약 시험 17/17
- [x] 04.07 Command Result 발행 — ✅ H
  - 근거: QoS 1
- [x] 04.08 PC Heartbeat·로봇 Timeout — ✅ C/H
  - 근거: PC 5Hz 발행 (`robot/mqtt_link.py:11,198-202`), 로봇 1.5초 timeout
- [x] 04.09 QoS·재전송·중복 처리 — ✅ H
  - 근거: `dg_cmdcheck.cpp:36-57`, `dg_cmd.cpp:105`
- [ ] 04.10 연결 중단 후 명령 상태 복구 — 🟡 C/H
  - 근거: retained online + LWT (`dg_mqtt.cpp:82-86`), 이전 부팅 LWT 경쟁 수정
  - 미완료: 끊긴 동안의 command result 재전송 처리 확인 안 됨
- [ ] 04.11 다중 로봇 동시 MQTT 연결 — 🟡 S
  - 근거: PC 시뮬레이션 브리지 4대 (`services/coordinator/sim/bridge_robot.py`), ACL은 로봇별 계정
  - 미완료: 2호기 이상 셋업(03.18) 후 연결
- [ ] 04.12 운영 Broker 인증·접근 제어 — 🟡 C 🔧통합
  - 근거: `mosquitto.robot-lan.conf`, `acl.robot-lan`
  - 미완료: Arduino 펌웨어가 인증 broker로 접속하도록 설정 전환 (지금은 익명 1885)
- [ ] 04.13 운영·시험 환경 분리 — 🟡 C
  - 미완료: 1885 시험 broker를 따로 두는 수준, 정식 환경 구성 없음

### WBS 05. Part A — Dashboard 및 Mission Blueprint

- [x] 05.01 Dashboard 기본 UI — ✅ C/U
  - 근거: aiohttp + WebSocket 8095 (`services/dashboard/dashboard/server.py:498-516`)
- [x] 05.02 미션맵 생성·편집 — ✅ C/U
  - 근거: `maps.py:232-333`, `static/editor.js`, `tests/test_maps.py`
- [x] 05.03 미션맵 크기·좌표계 — ✅ C/U
  - 근거: 0.2~20m (`maps.py:289`), 원점·방향 (`maps.py:10`)
- [x] 05.04 작업 구역·장애물 배치 — ✅ C/U
  - 근거: `maps.py:29`, 검증 `maps.py:154-191`
- [x] 05.05 Hopper·Stockpile·Work Zone — ✅ C/U
  - 근거: `hopper`, `storage`, 블레이드는 `kind:"bucket"` (`maps.py:12-14,98-110`), `test_hopper_and_storage`
- [x] 05.06 Blueprint 저장·불러오기 — ✅ C/U
  - 근거: `maps.py:268-315`
- [x] 05.07 Blueprint MQTT 발행 — ✅ C/U/I
  - 근거: `dogistics/site/blueprint` QoS 1 retain (`server.py:39,453`), Part B 수신 loopback 테스트 `test_nav_blueprint_compat.py:104`
- [x] 05.08 로봇별 실시간 상태 — ✅ C/H
  - 근거: telemetry·status·command_result 구독 (`server.py:91-93,139-162`), 로봇 카드 (`app.js:77-97`)
- [x] 05.09 로봇별 위치·방향 표시 — ✅ C
  - 근거: 미션맵 좌표로 표시 (`static/twin.js:50-71`), pose 구독 (`server.py:93,131`)
  - 비고: 실제 pose 공급은 14.11
- [ ] 🔁05.10 Nav map·공유 지도·경로 시각화 — ⬜
  - 근거: 팀 Dashboard 정적 파일에 `nav/map` 참조 없음 (Part B dashsim·twin 페이지에만 있음)
- [x] 05.11 작업 명령 생성·전송 — ✅ C
  - 근거: `dogistics/site/order` 발행 (`server.py:193-198`)
  - 비고: 수신 측은 10.04
- [x] 05.12 음성 명령 인식·변환 — ✅ I/H
  - 근거: Web Speech(ko-KR) + 규칙/LLM (`dashboard/voice.py`), 11-22 실물 1대
- [x] 05.13 작업 진행률·FSM 표시 — ✅ C
  - 근거: `dogistics/process/state` → P0–P6 막대 (`app.js:121-127`)
- [x] 05.14 오류·통신·안전 표시 — ✅ C/U
  - 근거: 연결 배지, last-seen (`server.py:288-301`), 넘어짐 경고 (`fall.py`, `test_fall.py`)
- [x] 05.15 STOP / E-STOP UI — ✅ C
  - 근거: `EMERGENCY_STOP` 전체 발행 + `CLEAR_ESTOP` (`server.py:260-273`), 펌웨어가 두 명령을 처리
- [ ] 05.16 실제 시스템 이벤트와 Dashboard 동기화 — 🟡 C 🔧통합
  - 미완료: 텔레메트리만 실시간, pose·process·blueprint 상태는 실서비스에서 오지 않음
- [ ] ➕05.17 Blueprint 수락·거부 표시 — ⬜
  - 근거: `site/blueprint/status` 미구독 (member-01 README:46)

### WBS 06. Part C — Camera 및 Object Perception

- [x] 06.01 카메라 하드웨어 연동 — ✅ H
  - 근거: ESP32-S3 자체 AP `HW_ESP32S3CAM`, MJPEG `192.168.5.1:81/stream` (`services/perception/src/cam_session.py:18-19`)
- [x] 06.02 영상 스트리밍·프레임 수집 — ✅ H
  - 근거: HTTP 직접 수신, MQTT 중계 (`member-03/2026-11-22-camera-bench-and-bridge-wifi-fault.md`)
- [ ] 06.03 영상 Timestamp·Robot ID — 🟡 C
  - 미완료: `timestamp_source:"server_receive"`, `capture_timestamp` None
- [x] 06.04 객체 클래스 정의 — ✅ DOC
  - 근거: ball·blade·doll·robot 4클래스 (`member-02/2026-11-25-c03-4class-dataset-round1.md:17`)
  - 비고: `fomo_live.py:34`·README는 구 3클래스
- [x] 06.05 실제 환경 데이터셋 — ✅
  - 근거: 실사진 450장, 합성 983장
- [ ] 06.06 라벨링·품질 검사 — 🟡
  - 근거: 450장 박스 완료 (ball 305, blade 125, doll 221, robot 126)
  - 미완료: 보고서가 미merge 브랜치 `origin/docs/member-02-2026-11-27-labels`에만 있음
- [ ] 06.07 객체 탐지 모델 학습 — 🟡
  - 근거: Edge Impulse FOMO 4클래스 v1 학습
  - 미완료: blade·ball 클래스가 사실상 검출되지 않아 2차 학습 필요 (보류 중)
- [ ] 06.08 실시간 추론 파이프라인 — 🟡 H
  - 근거: PC에서 MJPEG 추론 (`fomo_live.py`)
  - 미완료: MQTT 발행 없음, 3클래스 모델 기준
- [ ] 06.09 검출 결과 메시지 표준화 — 🟡 C 🔧통합
  - 근거: `object-detection.v1` 스키마
  - 미완료: `ball_bench.py`(공 전용)만 발행
- [ ] 06.10 이미지 좌표 → 지도 좌표 — ⬜
  - 근거: `map_position` 항상 None (`ball_bench.py:291`)
- [ ] 06.11 로봇·장애물·작업 대상 구분 — 🟡
  - 미완료: 클래스는 있으나 모델이 blade·ball을 구분하지 못함
- [ ] 06.12 검출 결과 → Shared World Model — 🟡 C 🔧통합
  - 근거: 수신 측 `nav/mqtt_node.py:149` → `handle_detection`
  - 미완료: 좌표가 없어 실제로는 동작하지 않음 (`nav/service.py:176-183`)
- [ ] 06.13 미검출·오탐·가림 처리 — ⬜
- [ ] 06.14 다중 카메라·다중 로봇 인식 — 🟡 S
  - 근거: `services/coordinator/src/multicam_bench.py --selftest` (가짜 4대)
  - 미완료: PC Wi-Fi가 카메라 AP 하나에만 붙는 구조

### WBS 07. Part B — SLAM 및 Localization

- [x] 07.01 SLAM 엔진 선정·실행 환경 — ✅ C
  - 근거: **stella_vslam** (`slam_engine/src/main.cc`, Dockerfile commit e445b54). ORB-SLAM3는 GPL로 제외
- [ ] 07.02 실제 카메라 ↔ SLAM — 🟡 H
  - 근거: 실시간 연결 동작
  - 미완료: 실물에서 대부분 Lost (11-27 Tracking 25 / Lost 1829). 회전 시작 약 0.76초 만에 Lost (`member-04/2026-11-17-slam-tracking-lost-analysis.md`)
- [x] 07.03 Camera Intrinsic — ✅ H (01호기)
  - 근거: `services/localization/data/calibrations/mechdog-01.json`
- [x] 07.04 Camera-to-Robot Extrinsic — ✅ C/H
  - 근거: pitch +1.7°, roll +2.3° 추정·적용 (11-27 §C), z-free pose
- [x] 07.05 초기 로봇 Pose — ✅ C/H
  - 근거: 마커 전용 모드에서 첫 마커 해로 시작 (`twin.py:166,327`)
- [x] 07.06 상대 이동·Heading — ✅ H
  - 근거: 자이로 heading + 명령량 기반 dead reckoning
- [x] 07.07 2D Map 생성 — ✅ H
  - 근거: 11-26 초음파 벽점 + dead reckoning 지도
  - 비고: SLAM 기반 occupancy map은 아님
- [x] 07.08 2D Map ↔ 미션맵 정합 — ✅ C/U
  - 근거: `nav/frames.Sim2`, 마커 경로
- [x] 07.09 AprilTag 생성 — ✅ C/U
  - 근거: tag36h11 ID 0–5 (`markers/`, `apriltag/tags.py`)
- [x] 07.10 마커 위치·높이·방향 등록 — ✅ H
  - 근거: `markers/marker_layout.yaml` (status measured)
- [x] 07.11 카메라 AprilTag 실물 검출 — ✅ H
- [x] 07.12 AprilTag 절대 Pose 계산 — ✅ C/U/S/H
  - 근거: 평면 제약 LM + IPPE (`apriltag/pose.py:161,205`)
  - 비고: 1m 거리 단일 마커 해의 점프 문제는 07.20
- [x] 07.13 SLAM ↔ 절대 Pose 정합 — ✅ S
  - 근거: `apriltag/alignment.py:154`, SIM Test A–F
  - 비고: 실물은 SLAM Lost(07.02) 때문에 동작하지 않음
- [x] 07.14 마커 기반 Scale Correction — ✅ S
- [x] 07.15 SLAM·마커 위치 융합 — ✅ S/H
  - 근거: `apriltag/fusion.py:101` `TagLocalizer`, 실물은 마커 + dead reckoning 융합
- [x] 07.16 절대 Pose 기반 2D Map 재추정 — ✅ S
  - 근거: `apriltag/reestimate.py:229`
  - 비고: stella 내부 3D map은 보정 대상 아님
- [x] 07.17 마커 가림·인식 실패 시 오차 관리 — ✅ S
  - 근거: SIM Test E
- [ ] 07.18 불확실성 기반 Navigation 제한 — 🟡 C/H 🔧통합
  - 근거: σ > 15cm 또는 15°면 lost, 이동 중단
  - 미완료: 이미 lost인 상태에서는 점프 검사 기준이 없어 잘못된 해를 받아들이는 결함 (11-27 §E-2.3)
- [x] 07.19 다중 로봇 공통 절대 좌표계 — ✅ C/U
  - 근거: `FleetLocalization` (`fusion.py:458`), `test_fleet_isolation`
- [ ] ➕07.20 단일 마커 점프 거부·다중 마커 동시 해·lost 게이트 수정 (11-27 H-1~H-8) — ⬜ 🔧통합
- [ ] ➕07.21 2~4호기 카메라 Intrinsic·Extrinsic 적용 — ⬜
  - 근거: `config/apriltag/robots.yaml:21-27` 2~4호기 `calibration_file: null` (마커 pose 거부)

### WBS 08. Part B — Exploration 및 Navigation

- [x] 08.01 Blueprint 기반 Navigation Map — ✅ C/U
  - 근거: `nav/blueprint_compat.py`, 24×36 격자(5cm), 오류 입력 15종 테스트
- [x] 08.02 Grid / Occupancy Grid — ✅ C/U/S
  - 근거: `nav/grid.py`
- [x] 08.03 시작 위치·목표 좌표 처리 — ✅ C/U/H
- [x] 08.04 A* 경로 탐색 — ✅ C/U/S
  - 근거: `nav/astar.py`
- [x] 08.05 장애물 반영·경로 차단 — ✅ C/U/S
- [x] 08.06 Body Footprint 안전 경로 — ✅ C/U/S
  - 근거: `nav/footprint_nav.py` (237×126mm, 회전 반경 0.165m)
- [x] 08.07 Motion Controller — ✅ C/H
  - 근거: `nav/executor.py:48` PathFollower
- [x] 08.08 Arduino Robot Bridge 연동 — ✅ H
  - 근거: `robot/mqtt_link.py`, `nav/follow.py`, `nav/twin.py`
- [x] 08.09 Waypoint Path Following — ✅ H
- [x] 08.10 Pose 기반 폐루프 주행 — ✅ C/H
  - 근거: Turn → 짧은 Forward → pose 재확인 (`executor.py`)
- [x] 08.11 경로 이탈·위치 오차 판정 — ✅ C/U
  - 근거: 0.10m 이상 이탈 시 재계획
- [x] 08.12 동적 장애물 감지·재계획 — ✅ C/S
  - 근거: shared world model, dashsim
  - 비고: 실물 장애물 입력은 06.10에 의존
- [x] 08.13 목표 위치 도달 판정 — ✅ C/H
  - 근거: 0.12m 이내
- [x] 08.14 Navigation 실패·중단·복구 — ✅ C/H
  - 근거: 로봇 거부 시 재계획, 3회 무진전 시 blocked
- [x] 08.15 Exploration / 미지 영역 탐색 — ✅ C/S/H
  - 근거: `explore/frontier.py`, 디지털 트윈 탐색 (`nav/twin.py`)
- [ ] 08.16 다중 로봇 경로 충돌 회피 — ⬜
  - 근거: `nav/mapf.py:1` "NO MAPF solver here", SIM 2대 교차 시 deadlock
- [ ] ➕08.17 nav/request 수신 → 실제 실행기 연결 — ⬜ 🔧통합
  - 근거: `nav/service.py:229` "motion execution is not implemented yet (B-06)"
- [ ] ➕08.18 실행 상태 nav/status MQTT 발행 (moving·arrived·blocked·failed) — ⬜ 🔧통합
  - 근거: `executor.py`·`follow.py`·`twin.py`에 publish 없음

### WBS 09. Part B — MARL 및 협동 정책

- [x] 09.01 다중 로봇 학습 환경 — ✅ S
  - 근거: `nav/marl/env.py`
- [x] 09.02 Observation·Action·Reward — ✅ S
  - 근거: 관측 537차원, 전역 상태 442차원, macro-action 8개
- [x] 09.03 학습·평가 시나리오 — ✅ S
  - 근거: A–E + demo
- [x] 09.04 QMIX 구현·학습 — ✅ S
- [x] 09.05 COMA 구현·학습 — ✅ S
  - 비고: 3 seed 모두 "항상 STOP"으로 수렴
- [x] 09.06 MAPPO 구현·학습 — ✅ S
- [x] 09.07 알고리즘별 정량 비교 (SIM) — ✅ S
  - 근거: `member-04/2026-11-18-part-b-marl-comparison-results.md` §4 (A*가 전 시나리오 우위)
- [x] 09.08 충돌·Deadlock·도달 지표 (SIM) — ✅ S
- [ ] 09.09 MARL 정책 → Navigation 연결 — 🟡 S 🔧통합
  - 근거: `nav simulate`·`evaluate-nav`만 (`nav/__main__.py:318-347`), `follow`·`twin`·`serve-mqtt`에는 없음
- [ ] 09.10 A*·MARL 실행 모드 선택 — 🟡 C
  - 미완료: CLI 옵션만, `nav/config` 토픽은 제안 단계 (`interfaces.md` §4.3)

### WBS 10. Part D — Coordinator / FSM

- [x] 10.01 전체 공정·상태 정의 — ✅ DOC
  - 근거: P0–P6, 약 46개 상태 (`member-03/2026-11-15-process-state-machine.md`)
- [x] 10.02 FSM 상태·전이 구현 — ✅ C/S
  - 근거: `services/coordinator/sim/process_flow.py:85-108` (시뮬레이션 엔진)
- [ ] 10.03 Mission Blueprint 수신 — ⬜ 🔧통합
  - 근거: `process_mqtt.py:14` 흉내 목록
- [ ] 10.04 사용자 작업 명령 수신 — ⬜ 🔧통합
  - 근거: `site/order` 미수신
- [x] 10.05 작업 순서·의존성 관리 — ✅ S
- [x] 10.06 로봇 상태 기반 임무 할당 — ✅ S
- [x] 10.07 다중 로봇 역할 분담 — ✅ S
  - 근거: 스포터·레이버러 (`member-03/2026-11-15-task-allocation-design.md`)
- [ ] 10.08 Navigation 요청 발행 — ⬜ 🔧통합
  - 근거: `robots/{id}/nav/request` 발행 코드 없음
- [ ] 10.09 Navigation 결과 수신 — ⬜ 🔧통합
  - 근거: `process_flow.py:452-454` `nav_plan()`이 시간만 더하고 True 반환
- [ ] 10.10 Planned·Moving·Arrived 구분 — 🟡 C 🔧통합
  - 근거: 스키마(`nav/messages.py:50`)와 `executor` 로컬 로그에만
- [ ] 10.11 실제 작업 실행 요청 — 🟡 S
  - 미완료: FORWARD·TURN만, 작업 명령(밀기·하역) 없음
- [ ] 10.12 실제 작업 완료 결과 수신 — 🟡 S
  - 미완료: command_result만
- [x] 10.13 작업 실패·재시도 — ✅ S
  - 근거: `nav_retry` 2, 응답 없음 재발행 2회 (`process_cases.py:208`)
- [x] 10.14 로봇 Offline·Fault 대응 — ✅ S
- [x] 10.15 임무 재할당·공정 복구 — ✅ S
  - 근거: `process_cases.py:200`
- [x] 10.16 전체 미션 완료 판정 — ✅ S
- [ ] 10.17 Dashboard 상태 연동 — 🟡 S/I 🔧통합
  - 근거: `dogistics/process/state` (`process_mqtt.py:231`) → Dashboard, 시뮬레이션 상태만
- [ ] ➕10.18 Coordinator 운영 서비스화 — ⬜ 🔧통합
  - 근거: `services/coordinator/README.md:3` "상태: 미구현"

### WBS 11. Shared World Model 및 Multi-Robot Collaboration

- [x] 11.01 공통 World Model 데이터 구조 — ✅ C/U
  - 근거: `services/localization/src/localization/nav/world_model.py` (`services/world-model`은 빈 서비스)
- [x] 11.02 로봇별 위치·방향·상태 관리 — ✅ C/U
- [ ] 11.03 센서·장애물 정보 공유 — 🟡 S 🔧통합
  - 미완료: 관측이 시뮬레이터(`nav/observation.py`)에서만 들어옴, 실제 초음파·카메라 관측 연결 필요
- [ ] 11.04 객체 인식 결과를 공통 지도에 반영 — ⬜
- [x] 11.05 다중 로봇 좌표계 정합 — ✅ C/U
  - 근거: `FleetLocalization`
- [x] 11.06 동일 장애물 중복 관측 처리 — ✅ C/U
  - 근거: 관측 융합, CONFLICT 처리
- [x] 11.07 지도 업데이트·충돌 관리 — ✅ C/U
- [ ] 11.08 로봇별 경로·작업 구역 공유 — 🟡 C
  - 근거: `mapf_snapshot()` 데이터 구조만
- [ ] 11.09 공간·통로 점유 충돌 회피 — ⬜
  - 근거: `world_model.py:511` "ReservationTable unused"
- [x] 11.10 작업 구역 기반 역할 분담 — ✅ S
- [x] 11.11 상태 변화에 따른 임무 재할당 — ✅ S
- [x] 11.12 4대 시뮬레이션 협업 — ✅ S
  - 근거: coordinator 시뮬레이션 4대, `nav/multisim.py`

### WBS 12. 물리적 작업

프로젝트가 고른 작업 장치: 로봇별 블레이드(토공), 등에 단 버켓 + 수동 호퍼(적재 → Stockpile 하역). 자재 공동 이송 방식은 미정.

- [x] 12.01 실험장 제작 — ✅ H
  - 근거: 120×180cm 폼보드, 마커 6개 (11-27)
- [ ] 12.02 실제 작업 시나리오 정의 — 🟡 DOC
- [ ] 12.03 블레이드 설계·제작 — 🟡 S
  - 근거: SIM 38cm I자 (`member-03/2026-11-18-part-d-review-blade-simulation.md`)
  - 미완료: 실물은 비전 학습용 폼 블레이드뿐
- [ ] 12.04 블레이드 로봇 장착·동작 — ⬜
- [ ] 12.05 버켓·호퍼 설계·제작 — 🟡 H
  - 근거: PET병 + 스펀지 공 + 막대 수동 호퍼 (`member-01/2026-11-20-hopper-station-and-map.md`)
  - 미완료: 20.5cm 받침에서 열리지 않아 18.5cm로 다시 제작 필요
- [ ] 12.06 적재·운송·하역 동작 — 🟡 H
  - 근거: 11-22 음성 시나리오 1~5단계 동작 (`member-01/2026-11-22-voice-scenario-robot-test.md`)
  - 미완료: 개인 펌웨어 사용(팀 펌웨어 명령은 03.19), 하역 단계까지 동작 안 됨
- [ ] 12.07 Hopper·Stockpile 작업 인터페이스 — 🟡 C 🔧통합
  - 근거: `site-blueprint.v1`에 `hoppers`, `storages`
  - 미완료: 공정·내비게이션이 이 항목을 쓰지 않음
- [ ] 12.08 실제 작업 대상 인식 — 🟡
  - 미완료: 모델이 blade·ball을 검출하지 못함 (06.07)
- [ ] 12.09 물리 작업 위치로 Navigation 연결 — ⬜ 🔧통합
- [ ] 12.10 작업 명령 ↔ 하드웨어 동작 — ⬜ (03.19에 의존)
- [ ] 12.11 작업 완료 감지·결과 전송 — ⬜
- [ ] 12.12 작업 실패·복구 — 🟡 S
  - 근거: 잔재 재작업 루프 P2-05 (최대 2회)
- [ ] ➕12.13 자재 공동 이송(P4–P5) 방식 결정·구현 — ⬜
  - 근거: 결속·견인 방법 미정 (Part D 계획 §2.2)

### WBS 13. 안전 제어 및 장애 대응

- [x] 13.01 안전 동작 요구사항 정의 — ✅ DOC
  - 근거: `interfaces.md` §7, 펌웨어 README, 일반·정밀 이동 구분
- [x] 13.02 센서 측정 실패 시 안전 정지 — ✅ C
  - 근거: 초음파 없음·stale 거부
- [x] 13.03 전방 장애물 안전거리 유지 — ✅ C/H
  - 근거: 15cm 정지선
- [x] 🔁13.04 초음파 무효값·지연값 처리 — ✅ C/H
  - 근거: 펌웨어 stale 400ms, PC 216cm 초과값 무효·2회 일치 확인 (`nav/twin.py`)
- [x] 13.05 MQTT Heartbeat Timeout 안전 정지 — ✅ C/U
  - 근거: 1.5초 timeout, selftest
- [x] 13.06 STOP / E-STOP 우선 처리 — ✅ H
- [x] 13.07 E-STOP 해제 후 자동 재이동 방지 — ✅ H
  - 근거: latch + CLEAR
- [x] 13.08 중복·만료·잘못된 명령 차단 — ✅ H
- [ ] 13.09 Pose 손실 시 자동 이동 중단 — 🟡 C/H 🔧통합
  - 미완료: 11-27 실물에서 게이트 결함 확인 (07.18와 같은 원인)
- [ ] 13.10 위치 불확실성 증가 시 이동 제한 — 🟡 C/H 🔧통합
- [ ] 13.11 로봇 간 충돌 위험 대응 — ⬜
- [x] 13.12 실험장 외부 이탈 방지 — ✅ C/H
  - 근거: `body_overlaps_field_edge` 검사
  - 비고: 추정 pose가 틀리면 보장 안 됨
- [ ] 13.13 저전압·전원 불안정 대응 — ⬜
  - 근거: 배터리 값 null
- [ ] 13.14 통신 복구 이후 안전한 상태 복원 — 🟡 C/H
  - 근거: LWT 경쟁 수정
  - 미완료: 복구 후 명령·상태 재동기 처리 확인 안 됨

### WBS 14. 전체 시스템 통합

- [x] 14.01 Arduino Bridge ↔ PC MQTT — ✅ H
- [ ] 14.02 Blueprint → Part B 지도 — 🟡 I 🔧통합
  - 미완료: loopback 테스트만, 실물 주행(`twin.py:122`)은 자체 지도 사용
- [ ] 14.03 작업 명령 → Part D FSM — ⬜ 🔧통합
- [ ] 14.04 Part C 인식 → Shared World Model — ⬜ 🔧통합
- [ ] 14.05 Part C·SLAM 카메라 입력 정합 — ⬜ 🔧통합
- [x] 14.06 Localization → Navigation — ✅ H
  - 근거: 마커 + dead reckoning pose → `twin.py` PathFollower
- [x] 14.07 A* → Arduino 이동 명령 — ✅ H
- [x] 14.08 Arduino 명령 결과 → Part B — ✅ H
  - 근거: 로봇 거부 → 재계획
- [ ] 14.09 Navigation 상태 → Part D — ⬜ 🔧통합
- [ ] 14.10 Part D 작업 지시 → 실제 물리 작업 — ⬜ 🔧통합
- [ ] 14.11 실제 로봇 위치 → Dashboard — ⬜ 🔧통합
- [ ] 14.12 실제 작업 결과 → Dashboard — ⬜ 🔧통합
- [x] 14.13 AprilTag 보정 → A* PathFollower — ✅ H
  - 근거: `--marker-only` 모드 (`twin.py:166,327`)
  - 비고: 단일 마커 점프 결함은 07.20
- [ ] 14.14 SLAM 2D Map Correction → 공통 지도 — 🟡 S 🔧통합
- [ ] 14.15 통신 장애 시 시스템 상태 일관성 — 🟡 S
  - 근거: coordinator 시뮬레이션 통신 끊김 케이스

### WBS 15. 테스트 체계

- [x] 15.01 단위 테스트 체계 — ✅
  - 근거: localization 496 passed, dashboard 19/20, firmware tools 15/16 (§2-2), CI workflow
- [ ] 15.02 모듈 간 Integration Test — 🟡
  - 미완료: `tests/integration/`은 README만, loopback MQTT 테스트와 coordinator 시뮬레이션만
- [ ] 15.03 MQTT 계약 테스트 — 🟡
  - 근거: CI 스키마 검증, 펌웨어 계약 시험 17/17 (`firmware/mechdog/arduino_bridge/tools/dga_contract.py`)
  - 미완료: 파트 간 계약 테스트 없음
- [x] 15.04 A* 경로 계획 성능 (SIM) — ✅ S
  - 근거: footprint 143회 평가, dashsim 평가
- [x] 15.05 MARL 알고리즘 비교 (SIM) — ✅ S
- [x] 15.06 다중 로봇 충돌·Deadlock (SIM) — ✅ S
- [x] 15.07 FSM 상태 전이·예외 — ✅ S
  - 근거: `services/coordinator/sim/process_cases.py`
- [ ] 15.08 실험 로그·결과 데이터 보존 — 🟡
  - 미완료: `services/localization/data/`가 git에 추적되지 않아 로컬에만 있음
- [ ] ➕15.09 테스트 재현성 — 🟡
  - 미완료: §2-2의 실패 3건이 모두 환경·로컬 설정 차이

### WBS 16. 운영·배포·최종 산출물

- [ ] 16.01 서비스별 실행 환경 문서 — 🟡
  - 미완료: `coordinator`·`world-model` README는 미구현 표기, 루트 README 낡음
- [ ] 16.02 Python 의존성·가상환경 — 🟡
  - 미완료: dashboard 전용 venv 없음
- [x] 16.03 Arduino 빌드·업로드 가이드 — ✅
  - 근거: `arduino_bridge/README.md` §3
- [ ] 16.04 로봇별 초기 설정·Calibration 가이드 — 🟡
  - 미완료: 2~4호기 절차 없음
- [x] 16.05 MQTT Broker 실행·복구 가이드 — ✅
  - 근거: `infra/mqtt/README.md`, 펌웨어 README §5
- [ ] 16.06 전체 서비스 실행·종료 절차 — ⬜
- [x] 16.07 환경변수·비밀정보 관리 — ✅
  - 근거: `.env.example`, `secrets.example.h`, 비밀번호 파일 git 제외
- [ ] 16.08 실험 로그·데이터 디렉터리 정리 — 🟡
- [ ] 16.09 전체 아키텍처 다이어그램 — 🟡
  - 미완료: 11-07 초기 구조
- [ ] 16.10 Part A~D 기술 문서 — 🟡
  - 근거: 날짜별 보고서, Part C 결과보고서 목차
- [ ] 16.11 최종 발표 자료 — ❓
  - 저장소 밖에 있을 수 있음
- [ ] 16.12 최종 시연 운영 매뉴얼 — ⬜
- [ ] 16.13 최종 Release·재현 가능성 — ⬜
- [ ] ➕16.14 README 현행화 — ⬜
  - 근거: 루트 README "애플리케이션 코드는 아직 없으며", 펌웨어 README 0.4.0/DRY, `dg_arduino_bridge.ino:5` 주석에 제거된 near lock 언급

---

## 4. 영역별 진행률

| WBS | 영역 | 전체 | 완료 | 부분 완료 | 미구현 | 확인 불가 | 진행률 | 참고: 완료율 |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| 01 | 프로젝트 관리 | 11 | 2 | 7 | 1 | 1 | 50% | 18% |
| 02 | 공통 인터페이스 | 10 | 4 | 6 | 0 | 0 | 70% | 40% |
| 03 | Arduino Firmware | 20 | 14 | 2 | 4 | 0 | 75% | 70% |
| 04 | MQTT / Infra | 13 | 9 | 4 | 0 | 0 | 85% | 69% |
| 05 | Part A | 17 | 14 | 1 | 2 | 0 | 85% | 82% |
| 06 | Part C | 14 | 4 | 8 | 2 | 0 | 57% | 29% |
| 07 | SLAM / Localization | 21 | 17 | 2 | 2 | 0 | 86% | 81% |
| 08 | Navigation | 18 | 15 | 0 | 3 | 0 | 83% | 83% |
| 09 | MARL | 10 | 8 | 2 | 0 | 0 | 90% | 80% |
| 10 | Coordinator | 18 | 9 | 4 | 5 | 0 | 61% | 50% |
| 11 | Multi-Robot | 12 | 8 | 2 | 2 | 0 | 75% | 67% |
| 12 | 물리적 작업 | 13 | 1 | 7 | 5 | 0 | 35% | 8% |
| 13 | Safety | 14 | 9 | 3 | 2 | 0 | 75% | 64% |
| 14 | Integration | 15 | 5 | 3 | 7 | 0 | 43% | 33% |
| 15 | 테스트 체계 | 9 | 5 | 4 | 0 | 0 | 78% | 56% |
| 16 | 운영 및 산출물 | 14 | 3 | 6 | 4 | 1 | 43% | 21% |
| **합계** | | **229** | **127** | **61** | **39** | **2** | **69%** | **55%** |

- 진행률 = (완료 × 1 + 부분 완료 × 0.5) ÷ 적용 항목 × 100. 미구현·확인 불가는 0점.
- 참고: 완료율 = 완료 ÷ 적용 항목 × 100.
- 이 진행률은 "기능 구현·연동" 기준이며, 실물에서 성능이 확인됐다는 뜻은 아니다.
- WBS 07·09·10은 SIM 수준 완료가 많다. 07의 SLAM 정합·Scale 보정·재추정(07.13~07.17)은 실물에서는 SLAM Lost 때문에 아직 쓰이지 않는다.

### 🔧통합 작업 항목 (33개)

미완료 100개(부분 61 + 미구현 39) 가운데 33개는 기능 자체보다 파트 사이 연결·수정이 남은 항목이다.

| 영역 | 항목 |
|---|---|
| 02 공통 인터페이스 | 02.02, 02.04, 02.10 |
| 04 인프라 | 04.12 |
| 05 Part A | 05.16 |
| 06 Part C | 06.09, 06.12 |
| 07 Localization | 07.18, 07.20 |
| 08 Navigation | 08.17, 08.18 |
| 09 MARL | 09.09 |
| 10 Coordinator | 10.03, 10.04, 10.08, 10.09, 10.10, 10.17, 10.18 |
| 11 World Model | 11.03 |
| 12 물리 작업 | 12.07, 12.09 |
| 13 Safety | 13.09, 13.10 |
| 14 Integration | 14.02, 14.03, 14.04, 14.05, 14.09, 14.10, 14.11, 14.12, 14.14 |

---

## 5. 미완료 작업 우선순위

### P0 — 통합 시연에 반드시 필요

| # | 항목 | 담당 | 선행 조건 | 남은 작업 | 차단 요인 | 확인 방법 |
|---|---|---|---|---|---|---|
| 1 | 01.04, 01.11 시연 시나리오·성공 조건 확정 | 담당 미지정 (팀장 결정) | — | 12-01 범위(1대 이동 E2E / 물리 작업 포함 / 로봇 대수)를 1장으로 정리 | 문서 간 시나리오 불일치 | 팀 합의 문서 |
| 2 | 07.20, 07.18, 13.09 위치 게이트 수정 | Part B | — | 단일 마커 점프 거부, 다중 마커 동시 해, lost 상태 게이트 수정 | 1m 거리 단일 마커 해 불안정 | 11-27 로그 재생으로 점프 거부 확인 |
| 3 | 08.17, 08.18 nav 실행·상태 발행 | Part B | — | nav/request → executor 연결, moving/arrived MQTT 발행 | `service.py` planned만 응답 | loopback 테스트 |
| 4 | 10.18, 10.08, 10.09, 10.03, 10.04 Coordinator 실연동 | Part D | #3 | 시뮬레이션 엔진의 nav·blueprint·site/order 흉내를 실제 토픽으로 교체 | 운영 서비스 없음 | 실제 nav/status로 상태 전이 |
| 5 | 14.11, 05.16 실제 pose → Dashboard | Part B + Part A | — | twin/follow 결과를 `dogistics/robots/{id}/pose`로 발행 | twin이 별도 페이지 | Dashboard 표시 |
| 6 | 02.02, 02.04 토픽·계약 정리 | Part A, Part D, Part B | — | `v1` 잔존 토픽을 브리지 형식으로, 미등록 메시지 스키마 등록 | 토픽 이원화 | 토픽 grep, CI 스키마 검증 |
| 7 | 03.19 + 12.04, 12.06 작업 동작 명령·장치 | FW + 담당 미지정 | #1 (물리 작업 포함 시) | 엎드림·기립·하역·PUSH_STEP 명령, 블레이드 장착, 호퍼 18.5cm 재제작 | 펌웨어 명령 부재 | 명령 계약 시험 |
| 8 | 03.18 2호기 펌웨어·offset·selftest | FW | #1 (2대 시연 시) | 플래싱, offset 백업, selftest | 1대만 셋업 | selftest 31/31 |

### P1 — 다중 로봇 협업·완성도

| 항목 | 담당 | 남은 작업 |
|---|---|---|
| 04.11, 04.12 | FW / 인프라 | 2대 이상 연결, 인증 broker 접속 설정 |
| 06.07, 06.08, 06.09, 06.10, 06.12 | Part C (06.10은 Part B와 합의) | 재학습(blade·ball), 검출 MQTT 발행, 지도 좌표 변환 |
| 07.02 | Part B | SLAM Lost 대책 (회전 중 추적 유지 또는 사전 지도 재위치) |
| 07.21 | Part B | 2~4호기 카메라 calibration |
| 08.16, 11.09 | Part B | 다중 로봇 경로 충돌 회피 |
| 11.03 | Part B | 실제 초음파·카메라 관측을 World Model로 |
| 03.08, 13.13 | FW | 배터리 핀 확인·전압 보고·저전압 정지 |
| 12.13 | 담당 미지정 | 자재 공동 이송 방식 결정 |
| 16.06, 16.12 | 담당 미지정 | 전체 실행 절차, 시연 매뉴얼 |
| 05.10, 05.17 | Part A | Nav map 표시, blueprint 수락·거부 표시 |

### P2 — 안정화·확장

- 09.09, 09.10 MARL 런타임 연결
- 06.14 다중 카메라 (네트워크 구조 변경 필요)
- 03.20 Watchdog·이벤트 로그
- 04.10, 13.14 통신 복구 후 재동기
- 16.14 README 현행화, 15.09 테스트 재현성

---

## 6. Critical Path

### 6-1. 차단 요인 Top 10 (모두 저장소 근거 확인)

| # | 차단 요인 | 근거 | 막고 있는 항목 |
|---|---|---|---|
| 1 | 최종 시나리오 미확정 | `README.md`·`transport.md`(공 운송)와 P0–P6(건설현장) 공존 | 12.x 범위, 03.19, 10.x 성공 조건 |
| 2 | Nav 실행 결과가 MQTT로 안 나감 | `nav/service.py:229` planned만, `executor.py` publish 없음 | 10.09, 14.09, 14.11 |
| 3 | 운영 Coordinator 없음 | `process_mqtt.py:14` nav·vision·site/order "아직 흉내" | 14.03, 14.09, 14.10 |
| 4 | 위치 추정 기능 결함 | SLAM 대부분 Lost, lost 상태에서 단일 마커 점프를 걸러내지 못함 (11-27) | 14.13 신뢰성, 13.09, 실물 Navigation 전반 |
| 5 | 작업 동작 명령 없음 | 펌웨어는 이동·정지 계열만, 16.5cm 이내 전진 거부 | 12.04, 12.06, 12.10 |
| 6 | Arduino 펌웨어 로봇 1대뿐 | 2~4호기 기록 없음, 11-28 "2대"는 준비 문서만 | 04.11, 다중 로봇 통합 |
| 7 | Perception → 지도 좌표 없음 | `map_position` None, `fomo_live.py` 발행 없음, blade·ball 미검출 | 14.04, 11.04, 12.08 |
| 8 | Dashboard와 실제 서비스 단절 | pose·nav map·blueprint status 미수신, twin은 8097 별도 페이지 | 14.11, 14.12, 05.16 |
| 9 | 토픽 이원화·미등록 계약 | `v1` 토픽 잔존, `nav-map`·`site-order`·`process/state` 스키마 없음 | 02.02, 02.10, 파트 간 연동 |
| 10 | 카메라 단일 AP 구조 | PC Wi-Fi를 카메라 AP로 전환 (`fomo_live.py:157-180`), broker는 Ethernet | 06.14, 14.05, 다중 로봇 카메라 동시 운용 |

### 6-2. 의존 사슬

```text
①시나리오 확정 ──► ⑤작업 동작 명령 ──► 물리 작업(12.x)
②nav 상태 발행 ──► ③Coordinator 연결 ──► ⑧Dashboard 실상태 ──► 1대 통합
④위치 게이트 수정 ──► 실물 Navigation 신뢰성
⑥2호기 셋업 ──► 다중 로봇 통합
⑦Perception 지도 좌표 ──► 토공 판정(P2/P3 잔재 개수), World Model 반영
```

- Perception(⑦)은 토공 판정에만 걸리므로, 이동만 하는 1대 통합은 막지 않는다.
- Robot Bridge(A* → Arduino)는 이미 실물로 연결되어 있어 Navigation을 막지 않는다.

---

## 7. 파트별 잔여 작업

### Part A — Dashboard
- 구현 완료: 미션맵 편집기, Hopper·Stockpile 항목, Blueprint 발행, 실시간 상태·위치 표시, 음성 명령, E-STOP 버튼, FSM 진행 표시
- 미완료: Nav map·공유 지도 표시(05.10), blueprint 수락·거부 표시(05.17)
- 🔧통합: 실제 pose(Part B)·process/state(Part D) 수신, scenario 모드 `v1` 토픽 정리

### Part B — SLAM·Localization·Navigation·MARL
- 구현 완료: A*, footprint 안전 경로, PathFollower, AprilTag 생성·검출·절대 pose, SIM 융합·재추정, 01호기 calibration, MARL SIM
- 미완료: MAPF(08.16), SLAM Lost 대책(07.02), 2~4호기 calibration(07.21)
- 🔧통합: nav/request 실행(08.17), nav/status 발행(08.18), 위치 게이트 수정(07.20), pose → Dashboard, 실제 관측 → World Model, 검출 지도 좌표 합의(Part C)

### Part C — Perception
- 구현 완료: 카메라 연동·스트리밍, 4클래스 정의, 실사진 450장
- 미완료: 재학습(blade·ball), 지도 좌표 변환(06.10), 미검출·가림 처리, 촬영 시각 기록
- 🔧통합: 검출 MQTT 발행, World Model 반영(Part B), 라벨링 브랜치 merge

### Part D — Coordinator / FSM
- 구현 완료: P0–P6 상태 정의, FSM 시뮬레이션 엔진, 할당·재시도·재할당·완료 판정 SIM, process/state 발행
- 미완료: 작업 명령(밀기·하역) 요청·결과
- 🔧통합: 운영 서비스화(10.18), blueprint·site/order 수신, nav request·result 실연동

### Arduino / Firmware
- 구현 완료: 0.4.3-a4 (부팅, IMU, 초음파, HIWONDER 보행, 전후진, 회전, Heading hold, STOP/E-STOP, 전방 정지, 통신 상실 정지, dedup, 재연결, 태스크 분리)
- 미완료: 배터리(03.08), 작업 동작 명령(03.19), Watchdog(03.20), 2~4호기 적용(03.18)
- 정리: 미커밋 `config.h` 처리 (커밋 시 firmware tools 테스트 기대값도 수정)

### 전체 통합
- 구현 완료: Arduino ↔ PC MQTT, Localization → Navigation, A* → Arduino, Arduino 결과 → Part B, AprilTag → PathFollower
- 미완료: 14.03·14.04·14.05·14.09~14.12
- 담당 미지정: 물리 작업 장치(블레이드 장착, 자재 공동 이송), `services/world-model` 소유권(실체는 Part B 코드 안), 전체 실행 절차·시연 매뉴얼

---

## 8. 통합 시연 전에 필요한 작업

1. **시연 시나리오 1장 확정**: 12-01이 "1대 이동 통합"까지인지, 물리 작업까지인지, 로봇 몇 대인지 정한다.
2. **11-28 범위 재조정**: 2대로 하려면 2호기 Arduino 펌웨어·offset 백업·selftest가 먼저 필요하다. 못 하면 1대 기준으로 한다.
3. **위치 게이트 수정(07.20)**: 단일 마커 점프 거부와 lost 게이트를 고친다.
4. **최소 연결 사슬**: nav/request → 실행 → nav/status(arrived) → process/state → Dashboard.
5. **토픽 정리**: Dashboard scenario 모드 등에 남은 `v1` 토픽을 브리지 형식으로 바꾼다.
6. **운영 정리**: 로컬 `config.h`(HIWONDER) 커밋 여부 결정, 시연 broker의 PC IP 변경 확인, 라벨링 브랜치 merge.

# 작업 보고서 — 2026-11-18 Part D 테스트·프로토콜 정리 (금요일 회의용)

| 항목 | 내용 |
|---|---|
| 작성자 | 이수민 (Member 03) |
| 담당 모듈 | `services/coordinator` (공정 엔진·시뮬레이터), 공정 상태 머신, 파트 간 메시지 |
| 작업 날짜 | 2026-11-10 ~ 2026-11-18 (모아서 정리) |
| 관련 검증 항목 | P0-3 인식–판단–제어 주기, ③ 물체 조작·운송, Part D D-01 ~ D-07 |
| 관련 Commit / PR | PR #1, #14, #18, #19, #20, #21 |

## 작업 목적

팀장님 요청(11-18): 각자 한 테스트와 프로토콜을 저장소에 정리해서 금요일에 의논한다. 자세한 내용은 아래 링크한 문서에 있고, 여기서는 "무엇을 시험했고 결과가 무엇인지", "어떤 메시지를 누가 쓰는지"만 모은다.

## 1. 테스트

### 1-1. 실제 로봇 (mechdog 1대)

| 날짜 | 시험 | 결과 | 문서 |
|---|---|---|---|
| 11-11 | PC → MQTT → 로봇 명령 왕복 (휴대폰 핫스팟) | 명령 330개 누락 0, ack 왕복 p50 약 93 ms · p95 약 236 ms | [11-11 보고서](2026-11-11-p0-3-control-timing-and-transport.md) |
| 11-11 | 하트비트 끊김 시 로봇 자체 정지 | 약 2 s 뒤 스스로 정지 확인 | 같음 |
| 11-11 | 카메라 수신 · 명령 간격 | 9.5–11 fps. 0.5 s 명령을 2프레임마다 보내면 끊김 0% | 같음 |
| 11-13 | 카메라 → 인식 → 판단 → 로봇 (공 따라가 앞에서 정지) | 3번 성공. 영상 수신 → 로봇 ack p50 약 0.3 s, p95 0.9–1.3 s (대부분 와이파이) | [11-13 보고서](2026-11-13-p0-3-e2e-follow.md) |
| 11-15 | 케이블 없이 와이파이만 (카메라 와이파이) | 누락 0, ack 왕복 p50 339–415 ms · p95 758–975 ms. 인식 처리 6.7–8.1 fps. 명령 후 움직임 시작 20번 중 15번 즉시 | [11-15 보고서](2026-11-15-p0-3-nousb-and-transport-method.md) |
| 11-15 | 공 운송: 끌고 가기 vs 차서 가기 (각 10회) | 끌고 가기가 목표에 2배 정확(차이 47 vs 104 cm), 차기가 2배 빠름 | 같음 |
| 11-18 | 카메라 화각 | 1 m 앞에서 보이는 폭 55 cm → 가로 31° | [작업 계획서](2026-11-15-part-d-task-planning-integration-plan.md) D-07 |
| 11-18 | 느린 전진 옆 밀림 (`MechDog.move(30, 0)` 3 s, 방향 보정 없음, 5번) | 전진 22.4 cm, 왼쪽 2.4 cm → 1 m 당 약 11 cm, 약 7.5 cm/s | 같음 |

### 1-2. 시뮬레이터 (`services/coordinator/sim/`, 로봇 없이 PC 에서)

| 시험 | 명령 | 결과 |
|---|---|---|
| 시나리오 11개 (정상, 잔재 재작업, 비상정지, 구역 변경, 경로 위 인형, 로봇 이탈, 배터리 부족, 자재 안 보임 등) | `python process_flow.py check` | 11/11 (블레이드·긴 판 둘 다) |
| 상태 전이: 46개 상태마다 조건 맞음/안 맞음 | `python process_cases.py` | 94/94 |
| 이동 오차 (1 m 당 왼쪽 12~20 cm) 50번 | `python process_flow.py drift --runs 50` | 50/50 관리자 알림 없이 끝남, 평균 4.9분 |
| 팀장님 로봇 코드(dgbridge·dgmqtt)를 PC 에서 4대 돌려 MQTT 로 붙이기 | `python process_mqtt.py run normal` | 앞 16.5 cm 안 전진 거절로 판대기·자재에 붙기/밀기 불가 확인 → DOCK·PUSH_STEP 제안. 비상정지 4/4, 이탈 시 남은 3대 STOP 3/3 |
| 공정 시간 비교 | `python process_plan.py opt` | 272 s → 출발 위치 일렬 242 s → 두 구역 동시(판정 거리 2.6 m 일 때) 약 206 s |
| 긴 판 vs 블레이드, 블레이드 폭·대형 | `bladecmp`, `bladefit` | 블레이드 결정. 지그재그(2·4번 20 cm 뒤) + 38 cm + 5 cm 넘게 벗어날 때만 줄 복귀 |
| 13단계 로봇 4대 행동표 | `python process_plan.py plan` | 단계마다 4대 기본 행동(TURN·FORWARD·BACKWARD·DOCK·PUSH_STEP·OBSERVE·ROLE·ACK·STOP) |

## 2. 프로토콜

### 2-1. 공정 흐름

[공정 상태 머신](2026-11-15-process-state-machine.md): P0~P6, 46개 상태, 13단계. 상태마다 넘어가는 조건과 실패 처리를 적었고 시뮬레이터로 시험한다 (위 94가지). 팀장님 의견대로 AI 가 아니라 상태 머신으로 간다.

### 2-2. 메시지 (토픽은 모두 브리지 형식 `dogistics/...`, 자세한 필드는 [MQTT 초안](2026-11-15-mqtt-message-draft.md))

| 토픽 | 보내는 쪽 → 받는 쪽 | 상태 |
|---|---|---|
| `robots/{id}/command`, `command_result`, `telemetry`, `status` | 공정 엔진·대시보드 ↔ 로봇 | **구현됨** (팀장님 브리지) |
| `site/blueprint` (`site-blueprint.v1`) | 대시보드 → 모두 | **계약 있음** (팀장님 PR #17) |
| `site/order` (`start`·`approve`·`pause`·`resume`… + `source`·`text`) | 대시보드 → 공정 엔진 | **대시보드 구현됨** (성민님), 초안과 맞춤 |
| `process/state` | 공정 엔진 → 모두 | 제안 (대시보드가 이미 받게 되어 있음) |
| `robots/{id}/nav/request` → `nav/status` (`navigation-status.v1`) | 공정 엔진 → Part B → 공정 엔진 | **구현됨** (팀장님 PR #17, 지금은 갈 수 있는지만 답함) |
| `robots/{id}/pose` (`robot-pose.v1`) | Part B → 모두 | **구현됨** |
| `nav/config` → `nav/config/status` (이동 방식 A*/MARL 선택) | 대시보드 → Part B | **구현됨** (규혁님 PR #24, Part A 제안 토픽) |
| `robots/{id}/detections` (`object-detection.v1`) | Part C → 모두 | 구현됨 (토픽 이름을 `v1` 빼고 맞추는 것만 남음) |
| `vision/check/request` → `result` (잔재 개수, 자재 확인, 도착, 경로 위 인형) | 공정 엔진 → Part C → 공정 엔진 | 제안 (여름님 확인 필요) |
| `process/approval`, `robots/{id}/approval/ack` | 공정 엔진 → 레이버러 → 공정 엔진 | 제안 |
| `robots/{id}/task`, `task/status` | 공정 엔진 ↔ 로봇 실행기 | 제안 |

정해진 기준값:
- 명령 응답은 2초 기다려 없으면 재발행 (실측 p95 0.76–0.98 s 근거).
- **5초 동안 신호가 없으면 로봇 이탈**로 판정 (11-18 팀장님 기준).
- 고장·배터리 부족 알람은 대시보드가 띄운다. 상태마다 최대 시간은 두지 않는다 (11-18).

제안했지만 아직 안 정한 것:
- 브리지 작업 전용 근접 이동 `DOCK`·`PUSH_STEP` (지금 브리지는 앞 16.5 cm 안 전진을 거절). 버켓을 등에 다는 방식이면 자재 이송에서는 필요 없을 수 있다.
- 브로커 권한을 파트별 사용자로 나누기 (지금은 PC 쪽이 `dogistics-pc` 하나).

## 3. 금요일에 의논할 것

1. 자재 이송 방식: 자재를 쌓아 두고 버켓에 싣는다면 버켓 위치(등 위 / 앞), 싣고 내리는 주체, 한 번에 몇 개, 구역마다 개수 → 상태 머신 P4·P5 를 이에 맞춰 바꿈 (자재 크기는 같게, 개수로 구분하기로 함).
2. 블레이드 실물: ㄷ자 크기, 초음파를 가리지 않는지 (P1-01 확인 기준), 로봇 중심에서 블레이드까지 거리.
3. `vision/check` 구조 (여름님): 잔재 개수·자재 개수·도착 확인을 요청·응답으로 할지, "3번 연속 같은 결과" 를 어디서 셀지. 실제 재료(11-21 수령 예정)로 반찬통 모델이 나오면 스포터 판정 거리(두 구역 동시 진행에 약 2.6 m 필요)를 같이 잰다.
4. 제안 메시지(`process/state`, `vision/check`, `process/approval`, `task/status`)를 `contracts/` 스키마로 만들 사람·시점.
5. 카메라 4대: 로봇마다 스트리밍 + PC 접속 방향 (STA 모드로 공유기에 붙이면 4대 동시 가능할 것으로 봄, 시험 필요).

## 4. 프로젝트 점검 결과 (2026-11-18 저녁 점검, 2026-11-20 `release` 1f337ba 로 다시 확인)

### 4-1. 시험

| 대상 | 결과 |
|---|---|
| 계약 검사 (`tests/contract/validate_contracts.py`) | 스키마 16개 모두 통과 |
| Part B `services/localization` pytest | 206 통과, 4 건너뜀 |
| Part A `services/dashboard` pytest (release 에 있는 것) | 3 통과 (성민님 브랜치의 새 시험은 아직 release 에 없음) |
| Part D 시뮬레이터 (`process_flow.py check`, `process_cases.py`) | 11/11, 94/94 |
| **GitHub CI (release)** | **실패.** 기록에 남은 30번 동안 통과한 적 없음. 지금 원인은 Structure 단계: `services/dashboard` 에 `Dockerfile`·`src/` 가 없고 compose 서비스로 등록돼 있지 않음 (나머지 Compose·Contracts 단계는 통과) |

### 4-2. 프로토콜이 서로 안 맞는 곳

| # | 문제 | 영향 | 누가 |
|---|---|---|---|
| 1 | 로봇 LAN 브로커 권한(`acl.robot-lan`)에 `dogistics/process/state`, `dogistics/site/order`(대시보드가 이미 씀), `site/result/ack`, `vision/#`, `metrics/#` 가 없고, `robots/+/detections` 는 읽기만 허용 | 1884(인증) 브로커에 붙으면 대시보드 지시·공정 상태·비전 검출 발행이 막힘. 지금은 각자 익명 로컬 브로커(1883)로 시험해서 안 드러남 | 통신 담당 (권한 목록) |
| 2 | 비전(`ball_bench.py`) 기본 토픽이 `dogistics/v1/robots/{id}/detections`, Part B 는 `dogistics/robots/+/detections` 를 받음 | `--mqtt-prefix dogistics` 를 안 주면 Part B 가 검출을 못 받음 | 여름님 (기본값 변경) |
| 3 | `interfaces.md` 4장 토픽 표가 아직 `dogistics/v1/...` (5장에만 새 형식) | 문서끼리 다름 | 통신 담당 |
| 4 | 쓰고 있는데 계약 스키마가 없는 메시지: `process/state`(대시보드·공정 엔진), `site/order`(대시보드 `site-order.v1`), `nav/request`, `blueprint-status`, `nav-map` | 형식이 바뀌어도 CI 가 못 잡음 | process/state·site/order 는 수민·성민, nav 쪽은 규혁님 |
| 5 | 로봇 텔레메트리: 브리지가 실제로 보내는 필드와 `robot-telemetry.v1` 스키마가 다름 | 대시보드·공정 엔진은 브리지 형식을 읽음. 스키마가 실제와 안 맞음 | 규혁님 |
| 6 | 옛 P0-3 도구(`firmware/mechdog/control_timing`, `services/coordinator/src/control_timing.py`, 시뮬레이터의 `fake_robot`·`fake_perception`)는 `dogistics/v1/...` 를 씀 | 시험용 옛 도구라 지금 흐름엔 영향 없음. 정리 대상 | 수민 |

### 4-3. 그 밖에

- 로봇 번호: 리포트(멤버) 순서대로 mechdog-01~04 로 붙이기로 함 (11-18).
- 시뮬레이터 레이버러 간격 12 cm 가 로봇 폭 12.6 cm 보다 좁음 → 버켓 방식 정해지면 같이 고침 (수민).
- Part D 시험(`process_flow.py check`, `process_cases.py`)은 CI 에 안 들어가 있음. coordinator 서비스에 test 단계를 붙이면 CI 에서도 돌릴 수 있음 (CI 가 먼저 통과해야 의미 있음).

## 다음 작업

- [ ] 금요일 결정에 맞춰 상태 머신 P4·P5 (버켓 이송) 수정, 시뮬레이터·시험 갱신
- [ ] 공정 엔진이 실제 메시지 형식(`nav/request`, `site/order`, `site-blueprint.v1`)으로 주고받게 바꾸기
- [ ] 블레이드 실물이 나오면 회전·간격 다시 계산, 초음파 확인 기준 정하기

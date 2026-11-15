# P0-3 — 인식–판단–제어 주기

| 항목 | 내용 |
|---|---|
| 담당 모듈 | `services/robot-gateway`, `services/perception`, `services/coordinator` |
| 주관 | 이수민 (Member 03) |
| 기록 스키마 | [`metrics/pipeline-timing.v1`](../../contracts/schemas/metrics/pipeline-timing.v1.schema.json) |
| 상태 | 진행 중 — 로봇 1대로 명령 왕복·카메라 FPS·E2E·케이블 없는 와이파이 측정 완료, 합격 기준 제안 (2026-11-15). 로봇 4대 동시·TTL 미완료 |

## 1. 검증 목적

영상 촬영부터 로봇 행동 실행까지 각 단계의 처리 시간과 전체 지연(End-to-End Latency)을 **단계별로 독립 측정**하고,
연속 명령 실행 시 안정성을 확인한다. 결과로 제어 명령 주기와 `ttl_ms` 기준을 정한다.

**카메라 FPS 와 제어 명령 주기를 동일하다고 가정하지 않는다.**

## 2. 검증 대상 및 하드웨어 조건

| 항목 | 값 |
|---|---|
| 로봇 / 카메라 | P0-1, P0-2 에서 확인된 구성 |
| 중앙 PC | TBD |
| 네트워크 | 동일 로컬 네트워크 (Wi-Fi 규격 TBD) |
| 시계 동기화 | 중앙 PC: NTP 동기화. 로봇 시계 동기화 가능 여부 **미확인** |

## 3. 검증 환경

- 파이프라인 단계:

```text
Camera Capture → Image Reception → Perception → Decision → Command Transmission → Robot Execution
   (robot)          (server)        (perception)  (coordinator)  (robot-gateway)       (robot)
```

- 단계별 시각 필드 (`PipelineTiming`):

| 단계 | 필드 | 시계 | 측정 가능성 |
|---|---|---|---|
| Camera Capture | `capture_timestamp` | 로봇 | 로봇이 제공할 때만. 아니면 null / 외부 기법으로 추정 |
| Image Reception | `receive_timestamp` | 서버 | 측정 가능 |
| Perception 완료 | `perception_completed_timestamp` | 서버 | 측정 가능 |
| Decision 완료 | `decision_completed_timestamp` | 서버 | 측정 가능 |
| Command 송신 | `command_sent_timestamp` | 서버 | 측정 가능 |
| Robot 응답 | `robot_response_timestamp` | 로봇 또는 gateway 관측 | 펌웨어 보고 여부에 따라 measured / estimated / unmeasured |

## 4. 실험 절차

1. **단계별 기준 측정**: 각 단계를 단독으로 반복 실행해 처리 시간 분포를 얻는다 (예: Perception 만, 명령 송신→응답만).
2. **Camera Frame Capture Rate**: 로봇 카메라의 실제 촬영 주기 (P0-1 결과 활용).
3. **Vision Processing FPS**: perception 의 처리 가능 FPS.
4. **Command Transmission / Robot Response Latency**: gateway 에서 명령 송신→응답(ack/실행 시작/완료) 시간.
5. **End-to-End**: 하나의 `trace_id` 로 모든 단계 시각을 기록한다.
6. **외부 관측 기법 (선택)**: 화면 타이머·LED 와 고속 카메라 등으로 촬영 시각·실행 시각을 외부에서 동시에 촬영해 추정한다.
7. **연속 명령**: 여러 명령 주기에서 명령 누락·중복·순서 역전·중첩(이전 명령 실행 중 새 명령 도착) 여부를 기록한다.
8. **TTL 동작**: 만료된 명령이 실행되지 않는지 확인한다.

## 5. 측정 데이터

| 측정 항목 | 계산 | 단위 |
|---|---|---|
| Camera Frame Capture Rate | 연속 `capture_timestamp` 간격 (없으면 receive 간격으로 대체·표시) | frame/s |
| Vision Processing FPS | perception 처리 완료 간격 | frame/s |
| Perception Latency | `perception_completed − receive` | ms |
| Decision Latency | `decision_completed − perception_completed` | ms |
| Command Transmission Latency | (서버 내부) `command_sent − decision_completed` | ms |
| Robot Response Latency | `robot_response − command_sent` | ms |
| End-to-End Latency | `robot_response − capture` (`end_to_end_latency_ms`) | ms |
| 명령 누락 / 중복 / 중첩 | `sequence`, `CommandResult` 집계 | count |
| 시계 동기화 오차 | `clock_offset_uncertainty_ms` | ms |

규칙:
- 서로 다른 장치(로봇–서버) 시각의 차이는 **시계 동기화 오차를 함께 기록**한다.
- 펌웨어가 실행 시점을 보고하지 못하면 `stage_quality.robot_response = estimated` 또는 `unmeasured` 로 표시한다.
- 측정하지 않은 값은 null — 0 으로 채우지 않는다.

## 6. 성공·실패 판단 기준

| 기준 | 합격 값 |
|---|---|
| 기준 | 합격 값 (제안, 2026-11-15) | 근거 (로봇 1대 측정) |
|---|---|---|
| 목표 제어 명령 주기 | **판단 2–3 프레임(약 0.2–0.3 s)마다, 걷기 명령 하나 길이 0.8 s** (공유기 재측정 후 0.5 s 로 줄일 수 있음) | 명령 간격 + 통신 지연 < 명령 길이 일 때 끊기지 않음 (11-10). 카메라 와이파이에서 0.5 s 명령은 끊김 30%, 0.8 s 는 17% (11-13) |
| 최대 허용 End-to-End Latency | **p50 0.5 s 이하, p95 1.0 s 이하** (영상 수신 → 로봇 응답) | 1.0 s 동안 로봇은 최대 약 9 cm 전진(9.1 cm/s) 또는 11° 회전 — 공 앞에서 다시 맞출 수 있는 범위. 현재 카메라 와이파이 p50 0.28–0.47 s 는 합격, p95 0.9–1.5 s 는 경계 → 팀 공유기에서 재확인 |
| 명령 누락·중복 허용 비율 | **누락 1% 이하, 중복 실행 0** | 측정 누락 0 / 중복 0 (핫스팟 330개, 카메라 와이파이 케이블 없이 90개). QoS 1 의 중복 수신은 `command_id`·`sequence` 로 걸러 실행하지 않음 |
| 기본 `ttl_ms` | **1000 ms** (명령 길이 0.8 s 보다 조금 김) | 이보다 늦게 도착한 명령은 이미 다음 판단이 나왔으므로 버린다. 카메라 와이파이 측정에서 1 s 를 넘은 응답은 정지 상태 3% (90개 중), 걸으며 영상 받을 때 9% (381개 중) — 이만큼은 버려지고 다음 명령으로 대신한다. **로봇은 아직 `ttl_ms` 를 검사하지 않음** — 로봇 시계 동기화가 필요한데 카메라 와이파이에는 인터넷이 없어 NTP 실패 (PC 시각을 MQTT 로 받는 방식 검토) |

위 값은 로봇 1대 기준 제안이다. 로봇 4대 동시·팀 공유기 측정 뒤 확정한다.

## 7. 기술적 제약 및 리스크

- 로봇이 촬영 시각·실행 시각을 보고하지 못하면 E2E 는 추정값만 가능하다.
- Wi-Fi 지연 변동(jitter)이 커서 평균보다 tail latency(p95/p99)가 중요할 수 있다.
- 다중 로봇 동시 제어 시 gateway·네트워크 부하가 증가한다.
- MQTT QoS 설정이 지연·중복에 영향을 준다.

## 8. 실험 결과 기록란

| 날짜 | 세션 ID | 로봇 수 | 구성 | Capture FPS | Vision FPS | Perception (p50/p95) | Decision (p50/p95) | Response (p50/p95) | E2E (p50/p95) | 누락/중복 | 기록자 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 2026-11-10 | ping-132357 | 1 | PC → MQTT(QoS 1) → 로봇 직접 접속, 핫스팟 2.4 GHz | 미측정 | 미측정 | 미측정 | 미측정 | 93.1 / 236.2 ms (ack 왕복, stop 100회) | 미측정 | 0 / 0 | 이수민 (Member 03) |
| 2026-11-10 | interval-132512, -132533 | 1 | 동일, 간격 2 / 1 / 0.5 / 0.2 / 0.1 / 0.05 s | 미측정 | 미측정 | 미측정 | 미측정 | 65.8–100.6 / 127.2–322.7 ms (간격별) | 미측정 | 0 / 0 (150회) | 이수민 (Member 03) |
| 2026-11-10 | camera-fps-140531 | 1 | PC 를 카메라 AP(`HW_ESP32S3CAM`)에 연결, MJPEG `:81/stream` 20 s, 로봇 정지 | **10.99** (PC 수신 기준, 프레임 간격 p50 90.1 / p95 129.5 / 최대 181.9 ms) | 미측정 | 미측정 | 미측정 | 미측정 | 미측정 | — | 이수민 (Member 03) |
| 2026-11-13 | follow-135832, -140238 | 1 | 카메라 AP, YOLO26n(공) → `follow` → 로봇, 명령 0.5 / 0.8 s, USB 연결 | 약 9.5 (수신) | — | 13 / 17 ms | 0.1 / 0.1 ms | 263–312 / 906–1327 ms | **279–326 / 920–1290 ms** (영상 수신 → ack, capture 없음) | 0 / 0 | 이수민 (Member 03) |
| 2026-11-15 | nousb-122255, -122645, -123014 | 1 | 카메라 AP, **로봇 명령은 와이파이만**(로봇 `main.py` 로 자동 실행), 색 검출 → `follow` → 차기 | 약 8–9 (수신) | — | 2 / 5 ms (색 검출) | 0.1 / 0.3 ms | 339–415 / 758–975 ms (stop 30회 ×3) | 338–472 / 1345–1455 ms | 0 / 0 | 이수민 (Member 03) |

### 2026-11-13 · 11-15 측정 메모 (인식 처리 FPS, 연속 명령)

- **Vision Processing FPS (§4-3)**: 처리 1장에 YOLO26n p50 13 / p95 16 ms, 색 검출 p50 2 / p95 6 ms (PC) → 처리 능력은 약 60 fps / 180 fps.
  실제 처리 FPS 는 **6.7–8.1 fps** (처리 완료 간격 중간값 123–149 ms, 4 세션) — 카메라 영상 수신이 병목이고 인식은 병목이 아니다.
- **연속 명령 (§4-7)**: 걷는·도는 명령 261개 중 **앞 명령 실행 중 새 명령 도착(중첩, `superseded`) 171개 (66%)** — 2 프레임마다 판단하므로 정상 동작이며, 로봇은 새 명령으로 바로 바꾼다 (`replace_active`).
  ack 도착 순서 역전 0 / 354, 누락 0, 중복 실행 0. 실패 1개 (차기 1회, 원인 미기록 → 이후 CSV `error` 열에 기록).
- **화면 변화가 잡음보다 뚜렷한가**: 같은 장면에서 공 검출 위치가 흔들리는 정도(잡음)와, 명령 하나 뒤 공 위치가 바뀌는 정도(신호)를 비교했다. 값은 화면 폭·높이 대비 비율.

  | 항목 | 잡음 (로봇·공 정지) | 명령 하나 뒤 변화 (중간값) | 신호 / 잡음 |
  |---|---|---|---|
  | 공 가로 위치 (회전 8.8°, 42회) | 표준편차 0.009 (62장, e2e-112251) | 0.108 | **약 12배** |
  | 공 아래쪽 위치 (전진 7.3 cm, 18회) | 약 0.004 (공 전체가 보일 때, 정지 프레임 쌍) | 0.024 | **약 6배** |
  | 공 너비 (전진 7.3 cm) | 약 0.003 (공 전체), **0.018 (화면 끝에 잘린 공)** | 0.011 | 약 3배 / 잘린 공은 0.6배 |

  → 회전·전진 명령 하나의 효과는 잡음보다 뚜렷하다. 단 **화면 끝에 잘린 공의 너비는 잡음에 묻히므로** 거리 판단에 쓰지 않고, 가로 위치·아래쪽 위치를 쓴다.
  잡음 표본이 적다(정지 장면 1 세션, 공 전체가 보이는 정지 프레임 쌍 3개). 팀 공유기 측정 때 정지 30 s 를 따로 기록해 보강.
- **명령 → 실제로 움직이기 시작 (11-15, `start-latency`)**: 로봇이 자이로(|x|+|y|+|z| ≥ 20 °/s)로 움직임 시작을 감지해 `executing` 을 보낸다.
  전진 5 cm·회전 15° 각 10회, 20/20 감지. accepted → executing 은 15회가 0 ms(같은 순간 도착 = 로봇 루프 한 번 안), 5회가 114–432 ms.
  PC 기준 보냄 → 움직임 시작 p50 433 / p95 815 ms (전진), 412 / 1047 ms (회전) — 대부분 카메라 와이파이 왕복.
- 기록: `data/control_timing/2026-11-13/follow-*.csv`, `2026-11-15/*follow-*.csv`, `2026-11-15/start-latency-141743.csv`, `data/vision/<세션>/vision-metrics.jsonl`.

### 2026-11-10 1단계 측정 메모 (명령 전달 왕복)

- Response 는 `robot_response − command_sent` 를 **PC 시계로 잰 왕복**(명령 송신 → 로봇 `accepted` 수신)이다. 로봇 시계는 쓰지 않았다.
- 간격별 상세, 동작 명령(forward 10 cm: done 1732 ms, left 30°: done 3354 ms), 하트비트 끊김 정지(약 2 s)는
  [작업 보고서](../reports/member-03/2026-11-11-p0-3-control-timing-and-transport.md) 참고.
- stop 명령 기준이다. 걷는 명령의 연속 전송·로봇 4대 동시·E2E 는 미측정.
- 같은 날 15:50 재측정 9.56 fps (로봇 정지), 로봇 회전 중 8.9–9.5 fps.
- **N 프레임마다 명령 (명령 길이 0.5 s, 카메라 AP)**: N=1, 2 끊김 0% / N=4 24% / N=8, 16 100%. 0.8 s 명령 N=8 50%.
  → 명령 간격 + 통신 지연 < 명령 길이 일 때 연속 동작. 카메라 AP 경유 ack 왕복 p50 241.7 / p95 326.2 ms, 3회 중 2회 연결 끊김.
  상세는 작업 보고서 참고.
- Capture FPS 는 로봇이 촬영 시각을 주지 않으므로 **PC 수신 간격**으로 대체했다 (§5 규칙). 320×240 기준 프레임 평균 4.7 KB.
  같은 카메라 펌웨어로 Member 03 로봇은 약 8.4 fps 였다.
- 도구: `services/coordinator/src/control_timing.py`, `firmware/mechdog/control_timing/mqtt_robot.py`.

## 9. 추후 실제 기능 개발과의 연결성

| 검증 결과 | 연결되는 기능 |
|---|---|
| 단계별 지연 분포 | Real-Time Control Pipeline 설계, 병목 단계 최적화 |
| 제어 주기·`ttl_ms` | `RobotCommand` 기본값, coordinator 루프 주기 |
| 명령 누락·중첩 패턴 | robot-gateway 명령 큐·대체 정책 (`replace_active`, `sequence`) |
| QoS 영향 | `interfaces.md` MQTT QoS/Retain 확정 |

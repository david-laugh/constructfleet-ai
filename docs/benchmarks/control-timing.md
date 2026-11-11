# P0-3 — 인식–판단–제어 주기

| 항목 | 내용 |
|---|---|
| 담당 모듈 | `services/robot-gateway`, `services/perception`, `services/coordinator` |
| 주관 | 이수민 (Member 03) |
| 기록 스키마 | [`metrics/pipeline-timing.v1`](../../contracts/schemas/metrics/pipeline-timing.v1.schema.json) |
| 상태 | 진행 중 — 1단계 명령 전달 왕복 측정 (2026-11-10, 로봇 1대) |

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
| 목표 제어 명령 주기 | TBD |
| 최대 허용 End-to-End Latency | TBD (로봇 이동 속도와 통로 폭 확인 후) |
| 명령 누락·중복 허용 비율 | TBD |
| 기본 `ttl_ms` | TBD |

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

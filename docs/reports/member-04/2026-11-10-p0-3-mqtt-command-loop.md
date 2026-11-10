# 작업 보고서 — 2026-11-10

| 항목 | 내용 |
|---|---|
| 작성자 | 이수민 (Member 04) |
| 담당 모듈 | `services/coordinator` (PC CLI), `firmware/mechdog/control_timing` (로봇 스크립트) |
| 작업 날짜 | 2026-11-10 |
| 관련 검증 항목 | P0-3 인식–판단–제어 주기 (1단계: 명령 전달 왕복) |
| 관련 Commit / PR | 브랜치 `feat/control-timing` |

## 요약

- **PC → MQTT → 로봇(와이파이) → 동작 → 완료 보고** 최소 루프를 실제 MechDog 1대에서 동작시켰다.
- 메시지는 팀 계약 `RobotCommand` v1 / `CommandResult` v1 을 그대로 쓰고, 토픽은 `interfaces.md` 초안 형식을 따랐다.
- 휴대폰 핫스팟(2.4 GHz)에서 명령 **330개 전송, 누락 0건**. ack 왕복(PC 기준) **p50 약 93 ms, p95 약 236 ms, 최대 548 ms**.
- 하트비트가 끊기면 로봇이 **약 2 s 뒤 스스로 정지**하는 것을 실제 로봇에서 확인했다.
- **로봇이 와이파이를 쓰려면 출고 `main.py`(BLE 앱)를 끄고 실행해야 한다** — 켜진 채로는 메모리 부족·크래시 (아래 "문제 및 원인").

## 작업 목적

P0-3 의 첫 단계로, 비전·판단 단계를 붙이기 전에 **명령 전달 경로 자체의 지연·누락**과 로봇의 완료 보고 방식을 확인한다.
(카메라 FPS·인식 지연·E2E 지연은 이번 범위가 아니다.)

## 수행 내용

| 작업 | 결과물 |
|---|---|
| 로봇 측 MQTT 명령 수신기 (MicroPython) | [`firmware/mechdog/control_timing/mqtt_robot.py`](../../../firmware/mechdog/control_timing/mqtt_robot.py) |
| 로봇 설정 예시 (와이파이 정보는 `ct_config.json`, Git 제외) | `firmware/mechdog/control_timing/ct_config.example.json` |
| 실험용 빈 `main.py` (출고 앱 대신 부팅 시 아무것도 실행 안 함) | `firmware/mechdog/control_timing/main_idle.py` |
| PC 측 서브커맨드 CLI 한 파일 (`send`, `ping`, `interval`, `estop`, 1 s 하트비트, CSV 기록) | [`services/coordinator/src/control_timing.py`](../../../services/coordinator/src/control_timing.py) |
| 사용법 | [`firmware/mechdog/control_timing/README.md`](../../../firmware/mechdog/control_timing/README.md) |
| 토픽 추가 (`all/heartbeat`, `all/emergency-stop`) | `blueprints/current/interfaces.md`, `blueprints/daily/2026-11-10.md` |

동작 규칙 (로봇):

- 명령 수신 즉시 `accepted`(= ack). 동작 시간이 끝나 `move(0,0)` 후 0.5 s(P0-2 Step 10 의 정지 후 안정 시간) 뒤 `completed`(= done).
- 실행 중 새 명령 → 이전 명령 `superseded`. 범위 밖(1 m, 180°, 10 s 초과) → `rejected`. 하트비트 없음 → move/turn `rejected`.
- 하트비트 2 s 끊김 → 정지, 실행 중 명령 `failed(robot_unreachable)`. `all/emergency-stop` → 정지, `cancelled`.
- 거리·각도 → 걷는 시간은 P0-2 보정표 v0.1 속도로 계산 (Member 01 로봇에서 측정한 값).
- 로봇은 `ttl_ms` 를 검사하지 않는다. 지연은 PC 시계로만 계산한다.

검증:

- 실제 로봇 전: PC 에서 `mqtt_robot.py` 를 그대로 실행(로봇 전용 모듈만 흉내, MQTT 는 micropython-lib 공식 `umqtt.simple`)해
  send / ping / interval / 범위 밖 / 하트비트 끊김 / 전체 정지를 확인. 주고받은 메시지 91개 모두 계약 스키마 통과.
- 실제 로봇: 아래 결과.

## 실험 결과

조건: MechDog 1대 (이수민 로봇, COM4, MicroPython 1.21.0), 휴대폰 핫스팟 2.4 GHz 채널 11, 로봇–PC 1 m 이내,
브로커 Mosquitto 2.1.2 (PC, 포트 1884), 명령 QoS 1 / 결과 QoS 0. 시간은 PC `perf_counter` 기준 왕복.

| 항목 | 조건 | 결과 (ms) | 비고 |
|---|---|---|---|
| ack 왕복 | `ping` stop 100회 | p50 93.1 / p95 236.2 / 최소 39.5 / 최대 547.5 | 누락 0 |
| ack 왕복 | `ping` stop 20회 (첫 시험) | p50 97.3 / p95 245.1 / 최대 333.1 | 누락 0 |
| 연속 전송 2 s 간격 | stop 20회 | p50 97.2 / p95 322.7 / 최대 404.7 | 누락 0 |
| 연속 전송 1 s 간격 | stop 20회 | p50 94.5 / p95 189.2 / 최대 490.6 | 누락 0 |
| 연속 전송 0.5 s 간격 | stop 20회 | p50 100.6 / p95 143.7 / 최대 167.4 | 누락 0 |
| 연속 전송 0.2 s 간격 | stop 30회 | p50 92.5 / p95 176.6 / 최대 201.0 | 누락 0 |
| 연속 전송 0.1 s 간격 | stop 30회 | p50 89.6 / p95 143.7 / 최대 173.1 | 누락 0 |
| 연속 전송 0.05 s 간격 | stop 30회 | p50 65.8 / p95 127.2 / 최대 153.2 | 누락 0 |
| forward 10 cm | 1회 | ack 222.4, done 1732.1 | 걷기 1098 + 안정 500 + 통신 |
| left 30° | 1회 | ack 95.9, done 3354.4 | 회전 2727 + 안정 500 + 통신 |
| 하트비트 끊김 정지 | forward 50 cm 중 PC 강제 종료 | PC 종료 후 약 1978 ms 에 로봇 정지 로그 | USB 로그 확인, ±100 ms |
| 실제 이동 거리·회전각 | — | 미측정 | 줄자 측정 필요 |
| 로봇 4대 동시 | — | 미측정 | |

- 통신 기준으로는 **0.05 s 간격까지 누락 없음**. 단 stop(움직이지 않는 명령) 기준이며, 걷는 명령을 짧은 간격으로 보내면 앞 명령이 `superseded` 로 끊긴다 (가짜 로봇에서 확인, 실제 로봇 미측정).
- 지연은 평균보다 **꼬리(p95 약 240 ms, 최대 548 ms)** 가 크다. `ttl_ms` 기본값은 최소 500 ms 이상이 필요해 보인다 (제안, 미확정).
- 원본 CSV: `data/control_timing/2026-11-10/` (Git 제외, 5개 파일).

## 문제 및 원인

| 문제 | 원인 (확인 / 추정 구분) | 조치 |
|---|---|---|
| 와이파이 켜는 순간 `Wifi Unknown Error 0x0101` 또는 멈춤 | 확인: 출고 `main.py` 가 BLE 를 켜 둔 상태에서 남은 메모리 약 39 KB | 코드에서 BLE 를 먼저 끄고, `WLAN()` 도 그 뒤에 생성 |
| BLE 를 끄고 접속하자 보드 크래시(Guru Meditation) 후 재부팅 | 추정: 출고 앱의 백그라운드 작업이 꺼진 BLE 를 사용 | 로봇 `main.py` 를 `main_idle.py` 로 교체 (원본은 PC 백업). **이 동안 스마트폰 앱 조종 불가** |
| 집 공유기(2.4 GHz, 채널 1)에 접속 안 됨 (30 s 동안 `STAT_CONNECTING`) | 추정: 공유기와 거리(신호 −64~−72 dBm), 같은 채널 1 에 카메라 모듈 AP(`HW_ESP32S3CAM`, −15 dBm)가 겹침. BSSID 지정·절전 끄기로도 해결 안 됨 | 휴대폰 핫스팟(채널 11)으로 3 s 만에 접속 |
| 로봇이 PC 브로커에 접속 불가 (Docker 브로커) | 확인: `compose.yaml` 의 Mosquitto 는 외부 포트 미공개(설계 의도) | PC 에 Mosquitto 를 별도 실행 (0.0.0.0:1884, 익명, 실험 중에만) |
| `mpremote` 가 COM4 접근 실패 | 확인: 다른 프로그램이 포트 사용 중 | 한 번에 하나만 접속 |

## 팀 공유 사항

- **Member 01, 03**: 로봇이 와이파이를 쓰려면 출고 `main.py`(BLE)를 끄고 실행해야 한다. 같은 펌웨어라면 다른 로봇도 같을 것으로 추정.
- **Member 02**: 카메라 모듈이 자체 AP `HW_ESP32S3CAM` 을 **채널 1** 로 아주 강하게(로봇 옆 −15 dBm) 내보낸다. 실험장 공유기 채널을 1 이 아닌 곳(6, 11)으로 잡는 게 안전해 보인다.
- **전체**: 실험장에서 로봇 4대 + PC 가 같이 쓸 **2.4 GHz 공유기**를 정해야 한다 (로봇 ESP32 는 2.4 GHz 만 지원).
- 이번 구조는 **로봇이 MQTT 브로커에 직접 접속**한다. 현재 설계(로봇은 robot-gateway 하고만 통신)와 다르므로 채택 여부를 회의에서 정해야 한다 (`blueprints/daily/2026-11-10.md`).

## 다음 작업

- [ ] 동작별(1걸음, 회전 1회, 차기 1회) 소요 시간·이동량·반복 편차 측정 (줄자)
- [ ] 걷는 명령으로 interval 측정 → 동작 기준 최소 명령 간격
- [ ] 로봇 4대 동시 측정 (팀 공유기 확정 후)
- [ ] 카메라 → PC 처리 → 명령까지 연결해 E2E 지연 측정 (P0-1 영상 경로 확정 후)
- [ ] 로봇 측 `ttl_ms` 처리 여부 결정 (NTP 동기화는 핫스팟에서 성공)

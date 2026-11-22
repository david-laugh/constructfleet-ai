# 작업 보고서 — 2026-11-22 저녁 브리지 와이파이 끊김 원인 좁히기 실험

| 항목 | 내용 |
|---|---|
| 작성자 | 이수민 (Member 03) |
| 대상 | mechdog-01 (이수민 로봇) 1대 |
| 작업 날짜 | 2026-11-22 (저녁) |
| 관련 코드 | `firmware/mechdog/dogistics_bridge/` (팀장님 브리지, 실험 설정 추가), `services/localization/src/localization/robot/wifi_exp.py` (실험 자동 실행) |
| 이전 보고서 | [2026-11-22-camera-bench-and-bridge-wifi-fault.md](2026-11-22-camera-bench-and-bridge-wifi-fault.md) (같은 날 오후), [member-04/2026-11-12-wifi-fault-isolation.md](../member-04/2026-11-12-wifi-fault-isolation.md) |

## 한 줄 요약

텔레메트리(약 450 B)를 보내는 조건은 7번 모두 0.5~5분 안에 끊겼고, 텔레메트리만 끈 조건은 2번 모두 11분을 버텼다.
텔레메트리와 관련된 것은 분명하지만, 횟수·전송 방식·배터리 읽기·메모리 부족은 원인이 아니었다. **근본 원인은 아직 확정하지 못했다.**

## 실험 방법

- 펌웨어: 팀장님 브리지 dg_main 0.3.0 / dgbridge 0.4.0(+idle2) / dgmqtt 0.2.2, MicroPython 1.21
- 네트워크: 휴대폰 핫스팟, PC 에서 인증 브로커(mosquitto) 실행, PC 링크는 `MechDogMqttLink` (HEARTBEAT 5 Hz)
- 로봇은 움직이지 않음. 매 실험 전 로봇 전원을 껐다 켬 (이전 실험의 메모리 상태가 남지 않게)
- 단계: 명령 없음 300 s → PING 5 Hz 60 s → PING 1 Hz 300 s. 텔레메트리(또는 PING 응답)가 3 s 없으면 그 단계에서 멈춤
- 실행: `python -X utf8 -m localization.robot.wifi_exp --host <PC IP> --cond <조건> --read-log`
  (`services/localization/src/localization/robot/wifi_exp.py`). 결과 JSON 은 `data/wifi_exp/` (git 제외)
- 조건은 같은 펌웨어에 setup 때 `dgmqtt.run(...)` 설정값만 바꿔서 만든다 (아래 "추가한 실험 설정")

## 결과

배터리는 setup 시점 값. "끊김" 시각은 해당 단계 시작부터의 초.

| 조건 | 바꾼 것 (idle2 대비) | 배터리 | 명령 없음 300 s | PING 5 Hz 60 s | PING 1 Hz 300 s | 끊긴 뒤 |
|---|---|---|---|---|---|---|
| control | 0.4.0 센서 주기, 텔레메트리 200 ms | 8.52 V | **60 s 끊김** | - | - | 재연결 실패 |
| idle2 | (기준) 정지 중 IMU 2.5 Hz·초음파 3 Hz, 텔레메트리 400 ms | 7.98 V | 통과 | **16.8 s 끊김** (응답 57) | - | 재연결 실패 |
| idle2_t2 | 소켓 제한 시간 0.4 s → 2.0 s | 8.10 V | **218 s 끊김** | - | - | 로봇 쪽 기록 없음 |
| tel1hz | 텔레메트리 1000 ms | 7.86 V | **162 s 끊김** | - | - | **로봇 멈춤** (USB Ctrl-C 무응답) |
| telreq | 텔레메트리 스트림 끔, PC 가 `TELEMETRY` 요청 2.5 Hz | 7.83 V | **27 s 끊김** | - | - | **로봇 멈춤** |
| nobat | 텔레메트리에서 배터리(ADC) 읽기 끔 | 7.99 V | 통과 | **24.3 s 끊김** (응답 86) | - | 재연결 성공, IDF 4 KB 남음 |
| txguard | IDF 여유 30 KB 미만이면 텔레메트리 멈춤 | 7.83 V | **117 s 끊김** | - | - | 재연결 기록 없음, `tx pause` 한 번도 안 걸림 |
| **notel** (2차) | 텔레메트리 끔 (HEARTBEAT 5 Hz·PING 은 그대로) | 8.52 V | 통과 | 통과 (282/282) | 통과 (300/300) | 끊김 0 |
| **notel** (3차) | 같음 | 8.24 V | 통과 | 통과 (260, 누락 1) | 통과 (297, 누락 3) | 1번 끊김 → **1.5 s 만에 재연결** |

- notel 1차(7.32 V)는 무효: 텔레메트리가 없어 PC 가 boot_id 를 몰라 PING 이 모두 `session` 으로 거절됐고,
  PC 링크가 HEARTBEAT 도 보내지 않았다 (텔레메트리가 신선할 때만 보냄). 실험 스크립트를 고친 뒤 2·3차를 다시 했다.
- 비교: 같은 로봇·같은 핫스팟에서 내 `mqtt_robot` (텔레메트리 없음, 묻는 것에만 답함) 은 PING 300번 300/300 응답
  (왕복 p50 303 ms, p95 514 ms, 최대 1126 ms). 단, 응답 후 0.1 s 쉬고 보내는 방식이라 실제로는 약 2.6 Hz 였다.
- 로봇 쪽 오류는 매번 `mqtt down io:[Errno 116] ETIMEDOUT wifi=1010`.

### 메모리 기록 (nobat)

로봇 기록 `mem before drop` (시각 s: gc/IDF 여유/IDF 최대 블록, KB):

```
386:43/45/42  388:46/46/42  390:45/46/42  393:43/4/1     ← 2 s 안에 IDF 46 KB → 4 KB
399.3 s  mqtt down ETIMEDOUT wifi=1010                  ← 그 6 s 뒤 끊김
```

다른 조건(control, idle2_t2, tel1hz, txguard)에서는 끊기기 직전 텔레메트리의 IDF 여유가 46~49 KB 로 정상이었다.
메모리 급감은 매번 일어나는 현상이 아니다.

## 확인된 것

1. **원인이 아닌 것**
   - 배터리: 8.5 V 완충에서도 끊김
   - USB: 오후 실험에서 확인
   - 핫스팟·로봇 하드웨어: 같은 환경에서 `mqtt_robot` 정상
   - 소켓 제한 시간 0.4 s
   - 텔레메트리 횟수: 1 Hz 도 끊김
   - 전송 방식: 요청-응답도 끊김
   - 배터리 ADC 읽기
   - IDF 메모리가 서서히 줄어드는 것
2. **텔레메트리와 관련 있다**: 텔레메트리를 보내면 7/7 끊김, 안 보내면 2/2 11분 통과.
   PING 응답은 로봇이 초당 5번 보내도 버텼다.
3. 센서를 덜 읽으면(idle2) 명령 없는 구간은 버티지만, 이것도 텔레메트리가 같이 줄어든 효과일 수 있다.

## 정정 (오후 보고서 대비)

- 오후에는 "센서를 덜 읽으면 개선"과 "소켓 제한 시간 0.4 s 가 원인일 수 있음"으로 적었다. 0.4 s 는 원인이 아니었다.
- 실험 중 "로봇이 혼자 보내는 것이 원인"이라는 추정을 했으나, 요청-응답(telreq)도 27 s 에 끊겨 틀렸다.
- "메모리 부족은 결과"라는 판단도 수정한다. 메모리 급감이 끊김보다 먼저 온 경우가 한 번 있었고(nobat),
  메모리 정상인 채로 끊긴 경우도 여러 번 있었다.

## 한계

- 조건마다 1~2회만 돌렸다. 같은 조건이어도 결과 편차가 크다 (idle2 는 명령 없는 300 s 를 버텼는데,
  거의 같은 txguard 는 117 s 에 끊김).
- 배터리가 7.3~8.5 V 로 실험마다 다르다.
- 핫스팟 하나에서만 시험했다.

## 다음 실험 제안

1. **작은 텔레메트리**: 약 100 B (yaw, gyro_z, sonar_cm, battery_mv, estop 등 꼭 필요한 값만) 를 2.5 Hz 로.
   - 버티면: 메시지 크기가 원인. 그대로 해결책으로 쓸 수 있다.
   - 끊기면: 크기도 아니다. 텔레메트리 생성 과정을 더 쪼갠다.
     남은 후보는 `idf_heap_info`, `rssi`, 문자열 포맷 (조건 `noidf`, `norssi` 준비됨).
2. notel / idle2 를 각 2~3회 반복해서 편차 확인.
3. (보류) IMU 스레드(`/dg_noimu`), 와이파이 절전 기본값(`pmdef`). 텔레메트리를 끄면 버티므로 주원인 가능성은 낮다.

## 추가한 실험 설정 (기본값은 동작 변화 없음, idle2 기본값 제외)

`dgmqtt.run(..., **cfg)` 에 넘기는 값:

| 설정 | 기본 | 내용 |
|---|---|---|
| `tel_ms` | 400 | 텔레메트리 주기. 0 = 스트림 끔 |
| `sock_timeout_s` | 0.4 | 소켓 읽기/쓰기 제한 시간 (정지 실험 전용, 주행 시험에 쓰지 않음) |
| `pm_none` | True | False = 와이파이 절전 설정을 드라이버 기본값으로 둠 |
| `tel_bat` / `tel_idf` / `tel_rssi` | True | False = 텔레메트리에서 해당 드라이버 호출 생략 (필드 null) |
| `tx_guard_kb` | 0 | IDF 여유가 이 값(KB) 미만이면 텔레메트리 건너뜀 (`tx pause` / `tx resume` 기록) |
| `idle_slow`, `idle_imu_ms`, `idle_sonar_ms` | True, 400, 333 | 정지 중 센서 주기 (idle2). False = 0.4.0 동작 |

- 명령 `TELEMETRY`: 텔레메트리 한 번 발행 (요청-응답 실험용)
- `dg_main.py`: 플래시에 `/dg_noimu` 파일이 있으면 IMU(QMI8658 reader thread)를 시작하지 않음 (`/dg_noservo` 와 같은 방식)
- 테스트: `services/localization/tests/test_dgmqtt.py`, `test_dgbridge.py` 43개 통과

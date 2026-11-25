# MechDog Arduino bridge — 0.4.0-a4 운영 브리지 (A1~A-3 통신 PoC 이후)

> **상태 (11-23):**
> - A-1~A-3(통신·센서 부하)은 실물에서 통과했다. 결과는 `docs/reports/member-04/2026-11-22-mechdog-arduino-bridge-a0-a1.md`에 있다. 그 상태는 로컬 태그 `arduino-bridge-a3-0.3.0`이다.
> - **0.4.0-a4**는 MicroPython `dgmqtt 0.2.2 + dgbridge 0.4.0`의 명령 계약과 안전 상태 기계를 C++로 옮긴 운영 브리지다(10장).
> - 빌드·정적 테스트·로직 테스트까지 했다. **실물 업로드·보행은 아직 하지 않았다.**
> - 기본 보행 백엔드는 `DGA_GAIT_DRY`로, **서보 신호를 내보내지 않는다**.
> - HIWONDER 백엔드(공식 `quad_kinematics` + 자체 서보 드라이버)는 빌드까지 확인했다. 부팅 시 다리를 움직이지 않으며, 실제 보행은 **미검증**이다(10-3·10-4).

기존 MicroPython 브리지(`../dogistics_bridge/dgmqtt.py`, `dgbridge.py`)는 수정하지 않는다. 이 폴더는 그와 별개인 Arduino(C++) 펌웨어다.
11-23 결정에 따라 운영 펌웨어는 Arduino로 옮긴다. MicroPython M3에서는 5 Hz 송신과 20 ms 주기를 유지하지 못했다(보고서 5-10절).

## 1. 구성 (0.4.0-a4)

```text
arduino_bridge/
├── dg_arduino_bridge/            ← Arduino IDE에서 여는 스케치 폴더
│   ├── dg_arduino_bridge.ino     setup(): 부팅 줄, 태스크 시작
│   ├── config.h                  비밀이 아닌 설정 (보행 백엔드, 토픽, 센서 주기, 태스크)
│   ├── secrets.example.h         → secrets.h (Wi-Fi·브로커·robot_id, git 제외)
│   ├── dg_core.*                 RobotCore: dgbridge 상태 기계 1:1 이식 (순수 C++, 시간·센서·보행 주입)
│   ├── dg_control.*              20 ms 제어 태스크: RobotCore 소유, STOP/E-STOP 우선 처리
│   ├── dg_cmdcheck.*             dgmqtt 명령 검증 순서 (순수 로직)
│   ├── dg_cmd.*                  명령 수신(esp-mqtt 태스크): cJSON 파싱, STOP 즉시 경로, 요청·결과 큐, 세션(NVS)
│   ├── dg_gait.*                 보행 백엔드 태스크: DRY(기본, 서보 없음) / HIWONDER(라이브러리 필요, 미검증)
│   ├── dg_sensor.*               QMI8658 + 초음파: 동작 중 자이로 50 Hz·초음파 10 Hz, 대기 5 Hz, yaw 적분
│   ├── dg_net.*                  NET 태스크: Wi-Fi·MQTT, telemetry 5 Hz, retained status, command_result, 시리얼 명령
│   ├── dg_selftest.*             보드 위 논리 시험 (시리얼 `selftest`, 별도 RobotCore, 서보 없음)
│   ├── dg_wifi.*, dg_mqtt.*, dg_diag.*   Wi-Fi 관리자, esp-mqtt(LWT·구독), heap·카운터
└── tools/                        dga_log.py(시리얼 기록·요약), dga_monitor.py, mosquitto.test.conf, tests/
```

### 실행 구조와 블로킹 방지

| 실행 영역 | 코어·우선순위 | 하는 일 | 하지 않는 일 |
|---|---|---|---|
| CONTROL | 코어 1, prio 10 | 20 ms마다: E-STOP·링크 손실·STOP 플래그 → heartbeat → 요청 큐(0 대기) → `RobotCore.tick` → 센서 주기·bias 설정 → 스냅샷 | 잠금 대기, Serial, 할당, 네트워크, 보행 라이브러리 호출 |
| GAIT | 코어 1, prio 7 | 원하는 `move(step, turn)`가 바뀌면 백엔드 호출, 호출 시간·지연 측정 | 판단 (값만 적용) |
| SENSOR | 코어 1, prio 5 | I2C 읽기, yaw 적분 `(gz − bias)·dt`, 보정용 누적합 | 판단 |
| esp-mqtt | IDF 기본 | 연결·keepalive·재접속, 명령 파싱·검증, STOP 즉시 경로 | 제어 상태 변경 (플래그·큐만) |
| NET | 코어 0, prio 3 | Wi-Fi, telemetry, status, command_result 발행, 1초 상태 줄, 시리얼 명령 | 제어 판단 |

- **STOP / EMERGENCY_STOP 경로:** esp-mqtt 태스크가 세션 검사보다 먼저 처리한다.
  1. `stop_inflight` 플래그를 켜고 `gait_stop_now()`를 호출한다. 보행 태스크가 5 ms 안에 `move(0,0)`을 적용한다.
  2. 다음 20 ms Tick에서 제어 태스크가 `RobotCore.stop/estop`을 실행한다. 그 Tick 중에 heading hold가 오래된 값을 보내도 `stop_inflight` 때문에 `(0,0)`으로 바뀐다.
- 제어 태스크는 보행 라이브러리를 직접 부르지 않는다. 라이브러리 호출이 블로킹이어도 20 ms Tick과 안전 판단은 계속 돈다. 다만 **정지가 실제로 얼마나 늦게 적용되는지는 라이브러리 호출 시간에 달려 있다.** 1초 상태 줄의 `gait=<backend>/<호출수>/<최대 호출 us>/<최대 지연 us>/step/turn`으로 실물에서 측정해야 한다.

- 텔레메트리 일정은 고정 주기다. 한 주기 이상 늦으면 빠진 슬롯을 다시 보내지 않고 버린다(`late` 카운터). MQTT가 끊긴 동안은 보내지 않는다(`skip`).
- 재시도에는 상한이 있다. Wi-Fi는 3 s → 6 → 12 → 24 → 30 s 백오프, MQTT는 esp-mqtt가 3 s마다 시도한다(시도 1회의 네트워크 동작 상한은 2 s).
- **보장하지 않는 것**: 코어 0의 Wi-Fi·NET 태스크가 막혀도 코어 1의 Tick은 돌아야 한다. 그러나 플래시 쓰기(NVS 등)는 두 코어의 캐시를 잠깐 끈다.
  인터럽트 지연도 있을 수 있다. 그래서 "Tick이 영향받지 않는다"는 실물 측정(`tkmaxall`, `tkmiss`)으로만 확인한다.

### MQTT 라이브러리 선택

| 방식 | 확인 결과 | 판단 |
|---|---|---|
| **esp-mqtt** (`mqtt_client.h`) | core 2.0.17(IDF 4.4)과 3.3.12(IDF 5.5) 모두에 포함됨. `esp_mqtt_client_enqueue()`, `esp_mqtt_client_get_outbox_size()`는 둘 다 있고, `outbox.limit`은 IDF 5에만 있어 IDF 4.4에서는 `mqtt_publish()`가 outbox 크기를 직접 확인해 상한을 지킨다. 링크된 ELF에서 `esp_mqtt_client_publish`/`start` 심볼 확인 | **채택.** 추가 라이브러리가 필요 없다. 연결·keepalive·재접속을 자체 태스크가 하므로 느린 TCP connect가 NET 태스크를 막지 않는다 |
| PubSubClient | 이 PC에 설치되어 있지 않다(라이브러리 폴더에 없음). 기본 버퍼가 256 B라 438 B payload를 보내려면 `setBufferSize(≥ 512+토픽 길이)`가 필요하다. `connect()`·`publish()`·`loop()`가 모두 호출한 태스크에서 동기로 돈다 | 미채택. 쓰려면 NET 태스크 전체가 TCP 연결 시간만큼 막힌다(MicroPython과 같은 구조) |

publish 방식은 `config.h`의 `DGA_PUB_MODE`로 고른다.
- `DGA_PUB_SYNC`(기본): NET 태스크에서 `esp_mqtt_client_publish()`를 호출해 호출 시간을 잰다. MicroPython `umqtt.simple.publish()`와 가장 비슷한 비교 조건이다.
- `DGA_PUB_ENQUEUE`: `esp_mqtt_client_enqueue(store=true)`를 쓴다. 실제 전송은 esp-mqtt 태스크가 한다. outbox 상한(4 KB)을 넘으면 **새 메시지**를 버린다(`obf`).
  esp-mqtt outbox에서는 오래된 QoS 0 메시지를 골라 지울 API가 없어 "새 것을 버리는" 정책이다.

두 방식 모두 컴파일·링크까지만 확인했다. 실제 동작 차이는 실물 시험 항목이다.

## 2. 업로드 전 필수 확인 (Phase A0)

| 항목 | 확인 결과 | 근거 |
|---|---|---|
| 메인 MCU | **ESP32-D0WD, 4 MB flash**, USB-Serial CH340 (11-11 기록 COM8) | `docs/reports/member-04/2026-11-11-...link-loss.md`, `services/localization/data/robot_backup/mechdog-01_factory/calibration_readout_2026-11-11.json` |
| 카메라 | 별도 ESP32-S3 비전 모듈(IIC 1 포트 연결). **이 펌웨어의 대상이 아니다** | Hiwonder wiki 5.5.1 |
| Arduino 보드 선택 | Hiwonder wiki: "ESP32 Dev Module". 공식 ESP32 패키지 버전은 wiki에 없다(Drive 배포 파일 이름이 `esp32_package_2.0.12`) | wiki 5.1.2, 부록 |
| 이 PC의 core | Arduino IDE가 쓰는 것은 **2.0.17** (ESP-IDF v4.4)이다(`D:\Arduino\Arduino15`, IDE 설정 `~/.arduinoIDE/arduino-cli.yaml`). 별도로 `%LOCALAPPDATA%\Arduino15`에 3.3.12 (ESP-IDF v5.5.5)도 있다. 스케치는 두 버전 모두 컴파일된다(esp-mqtt 설정 구조가 달라 `ESP_IDF_VERSION_MAJOR`로 나눔). Hiwonder 배포판 2.0.12와는 A2에서 호환 확인이 필요하다 | 두 Arduino15 폴더 |
| 공식 Arduino 라이브러리 | `MechDog_Arduino`, `MPU6050`(헤더 `HW_MechDog.h`, `mech_base_types.h`, 클래스 `MechDog`, `UltrasoundSonar`). 이 PoC는 **쓰지 않는다** | wiki 5.1.3, 5.4/5.5 예제 |
| IMU 불일치 | 우리 MicroPython 코드는 **QMI8658**을 쓰고, wiki Arduino 라이브러리 목록은 **MPU6050**이라고 적혀 있다. 하드웨어 리비전 차이인지 **미확인**. A2 전에 확인해야 한다 | `dgbridge.py` 헤더, wiki 5.1.3 |
| 업로드하면 지워지는 것 | wiki: "Arduino 프로그램을 내려받으면 ESP32의 MicroPython 펌웨어가 지워지고, **저장된 서보 캘리브레이션도 지워진다**" | wiki 5.1.2 |
| 서보 오프셋 위치 | 파일시스템이 아니다(추정: NVS). 2026-11-11 전체 재설치 후 모두 0이 됐다. 그 전 값은 `[9, -59, 20, -14, 5, 58, 2, -45, -2]`, angleoffset −2 | 위 백업 JSON |
| **현재** 로봇의 오프셋 | **미확인**. 11-11 재설치 뒤 다시 저장했는지 기록이 없다. 업로드 전에 읽어서 기록할 것 | — |
| MicroPython 복구 | 공식 절차는 wiki에 없다(Drive의 "Firmware Flashing Tool" 폴더만 있음). 11-11에 `MechDog_260306_0x000.bin`을 0x0에 써서 복구한 선례가 있다. 그 .bin 파일은 저장소에 없다 | 11-11 기록 |

### 업로드 전 절차 (운영자가 직접)

1. **로봇 자세**: 엎드린 자세로 두거나 거치대에 올린다. 이 펌웨어는 서보에 신호를 주지 않으므로 서보 힘이 빠질 수 있다. 서 있는 상태에서 올리지 않는다.
2. **현재 오프셋 읽기**(MicroPython이 살아 있을 때, 읽기만): REPL에서 `doghw.read_all_offset()`, `doghw.read_angleoffset()`를 실행하고 결과를 날짜와 함께 JSON으로 남긴다.
   260306 펌웨어의 인스턴스 이름은 `doghw`다. Hiwonder PC 소프트웨어의 "Read Calibration"으로도 읽을 수 있다.
3. **플래시 전체 백업**: NVS(오프셋), MicroPython, 파일시스템(`dgbridge` 등)을 4 MB 통째로 백업한다. 설치된 esptool v5.3.1을 쓴다.
   ```bat
   set ET=%LOCALAPPDATA%\Arduino15\packages\esp32\tools\esptool_py\5.3.1\esptool.exe
   %ET% --chip esp32 --port COM8 --baud 460800 read-flash 0 0x400000 mechdog-01_full_20261122_a.bin
   %ET% --chip esp32 --port COM8 --baud 460800 read-flash 0 0x400000 mechdog-01_full_20261122_b.bin
   certutil -hashfile mechdog-01_full_20261122_a.bin SHA256
   certutil -hashfile mechdog-01_full_20261122_b.bin SHA256
   ```
   두 해시가 같아야 백업이 유효하다. 파일은 저장소 밖(예: `services/localization/data/robot_backup/` 아래, git 제외 확인 후)에 둔다.
4. **복구 방법**(Arduino 시험이 끝난 뒤, 또는 문제가 생겼을 때):
   ```bat
   %ET% --chip esp32 --port COM8 --baud 460800 write-flash 0 mechdog-01_full_20261122_a.bin
   ```
   통째 이미지를 되쓰면 오프셋(NVS)도 함께 돌아온다. 이 방법은 **아직 이 로봇에서 해 본 적이 없다.**
   복구한 뒤 서보를 움직이기 전에 2번의 오프셋 값이 그대로인지 먼저 읽어서 확인한다.

3·4번이 끝나기 전에는 업로드하지 않는다.

## 3. Arduino IDE에서 빌드·업로드

1. **열 파일**: `firmware/mechdog/arduino_bridge/dg_arduino_bridge/dg_arduino_bridge.ino`
2. **설정 파일**: 같은 폴더의 `secrets.example.h`를 `secrets.h`로 복사하고 Wi-Fi SSID·비밀번호, `DGA_MQTT_URI`, 사용자, 토픽을 넣는다(5장 참고). 주기와 크기는 `config.h`에서 바꾼다.
3. **추가 라이브러리**: 없음(WiFi, esp-mqtt는 core에 포함).
4. **보드**: Tools → Board → esp32 → **ESP32 Dev Module** (esp32 by Espressif Systems, 이 PC의 IDE는 2.0.17)
   - Flash Size: 4MB (32Mb)
   - Partition Scheme: Default 4MB with spiffs (1.2MB APP/1.5MB SPIFFS)
   - PSRAM: Disabled (D0WD 보드, PSRAM 미확인)
   - CPU Frequency: 240MHz, Flash Mode: DIO(이 보드 정의의 기본값), Upload Speed: 921600 (실패하면 460800)
   - Core Debug Level: None (ESP-IDF 로그를 볼 때만 Info)
5. **Port**: Tools → Port → CH340 COM 포트(11-11 기록은 COM8)
6. **Compile**: Sketch → Verify (Ctrl+R). 정상이면 프로그램 크기가 약 1.0 MB(최대 1,310,720 B의 약 78%)로 나온다.
7. **Upload**: Sketch → Upload (Ctrl+U). 2장 3·4번을 마친 뒤에만 한다. 이 업로드가 MicroPython을 덮어쓴다.
8. **Serial Monitor**: 115200 baud, 줄 끝 "Newline". 부팅하면 다음 줄들이 나온다.
   `DGA BOOT ...` → `DGA HEAP boot ...` → `DGA EV wifi_up ...` → `DGA EV mqtt_up ...` → `DGA EV first_pub ...` → 1초마다 `DGA t=...`

### 1초 상태 줄 필드

| 필드 | 뜻 |
|---|---|
| `ws` | Wi-Fi 상태 0 Off, 1 Connecting, 2 Up, 3 Backoff |
| `mq` | MQTT 연결 여부 |
| `tx` / `txe` / `skip` / `late` | publish 성공·실패 누적 / 미연결로 건너뜀 / 한 주기 이상 늦어 버린 슬롯 |
| `slow` / `to` / `obf` / `ob` | publish 100 ms 초과 / 실패하면서 네트워크 타임아웃(2 s) 근처까지 걸림 / outbox 가득 참 / 현재 outbox 바이트 |
| `pn` `pavg` `pmax` `pmaxall` | 직전 1초의 publish 횟수·평균·최대(µs) / 부팅 후 최대(µs) |
| `fs=a/b` | 연속 실패 현재/최대 |
| `wd` `wf` `wr` | Wi-Fi 끊김 / 연결 시도 실패 / 마지막 끊김 사유 코드(예: 200 BEACON_TIMEOUT) |
| `md` `mc` `me` `errno` | MQTT 끊김 / 연결 횟수 / 오류 이벤트 / 마지막 소켓 errno (113 EHOSTUNREACH, 116 ETIMEDOUT 등) |
| `tk` `tkmax` `tklate` | 직전 1초의 Tick 수(정상 50) / 최대 간격 µs / 20 ms 슬롯 대비 최대 지연 µs |
| `tkmaxall` `tkmiss` `tkbig` | 부팅 후 최대 간격 / 5 ms 넘게 늦은 Tick 누적 / 40 ms 넘는 간격 누적 |
| `int=a/b/c` | MALLOC_CAP_INTERNAL\|8BIT free / largest block / 부팅 후 최저 |
| `d8=a/b/c` | MALLOC_CAP_8BIT: MicroPython `idf_heap_info(HEAP_DATA)`와 같은 종류. 단 MicroPython은 GC 영역을 미리 떼어 가므로 **절대값은 비교할 수 없고 변화량만 비교한다** |
| `imu=a/b` `ipn` `iavg` `imax` `imaxall` | (A-2~) IMU 읽기 성공/실패 누적 / 직전 1초 읽기 수(정상 5) / 평균·최대 µs / 부팅 후 최대 µs |
| `son=a/b` `spn` `savg` `smax` `smaxall` | (A-3) 초음파 읽기, 같은 형식 |

`DGA HEAP <tag>` 체크포인트: `boot`, `wifi_before`, `wifi_up`, `mqtt_before`, `mqtt_up`, `first_pub_before/after`, `wifi_lost`, `mqtt_down`, `mqtt_stopped`

### 시리얼 명령 (Serial Monitor 입력창 또는 `dga_log.py --cmd`)

| 명령 | 동작 |
|---|---|
| `wifi drop` | Wi-Fi를 끊는다. 관리자가 백오프 후 스스로 다시 연결한다(T4 모의 시험) |
| `mqtt stop` / `mqtt start` | esp-mqtt 클라이언트를 멈추고 다시 시작한다(브로커를 건드리지 않는 T5 대체 시험) |
| `block <ms>` | NET 태스크를 일부러 ms 동안 멈춘다(최대 60 s). Tick이 영향받지 않는지 보는 T6 시험 |
| `heap` | heap 체크포인트를 출력한다 |
| `reboot` | `esp_restart()`로 재부팅한다(T7) |

## 4. 측정 도구 (PC)

`services/localization/.venv`의 Python을 쓴다(pyserial, paho-mqtt 포함). 로그는 `arduino_bridge/logs/`(git 제외)에 저장한다.

```bat
set PY=services\localization\.venv\Scripts\python.exe
:: 로봇 USB 기록 (Arduino IDE Serial Monitor는 닫는다: 포트를 하나만 열 수 있다)
%PY% firmware\mechdog\arduino_bridge\tools\dga_log.py capture --port COM8 --secs 660 --out firmware\mechdog\arduino_bridge\logs\T3_r1.log --note "AP 3 m, 8.2 V"
:: 브로커가 실제로 전달한 것 (다른 창)
%PY% firmware\mechdog\arduino_bridge\tools\dga_monitor.py --host <PC IP> --port 1885 --topic dogistics/diag/arduino/mechdog-01/telemetry --secs 660 --out firmware\mechdog\arduino_bridge\logs\T3_r1.rx.jsonl
:: 요약
%PY% firmware\mechdog\arduino_bridge\tools\dga_log.py summary firmware\mechdog\arduino_bridge\logs\T3_r1.log
:: PC 테스트
%PY% -m pytest firmware\mechdog\arduino_bridge\tools\tests -q
```

## 5. 브로커와 토픽

- **기본(권장): 별도 시험 브로커.** `tools/mosquitto.test.conf`(포트 1885, 익명)를 쓰고 토픽은 `dogistics/diag/arduino/mechdog-01/telemetry`다. 팀 브로커와 팀 서비스에 영향이 없다.
- **팀 robot-lan 브로커로 E1·C2와 같은 조건을 만들 때**: ACL(`infra/mqtt/acl.robot-lan`)은 로봇 사용자에게 `dogistics/robots/<user>/telemetry|status|command_result` 쓰기만 허용한다.
  - ACL 밖 토픽에 QoS 0으로 보내면 mosquitto가 **조용히 버린다.** 로봇 쪽 publish는 "성공"으로 나오지만 아무것도 도착하지 않는다.
  - 따라서 dgdiag처럼 `dogistics/robots/mechdog-01/telemetry`를 써야 한다.
  - 그 시간 동안 이 토픽을 구독하는 PC 서비스(dashboard, localization, coordinator)는 끈다. payload는 `"diag":1,"synthetic":true`가 붙은 가짜이고 운영 필드(`state` 등)가 없다.
  - 이 사용 방식은 팀(브로커·대시보드 담당)과 먼저 합의한다. 브로커 설정은 바꾸지 않는다.

## 6. 실물 시험 절차 (T1–T7)

공통 조건(11-12 실험과 같게):
- 같은 위치·방향, 엎드린 자세, USB 연결 유지
- 매 시험 전 전원을 껐다 켬
- 배터리 전압 기록(`--note`)
- 같은 AP

| 시험 | 방법 | 판정에 쓰는 값 |
|---|---|---|
| T1 Wi-Fi | 부팅 후 `wifi_up` 이벤트 | `connect_ms`, ip, rssi, `HEAP wifi_before`→`wifi_up` |
| T2 MQTT | `mqtt_up`, `first_pub` | MQTT `connect_ms`, 첫 publish µs, `HEAP first_pub_before/after` |
| T3 400 ms 600 s | `capture --secs 660`와 `dga_monitor --secs 660`를 동시에 실행 | 로봇 `tx`·`txe`·`pmaxall`·`slow` / PC `received`·`lost_by_seq`·`rate_hz`·`interarrival max` / heap 추이(`free_first10pct_avg` 대 `free_last10pct_avg`) |
| T4 Wi-Fi 장애 | (모의) `--cmd 120:"wifi drop"` / (실제, 허용될 때만) 시험용 AP 전원 끄기 | `wifi_lost reason`, `wifi_outage_ms`, `mqtt_outage_ms`, `HEAP wifi_lost`→`wifi_up`→`mqtt_up` 회복 |
| T5 브로커 장애 | **시험 브로커만** `docker stop dga-test-broker` → 60 s → `docker start`. 또는 `mqtt stop`/`mqtt start` | `mqtt_down`, `txe`·`skip` 증가 방식, 재접속 시간, heap |
| T6 Tick 유지 | T3–T5 동안 계속 기록 + `--cmd 200:"block 5000"` | `tk`가 계속 50인지, `tkmaxall`, `tkmiss`, `tkbig` |
| T7 반복 부팅 | 같은 조건으로 3회 이상(전원 재투입 또는 `reboot`) | 첫 publish µs, Wi-Fi·MQTT 연결 시간, boot heap, 600 s 결과 비교 |

**팀 브로커는 끄지 않는다.** 실제 AP 차단은 운영자가 허용한 시험 환경에서만 한다.

## 7. MicroPython(E1·C2)과 비교

기존 기록 (`docs/reports/member-04/2026-11-12-wifi-fault-isolation.md`, `docs/reports/member-03/2026-11-22-bridge-wifi-cause-isolation.md`):

| 실험 | 펌웨어 | 송신 | 센서 루프 | 배터리 | 결과 |
|---|---|---|---|---|---|
| C2 (11-12) | dgdiag 0.1.2, MicroPython 1.21 | 5 Hz × 640 B 가짜 payload, 구독 없음 | 없음(서보 초기화만) | 중앙값 8.2 V | 600 s 무장애. 첫 publish 18.9 ms(이후 4–41 ms), IDF 46–49 K 유지 |
| E1 (11-13) | dgdiag 0.2.1 + 생산 dgbridge 0.4.0 | C2와 같음 | 자이로 50 Hz·초음파 10 Hz(I2C) | 7.5–7.85 V | MQTT 연결 5 s 만에 첫 publish 4,413 ms → ETIMEDOUT, IDF 2.3 K로 떨어진 뒤 회복 안 됨 |
| 11-22 idle2 등 | dgmqtt 0.2.2 + dgbridge 0.4.0+idle2, 휴대폰 핫스팟 | 약 450 B, 1–5 Hz 및 요청-응답 | 조건별 | 7.3–8.5 V | 텔레메트리가 있으면 7/7 끊김, 없으면 2/2 통과 |

주의할 점:
- C2와 E1은 AP·브로커 주소·배터리·센서 루프가 서로 다르다.
- 11-22 실험은 AP(핫스팟)부터 다르다.
- 따라서 Arduino 결과를 이 표에 바로 대입하면 **AP·배터리 차이가 섞인다.**

같은 조건 비교 설계:
- 같은 로봇·위치·AP·브로커를 쓰고, 배터리 8.2 V 이상에서 시작한다.
- 아래 조건을 **같은 날 번갈아** 각 3회 실행한다.

| 조건 | 펌웨어 | 설정 |
|---|---|---|
| M-438 | 현재 MicroPython dgmqtt (idle2, 400 ms) | `wifi_exp --cond idle2` |
| A-438 | 이 Arduino PoC | 기본 `config.h` (400 ms, 438 B, sync) |
| A-640-5Hz | Arduino | `DGA_TEL_MS 200`, `DGA_PAYLOAD_BYTES 640` (C2·E1과 같은 부하) |
| A-438-enq | Arduino | `DGA_PUB_MODE DGA_PUB_ENQUEUE` |
| (선택) A-438-work | Arduino | `DGA_TICK_WORK_US 6000` (MicroPython loop_once 평균 약 6 ms를 흉내 냄. 실제 I2C는 아님) |

- 펌웨어를 바꿀 때마다 업로드가 필요하다. MicroPython으로 돌아갈 때는 2장의 전체 이미지 복구를 쓴다. 매번 오프셋 확인을 반복해야 하므로 조건 순서를 미리 정한다.
- 한계: A1에는 실제 센서 I2C 호출이 없다. E1에서 바뀐 변수 중 하나(센서 I2C 부하)는 A2 전까지 같게 만들 수 없다.

## 8. Phase A2–A4 이식 계획 (11-22 계획 — A3·A4는 0.4.0-a4에서 구현, 10장)

| 단계 | 넣을 위치 | 내용 |
|---|---|---|
| A2 Sensor | **별도 센서 태스크** (A-2/A-3에서 구현, 9장) | IMU·초음파는 구현하고 실물에서 확인했다. I2C는 대기하므로 Control 안이 아니라 낮은 우선순위 태스크에 두었다. 남은 것: 배터리 전압(핀 미확인), dgbridge의 초음파 보정·필터 |
| A3 Command | esp-mqtt 이벤트(MQTT_EVENT_DATA) → 검증 → 1칸 mailbox → Control | 기존 토픽 `dogistics/robots/<id>/command`(QoS 1), session_id·boot_id·sequence·ttl(robot_t_ms)·command_id 중복을 `dgmqtt._on_msg`와 같은 규칙으로 처리. STOP·E-STOP은 atomic 플래그로 Control이 매 Tick 확인. `command_result`는 NET 태스크가 즉시 발행 |
| A4 Controller | Control 태스크 | `dgbridge.loop_once()` 상태 기계를 그대로 이식: heading hold 60 ms, 초음파 정지·거리 예산, heartbeat 1.5 s (near lock·jump check는 0.4.1/0.4.2에서 삭제, 아래 표), 명령 시간 제한, link-lost E-STOP 래치 |

기존 PC 클라이언트(`services/localization/src/localization/robot/mqtt_link.py`)는 A3에서 운영 telemetry·status·command_result JSON 필드를 같게 맞추면 수정 없이 재사용할 수 있다(필드 목록: `dgmqtt._telemetry`, `_status`, `_result`).
A1의 진단 payload는 운영 형식이 **아니므로** 그대로 연결하면 안 된다.

## 9. A-1~A-3 시험 조건과 센서 (11-23)

| 시험 | `config.h` | 결과 (보고서 절) |
|---|---|---|
| A-1 | `DGA_TEL_MS 200`, `DGA_PAYLOAD_BYTES 640`, `DGA_IMU_MS 0` | 통과 (5-6) |
| A-2 | A-1 + `DGA_IMU_MS 200`, `DGA_SONAR_MS 0` | 통과, IMU 읽기 버그 2건 수정 (5-7·5-8) |
| A-3 (현재 기본값) | A-2 + `DGA_SONAR_MS 200` | 통과 (5-9) |

각 시험은 660 s다. `dga_log.py capture --cmd 120:"wifi drop" --cmd 300:"wifi drop"`과 `dga_monitor.py`를 함께 쓴다.

**센서 버스** — Hiwonder 문서에 없어서 공장 MicroPython 이미지(`MechDog_260306_0x000.bin`)의 frozen `Hiwonder_IIC.py`를 해독했다.

| 항목 | 값 |
|---|---|
| 버스 | `IIC(1)` = `machine.I2C(0, scl=23, sda=22, freq=100000)` → `DGA_I2C_*` |
| IMU | QMI8658, 0x6A(응답 없으면 0x6B), WHO_AM_I(0x00) = 0x05 |
| IMU 설정 | 공장 `Config_apply` 6개(0x03=0x03, 0x04=0x43, 0x05=0, 0x06=0x11, 0x07=0, 0x08=0x03) + CTRL1(0x02)에 0x40(ADDR_AI) 추가 |
| IMU 데이터 | 0x35부터 12 B, little endian, ±2 g / **±256 dps(128 LSB/dps)**로 환산. CTRL3 0x43의 gFS=100. 11-24 이전 0.4.0-a4는 64로 나눠 각속도를 2배로 읽었다(보고서 §9) |
| 초음파 | 0x77, 레지스터 1(상위)·0(하위)을 1 B씩 읽어 (상위×256+하위)/10 = cm (원시값, dgbridge 보정 미적용) |

- **CTRL1에 쓰는 이유**: 전원을 켠 직후에는 주소 자동 증가가 꺼져 있다. 그 상태에서 블록으로 읽으면 같은 레지스터 값만 반복된다(A-2 run 1).
- **MicroPython도 같은 문제가 있을 수 있다(미확인).** 공장 드라이버는 CTRL1을 쓰지 않는다.
- **부팅 시 자가 점검**: `DGA EV imu_check`가 레지스터를 하나씩 읽은 값과 블록으로 읽은 값을 나란히 출력한다. 두 값이 같아야 한다.
- **초음파 모듈에는 아무것도 쓰지 않는다**(RGB LED 미사용).

## 10. 0.4.0-a4 운영 브리지 (11-23)

### 10-1. MicroPython에서 옮긴 기능 체크리스트

판정:
- 구현 = 코드와 빌드, 테스트까지 했다.
- 검증 필요 = 코드는 있지만 실물에서 확인하지 않았다.
- 미구현 = 코드가 없다.

| 기능 (MicroPython 기준) | Arduino 0.4.0-a4 | 판정 | 확인 방법 |
|---|---|---|---|
| 토픽·QoS·client id·clean session·LWT (dgmqtt) | `dg_net`, `dg_mqtt` | 구현, 검증 필요 | 정적 테스트, P0 |
| 명령 검증 순서 (STOP 우선, session/boot, HEARTBEAT, dedup 8, TTL, sequence) | `dg_cmdcheck`, `dg_cmd` | 구현, 검증 필요 | selftest 13 케이스, P2 |
| command_result (accepted/rejected/completed/stopped, 최종 결과 필드) | `build_result` | 구현, 검증 필요 | selftest JSON, P2 |
| telemetry 필드 (PC `get_status`가 읽는 키 전부) | `build_telemetry` | 구현, 검증 필요 | 정적 테스트, P0 |
| retained status (connect·STATUS·e-stop 변경 시) | `build_status` | 구현, 검증 필요 | P0 |
| FORWARD 정지선·거리 예산 | `RobotCore` | 구현, 실물 전진에서 동작 | selftest, P4, 11-24 경로 추종 |
| near lock·jump check (`sonar_suspect`) | — | **삭제** (0.4.1-a4 near lock, 0.4.2-a4 jump check). 걷는 중 바닥 반사(50~65 cm)로 빈 바닥에서 전진이 멈추고, 손으로 옮긴 뒤 잠금이 남았다. 사용자 결정 11-24. 남은 정지 조건: 15 cm 정지선, 초음파 무응답·오래된 값, 거리 예산, heartbeat, STOP/E-STOP | 보고서 §10 |
| heading hold (60 ms, kp 2.0, ±15) | `RobotCore` | 구현, 검증 필요 | selftest, P4 |
| TURN (±30 명령, 목표−2° 도달, 9 s 제한) | `RobotCore` | 구현, 검증 필요 | selftest, P5 |
| BACKWARD (≤ 1000 ms, 센서 없음) | `RobotCore` | 구현, 검증 필요 | selftest |
| 자이로 bias 보정 (부팅 1.5 s, CALIBRATE) | `RobotCore` + `dg_sensor` | 구현, 검증 필요 | selftest, P0 |
| heartbeat 1.5 s → 이동 중 정지 (`link_timeout`) | `RobotCore` | 구현, 검증 필요 | selftest, P1 |
| STOP / E-STOP / CLEAR_ESTOP, `link_lost` 래치 | `dg_cmd`, `dg_control` | 구현, 검증 필요 | selftest, P1 |
| `loop_error` 래치 (제어 루프 예외) | — | 해당 없음 | C++ 코드에 예외가 없음. 제어 태스크 정지는 감시하지 않음(미구현: watchdog) |
| 센서 주기 (이동 중 자이로 매 주기·초음파 100 ms) | `dg_sensor` | 구현, 검증 필요 | P4에서 상태 줄 `imu=`/`son=` 증가율 |
| roll/pitch (`read_angle`) | 가속도 `atan2` | 구현 (공장 공식과 다를 수 있음) | P0 |
| 배터리 전압 | `battery_mv: null` | **미구현** | 측정 핀 미확인. 임의 값을 보내지 않음 |
| 이벤트 로그 파일 (`dglog.txt`) | — | **미구현** | USB 시리얼 기록으로 대체 |
| 실제 보행 (`MechDog.move`) | `dg_gait` HIWONDER (`quad_kinematics` + `dg_servo`) | 구현, **검증 필요** | 10-3, P3~P5 |
| 서보 오프셋 복원 | 시리얼 `offsets set` (NVS, 공장 형식) | 구현, **검증 필요** | 10-4 |

### 10-2. 의도한 차이 (dgbridge 대비)

1. **FORWARD 판정 시점.** dgbridge는 요청 시점에 초음파를 동기로 읽었다. 0.4.0-a4는 요청 뒤 새 샘플(최대 `fresh_sonar_ms` 300 ms)로 판정한다. 그래서 accepted/rejected 응답이 최대 약 100~300 ms 늦다. PC ack 대기는 2.5 s다. 샘플이 오지 않으면 `sonar_invalid`로 거부한다.
2. **command_result QoS 1.** dgmqtt는 QoS 0이었다. 오프라인일 때 결과는 esp-mqtt outbox(최대 8 KB)에 남았다가 재접속 뒤 다시 보내진다. PC는 command_id로 구분한다.
3. **대기 중 센서 주기.** 대기 중에는 5 Hz로 읽는다(A-3에서 검증한 값). dgbridge idle2는 2.5 / 3 Hz였다.
4. **CALIBRATE 최종 결과.** dgmqtt는 accepted만 보냈다. 0.4.0-a4는 보정이 끝나면 `completed`(bias, calib_n)를 한 번 더 보낸다. 기존 PC 코드는 이 메시지를 무시한다.
5. **세션 전달 방식.** dgmqtt는 실행할 때 USB로 세션을 받았다. 0.4.0-a4는 USB 시리얼 `session <hex>`로 받아 NVS에 저장한다. `python -m localization.robot.arduino_setup session`이 이 일을 한다.
6. **추가 필드.** telemetry와 status에 `src:"arduino"`, `fw`, `gait`를 추가했다. PC는 `gait:"dry"`이면 이동을 거부한다(`nav.follow` 사전 점검).

### 10-3. 보행 백엔드 (11-23 Hiwonder 자료 확인)

**확인한 자료.** 둘 다 `vendor_tmp/`에 두고 읽기만 했다. git에서 제외했고 실행하지 않았다.
- `MechDog_Arduino.zip` v1.2.5
  - 헤더 `quad_kinematics.h`, `mech_base_types.h`와 미리 컴파일된 `MechDog_Arduino.a`만 있다.
  - 빌드 툴체인은 esp-2021r2-patch5 gcc 8.4.0으로, 우리 core 2.0.17과 같다.
- `Arduino Programming Projects.zip` (wiki 예제)
  - 각 예제 폴더에 `HW_MechDog.*`, `pwm_servo.*`, `Servo.*`, `Hiwonder.*`, `offset_setting.ino`가 있다.

**확인된 사실 (코드 기준)**

| 항목 | 내용 |
|---|---|
| 걸음새 엔진 | `quad_kinematics`(라이브러리). `begin(cb)`이 20 ms `esp_timer`(`pose_control_timer`)를 만든다. 서보 출력은 콜백 `cb(servo_index, pulse_us, duration_ms)`로 나간다. `move()`는 목표만 바꾼다(비블로킹) |
| `MechDog::move` (예제) | `move(speed_x, angle_rate_deg_s)` → `quad_kinematics::move(speed_x, rad/s)`. MicroPython `move(step_mm, turn_deg)`와 **같은 숫자를 쓰는지 미확인**이다. 그래서 `DGA_GAIT_STEP_SCALE`·`DGA_GAIT_TURN_SCALE`을 1.0으로 두었다. P4·P5에서 측정한다 |
| 초기화 (예제) | 서보 초기화 → `begin` → 1 s 대기 → 기본 발끝 `{59.25,46,-80} {-71.25,46,-80} {59.25,-46,-80} {-71.25,-46,-80}` mm로 1 s 동안 이동 → `set_gait_params(150, 200, 25)` |
| 서보 | PWM 10채널. GPIO 25 26 27 14 16 17 15 2 0 4, LEDC 채널 0~9, 50 Hz 16 bit, 500~2500 µs. 다리별 제한: 좌 허벅지 500~2300, 좌 종아리 900~1900, 우 허벅지 700~2500, 우 종아리 1100~2100. 5 ms 타이머가 선형으로 램프한다 |
| 오프셋 저장 | 서보: NVS `mechdog`/`offset_s1..8`, µs, ±125. 조향: NVS `move_angle`/`offset`(라이브러리가 `begin`에서 읽음) |
| I2C·IMU | 예제 `IIC1 = TwoWire(0)`, SDA22/SCL23은 우리 센서와 같은 버스다. `MechDog_init()`은 I2C를 쓰지 않는다. MPU6050은 `homeostasis()`에서만 쓴다. **0.4.0-a4는 예제 파일(`HW_MechDog`, `Hiwonder`, MPU6050)을 쓰지 않는다** |

**0.4.0-a4의 HIWONDER 백엔드**
- `dg_servo`: 위 사실로 새로 작성한 서보 드라이버다. 예제 파일은 복사하지 않았다.
- 걸음새는 라이브러리의 `quad_kinematics`를 쓴다.
- **부팅할 때 다리를 움직이지 않는다.** 아래 두 조건이 모두 맞아야 일어선다.
  - 운영자가 USB 시리얼에 `gait on`을 입력한다. **0.4.3-a4부터는 MQTT `GAIT_ON` 명령으로도 된다** (USB 없이 시연; E-STOP 중에는 `rejected/estop`). PC: `MechDogMqttLink.gait_on()`.
  - NVS에 오프셋 9개가 모두 있다.
- 그 전에는 이동 명령을 `gait_not_ready`로 거부한다.

**빌드 방법:**
1. Arduino IDE → Sketch → Include Library → Add .ZIP Library → `MechDog_Arduino.zip`을 고른다. MPU6050 라이브러리는 필요 없다.
2. `config.h`에서 `#define DGA_GAIT DGA_GAIT_HIWONDER`로 바꾼다.
3. 업로드한다.

11-23에 확인한 빌드:
- DRY: 경고 0, flash 72%
- HIWONDER + 라이브러리: 경고 0, flash 73%
- HIWONDER, 라이브러리 없음: `quad_kinematics.h` 없음 오류로 멈춤

**아직 미검증:** 실제 걸음, STOP 지연, step·turn 숫자의 의미, 서보 방향과 번호 대응.

### 10-4. 서보 오프셋 복원 (보행 전에 반드시)

현재 상태는 오프셋 0이다. 11-23에 MicroPython 공장 이미지를 다시 썼고, 그 뒤 Arduino를 업로드했다.

**백업값** (11-11, MicroPython `read_all_offset()`, `read_angleoffset()`):
- `read_all_offset` = `[9, -59, 20, -14, 5, 58, 2, -45, -2]`
- `read_angleoffset` = `-2`

**Arduino 순서로 바꾸면** (조향, 서보1..8): **`-2, 9, -59, 20, -14, 5, 58, 2, -45`**
- 이 변환은 **추론**이다. 근거는 다음과 같다.
  - MicroPython 목록의 마지막 원소(−2)가 `read_angleoffset`과 같다. 그래서 MicroPython 순서는 [서보1..8, 조향]으로 본다.
  - 단위(µs, ±125)도 같은 Hiwonder 드라이버 계열이라 같다고 본다.
- 처음 일어선 자세로 확인한다. 다리 각도가 이상하면 바로 전원을 끈다.

**절차** (USB 시리얼 115200, Newline, 펌웨어는 HIWONDER 빌드):
1. 로봇을 거치대에 올린다(다리가 바닥에 닿지 않게). 배터리를 켠다.
2. `offsets` 입력 → 현재 값과 `present=0/1`을 확인한다.
3. `offsets set -2,9,-59,20,-14,5,58,2,-45` 입력 → `ok=1`인지, 읽어 들인 값이 같은지 확인한다.
   - NVS 쓰기라 서보가 돌기 전에만 가능하다.
4. `gait on` 입력 → **다리가 1초 동안 기본 자세로 움직인다.** 좌우 대칭인지, 한 다리만 꺾이지 않았는지 본다.
5. 이상하면 전원 스위치를 끈다. 오프셋을 고친 뒤 재부팅하고 2번부터 다시 한다.

공장 예제 `offset_setting.ino`도 같은 NVS 키를 쓴다. 다만 MPU6050 라이브러리가 있어야 빌드되므로, 우리 펌웨어의 `offsets set`으로 대신한다.

### 10-5. 실물 시험 순서 (사용자가 직접 업로드·실행)

| 단계 | 펌웨어 | 내용 | 완료 기준 |
|---|---|---|---|
| P0 | 0.4.0-a4 DRY | 부팅, `selftest`, 세션 설정, telemetry·status 수신 | `DGA ST done fail=0`, `robot --mqtt status` 정상, `gait:"dry"` |
| P1 | DRY | STOP / E-STOP / CLEAR_ESTOP, heartbeat 끊김, Wi-Fi drop → `link_lost` 래치 | 상태 줄 `es=1 esr=...`, CLEAR 전 이동 명령 거부 |
| P2 | DRY | 명령 계약: 중복·stale·old_sequence·session·범위 오류 → rejected 사유 | 결과 사유가 dgmqtt와 같음 |
| P3 | HIWONDER | 오프셋 복원(`offsets set`)·`gait on` 기본 자세 (거치대) | 10-4 확인, 자세 대칭 |
| P4 | HIWONDER | 짧은 전진 (step 50, 500→1100 ms)과 STOP 지연 | 실제 거리 측정, `gait` 최대 지연 |
| P5 | HIWONDER | 좌·우 15°/30° 회전 | 실제 회전각, 회전 중심 이동 |
| P6 | HIWONDER | motioncal M0~M2 | 실측 CSV |
| P7 | — | 실제 Pose: 현재는 **수동 실측 입력만** 가능 (`ManualPoseSource`) | 입력 형식, 좌표계 확인 |
| P8~P10 | HIWONDER | `nav.follow` 단일·복수 waypoint, 장애물 | 실측 위치로 도착 판정 |

외부 위치 추정(카메라·마커·SLAM)이 없으므로 P8~P10은 **운영자가 매 동작 뒤 위치를 재서 입력하는 방식**으로만 한다. 자동 자율주행으로 실행하지 않는다.

#### 명령 (PC, `services/localization`에서 `PYTHONPATH=src`)

```bat
:: 0. 시험 브로커 (팀 브로커와 분리, 익명 1885)
docker start dga-test-broker
:: 1. secrets.h 생성 (비밀값은 출력하지 않음). 시험 브로커:
python -m localization.robot.arduino_setup secrets-h --test-broker --host <PC IP> --port 1885
::    Arduino IDE: dg_arduino_bridge.ino 열기 → ESP32 Dev Module, core 2.0.17 → Upload (사용자)
:: 2. 세션 설정 (포트를 열면 보드가 리셋되므로 2초간 로봇을 움직이지 않는다)
python -m localization.robot.arduino_setup session --port COM9 --host <PC IP> --broker-port 1885
:: 3. 시리얼 모니터 115200, Newline: selftest → "DGA ST done pass=31 fail=0" 확인 후 모니터를 닫는다
:: 4. 상태 확인 (이동 없음)
python -m localization.robot --mqtt status
python -m localization.robot --mqtt sonar
python -m localization.robot --mqtt stop
python -m localization.robot --mqtt estop
python -m localization.robot --mqtt clear
:: 5. (HIWONDER + 오프셋 확인 뒤) 짧은 전진 - motioncal 안전 절차
python -m localization.motioncal m0 --csv <csv> --tape-cm <cm> --check-stop
python -m localization.motioncal run M1 --csv <csv> --confirm-motion
:: 6. 경로 추종 리허설(모의) → 실물(수동 실측 위치)
python -m localization.nav.follow --blueprint <map.json> --goal 60,120 --sim --start 60,30,90
python -m localization.nav.follow --blueprint <map.json> --goal 60,120 --pose-source manual --confirm-motion
```

#### 정지와 복구

| 상황 | 조치 |
|---|---|
| 즉시 정지 | PC Ctrl-C(STOP 전송), `robot --mqtt estop`, 또는 USB 시리얼에 `estop` 입력 |
| 통신 끊김 | 로봇은 heartbeat 1.5 s 뒤 스스로 멈춘다. Wi-Fi/MQTT가 끊기면 `link_lost`로 래치된다. 로봇을 확인한 뒤 `robot --mqtt clear` |
| `estop_latched` 거부 | 원인을 확인한 뒤 CLEAR_ESTOP. 이동 중이면 거부되므로 idle 상태에서 보낸다 |
| `not_calibrated` | 부팅 직후 1.5 s 안에 움직였음. 로봇을 정지시키고 `robot --mqtt calib` |
| `session` 거부 | `arduino_setup session`을 다시 실행한다(보드 리셋됨) |
| 서보 이상 | 전원 스위치를 끈다. 오프셋을 다시 확인하기 전까지 HIWONDER 빌드로 이동하지 않는다 |

통신이 다시 연결돼도 이전 이동 명령은 다시 실행되지 않는다. 그 이유는 다음과 같다.
- clean session이라 오프라인 동안 명령이 쌓이지 않는다.
- retained 명령은 거부한다.
- 부팅이 바뀌면 boot_id가 달라진다.
- TTL과 sequence 검사로 늦게 도착한 명령을 거부한다.
- `link_lost` 래치가 걸린다.

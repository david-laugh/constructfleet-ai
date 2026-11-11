# firmware/mechdog/control_timing

P0-3 인식–판단–제어 주기 실험용 로봇 스크립트 (이수민, Member 03). PC 가 MQTT 로 보낸 명령을 로봇이 와이파이로 받아 실행하고 결과를 돌려준다.
Member 01 의 `firmware/mechdog/src/`(USB 시리얼 게이트웨이)와 분리된 별도 폴더다.

> **검증 상태 (2026-11-10):** 실제 MechDog 1대에서 와이파이(휴대폰 핫스팟 2.4 GHz) 접속, NTP, `ping`·`interval`(stop 330회 누락 0),
> forward·left 동작과 완료 보고, 하트비트 끊김 시 약 2 s 후 정지를 확인했다. 실제 이동 거리·회전각, 로봇 여러 대 동시는 미측정.
> 결과: [`docs/reports/member-03/2026-11-11-p0-3-control-timing-and-transport.md`](../../../docs/reports/member-03/2026-11-11-p0-3-control-timing-and-transport.md)

> **중요:** 출고 `main.py`(스마트폰 앱 BLE 제어)가 돌고 있으면 메모리 부족으로 와이파이가 실패하거나 보드가 크래시한다.
> 원본을 백업한 뒤 로봇 `:main.py` 를 `main_idle.py` 로 바꾸고 실행한다 (아래). 이 동안 스마트폰 앱 조종은 안 된다.

| 파일 | 내용 |
|---|---|
| `mqtt_robot.py` | 로봇 측 프로그램 (MicroPython) |
| `ct_config.example.json` | 설정 예시. 복사해서 `ct_config.json` 으로 쓴다 |
| `ct_config.json` | 실제 설정 (와이파이 비밀번호 포함) — **`.gitignore` 대상, 커밋 금지** |
| `main_idle.py` | 실험용 `main.py`. 부팅 시 아무것도 실행하지 않는다 (출고 앱 대신) |

PC 측 CLI: [`services/coordinator/src/control_timing.py`](../../../services/coordinator/src/control_timing.py)

## 확인된 로봇 환경 (2026-11-10, 이수민 로봇, COM4)

- MicroPython 1.21.0 (`MechDog with ESP32`), `network` ✅, `umqtt.simple` ✅ (별도 복사 불필요)
- 로봇 파일: `boot.py` 139 B, `main.py` 9,996 B (출고 원본으로 추정)

## 통신 규칙

| 방향 | 토픽 | 내용 |
|---|---|---|
| PC → 로봇 | `dogistics/v1/robots/<robot_id>/command` | `RobotCommand` v1 (QoS 1) |
| 로봇 → PC | `dogistics/v1/robots/<robot_id>/command/result` | `CommandResult` v1 (QoS 0 — 아래 참고) |
| PC → 전체 | `dogistics/v1/robots/all/heartbeat` | 1초마다. 내용 무관 |
| PC → 전체 | `dogistics/v1/robots/all/emergency-stop` | 즉시 정지. 내용 무관 |

- `heartbeat`, `emergency-stop` 토픽은 [`interfaces.md`](../../../blueprints/current/interfaces.md) 에 아직 없다 (PR 때 추가 필요).
- 결과를 QoS 0 으로 보내는 이유: `umqtt.simple` 의 QoS 1 발행은 PUBACK 을 기다리는 동안 제어 루프를 막는다.

| PC 명령 | RobotCommand | 로봇 동작 |
|---|---|---|
| `forward <cm>` | `move`, `distance_m` + | `move(step_forward, 0)` 를 거리 ÷ `speed_forward_cm_s` 초 동안 |
| `backward <cm>` | `move`, `distance_m` − | `move(step_backward, 0)` 를 거리 ÷ `speed_backward_cm_s` 초 동안 |
| `left <deg>` | `turn`, `angle_rad` + | `move(0, turn_left)` 를 **자이로 각도가 목표 − 2° 가 될 때까지** (`turn_mode: "imu"`, 기본) 또는 각도 ÷ `rate_left_deg_s` 초 동안 (`"time"`) |
| `right <deg>` | `turn`, `angle_rad` − | 위와 같음, `turn_right` |
| `stop` | `stop` | `move(0, 0)` |
| `posture <mm>` (`--pitch <deg>`) | `set_posture`, `height_mm`, `pitch_deg` | `set_pose([0,0,h],[0,pitch,0])`, 0/0 이면 `set_default_pose()`. 범위 −25~+15 mm, ±17° |
| `kick-left` / `kick-right` | `run_preset_action`, `preset_name` | `action_run("left_foot_kick")` 등, 끝은 `action_is_over()` 로 감지 (`presets` 목록만 허용) |

자이로 방식: 시작할 때 1 s 동안 정지 상태로 영점을 잰다 (**시작 직후 로봇을 움직이지 말 것**). 회전이 끝나면 USB 로그에
`turn <id> target=.. yaw_at_stop=.. yaw_final=..` 를 남긴다 (실제 회전량 확인용).

속도 기본값은 Member 01 의 P0-2 보정표 v0.1 (`firmware/mechdog/config/calibration.json`, 다른 로봇에서 측정) 값이다. 로봇마다 다를 수 있다.

### 응답 (CommandResult.status)

- `accepted` — 받자마자 (= ack). 동작 시작 **전**에 보낸다
- `completed` — 동작 시간이 끝나 `move(0,0)` 후 `settle_ms`(기본 500 ms) 지난 뒤 (= done)
- `rejected` — 범위 밖 (`max_distance_m`, `max_angle_deg`, `max_action_ms`), 지원 안 하는 action, 하트비트 없음, 이전 이하 `sequence`
- `superseded` — 실행 중 새 명령이 와서 중단됨
- `cancelled` — 전체 정지 / `emergency_stop`
- `failed` (`robot_unreachable`) — 실행 중 하트비트가 `heartbeat_timeout_ms`(기본 2 s) 동안 끊김 → 정지

로봇은 `ttl_ms` 를 검사하지 않는다 (로봇 시계 신뢰 불가). `timestamp` 는 NTP 성공 시 `robot_reported`, 실패 시 `estimated` 이며 밀리초는 근사값이다. **지연 계산은 PC 시계로만 한다.**

## 로봇에 올리고 실행하기

전원: **스위치 ON → USB 연결**. 끌 때는 USB 분리 → 스위치 OFF. `mpremote` 는 **반드시 `resume`** 을 붙인다.

```powershell
cd firmware/mechdog/control_timing
copy ct_config.example.json ct_config.json
# ct_config.json 에 wifi_ssid, wifi_password (2.4 GHz), broker_host (PC 의 IP) 입력

python -m mpremote connect COM4 resume cp ct_config.json :ct_config.json
python -m mpremote connect COM4 resume cp mqtt_robot.py :mqtt_robot.py

# 0) 원본 백업 후 실험용 main.py 로 교체, 로봇 껐다 켜기 (USB 분리 → 스위치 OFF → ON → USB 연결)
python -m mpremote connect COM4 resume cp :main.py <백업 폴더>\main.py
python -m mpremote connect COM4 resume cp main_idle.py :main.py

# 1) USB 연결한 채 실행. 화면에 IP 와 수신 로그가 나온다. Ctrl+C 로 종료
python -m mpremote connect COM4 resume run mqtt_robot.py
```

같은 부팅에서 여러 번 실행하면 메모리가 조각나 `MemoryError` 가 날 수 있다 → `python -m mpremote connect COM4 reset` 후 다시 실행.
배터리가 약 7 V 아래로 읽히거나 3.x V 로 읽히면 충전하거나 전원 순서(스위치 ON → USB)를 확인한다 (경고음이 난다).

PC 브로커: Windows 의 Mosquitto 서비스는 기본 설정이 `localhost` 전용이라 로봇이 붙을 수 없다. 실험 중에만 별도로 실행한다.
```powershell
# mosquitto_lan.conf (Git 밖에 둔다):  listener 1884 0.0.0.0  /  allow_anonymous true
& "C:\Program Files\mosquitto\mosquitto.exe" -c <경로>\mosquitto_lan.conf -v
```
이때 `ct_config.json` 의 `broker_port` 는 1884, PC CLI 에는 `--host <PC IP> --port 1884` 를 붙인다.
와이파이는 2.4 GHz 만 된다. 공유기와 멀면 접속이 `STAT_CONNECTING` 에서 멈출 수 있다 (2026-11-10: 핫스팟으로 해결).

케이블 없이 돌리려면 `mqtt_robot.py` 를 `:main.py` 로 올려야 한다. **원본 `main.py` 를 PC 에 백업한 뒤에만** 직접 한다.
```powershell
python -m mpremote connect COM4 resume cp :main.py <백업 폴더>\main.py      # 백업
python -m mpremote connect COM4 resume cp mqtt_robot.py :main.py           # 교체
python -m mpremote connect COM4 resume cp <백업 폴더>\main.py :main.py      # 원래대로
```

## PC 에서 명령 보내기

```powershell
pip install paho-mqtt
cd services/coordinator/src
python control_timing.py send forward 10       # 10 cm 전진
python control_timing.py ping -n 20            # stop 20번, ack 왕복 시간
python control_timing.py interval --intervals 0.5 1 2 -n 10
python control_timing.py estop                 # 전체 정지
python control_timing.py trial forward --values 2 5 10 20 -n 3    # 반복 측정: 매 회차 Enter -> 명령 -> 잰 값 입력
python control_timing.py trial kick-left -n 5
python control_timing.py approach --dx 3 --dy 5 --then kick-left --aim-dy 3     # 공 위치 -> 뒤로/회전/전진/차기
python control_timing.py transport push -n 5 --goal-cm 50 --posture-mm -15       # 밀기 운반 (자세 낮춤)
python control_timing.py transport kick -n 5                                     # 차기 운반 (공 위치 입력 반복)
```

자세별 전진 거리 (로봇 단독, USB): 정면 약 50 cm 앞에 상자를 세우고
```powershell
python -m mpremote connect COM4 resume run posture_sweep.py
```

카메라 (PC 가 카메라 AP HW_ESP32S3CAM 에 연결돼 있어야 함, 비밀번호 없음):
```powershell
python control_timing.py camera-fps --seconds 30                      # 카메라 수신 FPS
python control_timing.py frame-cmd --every 1 2 4 8 16 --host 192.168.5.2 --port 1884
#   N 프레임마다 명령 1개 (기본: left, 명령 하나 = 0.5 s 회전). 앞 명령이 끝나기 전에 다음 명령이 오면
#   이어서 움직이고(superseded), 늦으면 한 번 멈춘다(completed) -> N 별 끊김 비율
```

카메라 영상과 명령을 같이 쓰려면 **PC 와 로봇이 모두 카메라 AP 에** 붙어야 한다 (`ct_config.json`: `wifi_ssid` = `HW_ESP32S3CAM`, `wifi_password` = `""`, `broker_host` = PC 의 `192.168.5.x`).
카메라 AP 에는 **인터넷이 없다.** Windows 가 인터넷 되는 와이파이로 자동 전환할 수 있으니, 그 와이파이 프로필을 잠시 수동 연결로 바꾼다.

결과 CSV: `data/control_timing/<날짜>/` (Git 제외).

# 작업 보고서 — 2026-11-17 (Part B: 도면–지도 좌표계 통합 · Occupancy Grid · Localization 인터페이스)

| 항목 | 내용 |
|---|---|
| 작성자 | Member 04 (Part B — Exploration & Navigation) |
| 담당 모듈 | `services/localization/src/localization/nav/` (신규), `contracts/`, `infra/mqtt/acl.robot-lan` |
| 작업 날짜 | 2026-11-17 |
| 관련 WBS | B-03 도면 기반 공간 지도, B-04 위치 추정 (인터페이스), B-05 착수점, B-08 데이터 구조 |
| 브랜치 | `feature/part-b-nav-foundation` (기준: `feature/localization-service` dca624c) |

> **이 작업은 로봇·카메라·브로커 없이 했다.** 결과는 인터페이스가 명세대로 동작한다는 뜻이고, 실제 MechDog 의 위치 추정이 된다는 뜻이 아니다.
> 표기: **실측** = 로봇·센서로 확인, **재생** = 저장된 실기 데이터로 확인, **합성** = 만든 데이터로 확인, **가정** = 측정하지 않은 값.

## 0. 요약

- 도면(`site-blueprint.v1`) → `map` 좌표계 → 5 cm Occupancy Grid → 경로 가능 여부 판정까지 코드와 테스트를 만들었다. 대시보드 캔버스(px, 왼쪽 위 원점, y 아래) 도면도 같은 격자로 변환된다 (합성 테스트).
- SLAM(stella_vslam) 결과를 받아 `map` 좌표 pose 로 바꾸는 `LocalizationManager` 를 만들었다. **초기 위치·스케일을 모르면 위치를 만들지 않고 `unlocalized`(x/y = null) 를 낸다.** 운영자 초기 위치는 테스트 전용이며 `assumed_initial` / `operator_anchor` 로 따로 표시된다.
- 11-11 실기 SLAM 출력(1,101 프레임)을 재생하면: 정렬이 없으면 전부 `unlocalized`, 테스트용 앵커·스케일을 줘도 **3 프레임 뒤 SLAM 지도 리셋으로 `lost`** 가 된다. 당시 SLAM 이 실제로 멈춘 상황(회전 중 Lost)이 인터페이스에서도 그대로 드러난다.
- `robot-pose.v1` 에 선택 필드만 추가했다 (기존 메시지·소비자 호환). `site-blueprint.v1`, `navigation-status.v1` 스키마를 새로 넣었다. 계약 검증 13/13 통과.
- **실제 로봇의 절대 위치 추정은 아직 불가능하다.** 막는 것은 (1) 단안 SLAM 의 미터 스케일 부재, (2) 사전 지도 → 현장 도면 정렬 절차 부재, (3) 보행 중 SLAM 리셋, (4) 4대 카메라 동시 수신 불가, (5) 메인보드 Wi-Fi 장애(E1) 미해결이다.

---

## 1. Phase 1 — 기존 구현 조사

### 1.1 기능별 현황

| 기능 | 상태 | 구현 파일 | 검증 근거 | 미완료 사항 |
|---|---|---|---|---|
| 카메라 영상 수신 | **완료** (1대) | `camera/mjpeg.py`, `slam/frames.py` (LIVE), `robot/camera_mqtt_bridge.py` | **실측** 11-09 LIVE 9.3–9.5 fps, 드롭 0 (README §15.5) | 4대 동시 수신 불가 (§1.3). 촬영 시각 없음 (PC 수신 시각만) |
| Visual Odometry (자체) | **미구현** | — (`orientation/` 은 제자리 회전 Yaw 만) | README §2 "이동 기반 VO 미구현" | 병진 VO 없음. stella_vslam 이 대신함 |
| SLAM | **부분 구현** (PoC) | `slam_engine/` (stella_vslam e445b54, C++ TCP 서버), `slam/session.py`, `slam/validity.py`, `slam/walk_eval.py` | **실측** 손 병진 LIVE OK. **재생** 보행 C4/B4 사전 지도 재위치 0.92–0.98 (조건부 적용 가능, 녹화 1쌍). **실측** 11-11 실기 회전 중 Lost (Tracking 35/1,101) | 계속 보행 수십 초 미검증, 단안 스케일 없음, 실기 LIVE 보행 미검증, IMU 미사용 |
| 2D Mapping | **부분 구현** | `explore/room_grid.py` (초음파 + 데드레코닝), `spatial/occupancy.py`, `explore/map.py` | **실측** 11-11 부분 지도 2개 (통신 끊김으로 1–5 걸음에서 중단). 시뮬레이션 40회 | 방 전체 지도 없음. SLAM 점은 지도에 넣지 않음 (설계) |
| Localization | **부분 구현** (오늘 인터페이스) | `nav/localization.py` (신규), `nav/frames.py` (신규), 기존 `spatial/frames.py` | **합성·재생** 테스트 (§7). 기존: `spatial/frames.py` 의 Camera→Body→SLAM 평면 변환 | 실기 절대 위치 미검증. SLAM→map 정렬은 운영자 앵커(테스트용)·대응점 피팅만 |
| MQTT Pose 전송 | **부분 구현** (오늘) | `nav/messages.py`, `nav/mqtt_node.py` (신규) | **합성** 루프백 브로커 + 가짜 Part D 소비자, 스키마 검증 | 실제 브로커 미시험 (Docker 데몬·mosquitto 없음) |
| Blueprint 연동 | **부분 구현** (오늘) | `nav/blueprint.py`, `nav/grid.py` (신규), 스키마 `site-blueprint.v1` | **합성** 테스트. Part A 대시보드는 아직 도면을 보내지 않음 (A-03 은 11/22–24 예정) | Part A 와 형식 합의 필요 (§4.1) |
| Path Planning | **부분 구현** | `explore/frontier.py` (Dijkstra, 탐색용), `nav/grid.py: plan()` (도달 가능 여부 + 경유점) | **합성** | 방향·회전 비용·쏠림 미반영, 경로 추종(B-06) 없음 |

코드상 존재 ≠ 실기 검증: 위 "검증 근거" 열에서 **실측** 표시가 없는 항목은 로봇으로 확인되지 않았다.

### 1.2 SLAM 개발이 멈춘 지점 (git·보고서·데이터 추적)

| 날짜 | 커밋 / 데이터 | 상태 |
|---|---|---|
| 11-09 | 05c596d, README §14–15 | stella_vslam PoC, 체커보드 보정 (fx 551, HFOV 32.4°), LIVE 수신 OK, 손 병진 지도 OK |
| 11-10 | 4718998, `2026-11-10-walking-slam-localization.md` | 보행 녹화로 사전 지도 재위치 평가 → C4/B4 조건부 적용 가능. 실시간 기준만 실패 (frame 4 하나) |
| 11-11 | a2823f1, `data/outputs/slam/slam-20261111T004434Z-live` | 실기 탐색 중 LIVE SLAM: frame 37 초기화 → Tracking 35 프레임 → 지도 리셋 1 → 이후 Lost 994. **회전 중 Lost** |
| 11-11 | `slam-20261111T010252Z-live` | 프레임 0. PC 무선랜이 카메라 AP 에 연결되지 않음 |
| 11-11 ~ 13 | ed32bf5, 42ed91e | 메인보드 MQTT 링크 끊김 때문에 실기 주행이 1–5 걸음에서 중단 → Wi-Fi 원인 분리(A–C2, E1)로 전환. SLAM 코드는 11-11 이후 변경 없음 |

즉 **SLAM 은 "녹화 재생으로는 조건부 가능, 실기 LIVE 보행은 회전 중 Lost" 단계에서 멈췄다.** 멈춘 직접 원인은 SLAM 자체가 아니라 메인보드 Wi-Fi 장애로 실기 주행을 이어갈 수 없었던 것이다. 카메라 스트림(별도 ESP32-S3)과 메인보드 링크(ESP32, MicroPython)는 다른 하드웨어다.

### 1.3 Wi-Fi 와 카메라 네트워크 구조

| 항목 | 확인 내용 | 근거 |
|---|---|---|
| 메인보드 | ESP32-D0WD, MicroPython 1.21, 공유기 STA (DHCP, 예 172.30.1.32), MQTT `dogistics/robots/<id>/...` | 11-11·11-12 보고서 |
| 카메라 | ESP32-S3 (ESP-S3-EYE, GC2145), **AP 모드** SSID `HW_ESP32S3CAM` (암호 없음), `192.168.5.1`, MJPEG `:81/stream`, 320×240 | README §3, `services/perception/src/cam_session.py` |
| MQTT + 카메라 동시 사용 | **가능** (실측): PC 유선 → 공유기 (MQTT), PC 무선랜 → 카메라 AP. 11-11 실기 탐색 중 LIVE SLAM 1,101 프레임 수신 | 11-11 보고서 "시스템 구성", run 004434 |
| 메인보드 Wi-Fi 장애 | E1 (dgbridge 루프 + 실센서 + MQTT, 600 s) 2회 모두 재현: 첫 publish 가 4.4 s 막힘 → ETIMEDOUT → IDF heap 47 KB → 2.3 KB → 재접속 불가. 완충 배터리에서도 재현 → 배터리 단독 원인 아님. 센서 I2C/IMU 스레드 쪽 의심 (추정) | 11-12 보고서 §8 |
| 현재 상태 | **미해결.** 다음 실험 E1-0 / E1-S / E1-G (센서 하나씩) 미실시 | wifi_diag 마지막 기록 11-13 12:59 |
| SLAM 중 프레임 손실 | LIVE 는 최신 프레임만 처리하고 밀린 프레임은 버림 (`live_dropped_frames`). 측정된 LIVE 실행에서 드롭 0, 엔진 1–5 ms/프레임. 실패 원인은 손실이 아니라 보행·회전 중 시차·블러 | README §14.3, §15.5 |
| 순차 스트림 | `services/perception/src/cam_session.py` (Part C): `netsh wlan connect` 로 카메라 AP 접속 → 측정 → 원래 SSID 복귀. 1대 기준. AP 전환 시간 미측정 | 코드 |

**4대 카메라 동시 접근 분석.** 네 카메라가 모두 같은 SSID·같은 IP(`192.168.5.1`)·같은 서브넷이라면 (3대는 아직 확인 안 됨):

| 방식 | 판단 | 이유 |
|---|---|---|
| PC 무선랜 1개 | 1대만 | AP 하나에만 연결된다 |
| USB 무선랜 동글 4개 (Windows) | **현실적으로 어려움** | 네 인터페이스가 같은 192.168.5.0/24 를 받고, 카메라 주소도 모두 192.168.5.1 이다. Windows 는 목적지 주소로 경로를 고르므로 어느 카메라로 갈지 정할 수 없다. 소스 주소로 고르려 해도 각 AP 의 DHCP 가 PC 에 같은 주소(예 192.168.5.2)를 줄 수 있다. 같은 SSID 라 BSSID 고정도 필요하다. 미검증 |
| 동글 4개 + Linux 네트워크 네임스페이스 | 가능성 있음 | 동글마다 네임스페이스를 따로 두면 같은 주소 공간이 충돌하지 않는다. Linux 장비(노트북·라즈베리파이) 필요, Docker Desktop(Windows)은 USB 무선랜을 넘기지 못함. 미검증 |
| 카메라를 공유기 STA 로 전환 | **가장 깔끔** | 카메라마다 다른 IP, MQTT 와 같은 네트워크. 카메라 펌웨어 설정 변경이 필요하고 가능 여부 미확인 (Hiwonder 펌웨어). 2.4 GHz 대역에 영상 4개 (320×240 MJPEG 약 8 fps ≈ 0.6 Mbps/대, 추정) 가 더해져 이미 불안정한 메인보드 링크에 영향 줄 수 있음 |
| 로봇별 중계 보드 | 가능 | 카메라 AP ↔ 공유기 중계. `camera_mqtt_bridge.py` 를 중계 보드에서 돌릴 수 있음. 장비 4대 추가 |
| 순차 접속 (시간 분할) | **지금 가능** | 연속 SLAM 은 접속 중인 1대만. 나머지는 "멈춰서 관측" 할 때만 위치 갱신. AP 전환 시간 실측 필요 |

**제안:** 단기에는 mechdog-01 만 연속 영상, 나머지는 순차 접속으로 정지 관측. 그동안 (1) 나머지 3대 카메라의 SSID·IP 를 읽기 전용으로 확인하고 (2) 카메라 펌웨어의 STA 설정 가능 여부를 확인한다. 둘 다 안 되면 Linux 중계(네임스페이스)로 간다. 네트워크 구성이 정해질 때까지 Localization 은 로봇별로 `stale`/`lost` 를 정직하게 내도록 만들었다 (§3.4).

---

## 2. Phase 2 — 기준 로봇 설정 복제 구조

### 2.1 기준 로봇(mechdog-01) 설정이 있는 곳

| 설정 | 위치 | 성격 |
|---|---|---|
| 이동 보정 (속도·쏠림·회전) | `firmware/mechdog/config/calibration.json` | mechdog-01 실측 |
| 제어·안전 파라미터 | `firmware/mechdog/dogistics_bridge/dgbridge.py` `CFG` (펌웨어 기본값, `start(**cfg)` 로 덮어쓰기 가능) | 공통 + **초음파 보정 `sonar_a/b` 는 mechdog-01 실측** |
| MQTT 접속 | `dgmqtt.run(ssid, pw, host, port, user, mqtt_pw, robot_id, ...)` — PC 의 `mqtt-setup --robot-id` 가 USB 로 전달 | 개별 |
| MQTT 계정 | `data/secrets/mqtt.json` (git 무시), `make_mqtt_secrets()` | **로봇 계정이 `mechdog-01` 하나만 생성됨** |
| 카메라 내부 파라미터 | `data/calibrations/<robot_id>.json` | mechdog-01 만 있음 |
| 로봇 치수·속도 (탐색) | `explore/config.py` `RobotSpec` | mechdog-01 값 + 출처 표기 |
| 카메라 URL | `services/dashboard/robots.json`, `LOC_CAMERA_URL` | 개별 |
| control-timing 설정 | `firmware/mechdog/control_timing/ct_config.example.json` | 이전 P0-3 실험용 (`dogistics/v1` 토픽) |

### 2.2 공통 / 개별 분리 (신규 `services/localization/config/fleet/`)

- `common.json`: 이동 기준값(출처: mechdog-01), 내비게이션(격자 5 cm, 여유 2 cm), Localization 시간 기준, MQTT 토픽 형식·QoS, 카메라 스트림 경로·해상도. `bridge_cfg_overrides` 는 비어 있다 (펌웨어 기본값 그대로).
- `robots.json`: 로봇마다 `robot_id`, MQTT `user`/`client_id`/`secret_ref`(비밀번호는 참조만), 네트워크, 카메라 URL·SSID·BSSID·PC 인터페이스, 보정 출처. 02–04 의 모르는 값은 **null** 이다.
- `nav/fleet.py` 검사 (위반 = 오류): 식별 필드가 공통 파일에 있음, 로봇 간 `robot_id`/MQTT 계정/client_id/PC 인터페이스 중복, 설정 파일 안의 비밀번호 값, 안전 키(`stop_cm`, `hb_timeout_ms`, `sonar_a` 등) 덮어쓰기. 같은 카메라 URL 공유는 경고.
- 결과 (`python -m localization.nav fleet-check`): 오류 0. mechdog-01 만 준비 완료. 02–04 는 카메라 주소·내부 파라미터가 없어 미준비.

### 2.3 같은 설정 ≠ 같은 동작 (위치 오차 위험)

- 이동 보정값은 mechdog-01 한 대의 측정이다. 직진 1 m 당 왼쪽 쏠림은 01 에서도 약 0.10–0.20 m 이다 (step·배터리에 따라). Part D 시뮬레이터는 로봇마다 0.12–0.20 m/m 로 **가정**했다. 같은 값을 쓰면 1 m 이동에 로봇마다 수 cm–10 cm 이상 예측 차이가 날 수 있다 (추정). 그래서 데드레코닝 pose 는 항상 `degraded` / `dead_reckoning` 으로만 내고 `localized` 로 올리지 않는다.
- 초음파 보정 `sonar_a/b` 가 펌웨어 기본값으로 박혀 있어, 같은 펌웨어를 올리면 01 의 보정이 02–04 에 그대로 쓰인다. 거리 예산 정지(15 cm + 여유)의 정확도가 로봇마다 달라질 수 있다. **안전 기능은 이번 작업에서 바꾸지 않았다.** 로봇별 초음파 실측 후 `start(sonar_a=…, sonar_b=…)` 로 개별 적용하는 것을 다음 작업으로 남긴다.
- 카메라 내부 파라미터를 01 값으로 복사하면 fx 오차만큼 SLAM 기하가 틀어진다. 로봇마다 체커보드 보정 (README §7, 약 10분) 이 필요하다.
- `make_mqtt_secrets()` 는 로봇 계정을 하나만 만든다. 4대를 붙이려면 로봇별 계정 생성이 필요하다 (미구현, 비밀번호 파일을 다시 쓰는 작업이라 별도로 한다).

---

## 3. Phase 3 — 좌표계·도면·지도

### 3.1 기존 도면 데이터

- **저장소에 도면 JSON 은 없다.** Part A 계획서 A-02/A-03 이 `site/blueprint` 와 도면 편집기를 예정 (11/22–24). 대시보드 1차(#16)에는 미니맵이 없다.
- 실제 쓰이는 도면 구조는 Part D 시뮬레이터 `services/coordinator/sim/process_flow.py` 뿐이다: 현장 3 m × 3 m, 원점 (0, 0) 모서리, 단위 m, 구역은 중심 + 반폭, 로봇 시작 (0.6 + 0.5 i, 0.2) heading 90°, 판대기 (1.5, 0.45) 길이 1.2 m, 자재 3개, 도면 검사 P0-02a (현장 안, 겹침 없음).
- Part D MQTT 초안은 `dogistics/site/blueprint` (retain) 에 `blueprint_id`, `map_id`, 크기, `zones`, `plank`, `materials`, `obstacles` 를 제안했다.
- 그래서 `site-blueprint.v1` 은 Part D 초안의 필드와 `process_flow.py` 의 좌표 관례를 그대로 따르고, 버전·좌표계 정의·도형을 더했다. 시연 도면 `config/blueprints/site-demo.v1.json` 은 `make_world()` 배치를 옮긴 것이다 (기둥 1개 추가). **실제 현장 측정 도면이 아니다.**

### 3.2 공통 좌표계 (`nav/frames.py`)

| 이름 | 정의 | 기존 코드와의 관계 |
|---|---|---|
| `map` | 원점 = 대시보드에서 본 현장 **왼쪽 아래** 모서리, x 오른쪽, y 위쪽, m, yaw = +x 기준 반시계 rad (−π, π] | `RobotPose` 계약 평면, Part D `process_flow.py` 와 같음 |
| `slam` | stella_vslam 세계 W 를 바닥 평면으로 투영. 지도 epoch 초기화 시 몸체 좌표. **단위 임의**, 지도 리셋마다 바뀜 | `spatial/frames.py` 의 "M" (이름만 바꿔 부름, 코드 재사용) |
| `robot_base` | x 전방, y 좌측, z 위 | `spatial/frames.py` "B" |
| `camera` | OpenCV x 오른쪽, y 아래, z 전방 | `spatial/frames.py` "C" |

| 변환 | 구현 | 상태 |
|---|---|---|
| camera → robot_base | `spatial.frames.Extrinsics` (재사용) | 외부 파라미터 **가정** (카메라 = 몸체 원점, pitch 0) |
| robot_base → slam | `frames.base_pose_in_slam(T_wc)` → `spatial.frames.camera_to_map` 재사용 | 단위 임의 |
| slam → map | `frames.Sim2` (회전·이동·스케일). `from_anchor` (알려진 지도 위치 1곳 + 스케일), `fit` (대응점 ≥2, Umeyama, 스케일 추정) | **스케일 없으면 위치 변환 거부** (heading 만) |
| 도면 → map | `frames.DrawingFrame` (m/cm/mm/px, 원점 왼쪽 아래/위, y 위/아래) | y 가 아래면 각도 부호 반전 |

단위는 계약 규칙대로 m·rad 로 확정했다 (contracts/README "단위" 규칙, Part D 와 동일).

### 3.3 Occupancy Grid (`nav/grid.py`)

- 5 cm 격자 (3 m → 60 × 60), 행 0 = 아래쪽. 장애물은 셀 중심이 도형에서 반 셀 이내면 표시 (보수적).
- 셀 종류: `free` / `turn_restricted` (제자리 회전 시 닿을 수 있음) / `inflated` (로봇 중심 금지) / `occupied` / `keep_out`.
- 팽창: 중심 금지 = 몸체 반폭 0.063 + 여유 0.02 = 0.083 m, 회전 제한 = 회전 반경 0.145 (P0-2 유도값) + 0.02 = 0.165 m. 여유 0.02 m 는 **가정**. 현장 경계는 벽으로 본다.
- 막는 것: 장애물, 판대기, 자재, keep_out 구역, 동적 장애물 (Part C `doll` + `map_position`, TTL 10 s 가정). 작업 구역·토공 구역은 표시만 한다.
- 갱신: 새 `map_version` 이면 다시 그림 (동적 장애물 유지). 같은 버전에 다른 내용, 더 낮은 버전 (오래된 retain) 은 거부.
- 저장·불러오기: `navgrid.json` (zlib+base64 층, 원본 도면 포함). 불러올 때 도면을 다시 그려 저장값·버전 해시와 다르면 거부한다 (좌표계·버전 일관성 검사).
- 시각화: `python -m localization.nav build-map <도면>` → `data/outputs/nav/map_<id>_v<ver>/navgrid.png`. 시연 도면 결과 free 2,307 / turn_restricted 560 / inflated 608 / occupied 125 셀, 로봇 시작 4곳 모두 free.
- `plan(start, goal)`: 8-연결 Dijkstra (`explore/frontier.py` 재사용) + 가시선 단순화. 방향·회전 비용·쏠림은 고려하지 않는다 (B-05 출발점).

### 3.4 Localization 상태 (`nav/localization.py`)

| localization_status | 언제 | x/y | tracking_status (계약) |
|---|---|---|---|
| `unlocalized` | 정렬 없음 / 스케일 없음 (heading 만) / 카메라 끊김 (이전 위치 없음) | null | initializing |
| `assumed_initial` | 운영자 초기 위치만 있고 SLAM 미확인 | 운영자 값 | initializing |
| `localized` | SLAM Tracking + 정렬 + 스케일 + 현장 안 | 값 | tracking |
| `degraded` | 지도 미검증, 현장 밖, 데드레코닝 | 값 | degraded |
| `stale` | 1 s 동안 관측 없음 | 마지막 값 | degraded |
| `lost` | SLAM Lost, 지도 리셋, 5 s 관측 없음, 카메라 끊김 | null | lost |
| `map_mismatch` | 다른 map_id / 현장 크기 기준 정렬, 다른 버전의 pose | null | lost |

- 들어오는 관측: 1 s 보다 오래되면 거부 (`stale_observation`), 순서가 거꾸로면 거부 (`out_of_order`). 거부 횟수는 상태 조회에 남는다.
- 장애물만 바뀐 새 도면 버전은 정렬을 유지하고, 현장 크기·map_id 가 바뀌면 모든 정렬이 무효다.
- `confidence` 는 표시·순위용 **휴리스틱**이다 (확률 아님). 위치 표준편차는 근거가 있을 때만 (대응점 피팅 잔차) 넣고 나머지는 null.
- `timestamp` 는 추정 대상 시각이고, 실기 LIVE 는 카메라가 촬영 시각을 주지 않아 **PC 수신 시각** (`timestamp_basis: pc_receive`) 이다. 재생·시뮬레이션·운영자 입력은 각각 `replay`/`simulated`/`operator_entry` 로 구분한다.
- 라이브 연결: `SlamRun.frame_listeners` (추가형 훅, 기존 동작 불변) 로 엔진 프레임을 `NavigationFoundation.feed_slam_frame` 에 넘길 수 있다.

---

## 4. Phase 4 — 마커 없는 위치 추정 검토

### 4.1 기존 SLAM 재사용 가능성

| 질문 | 답 | 근거 |
|---|---|---|
| 방식 | 단안 Visual SLAM (stella_vslam, ORB). 자체 VO 없음 | README §14 |
| IMU 사용 | 안 함. IMU(QMI8658)는 메인보드에 있고 텔레메트리 5 Hz (yaw, gyro_z, roll, pitch) 로만 나옴 | dgmqtt.py `tel` |
| 미터 스케일 | 복원 불가 (단안). 11-11 표본 1개 "약 102 cm/unit" 은 사용 불가로 기록됨 | 11-11 보고서 |
| 내부 파라미터 | mechdog-01 만 실측 (주점은 가정) | `data/calibrations/mechdog-01.json` |
| 외부 파라미터 | 가정 | `spatial/frames.py` |
| 상대 / 절대 | 지도 epoch 안에서 상대. 사전 지도를 불러오면 **그 지도 좌표계 기준으로 반복 가능한 위치** | README §17.3, 11-10 보고서 |
| Relocalization | 가능 (재생): 같은 장면이면 frame 1 에서 재위치, 장면이 다르면 가짜 재위치 0 | 11-10 보고서 §3–4 |

이동 명령 기반 이동량은 쏠림·초과 이동 때문에 정답이 아니다. 스케일 추정에 쓸 수는 있지만 오차를 그대로 물려받으므로 `estimated` 로만 표시해야 한다.

### 4.2 방법 비교 (현재 하드웨어: 320×240, 약 6–9 fps, HFOV 32°, 촬영 시각 없음, 카메라·IMU 다른 보드)

| 기준 | A. 자연 특징 SLAM (사전 지도 + 재위치) | B. VIO | C. 알려진 구조 정합 | D. 초기 pose + VO 추적 | AprilTag/ArUco |
|---|---|---|---|---|---|
| 정확도 (3×3 m) | 지도 범위 안에서는 반복성 좋음 (재생 잔차 범위의 1–5 %). 미터 정확도 미평가 | 이론상 좋음 | 현장이 대칭이면 모호 | 시간에 따라 drift, 리셋 시 끊김 | 15–20 cm 마커 권장, 합성 거리 오차 3–4 % (10 cm 마커) |
| 구현 난이도 | 낮음–중간 (엔진·지도 저장·재위치 있음). 정렬 절차만 추가 | **높음**: stella_vslam 단안에 IMU 결합 없음, ORB-SLAM3 는 GPL 로 제외됨 | 높음: 바닥 높이 카메라에 보이는 구조 적음 | 낮음 (오늘 구현) | 낮음: `ranging/aruco.py` PnP 있음 |
| 실시간성 | 엔진 1–5 ms/프레임, OK | IMU 5 Hz 로는 불가 | 미정 | OK | OK (마커가 보일 때만) |
| Scale | 사전 지도를 도면에 **한 번** 맞추면 (실측 대응점 ≥2) 고정 가능 | 가능 (이론) | 가능 | 외부 입력 필요 | **직접 m** |
| 초기 위치 모름 | 지도 장면이 보이면 재위치로 해결 | 해결 못 함 | 대칭이면 못 함 | 해결 못 함 | 마커가 보이면 해결 |
| 기존 코드 연동 | 매우 좋음 | 엔진 교체 수준 | 신규 | 좋음 | 좋음 |
| 안정성 (블러·흔들림·끊김) | 지도 밖·회전 중 Lost (11-11 실측). 멈춰서 재위치 필요 | 이론상 가장 강함 | 미정 | 리셋 = 끝 | 멈춰서 보면 강함, 시야 32° 라 마커 배치 필요 |

- **B (VIO) 는 지금 불가능하다.** IMU 와 카메라가 다른 보드이고 공통 시계가 없다. IMU 는 5 Hz 텔레메트리로만 PC 에 온다. 대신 자이로 yaw 를 heading 사전값으로 느슨하게 쓰는 것은 가능하다 (다음 작업).
- **C 는 이 현장에서 약하다.** 카메라가 바닥 가까이 있고 화각이 좁아 벽·경계선이 잘 안 보인다. 정사각형 현장은 4방향 대칭이다. 구조를 일부러 다르게 만들면 사실상 마커에 가까워진다.
- **D 는 오늘 인터페이스로 구현했다.** 그러나 11-11 실기 데이터에서는 3 프레임 만에 지도 리셋으로 끊긴다. 단독으로는 운용 불가.

### 4.3 판단과 권장

- **마커 없는 방식 중 가능성이 있는 것은 A 하나다:** 사전 지도를 로봇 카메라 높이로 실제 이동 경로·주변 각도까지 찍어 두고, 그 SLAM 지도를 현장 도면에 한 번 정렬 (줄자로 잰 위치 ≥2곳에 로봇을 두고 재위치한 SLAM 위치와 대응 → `Sim2.fit`) 한 뒤, 운용 중에는 위치 추정 모드로 재위치한다. 필요한 환경 조건: 질감 있는 정적 배경 (조명·배치 고정), 지도가 경로 양옆 각도까지 덮을 것, 로봇이 회전 후 잠시 멈출 것, 카메라 연속 수신.
- 이 조건은 **아직 실기로 확인되지 않았다** (보행 재생 1쌍, 계속 보행 3 초). 단안 스케일은 정렬로 한 번 고정할 수 있지만, 지도 리셋이나 지도 확장 시 다시 틀어질 수 있다.
- **권장 (단계별):**
  1. 기준값 확보: 현장 경계에 15–20 cm ArUco 마커 몇 개를 두고 기존 `ranging/aruco.py` 로 **절대 위치·스케일의 기준값**을 만든다. 마커를 주 위치원으로 쓰라는 뜻이 아니라, 마커 없는 방식의 오차를 재기 위한 기준이다.
  2. A 방식 실험: 사전 지도 + `Sim2.fit` 정렬 + 재위치를 마커 기준값과 비교한다. 정지 위치 오차와 보행 중 유지율을 잰다.
  3. 판정: A 가 정지 위치 오차·유지율 기준을 넘으면 마커 없이 간다. 못 넘으면 마커를 정지 관측 시 보정용으로 쓴다 (B-04 계획서 원안).
  - 정량 기준 (예: 정지 위치 오차 ≤ 10 cm, Part D 도착 허용 오차 0.10 m 와 같은 값) 은 팀 합의 후 실험 **전에** 고정한다.

---

## 5. Phase 5 — MQTT·파트 간 인터페이스

### 5.1 토픽 조사 결과

- 팀 문서(`interfaces.md` §4, `contracts/`)는 `dogistics/v1/...`, 로봇 브리지·로봇 LAN 브로커 ACL 은 `dogistics/robots/<id>/...` (v1 없음). 11-15 결정으로 브리지 형식 통일. 대시보드(#16)·Part D `process_mqtt.py` 는 이미 브리지 형식이다.
- Part C `ball_bench.py` 는 아직 `dogistics/v1/robots/{id}/detections` (`--mqtt-prefix dogistics` 로 바꿀 수 있음).
- 이번 변경 범위: Part B 토픽만 브리지 형식으로 추가했다. 다른 파트 토픽과 `interfaces.md` §4 표는 바꾸지 않았다 (새 절 §4.1 추가).

### 5.2 Part B 제공 인터페이스 (`nav/service.py: NavigationFoundation`)

| 요청된 이름 | 구현 | 비고 |
|---|---|---|
| `load_blueprint()` | `load_blueprint(dict/str/path)` | 파싱·검증만 |
| `build_occupancy_map()` | `build_occupancy_map(bp)` | 버전 검사, 좌표계 등록 |
| `get_robot_pose()` | `get_robot_pose(robot_id) -> PoseEstimate` | |
| `update_robot_pose()` | `update_robot_pose(SlamObservation / MapPoseObservation)`, `feed_slam_frame(rec)` | 기존 frames.jsonl 형식 그대로 |
| `get_localization_status()` | `get_localization_status(robot_id)` | 정렬 상세, 거부 횟수, 카메라 상태 |
| `publish_robot_pose()` | `publish_robot_pose(robot_id)` | `dogistics/robots/{id}/pose` |
| `update_obstacles()` | `update_obstacles(list, source, ttl_s)`, `handle_detection(msg)` | Part C 검출 |
| (Part D 연동) | `check_navigation(robot_id, request)` | 이동 가능 여부만, 이동 실행 없음 |

### 5.3 데이터 계약 변경

| 계약 | 변경 | 호환성 |
|---|---|---|
| `robot-pose.v1` | 선택 필드 추가: `map_version`, `localization_status`, `confidence`, `alignment`, `timestamp_basis`, `status_reason`. `source` 에 `operator_initial`, `simulated` 추가. `timestamp` 설명 보완 | 필수 필드·기존 값 그대로. 기존 예시 통과. 새 `source` 값을 엄격히 검사하는 외부 소비자는 없음 (확인: 저장소 내 RobotPose 소비 코드 없음) |
| `site-blueprint.v1` | 신규 | Part A 와 형식 합의 필요 |
| `navigation-status.v1` | 신규 (Part D 초안의 `nav/status` 를 구체화) | Part D 와 합의 필요 |

- 관측 종류 구분: `source` (visual_slam / dead_reckoning / operator_initial / simulated / external_reference) + `alignment` (operator_anchor 이면 절대 좌표가 사람 입력 기준) + `timestamp_basis`.
- 도면 수락·거부는 `dogistics/site/blueprint/status` (retain), 격자는 `dogistics/nav/map` (retain) 로 낸다. 두 메시지는 내부 형식이며 스키마로 등록하지 않았다 (대시보드 표시 방식이 정해지면 등록).

### 5.4 공정 엔진 연결

- Part D → `nav/request` → Part B: 지도·위치·경로를 확인하고 `nav/status` 로 `planned` (경로 있음, `execution: not_implemented`) 또는 `failed`/`rejected` + 오류 코드 (`UNLOCALIZED`, `POSE_STALE`, `MAP_MISMATCH`, `GOAL_BLOCKED`, `NO_PATH`, …) 를 돌려준다.
- **로봇은 움직이지 않는다.** 경로 추종 (B-06) 과 Robot Bridge 명령 변환은 다음 단계다. 지금 Part D 가 `planned` 뒤에 `arrived` 를 기다리면 오지 않는다.

---

## 6. Phase 6 — MAPF 확장 구조 (`nav/mapf.py`, 알고리즘 없음)

- 공통 기준: 같은 `NavGrid` 셀, 시간 = 계획 시작 `t0` (UTC) 기준 `dt_s` 단계, 로봇 상태 `RobotNavState` (pose + localization_status + 목표 + 우선순위 + 시간 경로).
- 충돌 모델: 같은 단계에 Chebyshev 거리 `min_sep_cells` 이내 = vertex 충돌, 두 로봇이 셀을 맞바꾸면 edge 충돌. `ReservationTable` 은 (셀, 단계) 예약, 도착 후 목표 셀 점유, edge 충돌 검사를 한다.
- 위치가 `localized`/`degraded` 가 아닌 로봇은 `plannable = False` 다.
- 격자 시간 경로는 추상 계획이다. 쏠림·회전 시간·정지 미끄러짐·위치 오차는 경로 추종기(B-06) 가 맡고, 벗어나면 다시 계획한다. 두 모듈을 분리해 두었다.

---

## 7. 테스트

```powershell
cd services/localization
$env:PYTHONPATH="src"; .venv\Scripts\python -m pytest -q -p no:cacheprovider tests                 # 전체
.venv\Scripts\python -m pytest -q tests/test_nav_foundation.py                                        # 이번 작업
python tests/contract/validate_contracts.py                                                           # 저장소 루트, jsonschema 4.26 + rfc3339-validator
python -m localization.nav build-map config/blueprints/site-demo.v1.json
python -m localization.nav replay-slam data/outputs/slam/slam-20261111T004434Z-live --blueprint config/blueprints/site-demo.v1.json
python -m localization.nav fleet-check
python -m localization.nav demo-loopback
```

| 구분 | 테스트 | 데이터 |
|---|---|---|
| T1 도면 파싱 | 시연 도면, 오류 모아서 보고 (중복 id·현장 밖·겹침·도형), **캔버스 px/왼쪽 위/y 아래 도면 = m 도면과 같은 격자** | 합성 |
| T2 격자 | 셀 종류·팽창 거리, 장애물 이동·keep_out 다각형 반영, 동적 장애물 TTL, 저장·불러오기·수정 감지, 버전 규칙, 경로 선분이 통행 셀만 지남 | 합성 |
| T3 좌표 변환 | 도면 ↔ map 왕복·각도 부호, camera → base → slam 체인, Sim2 앵커·피팅 (스케일 복원, 거울 거부, 퇴화 거부) | 합성 |
| T4 위치 인터페이스 | 정렬 없음 → unlocalized, 운영자 위치 = assumed_initial (기본 비활성), 스케일 없음 → heading 만, 스케일 있음 → 1 단위 전진 = 0.5 m, degraded·데드레코닝, **실기 11-11 SLAM 출력 재생** (data 없으면 skip), **SlamRun 라이브 훅 (가짜 엔진)** | 합성 + 재생 |
| T5 MQTT | 루프백 브로커: retain 도면 → 격자, 가짜 Part D 가 pose·nav status 수신, 미위치 로봇 null, Part C doll → 장애물 → 지도 재발행, 잘못된 JSON 무시. 생성 메시지 5가지 상태의 **계약 스키마 검증** | 합성 |
| T6 실패 처리 | 카메라 끊김, SLAM 결과 끊김 (stale → lost), 늦은 관측·역순 관측 거부, SLAM Lost·지도 리셋, 도면 버전 불일치·현장 크기 변경, nav 요청 실패 코드 | 합성 |
| 기타 | fleet 설정 (복사된 식별자·비밀번호·안전 키 거부), MAPF 충돌·예약 | 합성 |

**결과 (2026-11-17, Windows 호스트 `.venv`, Python 3.12):**

| 실행 | 결과 |
|---|---|
| 작업 전 기준선 `pytest tests` | 138 passed, 1 skipped |
| 작업 후 `pytest tests` | **166 passed, 2 skipped** (신규 28 통과. 추가 skip 1 = jsonschema 미설치로 계약 적합성 테스트 skip) |
| 계약 적합성 테스트 (jsonschema 4.26 별도 venv) | T5·T6 6 passed (pose 5개 상태, nav status, blueprint 스키마 통과) |
| `validate_contracts.py` (CI 와 같은 고정 버전) | 13 / 13 PASS |
| `.github/scripts/check_structure.py` | 3 errors — **작업 전과 같음** (`services/dashboard/` 에 Dockerfile·src·compose 서비스 없음, PR #16 에서 생긴 기존 문제) |
| 재생: 11-11 실기 SLAM (1,101 프레임) | 정렬 없음 → unlocalized 1,101. 테스트용 앵커 + 스케일 → localized 3 → 지도 리셋 → lost |
| 재생: 11-10 LIVE (11,147 프레임, 거의 정지) | 테스트용 앵커 + 스케일 → localized 11,141 (위치 범위 ±4 cm, 테스트 스케일 기준) |

**실제 로봇·카메라·MQTT 브로커 테스트는 하지 않았다** (오늘 범위가 아니고, PC 에 Docker 데몬과 mosquitto 가 실행 중이지 않았다). Docker `test` 스테이지 빌드도 같은 이유로 돌리지 못했다 (Dockerfile 에 `config/` 복사를 추가했다).

## 8. 남은 문제 (우선순위)

1. **스케일·정렬 절차 (B-04 핵심):** 사전 지도를 현장 도면에 맞추는 실측 대응점 절차 (`Sim2.fit` 입력 도구) 와 ArUco 기준값 실험 설계. 판정 기준을 먼저 고정.
2. **카메라 네트워크:** 02–04 카메라 SSID·IP 확인 (읽기 전용), STA 전환 가능 여부 확인, 순차 접속 전환 시간 측정.
3. **메인보드 Wi-Fi E1 분리 실험 (E1-0 / E1-S / E1-G):** 실기 주행·보행 SLAM 재개의 전제.
4. **Part A·D 형식 합의:** `site-blueprint.v1` (특히 캔버스 좌표계 선언), `navigation-status.v1`, `planned` 이후 흐름.
5. **실제 브로커 시험:** `python -m localization.nav serve-mqtt --host <LAN IP> --secrets` 로 1884 리스너 + 새 ACL 확인.
6. 로봇별 MQTT 계정 생성 (`make_mqtt_secrets` 확장), 로봇별 카메라 보정, 로봇별 초음파 보정 (안전 기능은 별도 리뷰).
7. 자이로 yaw 를 heading 사전값으로 결합 (텔레메트리 5 Hz, 시각 정렬 방법 필요).
8. 경로 계획 고도화 (B-05: 방향·회전 비용, 쏠림 여유) → 경로 추종 (B-06) → MAPF (B-08).

이번 작업에서 하지 않은 것 (지시 범위 밖): 이동 제어·안전 기능 재검증·변경, 초음파 제한 변경, 판대기 접근 예외, 개체별 이동 보정, 협동 밀기·견인, MAPF 알고리즘, 강화학습.

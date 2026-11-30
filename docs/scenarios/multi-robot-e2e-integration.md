# 다중 로봇 End-to-End 통합: 연결 현황, 구현, 검증 수준

- 작성자: 이규혁
- 작성일: 2026-11-30
- 앞 문서: `docs/scenarios/hopper-coop-architecture.md` (호퍼 판단 로직), `docs/scenarios/hopper-alignment-alternatives.md`
- 검증 수준 표기: **CODE** 코드 있음 · **UNIT** 단위 테스트 · **INTEGRATION** 실제 서비스끼리 연결 · **SIMULATION** 전체 흐름 시뮬레이션 · **REAL_SENSOR** 실제 카메라·센서 · **REAL_ROBOT** 실물 주행 · **END_TO_END** 실물 전체 임무

---

## 0. 핵심 질문에 대한 답

> **"지금 MechDog 2대를 켜면 각자 SLAM으로 위치를 추정하고, 지도를 공유하고, 목적지까지 자율 이동하고, 호퍼 작업에서 협업할 수 있는가?"**

**코드 경로는 처음부터 끝까지 연결됐다. 그러나 실물에서는 아직 "할 수 있다"고 말할 수 없다.** 가장 큰 이유는 카메라 무선이다.

| 단계 | 코드 경로 | 지금 실물에서 |
|---|---|---|
| ① 두 로봇이 각자 SLAM | 로봇마다 엔진 컨테이너 + `SlamFeed`(관련 파일 `nav/slam_pose.py`). 카메라는 중계 서버를 거침 | **안 됨.** 엔진 2~4개 동시 실행은 녹화 영상으로 확인했다. 하지만 지금 핫스팟으로 들어오는 영상이 1호기 1.4~3.9장/초, 2호기 0.1~0.9장/초다. SLAM이 가정하는 약 8장/초에 크게 못 미친다 |
| ② 지도 공유 | 로봇 주행 노드(`nav/live_fleet.py`)가 위치와 초음파 관측을 공유 지도(`world_model.py`)로 보낸다 | 실제 초음파 값이 지도 칸으로 바뀌는 것은 확인했다(REAL_SENSOR). 실물 위치로 지도를 합치는 것은 미검증이다 |
| ③ 목적지까지 자율 이동 | `nav/request` → A*(공유 지도 + 다른 로봇을 장애물로) → `PathFollower` → MQTT 명령 → `nav/status` | 시뮬레이션만 했다(SIMULATION). 실물 위치는 자이로 추측항법, SLAM, 마커, 초음파 벽 보정이다. SLAM이 없으면 추측항법만 남아 3번 이동하면 멈춘다 |
| ④ 호퍼 협업 | 코디네이터 P7 단계: 역할 배정 → 두 로봇 이동 → `task` 토픽 → `hopper_run`(관찰자 포함) | 시뮬레이션만 했다. 호퍼 진입 실물 시험은 19회차까지이고, 관찰자 협동 진입은 실물에서 아직 안 했다 |

**실물로 가려면 꼭 풀어야 할 것 (Critical Path)**
1. **카메라 무선 (최우선)**
   - 11-25에 PC가 카메라 AP에 직접 붙었을 때는 9.6장/초가 나왔다. 지금 PC 노트북 무선(MediaTek MT7925)의 모바일 핫스팟에서는 0.1~3.9장/초이고, 시간에 따라 크게 흔들린다.
   - 품질 설정을 바꿔도 같았다. 그래서 대역폭이 아니라 링크 품질 문제로 판단한다.
   - **해결 제안**: 사무실 공유기(또는 2.4 GHz AP 하나)에 SSID `HiwonderESP` / 비밀번호 `hiwonder`를 추가한다. 카메라가 그 AP에 붙고, PC는 유선으로 받는다. 펌웨어 수정은 필요 없다. 카메라 4대도 같은 방식이다.
2. **SLAM 사전 지도**
   - 11-17 분석에 따르면 돌면서 새 지도를 만드는 방식은 구조적으로 실패한다(Lost).
   - 로봇마다 미리 걸어서 지도를 만들고(`--map-out`), 위치 추정 전용(`--localize-only`)으로 쓴 뒤, Sim2로 지도에 맞춰야 한다(`slam_pose align`).
3. **각 로봇의 시작 위치**
   - 대시보드 지도에 `robot_start`가 있어야 한다. 시작 위치를 지어내지 않고, 없으면 주행 노드가 시작을 거부한다.
   - 실행 뒤에는 SLAM과 마커가 위치를 바로잡는다.
4. **2호기 보정**: 카메라 보정과 서보 오프셋이 1호기 값을 복사한 상태다.

---

## A. 기존 구현 감사 (연결별)

| 연결 | 코드 위치 | 상태 (이번 작업 전 → 후) |
|---|---|---|
| Camera → SLAM | `slam/frames.LiveFeed` → `camera/mjpeg.LiveMjpegSource` | 전: 카메라에 직접 연결해서 한 명만 쓸 수 있었다(ESP32는 손님 1명). **후**: 카메라 중계 서버(`camera/relay.py`)를 거친다. SLAM·호퍼·관찰자가 같은 카메라를 동시에 쓴다(REAL_SENSOR) |
| SLAM → Localization | `SlamFeed._on_frame` → `nav.feed_slam_frame` → `LocalizationManager` | 로봇별로 분리돼 있었다(CODE/UNIT). 엔진은 한 세션만 받는다. **후**: 로봇마다 컨테이너를 띄워 해결(INTEGRATION, 녹화 영상) |
| Localization → Shared Map | 전: 실제 `pose`나 `nav/observation`을 내보내는 곳이 없었다(시뮬레이터 `VirtualRobot`만 있음) | **후**: `LiveRobot`이 이동할 때마다 위치와 초음파 관측(`real_sonar`)을 내보낸다(INTEGRATION) |
| Sonar → 지도 | 전: 없었다(시뮬레이터 레이캐스트만 있음) | **후**: `sonar_cells`. 3갈래 광선으로 빈 칸을 찍고, 메아리 지점을 장애물로 찍는다. 원뿔 각도는 가정값(REAL_SENSOR로 값 변환까지 확인) |
| Shared Map → A* | `planning_view`는 시뮬레이터에서만 쓰였다 | **후**: `LiveRobot.knowledge_state` = 공유 지도 + 자기 관측 + 다른 로봇 몸(반경 16 cm)(INTEGRATION) |
| A* → PathFollower → MQTT | `PathFollower`, `MechDogMqttLink`. 한 대 실물 경로는 원래 있었다(`twin`, `open_loop`) | **후**: `nav/request`를 받아 실행하고 `nav/status`(moving/arrived/failed)를 보낸다. 공유 지도가 바뀌어 경로가 막히면 다시 계획한다(INTEGRATION, 모의 이동) |
| MQTT 결과 → 다음 판단 | `executor.py:328-340`(거절·초음파 멈춤 → 다시 계획) | 그대로 재사용 |
| IMU yaw → 방향 | `open_loop.dead_reckon`(명령 결과의 자이로 yaw) | 그대로 재사용(실물 주행 노드의 위치 추정기) |
| 위치 불확실 → 정지 | `check_pose`, `LocConfig` stale 1 s / lost 5 s | **추가**: SLAM·마커 보정 없이 추측항법만으로 3번 이동하면 위치를 주지 않는다 → 움직이지 않음(`GuardedPose`) |
| Coordinator → Navigation | 전: 코디네이터가 가짜 로봇에 직접 FORWARD/TURN을 보냈고, 위치는 `dogistics/sim/...`이었다 | **후**: `process_live.py`는 `nav/request`만 보내고 실제 `pose`를 받는다. 로봇에 직접 명령하지 않아서 명령 주체가 둘이 되지 않는다 |
| Coordinator → Hopper | 전: 호퍼는 목적지 목록에만 있었다 | **후**: P7-01~05 단계(역할 배정 → 이동 → `task` → 결과). 실패하면 관리자에게 알리고, 같은 동작을 반복하지 않는다 |
| Spotter → 협동 관측 | `hopper_spotter` + `hopper_local`(이전 작업) | 그대로. 카메라는 중계 서버를 거친다 |
| 결과 → Dashboard | `process/state`(roles 포함)를 보낸다. `app.js`는 단계·상태만 표시한다 | 그대로. roles나 호퍼 단계 표시는 남은 일 |
| 다중 로봇 충돌 | 전: MAPF는 자료구조만 있었고, 다른 로봇을 장애물로 보지 않았다 | **후**: 다른 로봇의 최신 위치를 몸 크기 장애물로 본다. 예약(Reservation)·교차 우선순위는 미구현 |
| MARL | `marl/`, QMIX | 시뮬레이터 전용이고 실제 제어 경로와 연결돼 있지 않다. 이번에 학습하지 않았다 |

**중복되거나 잘못 결합된 것**
- 코디네이터(`process_mqtt`)와 로봇 주행 코드가 각자 로봇에 동작 명령을 보낼 수 있었다 → 실물 모드에서는 명령 주체를 주행 노드 하나로 정했다.
- 카메라를 여러 프로그램이 각자 열었다 → 중계 서버로 하나로 모았다.

---

## B. 통합 구조

```text
  ESP32-S3 카메라 01..04 ──(핫스팟 / 권장: 공유기 SSID HiwonderESP)──▶ 카메라 중계 서버 camera/relay.py :8180
                                                                     (로봇별 연결 1개, 최신 사진만, MAC→IP 재탐색)
        │ http://127.0.0.1:8180/<robot>/stream                         │
        ▼                                                              ▼
  SLAM 엔진 컨테이너 (로봇마다, 7100 / 7102 / 7103 / 7104)          hopper_run / hopper_spotter (작업 때)
        │ SlamFeed (로봇별 프로세스 또는 순서대로 생성)
        ▼
  위치 추정기 (로봇별) DeadReckoningPose = 자이로 추측항법 + SLAM 위치 + AprilTag 확인 + 초음파 벽 보정
        │                                          ▲ MotionResult (자이로 yaw, 초음파)
        ▼                                          │
  LiveRobot (로봇별, nav/live_fleet.py) ── PathFollower ── MechDogMqttLink ──MQTT──▶ MechDog (Arduino 0.4.3-a4,
        │  pose / nav/observation(초음파) / nav/status / task/status                  초음파 정지·E-STOP 그대로)
        ▼
  WorldModelNode + SharedWorldModel (map 좌표계, 2D 칸, 충돌·출처 관리) ──▶ dogistics/nav/world ──▶ 각 LiveRobot A*
        ▲
        │ nav/request, task                  ▲ pose, nav/status, task/status
  코디네이터 process_live.LiveEngine (process_flow 상태 머신 + P7 호퍼 단계)
        ▲ site/blueprint (hoppers[], robot_starts[]), site/order start          ▼ process/state (roles)
  대시보드 (지도 편집·적용, 음성/버튼 '작업 시작')  ◀──────────────────────────────┘

  Task controller: hopper = hopper_run (hopper_local 판단 + 관찰자 협동). cargo = 미구현 (거절됨, 성공 처리 안 함)
```

---

## C. 이번 코드 변경

| 항목 | 파일 | 내용 |
|---|---|---|
| 카메라 관리 | `localization/camera/relay.py` (신규), `camera/latest.py` | 로봇별 연결 1개와 최신 사진 버퍼, 소비자 여러 명, `/status`(fps, 간격 P50/P95, 사진 나이, 재연결, IP), 끊기면 MAC으로 다시 찾음. `resolve_camera`는 `DG_CAMERA_RELAY`가 있으면 중계 주소를 돌려준다 |
| 다중 SLAM | 코드 수정 없음 + `fleet_up.py` (신규) | 로봇마다 엔진 컨테이너(포트 7100 + n). 엔진 자체가 세션 1개만 받기 때문 |
| 실물 주행 + 공유 지도 | `localization/nav/live_fleet.py` (신규) | `LiveRobot`(`VirtualRobot` 상속): 실제 위치, 초음파 관측, `nav/request` 실행, 다른 로봇 회피, 막히면 다시 계획, `task` 토픽. `LiveFleet.build`는 로봇 수와 상관없이 같은 코드 |
| 호퍼 작업 연결 | `hopper_run.main(argv, link=None)` | 주행 노드의 링크를 그대로 받는다(같은 로봇에 연결 2개를 만들지 않음) |
| 코디네이터 | `coordinator/sim/process_flow.py`, `site_link.py`, `process_live.py` (신규) | P7 호퍼 단계 5개, `hopper_site`(출발점·관찰 위치를 호퍼 기준 상대 위치로 계산하고 지도 밖이면 거부), 호퍼만 있는 지도는 호퍼 임무, 실물 모드 엔진 |
| 실행 | `localization/fleet_up.py` (신규) | 중계 서버 → 엔진 → 주행 노드 → 코디네이터를 한 명령으로 띄운다. 기본은 계획만 출력, `--confirm-motion`이 있어야 실행 |

**바꾸지 않은 것**: Arduino 펌웨어(보행, 초음파 정지, E-STOP), SLAM 엔진, `SharedWorldModel`, `PathFollower`, 메시지 계약(오류 코드도 기존 목록만 사용), 대시보드.

---

## D. 테스트 결과

| 구분 | 결과 | 수준 |
|---|---|---|
| localization 전체 | **535 통과** (새 테스트: 주행 노드 7, 전체 흐름 2) | UNIT / INTEGRATION |
| camera-bridge | 13 통과 | UNIT |
| 코디네이터 `site_link` | 7 통과 (호퍼 위치 계산, 지도 밖 거부, 호퍼 임무) | UNIT |
| 상태 머신 시나리오 (`process_flow.py check`) | **14/14** (기존 11 + hopper, hopper_only, hopper_fail) | SIMULATION |
| 대시보드 | 31 통과 | UNIT |
| **주행 노드 통합** (`test_nav_live_fleet.py`) | 실제 공유 지도, A*, PathFollower, 메시지로 목적지 도착. 초음파 관측이 공유 지도에 반영됨. 다른 로봇을 피해 돌아감. 추측항법만이면 정지. 작업 토픽 처리. **3대·4대도 같은 코드로 도착** | INTEGRATION (이동·위치는 모의) |
| **전체 흐름** (`test_e2e_hopper_mission.py`, 격리 브로커 127.0.0.1:18832) | 지도 적용 → 작업 시작 → 코디네이터 P0~P7 → 역할 배정 → 두 로봇이 각자 A*로 관찰 위치·출발점 도착 → 호퍼 작업(결과는 모의) → 완료. **1.2×1.8 m 크기 지도와 3.0×2.7 m 지도 모두 통과** | SIMULATION (실제 MQTT, 실제 코드, 이동·위치·호퍼 결과는 모의) |
| 카메라 성능 (실물, 정지) | 아래 표 | REAL_SENSOR |
| SLAM 동시 실행 | 엔진 1·2·4개 동시, 녹화된 실물 영상 278장 | INTEGRATION (녹화) |
| 초음파 → 지도 칸 | 실제 원격 측정(1호기 약 53 cm, 2호기 약 32 cm) → 장애물 3칸, 빈 칸 14~26칸 | REAL_SENSOR |
| 실물 주행, 실물 협동 호퍼 | **하지 않음** | — |

**전체 흐름 시험에서 찾아 고친 설계 결함**
- 3.0×2.7 m 지도 가장자리 호퍼에서는 축 위 1.05 m 뒤 관찰 위치가 지도 밖이었다. 관찰 로봇이 도착하지 못하고 관리자 알림으로 끝났다.
- 고친 방법: 관찰 위치를 1.05 → 0.95 → 0.90 m 순서로 시도한다. 모두 밖이면 이동을 시작하기 전에 이유를 담아 관리자에게 알린다.

### 카메라 (실물, 로봇 정지, 11-30 오후)

| 측정 | 1호기 | 2호기 |
|---|---|---|
| 요청마다 새 연결 (40 s) | 장당 1.30 s (P95 2.94 s) | 장당 2.54 s (P95 4.96 s), 실패 1 |
| 연결 유지 (40 s, 두 대 동시) | 3.94장/초, 간격 P50 0.25 s / P95 0.67 s | 0.86장/초, 간격 P50 1.16 s / P95 1.69 s |
| 연결 유지, 혼자 (20 s, 1시간 뒤) | 1.42장/초 | 0.17장/초 (간격 P50 5.7 s) |
| 두 대 동시 (20 s, 1시간 뒤) | 2.75장/초 | **0장, 재연결 6번** |
| 중계 서버 경유 (30 s) | 원본 3.43장/초 → 소비자 2명 각각 3.21장/초 | 30 s에 4장 |
| 사진 크기 / JPEG 해독 | 11.2 KB / 0.15 ms | 11.3 KB / 0.15 ms |
| 카메라 HTTP `/status` 응답 | 0.58 s | 3.7 s |
| 참고: 11-25 카메라 AP 직접 연결 | 9.6장/초 | — |

- **해석**
  - 해독(0.15 ms)과 SLAM 처리(약 5 ms)는 병목이 아니다.
  - 병목은 카메라 → PC 무선이다. 같은 장소에서도 시간에 따라 3배 넘게 흔들리고, 2호기는 거의 끊긴다.
  - JPEG 품질을 낮춰도 1호기 속도는 같았다.
- **영상을 MQTT로 보내는 것**: 병목은 MQTT 앞 구간이라 빨라지지 않는다. 결과(관측, 위치)만 MQTT로 보내는 지금 구조가 맞다.

### SLAM 동시 실행 (실제 엔진, 녹화된 MechDog B 영상 278장, 실시간 속도)

| 엔진 수 | 추적 성공 (278장 중) | 엔진 처리 시간 중앙값 | 엔진당 CPU | 엔진당 메모리 |
|---|---|---|---|---|
| 1 | 168 (Lost 106) | 4.9 ms | — | — |
| 2 | 269 / 272 | 5.2 / 5.3 ms | 9~11% | 79~136 MiB |
| 4 | 276 / 273 / 274 / 203 (Lost 74) | 4.1~5.0 ms | 9~10% | 73~142 MiB |

- 추적 성공 수는 실행마다 다르다. 초기화 시점에 따라 달라지기 때문이다(엔진 1개일 때가 오히려 Lost가 많았다).
- PC 연산은 4대까지 여유가 있다. 다만 실물 영상 속도에서는 검증하지 않았다.

---

## E. 실행 가이드 (한 문서, 한 명령)

1. **네트워크**
   - 권장: 공유기에 2.4 GHz SSID `HiwonderESP` / `hiwonder`(WPA2)를 추가한다.
   - 지금 방식: PC 모바일 핫스팟(같은 SSID, 2.4 GHz, WPA2).
   - MQTT 브로커 172.30.1.70:1885가 동작 중인지 확인한다.
2. **로봇 켜기**: 두 로봇을 충전하고 켠다. 배터리 전압은 원격 측정에 안 나오니 충전 상태를 직접 확인한다.
3. **카메라 확인 (움직임 없음)**
   ```
   cd services/localization
   PYTHONPATH=src python -m localization.camera.relay --robots mechdog-01,mechdog-02
   ```
   `/status`에서 fps를 본다. SLAM을 쓰려면 로봇마다 5장/초 이상이 필요하다.
4. **지도**
   - 대시보드 지도 편집에서 호퍼(위치, 방향 = 로봇이 지나가는 방향)와 각 로봇의 `robot_start`를 넣고 "현재 지도로 적용"을 누른다.
   - 같은 지도 JSON을 `--blueprint`로 쓴다.
5. **SLAM (선택, 사전 지도가 있을 때)**
   - 로봇마다 `slam-run live --map-out <robot>.msg`로 지도를 만든다(걸으면서).
   - 그다음 `nav.slam_pose align`으로 정렬 파일을 만든다.
6. **실행 (한 명령)**
   ```
   PYTHONPATH=src python -m localization.fleet_up --host 172.30.1.70 --port 1885 \
       --robots mechdog-01,mechdog-02 --blueprint <지도.json> \
       [--slam mechdog-01=m1.msg,m1.align.json --slam mechdog-02=m2.msg,m2.align.json] --confirm-motion
   ```
   `--confirm-motion` 없이 실행하면 계획만 출력한다.
7. **임무**: 대시보드에서 "작업 시작"(버튼 또는 음성)을 누른다.
   - 코디네이터가 P7 단계를 진행하고 역할을 배정한다.
   - 두 로봇이 각자 이동한 뒤 작업 로봇이 호퍼 작업을 수행한다.
8. **확인**
   - `dogistics/process/state`(대시보드 단계 막대, roles), 로봇별 `nav/status`와 `task/status`를 본다.
   - 실행 기록: `services/localization/data/outputs/hopper_run/<시각>/`, `services/coordinator/sim/data/process_live/`
9. **비상**
   - 대시보드 정지(E-STOP 전송)를 누르거나 Ctrl+C(주행 노드가 STOP을 보냄)를 누른다.
   - 펌웨어 초음파 정지는 항상 켜져 있다.
10. **전체 흐름 시험 다시 돌리기 (로봇 없이)**
    ```
    docker run -d --name dg-e2e-broker -p 127.0.0.1:18832:1883 -v <conf>:/mosquitto/config/mosquitto.conf eclipse-mosquitto:2
    DG_E2E_BROKER=127.0.0.1:18832 python -m pytest tests/test_e2e_hopper_mission.py
    ```
    conf: `listener 1883 0.0.0.0` / `allow_anonymous true`. 로봇 브로커 1885는 절대 쓰지 않는다.

---

## F. 프로젝트 완성 관점의 잔여 작업

| 기능 | 현재 상태 | 통합 상태 | 검증 수준 | 남은 작업 |
|---|---|---|---|---|
| 단일 로봇 SLAM | 엔진, 사전 지도, 위치 추정 전용 | `SlamFeed` → 위치 추정 | INTEGRATION(녹화), 실물 Lost 분석 있음 | 영상 속도 확보 후 실물 위치 추정 확인 |
| 2대 동시 SLAM | 엔진 컨테이너 로봇별 | `fleet_up`에서 띄움 | INTEGRATION(녹화, 2·4대 동시) | 실물 영상 속도(카메라 무선) |
| 4대 확장 | 같은 코드(포트 7100 + n, 중계 서버, `LiveFleet`) | 주행·코디네이터는 로봇 수와 무관 | 엔진: INTEGRATION 4대. 주행: INTEGRATION 4대(모의) | 카메라 4대 무선 대역, 실물 3·4호기 펌웨어·보정 |
| 초음파 지도 반영 | `sonar_cells` → `local-observation.v1` | 주행 노드 → 공유 지도 | REAL_SENSOR(변환), INTEGRATION(합치기, 모의 위치) | 원뿔 각도·거리 실측, 실물 위치로 합치기 |
| Shared Map | `SharedWorldModel` 실물 경로 연결 | 주행 노드 안 | INTEGRATION | 대시보드 표시(`nav/world`), 실물 다중 관측 |
| 자율 경로 계획 | A* + 다른 로봇 몸 + 다시 계획 | `nav/request` 실행 | INTEGRATION / SIMULATION | 실물 주행(REAL_ROBOT), 예약·교차 우선순위 |
| Coordinator | P0~P7, 실물 모드(`nav/request`, `task`) | 대시보드 지도·지시와 연결 | SIMULATION(14 시나리오 + 전체 흐름) | 실물 실행, 대시보드 roles·호퍼 단계 표시, 실물에서 토공·자재 단계 |
| 호퍼 협업 | `hopper_local` + `hopper_spotter` + P7 | 작업 토픽으로 코디네이터와 연결 | UNIT/SIMULATION. 실물은 19회차까지 단독 | 실물 협동 진입, 작동 확인 센서 |
| 박스 운반 확장 | `RelativeObservation`(작업 좌표계 cargo), task 토픽 일반화 | 핸들러 없음 → 거절(성공 처리 안 함) | CODE | 운반 동작·안전 조건 설계 |
| End-to-End 시연 | 모든 연결 코드 있음 | `fleet_up` 한 명령 | **SIMULATION만** | 위 Critical Path 1~4 |

### Critical Path (순서)
1. **카메라 무선**: 공유기 SSID 추가를 권장한다. 로봇마다 5장/초 이상 나오는지 relay `/status`로 확인한다.
2. **로봇별 SLAM 사전 지도와 정렬 → 정지·짧은 이동에서 위치 확인**: 실물 위치가 나와야 주행 노드가 움직인다.
3. **`robot_start` 포함 지도로 `fleet_up --confirm-motion` → 한 대씩 `nav/request` 실물 주행**
4. **두 대 실물 주행 (서로 피하기)**
5. **호퍼 임무 실물**: 2호기 보정(카메라·서보) 뒤 진행한다.
6. **배터리 전압 원격 측정, 작동 확인 센서**

### 4대로 확장할 때
- **코드**
  - 바꿀 것이 거의 없다. `--robots` 목록과 `robots.json`(카메라 MAC, 보정)만 채운다.
  - 엔진 포트는 7103·7104가 자동으로 정해진다.
  - 주행 노드, 공유 지도, 코디네이터는 로봇 수와 상관없다(모의 4대 시험 통과).
- **자원**
  - PC: SLAM 엔진 4개는 CPU 약 40%(엔진당 약 10%), 메모리 약 0.5 GiB로 여유가 있다(녹화 영상 기준).
  - 카메라 무선: 4대 × 약 11 KB × 8장/초 ≈ 2.8 Mbit/s. 공유기 2.4 GHz로 충분하다. 노트북 핫스팟은 지금 2대도 부족하다.
- **미완료**
  - 교차로·좁은 통로 예약(`ReservationTable` 미사용)
  - 3·4호기 펌웨어·보정
  - 4대 실물 카메라 부하 시험

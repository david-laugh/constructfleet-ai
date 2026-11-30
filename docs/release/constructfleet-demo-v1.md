# ConstructFleet AI — Final Release v1: 진행 보고서 (1차)

- 작성자: 이규혁
- 작성일: 2026-12-01
- 브랜치: `release-constructfleet-demo-v1`
  - `release/constructfleet-demo-v1`은 만들 수 없었습니다. 로컬과 원격에 이미 `release` 브랜치가 있어서 Git이 `release/…` 이름을 허용하지 않습니다.
- 이 문서는 **1차 진행 보고**입니다. 지시서 R1–R12 중 완료한 것, 부분 완료한 것, 아직 하지 않은 것을 검증 수준별로 나눕니다.
  - 실물 로봇 두 대는 12-01 06시 무렵 배터리 방전으로 꺼졌습니다. 그래서 REAL_* 수준의 시험은 이번에 하지 않았습니다.

## 1. 이번에 한 작업

| 항목 | 결과 | 검증 수준 |
|---|---|---|
| 진행 중이던 병합(`release` → feature 브랜치) 정리 | `server.py` 충돌 하나를 양쪽 코드를 모두 살려 해결하고 병합을 마쳤습니다(`d1c823b`). 대시보드 테스트 36개 통과 | UNIT |
| 릴리즈 브랜치 | `release-constructfleet-demo-v1` 생성 | CODE |
| 프로젝트명 | README 제목과 개요, 대시보드 `/`·`/mission` 제목과 머리글, Compose 프로젝트 이름(`constructfleet-ai`), 새 마커 출력물, 이 보고서 | CODE / UNIT |
| 이름 유지(Legacy Alias) | MQTT `dogistics/...`, Python 패키지, `data/` 경로, 펌웨어 설정, SLAM 엔진 이미지 이름 | — |
| `firmware/examples/` | `.gitignore`에 추가했습니다. 원래 추적 중인 파일이 **0개**였으므로 Git 인덱스는 바뀌지 않았고, 작업 파일도 지우지 않았습니다 | CODE |
| **AprilTag 출력 파일** (R4) | 고정 마커 12개(ID 10–21, 120 mm)와 블레이드 마커 3개(ID 30–32, 50 mm)를 만들었습니다. A4 PDF, 개별 SVG·PNG, 목록 파일, 배치도(PDF/SVG), 시연맵 배치 파일(측정 전 `planned`), 블레이드 부착 가이드(PDF), 한국어 인쇄·설치·측정 가이드를 포함합니다 | UNIT (실제 인쇄물 검출은 미시험) |
| 마커 검증 도구 | 파일을 다시 읽어 검출하는 자동 테스트(`test_release_markers.py`, 3개 통과)와 실제 카메라로 확인하는 `release_markers check-live` | UNIT |
| Bridge↔AI 메시지 계약 | `contracts/schemas/bridge-ai-envelope.v1` 스키마와 예시. 계약 검증기에서 17/17 통과 | UNIT |
| Bridge 행동 게이트 | `nav/bridge_gate.py`. 원격 AI가 낸 행동 제안 가운데 다음을 거부합니다(테스트 3개 통과): 오래된 것, 중복, 순서가 뒤바뀐 것, 지도 버전이 다른 것, FSM 단계가 다른 것, 제어권이 없는 것, AI 연결이 끊긴 상태의 것, 위치가 오래됐거나 불확실하거나 다른 위치에서 계산된 것. STOP은 항상 허용합니다 | UNIT |

### 마커 크기 근거 (시뮬레이션)

실제 위치 추정기와 1호기 렌즈 모델로 정면 단일 마커를 계산했습니다.

| 크기 | 고정점이 통과하는 거리 | 위치 표준편차 |
|---|---|---|
| 84 mm | 약 0.6 m | 0.6 m에서 8.7 cm |
| 120 mm | 약 1.0 m | 1.0 m에서 11.7 cm |

- 2.2 m 거리에서도 30 px로 검출됩니다.
- 실제 인쇄물을 ESP32-S3 카메라로 검출하는 시험은 **아직 하지 않았습니다.**


## 1-2. 2차 작업 (분산 실행 · Docker · YOLO · 대시보드 탭)

| 항목 | 결과 | 검증 수준 |
|---|---|---|
| Bridge↔AI 연결 (`localization/remote/`) | AI 쪽 게이트웨이와 Bridge 쪽 업링크를 구현했습니다. 통신은 WSS 하나로 하고, Bearer 토큰으로 인증합니다. 연결된 구성 요소는 아래 4줄입니다 | INTEGRATION (프로세스 안 종단 간 테스트 4개 + 컨테이너 연기 시험) |
| 　카메라 | JPEG를 다시 압축하지 않고 그대로 보냅니다. 로봇마다 최신 프레임 하나만 유지하고 누락은 셉니다. AI 쪽은 기존 카메라 중계와 같은 형식(`/<rid>/stream`, `/status`)으로 다시 제공하므로 SLAM·AprilTag 코드는 바꾸지 않았습니다. 바이트가 그대로 전달되는 것을 테스트로 확인했습니다 | |
| 　MQTT | 허용 목록에 있는 토픽만 정해진 한 방향으로 중계합니다. 로봇 명령 토픽은 AI에서 Bridge로 STOP과 EMERGENCY_STOP만 보낼 수 있고, 이동 명령이 전달되지 않는 것을 테스트로 확인했습니다 | |
| 　이동 | AI 쪽 원격 구동기가 MAPPO 행동을 제안하면, Bridge가 게이트를 거쳐 실제 명령을 내리고 결과를 돌려줍니다. FSM 단계나 지도가 다르거나 위치가 없으면 거부되는 것을 테스트했습니다 | |
| 　연결 끊김 | 최근에 움직인 로봇에만 STOP을 보냅니다 | |
| `live_fleet --remote-exec` | 지정한 로봇은 Bridge를 거쳐서만 움직입니다. 주행 정책과 미션 코드는 바꾸지 않았고, Bridge 게이트용으로 위치를 초당 5회 MQTT에 게시합니다 | UNIT / INTEGRATION |
| Docker Compose | `deploy/bridge/compose.yaml`(MQTT, 카메라 중계, AI 링크, FSM)과 `deploy/ai/compose.yaml`(Caddy TLS 443, 게이트웨이, SLAM ×4, ai-fleet, YOLO 프로파일 2종, 대시보드). 상태 검사, 재시작 정책, 자원 제한, 로그 회전, 볼륨, `.env` 예시 포함 | `compose config` 통과, AI 이미지 빌드 성공 |
| 컨테이너 연기 시험 | 게이트웨이 컨테이너와 호스트 업링크가 연결되고, 잘못된 토큰은 HTTP 403으로 거부됩니다. 로컬 Docker 왕복 지연 p50 1.4 ms | INTEGRATION (**인터넷 구간 아님**) |
| 브로커 권한 목록 | PC 사용자에게 `process/state`, `site/order`, `task`, `mission/#`, `runs/#`를 허용했습니다. 로봇 사용자는 그대로입니다 | CODE |
| YOLO 워커 (`perception/src/yolo26/worker.py`) | 학습한 6클래스 모델을 쓰고, 결과를 `object-detection.v1`로 보냅니다. `map_position`은 null로 둡니다. 메트릭을 제공하고, 공유/로봇별 비교용 벤치마크 모드가 있습니다 | REAL_SENSOR 녹화 프레임 벤치마크 |
| YOLO 배치 결정 | RTX 5060 Ti에서 4대 × 9 fps를 처리했을 때 결과는 아래와 같습니다. **로봇별 워커를 기본값으로 정했습니다** | 측정 |
| 대시보드 상단 탭 | Mission Control / World Map / Cameras & Perception(영상과 YOLO 박스) / Robots / AI Infrastructure / Runs & Logs. 지원 엔드포인트 `/api/infra`와 `/cam/<rid>/stream`(영상을 바이트 그대로 전달) | UNIT (테스트 2개) + 실제 서버 HTTP 확인. **브라우저 화면은 확인하지 못함** (확장 미연결) |

YOLO 배치 측정값:

| 형태 | 처리 fps | 누락 프레임 | GPU 메모리 |
|---|---|---|---|
| 로봇별 워커 4개 | 36.0 | 0 | 230 MB |
| 공유 워커 1개 | 32.4 | 72 | 95 MB |

아직 측정하거나 시험하지 않은 것:
- 실제 인터넷 왕복 지연과 지터, 443 외부 접속, Caddy 인증서 발급, 카메라 4대 동시 업링크 대역폭
- SLAM과 YOLO를 동시에 돌릴 때의 자원 경합
- YOLO 워커 컨테이너 이미지 빌드
- 컨테이너 CPU/RAM/GPU 수집 (docker socket 또는 cAdvisor 필요)
- 실물 로봇 동작 전체

## 2. 기존 코드 감사 결과 (요약)

| 영역 | 현재 구조 (실제 진입점) | 목표 구조 | 바꿔야 할 연결 | 재사용 파일 |
|---|---|---|---|---|
| 작업 순서(FSM) | `services/coordinator/sim/process_flow.py`의 `Engine`(P0–P7, 상태 핸들러 `s_<state>`)을 `python process_flow.py`로 실행합니다. Docker 이미지에는 들어 있지 않습니다(빈 컨테이너) | Bridge에서 실행 | 실물 실행은 `process_live.py`의 `LiveEngine`인데 **호퍼(P7)만 지원**합니다. 다른 작업은 시뮬레이션뿐입니다 | process_flow, process_live, site_link |
| 역할 배정 | 위치 기반으로 동적 배정합니다. 관찰 로봇은 관찰 지점에서 가장 가까운 로봇, 작업 로봇은 작업물에서 가장 가까운 로봇입니다(`s_P4_04a`, `s_P4_05`, `s_P7_02`) | 그대로 사용 | 역할 이름은 spotter와 laborer 둘뿐입니다. `make_world`는 mechdog-01..04를 고정 위치로 가정합니다 | process_flow |
| 로봇↔PC | MQTT `dogistics/robots/<id>/{command,telemetry,status,command_result}`. 하트비트는 command 토픽의 HEARTBEAT 동작입니다(PC가 0.2 s마다 보냄). 펌웨어는 하트비트가 **1.5 s** 끊기면 정지하고, 명령 TTL은 **1 s**, 초음파 정지는 15 cm입니다 | 그대로 사용 (Bridge 쪽) | 없음 | firmware `dg_*`, `robot/mqtt_link.py` |
| 카메라 | `localization.camera.relay`(:8180, MJPEG, 카메라마다 업스트림 1개, `/status`) | Bridge | AI 서버로 보내는 업링크가 **없습니다** | camera/relay.py |
| SLAM | stella_vslam 엔진 컨테이너를 로봇마다 하나씩 띄웁니다(`dogistics-slam-engine:dev`, 7100+n). `fleet_up.py`가 실행합니다 | AI 서버 | 프레임을 받는 입구가 로컬 HTTP 스트림입니다. 원격에서 받으려면 프레임 분배기가 필요합니다 | slam_engine, slam/session.py |
| 위치·공유 지도 | `nav/live_fleet.py`에서 관측 경로, AprilTag 위치 융합, SharedWorldModel, LivePolicy(MAPPO+A*), 미션 실행을 **한 프로세스**로 돌립니다 | 계산은 AI 서버, 명령은 Bridge | 이 프로세스를 AI 쪽(위치·지도·정책)과 Bridge 쪽(제어권·게이트·명령)으로 나눠야 합니다. 이번에 계약과 게이트를 만들었습니다 | live_fleet, live_exec, live_policy, mission_live |
| 인식 | **추론 서비스가 없습니다**(학습 코드만 있음). 모델 4개의 클래스는 ball, doll, robot, material, cone, box입니다(`models/README.txt`, `common.py:21`, 모델 파일 내부 메타데이터 일치). **blade와 hopper 클래스는 없습니다** | AI 서버 YOLO 워커 | 추론 워커를 새로 만들어야 합니다 | perception/models, src/yolo26 |
| 대시보드 | `dashboard.server`(:8095, `/`, `/mission`, `/ws`, `/api/*`). Docker 설정이 없습니다 | AI 서버 | 상단 탭으로 묶기, 카메라·인프라 탭 추가 | dashboard |
| Docker | 루트 `compose.yaml`에서 실제로 동작하는 것은 MQTT뿐이고, 앱 서비스 5개는 빈 컨테이너입니다 | Bridge용·AI 서버용 Compose 분리 | 실제 진입점으로 다시 구성해야 합니다 | compose.yaml, infra/mqtt |
| 브로커 권한 목록 | `infra/mqtt/acl.robot-lan`이 `process/state`, `site/order`, `robots/+/task*`를 허용하지 않습니다 | 수정 필요 | 인증 브로커를 쓰면 코디네이터 토픽이 거부됩니다 | infra/mqtt |

## 3. 원격 분산 실행에서 확인한 제약

- **펌웨어 하트비트(1.5 s)와 명령 TTL(1 s)은 Bridge가 맡아야 합니다.**
  - 하트비트와 실제 명령은 현장 Bridge의 `mqtt_link`가 보냅니다.
  - 그래서 인터넷이 끊겨도 로봇은 펌웨어 자체 규칙으로 멈추고, Bridge는 STOP을 직접 보낼 수 있습니다.
- **원격 MAPPO는 한 동작 단위로만 씁니다.** MAPPO 동작 하나는 약 1.1–2.2 s짜리 이동입니다.
  - AI의 제안은 수신 시점부터 1 s(`ttl_ms`)만 유효하게 하고, 그 동작 전후로 Bridge가 위치를 다시 확인합니다.
  - 인터넷 왕복 지연(RTT)이 이 시간에 가까우면 이동이 자주 막히고 주행이 불안정해집니다. **RTT 측정이 필요하고, 아직 측정하지 않았습니다.**
- 호퍼 진입과 운반 정렬 같은 정밀 작업은 지금처럼 **현장에서 직접 제어**하는 것(`hopper_run`, 로컬 카메라)을 권장합니다. 원격 왕복 지연 때문입니다.

## 4. 포트 구성 (계획, 아직 설치하지 않음)

| 위치 | 포트 | 공개 범위 |
|---|---|---|
| 집 AI 서버 게이트웨이 | TCP 443 (HTTPS/WSS, TLS 필수, Bridge 토큰 인증) | 인터넷 공개. 공유기에서 포트포워딩 필요 |
| SLAM(7100–7103), YOLO, MAPPO, 대시보드(8095) | 내부 | Docker 내부망 또는 127.0.0.1. 외부 공개 금지 |
| 현장 MQTT | 1883/1885 | 현장 Wi-Fi 안에서만. 인터넷 공개 금지 |

- **CGNAT 확인:** 공유기의 WAN IP와 `curl ifconfig.me` 결과를 비교합니다. 두 값이 다르면 CGNAT이라 포트포워딩이 안 되므로, WireGuard VPN이나 터널을 대안으로 씁니다.

## 5. 남은 작업 (R1–R12)

| 단계 | 상태 | 다음 할 일 |
|---|---|---|
| R1 | 대부분 완료 | 전체 테스트 기준선 기록(아래 7절) |
| R2 Docker | **완료** (Compose 2개, 이미지 빌드, 연기 시험) | 시연장 실기 배포 |
| R3 Network | **구현 완료** (게이트웨이, 업링크, 재연결, 최신 프레임 유지, RTT 메트릭) | 실제 인터넷 RTT 측정, 443 외부 접속 |
| R4 AprilTag | **완료**(실제 인쇄물 검출 시험은 남음) | 인쇄, 설치, 실측 등록, `check-live` |
| R5 SLAM | 정합 파일 생성 도구 완료(12-01) | 전체 시연맵 지도 만들기와 정합(로봇 충전 후) |
| R6 공유 지도 | 기존 기능 있음 | 4대 실물 관측 검증 |
| R7 인식 | **워커 구현과 GPU 비교 완료** | 카메라 4대 실시간 실행, 물체 월드 위치 추정(미구현) |
| R8 주행 | 원격 제안 경로 연결 완료 (`--remote-exec`) | 실물 시험 |
| R9 FSM | 감사만 완료 | Bridge에서 FSM 실행 연결. 실물 모드는 호퍼만 가능 |
| R10 대시보드 | **상단 탭과 카메라·인프라 페이지 완료** | 컨테이너 자원 수집, 브라우저 화면 확인 |
| R11 / R12 | 미착수 | — |

## 6. 지금은 할 수 없는 것 / 하면 안 되는 것

- **YOLO로 블레이드나 호퍼를 찾을 수 없습니다.** 해당 클래스가 모델에 없습니다. 블레이드는 마커 30–32로, 호퍼는 마커 0·6–9로 찾습니다.
- 블레이드 장착, 토공, 운반 작업은 실물 구동 기구와 검증 수단이 없습니다. 지금은 Mock으로만 동작하며, 성공으로 표시하지 않습니다.
- 4대 운반 시뮬레이션 테스트 2건 실패(12-01 분석):
  - 일을 마친 로봇이 운반 통로를 막는데, 미션 계층에는 길을 비켜 주게 하는 기능이 없습니다.
  - 출발 위치를 조금만 흔들어도 10회 중 4회 실패하는 불안정한 시나리오입니다.
  - 범용 시스템의 제한사항으로 남겨 둡니다.

## 7. 회귀 테스트

- localization: 581개 통과, 2개 실패(6절의 운반 시나리오), 2개 건너뜀 (2차 작업 후)
- dashboard: 38개 통과
- contracts: 17/17 통과
- 새로 추가한 테스트: 마커 3개, 게이트 3개, 원격 연결 종단 간 4개, 대시보드 탭 2개

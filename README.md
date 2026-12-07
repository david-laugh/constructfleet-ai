# ConstructFleet AI

**Physical AI 기반 다중 4족 로봇 협동 시스템: 축소 건설현장 적용 검토**

> 이전 프로젝트명은 **Dogistics**입니다. 호환성을 위해 MQTT 토픽(`dogistics/...`), Python 패키지, 데이터 경로, 펌웨어 설정에는 예전 이름이 그대로 남아 있습니다.
> 최종 코드 기준 브랜치는 `feature/constructfleet-final`이고, 실물 시연은 2026-12-03에 했습니다.

## 목차

1. [프로젝트 개요](#1-프로젝트-개요)
2. [구성과 준비](#2-구성과-준비)
3. [설치](#3-설치)
4. [실행 및 준비](#4-실행-및-준비)
5. [문제 해결](#5-문제-해결)
6. [실험 결과와 한계](#6-실험-결과와-한계)
7. [담당](#7-담당)

---

## 1. 프로젝트 개요

Hiwonder MechDog 4대가 약 2.4 × 2.7 m 크기의 축소 건설현장에서 다음 작업을 나눠 맡습니다.

- 자기 위치 추정
- 충돌을 피하는 이동
- 호퍼에서 재료 받기
- 박스 협동 운반

이 프로젝트는 건설 자동화 제품이 아닙니다. **다중 로봇 협동 시스템을 설계하고 실제 하드웨어에서 어디까지 동작하는지 검토하는 것**이 목적입니다.

### 설계 원칙

| 원칙 | 구현 |
|---|---|
| 상위 공정과 하위 행동의 분리 | 규칙 기반 공정 상태머신(P0–P7, 51개 상태)이 작업 순서와 전이 조건을 정합니다. 주행 계층은 위치, 공유 지도, 경로를 맡습니다 |
| 의사결정과 물리 제어의 분리 | 중앙 AI 서버는 **행동 제안**만 보냅니다. 실제 로봇 명령은 현장 Bridge의 게이트를 통과해야 나갑니다. 펌웨어는 초음파 정지, 하트비트 감시, 비상정지를 자체 처리합니다 |
| 알고리즘 경로 계획 + 학습 정책 | A\*가 기준 경로와 복구를 맡고, MAPPO가 다중 로봇 상황에서 행동을 고르는 하이브리드 제어기를 씁니다 |
| 운영자 정의 의존성 줄이기 | 처음에는 자율 탐색과 공동 지도 생성을 목표로 했습니다. 최종 구현은 **도면 기반 지도 + AprilTag 위치 추정**입니다. 자율 탐색은 초기 시험 후 범위에서 제외했습니다([6.2](#62-구현-상태)) |

### 세 가지 협동

이 분류는 프로젝트에서 정한 설계 개념이며, 학계의 일반적인 분류가 아닙니다.

| 협동 | 설계 목표 | 실제 구현 범위 |
|---|---|---|
| 정보 공유 (Information Sharing) | 로봇별 부분 관측과 위치를 공유 월드 모델에 통합 | 로봇별 초음파 관측과 위치를 하나의 점유 격자에 융합합니다. 다른 로봇이 본 장애물로 경로가 바뀌는 것은 **시뮬레이션에서만** 확인했습니다 |
| 인지 협동 (Cooperative Perception) | 다른 로봇의 관측으로 작업 로봇의 사각지대 보완 | 호퍼 작업에서 스포터 로봇이 작업 로봇의 좌우 오차를 관측해 힌트로 줍니다. 범용 관측 기반 폐루프는 구현하지 않았습니다 |
| 물리 협동 (Physical Cooperation) | 한 대로 못 하는 작업을 여러 대가 함께 수행 | 공정 엔진이 자재 크기별 로봇 수, 대형, 운반 순서를 계산합니다. 실물에서는 박스 2대 동시 밀기에 성공했지만, 박스 뒤 자리 잡기는 사람이 도왔습니다 |

### 시스템 구조

```text
[현장 Bridge 노트북]                                     [Central AI Server]
 로봇 MQTT 브로커 (호기별 계정, ACL)                       ai-fleet: AprilTag(+SLAM) 위치 융합, 공유 월드 모델,
 카메라 중계 (JPEG 그대로 전달)  ───── WSS 443 (TLS) ────▶          MAPPO + A* 하이브리드, 경로 추종
 업링크 + 행동 게이트 (ActionGate) ◀──── 행동 제안 ─────   YOLO 워커 (로봇별), 대시보드 + AI Copilot (Gemini)
 코디네이터 FSM (P0–P7), 호퍼 제어기                        ※ AI → 로봇 직접 명령은 STOP / E-STOP만 허용
        │ MQTT (현장 Wi-Fi)
 MechDog ×4: 메인보드 Arduino 브리지 0.4.x (20 ms 제어, 초음파 15 cm 정지, 하트비트 1.5 s, E-STOP)
             카메라 ESP32-S3 (320×240 MJPEG)
```

이동 명령은 **AI 제안 → 게이트웨이 → TLS → Bridge 게이트 → 로봇 MQTT**의 한 경로로만 나갑니다. 게이트는 다음 제안을 거부합니다.

- 오래된 제안, 중복 제안
- 지도 버전이나 FSM 단계가 맞지 않는 제안
- 위치가 없거나 오래된 로봇에 대한 제안

---

## 2. 구성과 준비

### 하드웨어

| 구성 | 사양 / 수량 | 비고 |
|---|---|---|
| 로봇 | Hiwonder MechDog ×4 (`mechdog-01` ~ `04`) | 메인보드 ESP32(보행, 초음파, QMI8658 IMU), 카메라 ESP32-S3 비전 모듈 |
| 현장 Bridge | 노트북 1대 (Windows 또는 Linux) | 로봇과 같은 Wi-Fi에 연결합니다. MQTT 브로커, 카메라 중계, 업링크, FSM을 실행합니다 |
| Central AI Server | NVIDIA GPU PC 1대 | 12-01 측정은 RTX 5060 Ti 16 GB로 했습니다. CPU만으로도 실행되지만 YOLO 처리 속도가 낮아집니다 |
| 네트워크 | 현장 Wi-Fi AP 1대 | 맵 옆에 둡니다. 거리가 멀면 카메라 fps가 떨어집니다([5장](#5-문제-해결)) |
| 위치 마커 | AprilTag tag36h11 | 벽 마커 ID 10–21 (120 mm), 블레이드 마커 ID 30–32 (50 mm), 호퍼 마커 ID 0, 6–9 |
| 작업 기구 | 호퍼(무동력), 블레이드, 자재, 박스 | 호퍼 구조와 높이 규칙: [Part A 보고서 3.4](docs/reports/member-01/2026-12-04-part-a-dashboard-voice-final-result-report.md) |

### 소프트웨어 구성

| 경로 | 역할 |
|---|---|
| [`services/localization`](services/localization/) | 위치 추정(AprilTag, SLAM), 공유 월드 모델, A\*/MAPPO 주행, 안전 검사, 카메라 중계, Bridge↔AI 원격 링크(`remote/`), 가상 로봇(`sim_site`) |
| [`services/coordinator/sim`](services/coordinator/sim/) | 공정 상태머신. `process_flow.py`는 시뮬레이션용이고, `process_live.py`는 실물/리허설에서 Bridge 쪽에서 실행합니다 |
| [`services/dashboard`](services/dashboard/) | 관제 화면, 음성/텍스트 AI Copilot, 도면 입력과 Gemini 목적지 계획, 실행 기록 |
| [`services/perception`](services/perception/) | YOLO 학습 코드와 추론 워커(`src/yolo26/worker.py`) |
| [`firmware/mechdog/arduino_bridge`](firmware/mechdog/arduino_bridge/) | MechDog 메인보드 운영 펌웨어 (Arduino, C++) |
| [`firmware/esp32s3_camera`](firmware/esp32s3_camera/) | 카메라 펌웨어 재빌드 (프레임 수 제한, 현장 Wi-Fi 설정) |
| [`deploy/`](deploy/) | Bridge용과 AI 서버용 Docker Compose, 시뮬레이션 리허설 스크립트 |
| [`contracts/`](contracts/) | 서비스 간 메시지 JSON Schema |
| [`docs/reports/`](docs/reports/) | 파트별 작업 보고서와 최종 결과보고서 |

### 현장 준비

1. **현장 지도:** 기본 시연맵은 `services/localization/config/blueprints/constructfleet-demo-site-v1.json`과 대시보드 `services/dashboard/dashboard/site.json`(2.44 × 2.74 m)입니다. 현장을 바꾸면 대시보드 지도 편집기에서 다시 만듭니다.
2. **마커:** [`services/localization/markers/constructfleet-demo-site-v1/`](services/localization/markers/constructfleet-demo-site-v1/)의 PDF를 **100 % 배율**로 인쇄합니다. 배치도대로 벽에 붙이고, 로봇 대기 자리는 마커 정면 0.6 ~ 0.7 m에 둡니다. 위치 추정은 이 거리에서만 신뢰할 수 있습니다([6.1](#61-검증-결과)).
3. **카메라 장착값:** `services/localization/config/apriltag/robots.yaml`에 로봇별 카메라 장착각과 위치를 넣습니다. 렌즈 보정은 1호기 값만 실측이고, 2–4호기는 이 값을 빌려 씁니다.
4. **포트:** AI 서버는 TCP 443만 외부에 공개합니다. 로봇 MQTT(1885), 대시보드(8095), SLAM, YOLO 포트는 인터넷에 공개하지 않습니다. 전체 표는 [`deploy/README.md`](deploy/README.md) 1절에 있습니다.

---

## 3. 설치

### 3.1 공통 요구 사항

| 항목 | 버전 |
|---|---|
| Python | 3.12 (Windows 11, `python:3.12-slim`에서 확인) |
| Docker | Docker Engine + Compose v2 (Windows는 Docker Desktop) |
| Arduino IDE | 2.x, esp32 core 2.0.17 (메인보드 펌웨어) |
| 브라우저 | Chrome (음성 입력은 Web Speech API를 사용) |

### 3.2 소스와 Python 환경

```bash
git clone https://github.com/david-laugh/dogistics-multi-mechdog-delivery.git constructfleet
cd constructfleet

# 서비스별 가상환경 (리허설 스크립트는 services/localization/.venv를 사용합니다)
python -m venv services/localization/.venv
services/localization/.venv/Scripts/python -m pip install -r services/localization/requirements-dev.txt
services/localization/.venv/Scripts/python -m pip install -r services/localization/requirements-marl.txt \
    --index-url https://download.pytorch.org/whl/cpu          # MAPPO 정책 실행용 (CPU torch)

python -m venv services/dashboard/.venv
services/dashboard/.venv/Scripts/python -m pip install -r services/dashboard/requirements.txt
```

Linux에서는 `Scripts/python` 대신 `bin/python`을 씁니다.

### 3.3 Git에 없는 파일

용량이나 보안 때문에 다음 파일은 저장소에 없습니다. 팀 외부 저장소에서 받아 아래 경로에 둡니다.

| 파일 | 위치 | 용도 |
|---|---|---|
| YOLO 가중치 `yolo26n_6cls_box.pt` | `services/perception/models/` | YOLO 워커 |
| MAPPO 체크포인트 (`mappo-train.v2_mappo_seed2/final.pt`) | `services/localization/data/outputs/nav/marl/` | 하이브리드 주행 (`CF_NAV_CHECKPOINT`) |
| SLAM 사전 지도 | `services/localization/data/slam_maps/` | SLAM 보조 위치 추정 (선택) |
| `.env` (AI 서버, Bridge) | `deploy/ai/.env`, `deploy/bridge/.env` | `.env.example`을 복사해서 채웁니다 |
| 브로커 계정 | `infra/mqtt/secrets/passwd` | 로봇별 MQTT 계정. `python -m localization.robot mqtt-secrets`로 만듭니다 |
| Gemini API 키 | `services/dashboard/data/secrets/gemini.json` 또는 `GEMINI_API_KEY` | AI Copilot, 도면 분석 |
| 펌웨어 비밀 설정 | `firmware/mechdog/arduino_bridge/dg_arduino_bridge/secrets.h` | Wi-Fi, 브로커 주소, `robot_id` |

### 3.4 Docker 이미지

```bash
# SLAM 엔진 (stella_vslam). AI 서버 Compose와 fleet_up.py가 이 이름을 씁니다
docker build -t dogistics-slam-engine:dev services/localization/slam_engine

# AI 서버 이미지 (localization, dashboard, YOLO 워커)
docker compose -f deploy/ai/compose.yaml --env-file deploy/ai/.env build

# Bridge 이미지
docker compose -f deploy/bridge/compose.yaml --env-file deploy/bridge/.env build
```

- YOLO 워커 이미지(`Dockerfile.worker`)는 CUDA 베이스라 수 GB입니다. 컨테이너 빌드는 시험하지 않았습니다.
- 12-01 측정은 호스트에서 `python -m yolo26.worker`로 실행한 결과입니다.

### 3.5 펌웨어

**메인보드 (Arduino 브리지 0.4.4-a4)**

1. `secrets.example.h`를 `secrets.h`로 복사하고 Wi-Fi, 브로커 URI와 계정, `robot_id`를 넣습니다.
2. Arduino IDE에서 `dg_arduino_bridge/`를 엽니다. 보드는 **ESP32 Dev Module**을 고르고 업로드합니다.
3. 자세한 보드 설정과 사전 확인은 [`firmware/mechdog/arduino_bridge/README.md`](firmware/mechdog/arduino_bridge/README.md)에 있습니다.

> ⚠ Arduino 펌웨어를 업로드하면 MicroPython과 **저장된 서보 오프셋이 지워집니다.** 업로드 전에 현재 오프셋을 읽어서 기록하세요.

**카메라 (ESP32-S3)**

순정 이미지와 같은 구성으로 다시 빌드합니다. 절차는 [`firmware/esp32s3_camera/README.md`](firmware/esp32s3_camera/README.md)에 있습니다.

---

## 4. 실행 및 준비

### 4.1 시뮬레이션 리허설 (로봇 없이)

실제 Bridge와 AI 서버를 띄우고 가상 MechDog 4대를 붙입니다. 가상 로봇에는 실측 속도, 쏠림, 초음파 정지가 반영되어 있습니다. 처음 설치를 확인할 때 이 방법을 권장합니다.

```bash
python deploy/sim/run_sim.py            # AI 서버(Docker) + Bridge + 가상 로봇 4대 + FSM 시작
#  → 브라우저에서 http://127.0.0.1:8095 접속
#  → 시뮬레이션 지도가 적용된 상태에서 "작업 시작" 실행, P1-05b 단계에서 "승인"
bash deploy/sim/rehearse_once.sh run1   # (선택) 같은 과정을 자동으로 1회 실행
python deploy/sim/run_sim.py --stop     # 종료
```

로그는 `services/localization/data/outputs/sim_day2/`에 남습니다.

### 4.2 실물 운영

**사전 점검 (매번)**

- [ ] 배터리 충전. 대시보드 로봇 카드가 노랑(7.0–7.4 V) 이하이면 교체합니다
- [ ] 카메라 전원을 재시작합니다. 오래 켜 두면 fps가 떨어집니다
- [ ] Bridge 노트북의 Wi-Fi IP를 확인합니다. 바뀌었으면 `.env`의 `MQTT_LAN_BIND`와 펌웨어 `secrets.h`의 브로커 주소를 바꿉니다
- [ ] 로봇을 마커 정면 대기 자리에 둡니다. 자이로 보정 동안 로봇을 움직이지 않습니다
- [ ] 비상정지 수단을 확인합니다. 대시보드 정지 버튼(Space)과 로봇 전원 스위치

**1) Central AI Server**

```bash
cp deploy/ai/.env.example deploy/ai/.env           # 토큰, 지도, 로봇 목록, 체크포인트 경로 입력
docker compose -f deploy/ai/compose.yaml -f deploy/ai/compose.live.yaml --env-file deploy/ai/.env \
    up -d ai-gateway ai-tls-proxy ai-fleet dashboard slam-mechdog-01 slam-mechdog-02 slam-mechdog-03 slam-mechdog-04
docker compose -f deploy/ai/compose.yaml --env-file deploy/ai/.env --profile yolo-per-robot up -d   # (선택) YOLO
```

443 포트포워딩, CGNAT 확인, TLS 인증서 설정은 [`deploy/README.md`](deploy/README.md) 2절을 따릅니다.

**2) 현장 Bridge**

```bash
cp deploy/bridge/.env.example deploy/bridge/.env   # CF_AI_URL, CF_BRIDGE_TOKEN(AI 서버와 같은 값), 로봇 목록
docker compose -f deploy/bridge/compose.yaml --env-file deploy/bridge/.env --profile fsm up -d
```

Windows 노트북에서는 Docker의 host 네트워크로 카메라 mDNS를 찾기 어렵습니다. 그래서 카메라 중계와 업링크는 직접 실행합니다([`deploy/README.md`](deploy/README.md) 3절). 상태는 `http://127.0.0.1:8190/`에서 확인합니다(연결, 왕복 지연, 수락/거부 수).

**3) 대시보드에서 작업**

1. `http://127.0.0.1:8095`에 접속합니다. 다른 PC에서는 SSH 터널이나 443 basic auth로 접속합니다.
2. **Robots** 탭에서 4대가 모두 연결되어 있는지 확인합니다. **World Map**에서 위치가 `localized`인지 확인합니다.
3. **지도 입력:** 도면(PNG/JPG/SVG)을 올립니다.
4. "작업 시작"을 실행합니다. 버튼이나 Copilot 음성으로 할 수 있습니다.
   - 시작하면 Gemini가 목적지 후보를 내고, 서버가 검사해 목적지를 확정합니다.
   - 확정된 지도는 공정 엔진에 적용됩니다.
5. P1-05b에서 "승인"을 실행합니다. 이후 공정은 FSM이 진행합니다.
6. **정지:** 다음 방법은 모두 Gemini를 거치지 않고 바로 실행됩니다.
   - Space 키 또는 상단 정지 버튼
   - "멈춰" 같은 정지 계열 음성
   - 재개는 '실행' 확인을 거칩니다.
7. 실행 기록은 **Runs & Logs** 탭에서 보고, JSON/CSV로 내보낼 수 있습니다.

### 4.3 시험 실행

```bash
services/localization/.venv/Scripts/python -m pytest -q services/localization/tests   # 위치·주행·안전·원격 링크
cd services/dashboard && .venv/Scripts/python -m pytest -q tests                      # 대시보드, Copilot, 도면 계획
cd services/coordinator/sim && python process_cases.py                                # 상태 전이 (P0–P6)
cd services/coordinator/sim && python process_flow.py check                           # 공정 시나리오
python tests/contract/validate_contracts.py                                           # 메시지 계약 (tests/contract/requirements.txt 필요)
```

---

## 5. 문제 해결

| 증상 | 원인 | 조치 |
|---|---|---|
| 로봇이 MQTT에 붙지 않음 | Bridge PC의 IP 변경(DHCP), 계정이나 ACL 불일치 | IP를 확인하고 `MQTT_LAN_BIND`, `secrets.h`를 수정합니다. 또는 DHCP 예약을 합니다. 브로커 로그에서 거부 사유를 확인합니다 |
| 카메라 수신이 0 ~ 4 fps | 카메라 장시간 가동, AP와의 거리 | 카메라 전원을 재시작하고 AP를 맵 옆에 둡니다. 12-03에는 이렇게 해서 8.8 ~ 8.9 fps로 회복했습니다 |
| 위치가 `lost` 또는 마커 보정이 거부됨 | 마커가 멀거나(>0.8 m) 비스듬함, 걷는 중 프레임 사용, 카메라 장착각 오차 | 로봇을 마커 정면 0.6 ~ 0.7 m로 옮기고 멈춘 상태에서 다시 확인합니다. `robots.yaml` 장착값을 확인합니다 |
| 출발 전 이동 거부 ("gyro") | 서 있는데 자이로가 2°/s 넘게 회전으로 읽음 | 로봇을 내려놓고 움직이지 않은 상태로 전원을 재시작해 자이로를 다시 보정합니다 |
| AI 제안이 전부 거부됨 | 위치가 오래됨, 지도 버전이나 FSM 단계 불일치, AI 링크 끊김 | Bridge 상태 페이지(`:8190`)에서 거부 사유를 보고, 대시보드에서 지도를 다시 적용합니다 |
| 로봇이 한쪽으로 크게 쏠림 | 개체별 보행 편차(1 m당 0.10 ~ 0.45 m), 다리 결함 | 경로 복귀 추종이 짧은 구간마다 바로잡습니다. 쏠림이 0.4 m/m를 넘는 개체는 스포터(정지 관측)로 씁니다 |
| 벽 앞에서 멈추거나 박스에 붙지 못함 | 펌웨어 초음파 15 cm 정지는 끌 수 없음 | 목표를 벽에서 0.32 m 이상 떨어뜨립니다. 근접 작업은 공정 엔진의 대열 이동을 씁니다 |
| Copilot이 "명령 아님"으로 답하거나 LLM 오류 | API 키 없음, 무료 한도(429), 혼잡(503) | 키를 확인합니다. 정지는 LLM 없이 처리되므로 영향이 없습니다. 도면 분석이 실패하면 작업이 시작되지 않습니다 |
| 업로드 후 다리 자세가 틀어짐 | Arduino 업로드로 서보 오프셋이 지워짐 | 업로드 전에 기록한 오프셋을 다시 저장합니다 |
| 대시보드가 다른 PC에서 열림 | 대시보드 자체에는 로그인이 없음 | `CF_DASHBOARD_BIND=127.0.0.1`을 유지하고 8095를 포트포워딩하지 않습니다 |

더 자세한 장애 기록은 [Part B 최종 결과보고서 4장](docs/reports/member-04/2026-12-04-part-b-navigation-localization-final-result-report.md)에 있습니다.

---

## 6. 실험 결과와 한계

결과의 검증 환경을 아래처럼 구분해 표기합니다.

| 표기 | 의미 |
|---|---|
| **SIM** | PC 시뮬레이션 |
| **MOCK** | 가짜 구동이나 가짜 인식 |
| **REAL** | 실물 하드웨어 |
| **INTERNAL** | 시스템이 스스로 낸 추정값 |
| **EXTERNAL** | 줄자 등 독립된 기준으로 잰 값 |

수치는 모두 기존 시험 기록에서 가져왔습니다.

### 6.1 검증 결과

| 영역 | 시험 | 결과 | 환경 |
|---|---|---|---|
| 공정 상태머신 | 상태별 전이 조건 (P7 추가 **전 46개 상태**) | 94/94 통과. P7 5개 상태는 상태별 전이 시험을 하지 않았습니다 | SIM |
| | 공정 시나리오 (정상, 재작업, 비상정지, 로봇 이탈, 배터리 부족 등) | 11/11 (11-18), 시연장 배치 반영 후 14/14 (12-02) | SIM |
| | 이동 오차 조건 (1 m당 12–20 cm) 50회 / 블레이드 대형 200회 | 50/50 관리자 알림 없이 완료 / 공 빠짐 1회 | SIM |
| 경로 계획 | A\* vs QMIX · COMA · MAPPO (3 seed, 75만 step, 평가 지도 30개) | 모든 시나리오에서 A\*가 가장 높았습니다. MAPPO > QMIX > COMA 순이고, COMA는 "항상 STOP"으로 수렴했습니다 | SIM |
| | 몸체 모델 통일 (같은 조건 143회) | 충돌 22 → **0**, 안전 거부 3,152 → **10**, 재계획 2,513 → **48**. 경로 계획 성공률은 0.85 → **0.34**로 낮아졌습니다. 실행하면 닿을 경로를 처음부터 거부하기 때문입니다 | SIM |
| | MAPPO+A\* 하이브리드 (9개 시나리오 × 30회, 안전 계층 포함) | 로봇 도착률 0.84–0.87 (A\* 0.82, MAPPO 0.77–0.83), 미션 성공률 0.72–0.77 (A\* 0.74), 충돌 0–1건 | SIM |
| | 통신 지연 3 s, 로봇 4대 | 충돌 0건 (A\* 20건, MAPPO 14건). 대신 도착률이 0.41–0.46으로 떨어졌습니다 | SIM |
| 객체 인식 | FOMO vs YOLO26n (같은 시험 사진 90장, 4클래스) | F1 0.64 → 0.97 | 녹화 사진 |
| | 최종 6클래스 모델 4종 (시험 323장, 정답 630개) | F1 0.958–0.966. 차이 ±0.008은 seed 차이 수준입니다. **YOLO26n 박스, conf 0.40**을 배치했습니다 | 녹화 사진 |
| | 로봇별 워커 4개 (RTX 5060 Ti, 4대 × 9 fps 녹화 프레임) | 36.0 fps, 누락 0, 추론 p50 9.3 ms | REAL 프레임 |
| 위치 추정 | 단안 SLAM, 실물 회전 중 새 지도 생성 | 약 8° 회전에서 추적이 무너졌습니다(Lost). 스케일도 없습니다 → 보조로만 사용 | REAL |
| | AprilTag 모의 924자세 (10 cm 마커) | 위치 오차 중앙값 0.57 cm, p95 4.21 cm | SIM |
| | 카메라 장착값 실측 후 대조 (마커 99 cm) | 1호기 1.6 cm / 1.0°, 2호기 최대 8.6 cm (빌린 렌즈 보정값) | EXTERNAL |
| | 12-03 시연 당일 4대 정지 위치 | 4대 모두 `localized`, 표준편차 3.2–5.7 cm | INTERNAL |
| | 12-03 2대 이동 (0.2–0.25 m 직선) | 목표 대비 줄자 실측 차이 2.2 / 3.2 cm | EXTERNAL |
| 통신·펌웨어 | Arduino 브리지, 660 s, Wi-Fi 강제 끊김 2회 | 송신 5.000 Hz, 유실 0, **20 ms 제어 Tick 최대 20.089 ms**, Wi-Fi 복구 약 3.3 s / MQTT 복구 약 7.5 s | REAL |
| | 같은 조건 MicroPython | 송신 4.76 Hz, **메인 루프 간격 최대 165 ms**. 측정 대상이 Tick과 달라 직접 비교하지 않습니다. 기준 미달로 Arduino로 전환했습니다 | REAL |
| | MicroPython 통신 장애 원인 분리 | 텔레메트리를 보내면 7/7 끊김, 끄면 2/2 통과. 관련성은 보였지만 근본 원인은 확정하지 못했습니다 | REAL |
| | PC → 로봇 명령 왕복 (핫스팟, 명령 330개) | 누락 0, p50 약 93 ms / p95 약 236 ms | REAL |
| | Bridge ↔ AI 왕복 | 같은 PC에서 p50 2.2 ms / p95 45 ms. **실제 인터넷 구간은 측정하지 않았습니다** | SIM / 로컬 |
| AI Copilot | 음성 정지 (실제 마이크 13회) | 말하기 시작부터 정지 **전송**까지 0.76 s. 로봇이 실제로 멈추기까지의 시간은 측정하지 않았습니다 | REAL (전송까지) |
| | 규칙에 없는 문장의 LLM 해석 (11월 인터페이스) | 6/6 정답, 0.8–1.7 s | REAL API |
| | 최종 Copilot과 도면 → 목적지 계획 | 단위 시험 19개 통과. 도면 분석 성공률이나 목적지 검증 통과율은 정량 시험하지 않았습니다 | UNIT |
| 통합 | 실제 Bridge·AI 서버 + 가상 로봇 4대 리허설 (run 8) | 상태 전이 71회, 관리자 개입 0, 게이트 제안 1,438건 중 거부 4건 | SIM |
| | 12-03 실물 연속 시연 (1회, 하나의 프로세스, 연속 촬영) | 4대 위치 확정 → 하이브리드 이동 → 호퍼 진입·작동·퇴장(4호기, 3호기 스포터) → 박스 2대 동시 밀기. **배터리 부족, 벽 끼임, 박스 뒤 자리 잡기는 사람이 도왔습니다** | REAL |

**평가 기준 참고**

- 객체 인식 F1은 **예측 박스 중심이 같은 클래스 정답 박스 안에 있으면 정답**으로 계산했습니다. 일반적인 IoU 기준이 아니므로 다른 연구의 mAP와 직접 비교할 수 없습니다.
- F1 변화(0.63 → 0.97 → 0.911 → 0.966)는 데이터셋 버전과 클래스 수가 달라 같은 조건의 개선 추이가 아닙니다.
- 최종 모델 비교 시간(8.1–11.3 ms)은 RTX 3050 노트북에서 잰 값입니다.

### 6.2 구현 상태

| 구성 요소 | 초기 목표 | 최종 구현 | 상태 |
|---|---|---|---|
| 공정 계획 | 공정 순서 자동 진행 | 규칙 기반 FSM P0–P7 (51개 상태). 실물 모드는 호퍼(P7) 단계를 실행하고, 토공·자재 단계는 `--sim`(가상 로봇) 전용입니다 | 부분 통합 |
| 임무 할당 | 상황에 따른 동적 할당 | 위치 기반 스포터/레이버러 선정, 자재 크기별 로봇 수 | 시뮬레이션 검증 |
| 공유 월드 모델 | 다중 로봇 관측 통합 | 초음파 관측과 다른 로봇 위치 융합 | 구현, 실물 검증 제한 |
| 자율 탐색 | Frontier 기반 분산 탐색 | 초기 PoC 후 범위 제외 | 미구현 |
| Visual SLAM | 로봇별 위치 추정과 공동 지도 | 사전 지도 + 위치만 추정하는 보조 수단 | 구현, 실물 검증 제한 |
| AprilTag 위치 추정 | (후속 추가) | IPPE + 평면 제약 LM, 자이로 융합, `MotionPoseGate` | 구현·검증 (근거리 정면 조건) |
| 객체 인식 | 운송물 인식 | 6클래스 YOLO26n, 로봇별 워커, MQTT 발행 | 구현·검증 (녹화 사진) |
| 객체 등록 | 검출 결과를 지도에 등록 | `map_position` = null. 지도 좌표로 바꾸지 않습니다 | 미구현 |
| 협동 주행 | 다중 로봇 충돌 회피 | 하이브리드 제어기, 도달 가능 영역, 통로 임대, `ControlLease` | 시뮬레이션 검증, 실물 1회 |
| 물리 협동 | 협동 운반 | 대형·순서 계산, 실물 2대 동시 밀기 | 구현, 실물 검증 제한 (사람 보조) |
| 로봇 펌웨어 | 안정적 제어와 통신 | Arduino 브리지 (2코어 분리, 안전 정지) | 구현·검증 |
| 통신 인프라 | 원격 AI 서버 연결 | WSS 게이트웨이/업링크, 행동 게이트, Docker | 구현. 인터넷 구간 미검증 |
| AI Copilot | 음성 지휘 | Gemini 해석, 제어/조회 분리, 승인과 반영 확인 | 구현, 실물 검증 제한 |
| 멀티모달 계획 | 도면 기반 작업 계획 | Gemini 목적지 후보 → 좌표 변환 → 기하 검사 → 운반 순서 | 구현. 정량 검증 없음 |

**확인된 미연결 부분**

- YOLO 검출 결과는 공정 판단(잔재 수, 자재 크기, 경로 위 사람, 도착)에 연결되어 있지 않습니다. 시뮬레이션에서는 이 판단을 현장 모델의 가상 인식으로 합니다.
- 공정 전체를 실물에서 반복한 시험은 없습니다.

### 6.3 한계

- **네트워크 의존:** 로봇 연산 자원이 작아 위치 추정, 정책, 인식을 중앙에서 처리합니다. 그래서 현장 Wi-Fi 품질에 크게 의존합니다.
  - 실제로 겪은 문제: 카메라 fps 저하, 이동 중 Wi-Fi 끊김(MicroPython 시기)
  - 측정하지 않은 위험: 인터넷 왕복 지연, 4대 동시 영상 업링크 대역폭
  - Gemini는 중앙 AI 서버와 별개인 외부 클라우드 API이므로 인터넷이 필요합니다.
- **지연과 안전:** 안전 검사 시점과 실행 시점 사이에 위치가 달라질 수 있습니다. 이를 다음 장치로 줄였습니다.
  - 도달 가능 영역, `ActionGate`, `ControlLease`
  - 명령 TTL 1 s, 하트비트 1.5 s, 펌웨어 초음파 정지
  - 다만 충돌 0건은 시뮬레이션 결과입니다. 초음파 빔(±12.5°) 밖이나 낮은 장애물은 닿기 전까지 감지하지 못합니다.
- **개체별 하드웨어 차이:** 같은 모델이어도 차이가 큽니다.
  - 1 m 직진당 옆 쏠림: 1호기 0.10–0.20 m, 2호기 0.45 m, 3호기 0.40 m
  - 3호기는 다리 결함이 있어 걷지 않는 스포터로만 썼습니다.
  - 관절 마찰, 조립 공차, 서보 영점, 기어 유격이 원인 후보입니다. 측정으로 확정하지는 않았습니다.
  - 로봇마다 특성 측정과 사전 점검이 필요합니다.
- **센서 사각지대:** 좁은 화각(약 32°), 초음파 15 cm 정지, 블레이드에 의한 가림 때문에 근접 작업 대상을 직접 보기 어렵습니다.
  - 박스의 좌우 방향을 구분하지 못해 사람이 자리 잡기를 도왔습니다.
  - 인식 모델 정확도가 높아도 물리적 사각지대는 해결되지 않습니다.
- **시뮬레이션과 실물의 차이:** MARL과 하이브리드 성능은 시뮬레이션 수치입니다. 실물 하이브리드 주행의 도착률과 개입 횟수는 통계로 정리하지 않았습니다.
- **인식–판단–행동 루프 미완성:** 다음 단계들이 연결되어 있지 않습니다. 시연에 사람이 개입한 것도 이 범위의 한계 때문입니다.
  - 검출 결과의 지도 좌표 변환
  - 월드 모델 등록
  - 관측 기반 공정 판단
  - 작업 결과 재관측

상세 한계는 각 최종 결과보고서 5장에 있습니다.

### 6.4 향후 과제

이 항목들은 구현된 기능이 아니라 후속 개발 방향입니다.

1. **폐루프 협동:** 인식 → 위치 → 공유 월드 모델 → 협동 판단 → 행동 → 결과 재관측 → 월드 모델 갱신을 하나로 연결합니다. 첫 단계는 YOLO 검출을 지도 좌표로 바꾸고 공정 판단 상태에 연결하는 것입니다.
2. **로봇별 능력 프로파일:** 쏠림, 회전 응답, 정지 거리, 배터리별 특성을 로봇마다 측정합니다. 이를 할당, 경로, 안전 검사에 반영합니다. 성능이 떨어진 로봇은 자동으로 작업에서 뺍니다.
3. **Edge–Cloud 책임 분리:**
   - 클라우드: 고수준 계획, 학습
   - 현장 Edge: 공정 실행, 안전 검사
   - 로봇: 즉시 정지, 통신 상실 감시
   - 이를 위해 실제 인터넷 RTT를 측정하고, 그 값에 맞춰 경계를 정합니다.
4. **Sim-to-Real:** 실측값으로 시뮬레이터를 보정합니다(System Identification, 지연·센서 오차 모델링, Domain Randomization). Hardware-in-the-Loop 시험으로 반복 검증합니다.
5. **자율 탐색과 공유 지도:** 초기 목표였던 다중 로봇 탐색, 지도 정합, Semantic Mapping으로 운영자의 수작업 공간 입력을 줄입니다.
6. **미션 중심 계층 구조:** 상태머신의 추적 가능성을 유지하면서 미션별 상태 구성, 실패 시 재계획, 능력 기반 로봇 선정을 추가합니다.

다른 로봇 플랫폼이나 산업 현장(물류, 시설 점검 등)에 적용한 사례는 없습니다. 적용하려면 플랫폼, 센서, 네트워크, 안전 요구 사항을 별도로 설계하고 검증해야 합니다.

---

## 7. 담당

| 이름 | 역할 | 담당 영역 | 최종 결과보고서 |
|---|---|---|---|
| 이규혁 (팀장) | Member 04 | Part B: 위치 추정, 경로 계획, 다중 로봇 주행, Arduino 브리지 펌웨어, 카메라 펌웨어. Bridge / AI 서버 분산 구조, 최종 통합과 실물 시연, AI Copilot과 도면 계획 통합 | [Part B](docs/reports/member-04/2026-12-04-part-b-navigation-localization-final-result-report.md), [배포 가이드](deploy/README.md) |
| 이성민 | Member 01 | Part A: 대시보드, 음성 인식과 LLM 명령, 지도 편집기, 호퍼 적재소. P0-2 이동·회전 능력 측정 | [Part A](docs/reports/member-01/2026-12-04-part-a-dashboard-voice-final-result-report.md) |
| 박여름 | Member 02 | Part C: 객체 인식 데이터셋 구축, 자동 라벨링, FOMO → YOLO 전환. P0-1 비전 성능 | [Part C](docs/reports/member-02/2026-12-04-part-c-final-result-report.md) |
| 이수민 | Member 03 | Part D: 공정 상태머신, 임무 할당, 블레이드 협동 토공 설계. P0-3 제어 주기 측정, 전처리 비교와 최종 YOLO 학습 | [Part D](docs/reports/member-03/2026-12-04-task-state-machine-final-result-report.md) |

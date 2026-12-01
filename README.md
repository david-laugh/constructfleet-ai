# ConstructFleet AI

**Shared-World Multi-Robot Construction & Logistics**

> 이전 프로젝트명: **Dogistics**. MQTT 토픽(`dogistics/...`), Python 패키지, 저장 데이터, 펌웨어 설정은 호환성을 위해
> 기존 이름을 그대로 쓰는 Legacy Alias 입니다. 사용자에게 보이는 이름과 새 서비스·설정·문서에만 ConstructFleet AI 를 씁니다.
> 릴리즈 브랜치: `release-constructfleet-demo-v1` (보고서: `docs/release/constructfleet-demo-v1.md`)

4대의 Hiwonder MechDog 이 제한된 실내 공간을 분산 탐색하고, 발견한 운송물의 위치와 수량을 공유하며,
공동 작업 계획을 통해 물체를 지정된 공간 밖의 목적지로 운송하는 다중 로봇 협동 시스템입니다.

> **현재 상태:** 초기 Repository 단계입니다. 애플리케이션 코드는 아직 없으며, Docker 로 기동되는 서비스는
> MQTT broker 를 제외하고 모두 **개발용 빈 컨테이너**입니다. 자세한 내용은 [Current Development Status](#10-current-development-status) 를 참고하세요.

---

## 1. Project Overview

| 항목 | 내용 |
|---|---|
| 대상 로봇 | Hiwonder MechDog x4 |
| 제어 구조 | 외부 중앙 제어 PC (Docker) + 로봇 실행 계층 |
| 통신 | 동일 로컬 네트워크 (구체적 방식은 검증 중) |
| 주요 기술 | Visual Odometry / Visual SLAM, Object Detection, Shared World Model, Multi-Robot Task Allocation |

### 주요 기능 (목표)

1. 로봇별 공간 탐색 및 위치 추정
2. 카메라 기반 운송물 인식
3. 공유 지도 및 로봇 상태 관리
4. 다중 로봇 탐색 구역 및 임무 할당
5. 로봇 간 관측 지원 및 협동 운송
6. 이동·조작 명령 실행과 안전 제어

## 2. Project Goal & Representative Scenario

> **"4대의 MechDog 이 제한된 공간을 협동 탐색하고, 발견한 운송물을 공유 지도에 등록한 뒤,
> 공동으로 운송 임무를 수행해 지정된 목적지로 이동시키는 서비스."**

1. 공간을 탐색 구역으로 나누어 각 로봇에 할당
2. 각 로봇이 이동하며 위치를 추정하고 영상을 수집
3. 운송물(공)을 검출해 공유 지도에 등록하고 중복 관측을 통합
4. 운송 대상·담당 로봇·관측 지원 로봇을 결정
5. 협동으로 운송물을 목적지까지 이동

로봇에 고정 역할을 두지 않고, 상황에 따라 탐색·관측·운반·지원 작업을 동적으로 할당합니다.
상세 시나리오: [`docs/scenarios/transport.md`](docs/scenarios/transport.md)

## 3. Hardware & Software Architecture

```text
[ Upper Layer ]  Central Control Server  (external PC, Docker Compose)
    robot-gateway | perception | localization | world-model | coordinator | mqtt
                              |
                              |  local network (protocol TBD)
                              v
[ Lower Layer ]  MechDog Robot Layer  (x4)
    camera/sensor capture | SDK gait & actions | status report | command receive | local safety stop
```

### Hardware

- Hiwonder MechDog 4대 (`mechdog-01` ~ `mechdog-04`)
- 각 로봇의 카메라/센서 — 실제 장착 사양 확인 중
- 외부 중앙 제어 PC
- 동일 로컬 네트워크

### 설계 원칙

- 로봇의 **의사결정**(중앙)과 **기본 구동 제어**(로봇 SDK)를 분리
- VO/SLAM 및 Vision 연산은 MechDog 연산 자원 제약을 고려해 우선 **중앙 PC** 에서 처리
- 로봇별 독립 관측·실행, 중앙에서 관측 통합 및 공동 작업 할당
- 서비스 간 연동은 버전된 JSON Schema 데이터 계약(`contracts/`)으로 정의

상세: [`blueprints/current/architecture.md`](blueprints/current/architecture.md), [ADR-0001](blueprints/decisions/ADR-0001-system-architecture.md)

## 4. Repository Structure

```text
dogistics/
├── README.md
├── compose.yaml              # Docker Compose 개발 환경
├── .env.example              # 환경변수 예시 (복사해 .env 로 사용)
├── .github/                  # CI/CD Workflow, 검증 스크립트, CODEOWNERS
├── blueprints/               # 설계 청사진
│   ├── current/              #   현재 합의된 아키텍처·인터페이스·마일스톤·초기 검증 계획
│   ├── daily/                #   날짜별 설계 변경 내역
│   └── decisions/            #   Architecture Decision Records
├── docs/
│   ├── meetings/             # 전체 팀 회의록
│   ├── reports/member-0N/    # 개인 작업 보고서
│   ├── scenarios/            # 서비스 시나리오
│   ├── benchmarks/           # 성능·검증 측정 계획 및 결과
│   └── guides/               # 개발 환경 가이드
├── services/                 # 중앙 제어 서버 서비스 (각각 Dockerfile, README, src/)
│   ├── robot-gateway/
│   ├── perception/
│   ├── localization/
│   ├── world-model/
│   └── coordinator/
├── firmware/mechdog/         # MechDog 펌웨어·SDK 연동 (예정)
├── contracts/                # 서비스 간 데이터 계약
│   ├── schemas/              #   JSON Schema (운영 메시지 + metrics/)
│   └── examples/             #   유효 예시
├── infra/mqtt/               # Mosquitto 설정
└── tests/                    # contract / integration 테스트 (예정)
```

## 5. Service Responsibilities

| Service | 책임 | 주요 Output | 주관 |
|---|---|---|---|
| [`robot-gateway`](services/robot-gateway/) | MechDog 연결·개별 제어, 명령 변환, 상태·응답 수집, 제어 주기·통신 지연 측정 | `RobotTelemetry`, `CommandResult` | Member 01 |
| [`perception`](services/perception/) | 카메라 영상 처리, 공 및 객체 검출 | `ObjectDetection` | Member 02 |
| [`localization`](services/localization/) | Visual Odometry / Visual SLAM, 위치·방향 추정, 좌표계 정렬, 신뢰도 관리 | `RobotPose` | Member 03 |
| [`world-model`](services/world-model/) | 로봇 상태, 공 위치·수량, 공유 지도·탐색 영역, 중복 관측 통합 | `WorldState` | P0 이후 배정 |
| [`coordinator`](services/coordinator/) | 탐색 구역 할당, 운송 임무 배정, 관측 지원 작업, 경로 계획, 작업 상태 관리 | `TaskAssignment`, `RobotCommand` | Member 04 |
| `mqtt` | 서비스 간 메시지 전달 (Eclipse Mosquitto) | — | Member 04 |

메시지 흐름과 MQTT Topic 초안: [`blueprints/current/interfaces.md`](blueprints/current/interfaces.md)
데이터 계약: [`contracts/`](contracts/)

## 6. Development Environment Requirements

| 항목 | 요구 사항 |
|---|---|
| OS | Windows / macOS / Linux |
| Docker | Docker Engine + Docker Compose v2 (Windows/macOS 는 Docker Desktop) |
| Git | 2.x |
| GPU | 불필요 (필요 시 모듈별로 추가 — [docker guide](docs/guides/docker.md#6-gpu-사용-선택)) |
| 네트워크 | 최초 이미지 pull 시 인터넷 연결 |

## 7. Getting Started

```bash
git clone <repository-url> dogistics
cd dogistics

# (선택) 로컬 환경변수 — 없어도 기본값으로 기동됨
cp .env.example .env

docker compose config --quiet
docker compose up -d --build
docker compose ps
```

정상이라면 6개 컨테이너가 `Up` 상태이며 `mqtt` 는 `healthy` 로 표시됩니다.
**애플리케이션 컨테이너는 `sleep infinity` 로 대기만 하며 어떤 기능도 수행하지 않습니다.**

실제 MechDog 과 연결하려면 로봇 통신 방식 확인, IP·포트·인증 설정이 추가로 필요합니다 —
[`docs/guides/docker.md` §5](docs/guides/docker.md#5-실제-mechdog-연결-시-필요한-작업).

## 8. Docker Build / Start / Stop Commands

| 목적 | 명령 |
|---|---|
| 설정 검증 | `docker compose config --quiet` |
| 빌드 + 기동 | `docker compose up -d --build` |
| 상태 확인 | `docker compose ps` |
| 로그 | `docker compose logs -f <service>` |
| 컨테이너 셸 진입 | `docker compose exec <service> bash` |
| 특정 서비스 재빌드 | `docker compose build <service>` |
| 정지 (컨테이너 유지) | `docker compose stop` |
| 정지 + 삭제 | `docker compose down` |

네트워크: 모든 서비스는 내부 네트워크 `backend` 에서 서비스명(예: `mqtt:1883`)으로 통신합니다.
호스트에 공개된 포트는 없습니다. `robot-gateway` 만 향후 로봇 LAN 통신용 `robot-lan` 네트워크에 연결됩니다.

## 9. Development Workflow

### 팀 구성과 담당 영역 (제안)

| 담당 | 주관 영역 | 초기 검증 | 장기 기능 영역 |
|---|---|---|---|
| Member 01 | `services/robot-gateway`, `firmware/mechdog` | P0-2 이동·회전 가능 범위 | Robot Motion & Navigation |
| Member 02 | `services/perception` | P0-1 카메라 및 Vision 성능 | Object Perception |
| Member 03 | `services/localization` | P0-4 Visual Odometry / Visual SLAM | Multi-Robot Localization & Shared Mapping |
| Member 04 | `services/coordinator`, `contracts/`, `infra/` | P0-3 인식–판단–제어 주기, 시스템 통합 | Real-Time Control Pipeline |

### Branch 규칙

- `release` — 통합 기준 브랜치. 직접 push 하지 않고 Pull Request 로만 병합
- 기능별 브랜치에서 작업 후 PR 생성

| 접두사 | 용도 | 예시 |
|---|---|---|
| `feat/` | 기능 개발 | `feat/robot-control`, `feat/visual-localization`, `feat/object-detection`, `feat/task-allocation` |
| `chore/` | 환경·설정 | `chore/docker-setup` |
| `docs/` | 문서 | `docs/architecture` |
| `fix/` | 버그 수정 | `fix/command-ttl` |

### 작업 규칙

| 상황 | 규칙 |
|---|---|
| 인터페이스 변경 | `contracts/` 와 `blueprints/current/interfaces.md` 를 **같은 PR** 에서 수정, 영향 모듈 담당자 리뷰 |
| 설계 변경 | `blueprints/daily/YYYY-MM-DD.md` 에 변경 내역 기록 |
| 중요한 결정 | `blueprints/decisions/ADR-NNNN-*.md` 추가 |
| 전체 회의 | `docs/meetings/` ([템플릿](docs/meetings/TEMPLATE.md)) |
| 개인 작업 결과 | `docs/reports/member-0N/` ([템플릿](docs/reports/TEMPLATE.md)) |
| 측정 결과 | `docs/benchmarks/` 해당 문서의 결과 기록란 |
| 코드 백업 | 매일 Git commit 으로 관리 (기능 브랜치에 push) |
| 비밀 정보 | `.env`, Wi-Fi·인증 정보는 커밋 금지 |
| 대용량 파일 | 영상 녹화·데이터셋·모델 가중치는 Git 외부 저장소에 보관 |

### Development & CI/CD

GitHub Actions Workflow [`.github/workflows/ci-cd.yml`](.github/workflows/ci-cd.yml) 가 다음과 같이 동작합니다.

| 이벤트 | 동작 |
|---|---|
| Pull Request 생성·업데이트 | 저장소 구조, Compose 설정, JSON Schema 계약, 서비스별 Docker 빌드, Compose smoke test 자동 검증 |
| `release` 에 병합(push) | 위 CI 재실행 후, 성공 시 서비스별 이미지를 `ghcr.io/<owner>/dogistics/<service>:sha-<commit>` 로 게시 |
| 수동 실행 (`workflow_dispatch`) | CI 만 실행 |

PR 병합 전 `CI result` 체크가 통과해야 합니다. CI 는 소프트웨어 구성과 빌드만 검증하며 실제 로봇 동작은 검증하지 않습니다.
상세: [`docs/guides/ci-cd.md`](docs/guides/ci-cd.md)

## 10. Current Development Status

| 영역 | 상태 |
|---|---|
| Repository 구조, 문서 템플릿 | 준비됨 |
| Docker Compose 개발 환경 | 준비됨 — 앱 서비스는 빈 컨테이너, `mqtt` 만 동작 |
| 데이터 계약 (JSON Schema v1 초안) | 준비됨 — 팀 검토 필요 |
| CI/CD (GitHub Actions, GHCR) | Workflow 준비됨 — 서비스 테스트는 아직 없음 |
| MechDog 통신·카메라 스트리밍 방식 | **미확인** |
| MechDog 제어, 객체 검출, VO/SLAM, 작업 할당, 협동 운송 | **미구현** |

### 현재 진행 중인 초기 기술 검증 (P0)

| ID | 검증 항목 | 모듈 | 측정 문서 |
|---|---|---|---|
| P0-1 | MechDog Vision 성능 | perception, robot-gateway | [vision-performance.md](docs/benchmarks/vision-performance.md) |
| P0-2 | 이동·회전 가능 범위 | robot-gateway, firmware/mechdog | [motion-capability.md](docs/benchmarks/motion-capability.md) |
| P0-3 | 인식–판단–제어 주기 | robot-gateway, perception, coordinator | [control-timing.md](docs/benchmarks/control-timing.md) |
| P0-4 | 로봇 위치 추정 (VO / Visual SLAM) | localization | [localization-accuracy.md](docs/benchmarks/localization-accuracy.md) |

검증 계획 전체: [`blueprints/current/initial-validation-plan.md`](blueprints/current/initial-validation-plan.md) · 마일스톤: [`milestones.md`](blueprints/current/milestones.md)

## 11. Documentation Structure

| 위치 | 내용 |
|---|---|
| [`blueprints/current/`](blueprints/current/) | 현재 합의된 아키텍처, 인터페이스, 초기 검증 계획, 마일스톤 |
| [`blueprints/daily/`](blueprints/daily/) | 날짜별 설계 변경 내역 |
| [`blueprints/decisions/`](blueprints/decisions/) | ADR |
| [`contracts/`](contracts/) | 데이터 계약 (JSON Schema + 예시) |
| [`docs/meetings/`](docs/meetings/) | 전체 팀 회의록 |
| [`docs/reports/`](docs/reports/) | 개인 작업 보고서 (`member-01` ~ `member-04`) |
| [`docs/scenarios/`](docs/scenarios/) | 서비스 시나리오 |
| [`docs/benchmarks/`](docs/benchmarks/) | 성능·검증 측정 계획 및 결과 |
| [`docs/guides/`](docs/guides/) | 개발 환경·CI/CD 가이드 |
| [`.github/`](.github/) | CI/CD Workflow 및 검증 스크립트, CODEOWNERS |
| `services/*/README.md` | 모듈별 책임, Input/Output, 현재 작업 |

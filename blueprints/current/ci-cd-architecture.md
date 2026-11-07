# CI/CD Architecture

| 항목 | 내용 |
|---|---|
| 상태 | Draft (초기 합의안) |
| 구현 | [`.github/workflows/ci-cd.yml`](../../.github/workflows/ci-cd.yml) |
| 결정 기록 | [ADR-0002](../decisions/ADR-0002-ci-cd-pipeline.md) |
| 운영 가이드 | [`docs/guides/ci-cd.md`](../../docs/guides/ci-cd.md) |

## 1. 범위

| 포함 | 제외 |
|---|---|
| PR 자동 검증 (구조, Compose, 계약, 이미지 빌드, 컨테이너 기동) | 실제 로봇·카메라·서보 동작 검증 |
| `release` 병합 시 서비스별 이미지 GHCR 게시 | 중앙 PC·로봇으로의 자동 배포 |
| 서비스 테스트 확장 지점 (Dockerfile `test` stage) | SLAM 정확도, 운송 성공률 측정 (HIL, 향후) |
| | Kubernetes, 클라우드 인프라 |

## 2. Pipeline 구조

```mermaid
flowchart LR
    subgraph Trigger
        PR[pull_request]
        PUSH[push: release]
        WD[workflow_dispatch]
    end

    subgraph CI["CI (permissions: contents: read)"]
        S[structure<br/>layout + compose rules<br/>→ services matrix]
        C[compose<br/>docker compose config]
        K[contracts<br/>JSON Schema 2020-12<br/>+ examples]
        B["build ×N<br/>services/&lt;svc&gt;/Dockerfile<br/>+ optional test stage"]
        SM[smoke<br/>compose up · lifecycle<br/>mqtt · DNS · isolation]
        R{{ci-result<br/>required check}}
    end

    subgraph CD["CD (packages: write)"]
        P["publish ×N<br/>ghcr.io/&lt;owner&gt;/dogistics/&lt;svc&gt;<br/>:sha-&lt;commit&gt;"]
    end

    PR --> S & C & K
    PUSH --> S & C & K
    WD --> S & C & K
    S --> B
    C --> SM
    B --> SM
    S & C & K & B & SM --> R
    R -- "push to release && success" --> P
    S -. services matrix .-> P
```

## 3. 서비스와 빌드·검증 관계

| Service | Build context | CI 검증 | 관련 초기 검증 | 게시 이미지 |
|---|---|---|---|---|
| `robot-gateway` | `services/robot-gateway` | 이미지 빌드, Scaffold smoke, 제어 계약(`RobotCommand`, `CommandResult`, `RobotTelemetry`, `MotionMetrics`) | P0-2, P0-3 | `.../dogistics/robot-gateway` |
| `perception` | `services/perception` | 이미지 빌드, Scaffold smoke, `ObjectDetection`, `VisionMetrics` | P0-1, P0-3 | `.../dogistics/perception` |
| `localization` | `services/localization` | 이미지 빌드, Scaffold smoke, `RobotPose`, `LocalizationMetrics` | P0-4 | `.../dogistics/localization` |
| `world-model` | `services/world-model` | 이미지 빌드, Scaffold smoke, `WorldState` | — | `.../dogistics/world-model` |
| `coordinator` | `services/coordinator` | 이미지 빌드, Scaffold smoke, `TaskAssignment`, `RobotCommand`, `PipelineTiming` | P0-3 | `.../dogistics/coordinator` |
| `mqtt` | (공식 이미지) | healthcheck, pub/sub 왕복, internal 네트워크 한정 | P0-3 통신 구성 | 게시 안 함 |

- **서비스 목록의 단일 기준은 `compose.yaml` + `services/` 디렉터리**다. `structure` Job 이 두 곳이 일치하는지 확인하고 그 목록으로 build/publish matrix 를 만든다. 새 서비스는 디렉터리와 compose 서비스를 추가하면 자동으로 CI/CD 대상이 된다.
- 계약 검사는 서비스별이 아니라 `contracts/` 전체에 대해 수행한다 (서비스 간 공용이므로).

## 4. 권한 모델

| Job | `GITHUB_TOKEN` 권한 | 실행 조건 |
|---|---|---|
| structure, compose, contracts, build, smoke, ci-result | `contents: read` | 모든 트리거 |
| publish | `contents: read`, `packages: write` | `push` to `release` 이고 `ci-result` 성공 |

- `pull_request_target` 미사용 → PR(특히 Fork) 코드는 쓰기 권한·Secret 없이 실행된다.
- checkout 은 `persist-credentials: false` 로 토큰을 작업 디렉터리에 남기지 않는다.
- Registry 인증은 `GITHUB_TOKEN` 만 사용한다 (PAT 불필요). 이미지에는 인증 정보가 들어가지 않는다.
- Smoke test 는 호스트 포트를 공개하지 않으며, Docker socket 을 컨테이너에 마운트하지 않는다.
- 외부 Action 은 전체 commit SHA 로 고정한다.

## 5. 이미지 버전 정책

| 단계 | 태그 | 의미 |
|---|---|---|
| 현재 | `sha-<commit>` | `release` 의 특정 커밋에서 CI 를 통과한 개발 빌드 |
| 향후 | `vX.Y.Z` | 마일스톤 단위 Release (semver) — 미도입 |

`latest` 는 사용하지 않는다. 배포·실험 시에는 항상 SHA 태그로 이미지를 지정해 실험 결과(`docs/benchmarks/`)와 코드 버전을 연결한다.

## 6. 하드웨어 검증과의 경계

```text
GitHub-hosted CI  : 구성·빌드·계약·컨테이너 기동         ← 현재
HIL (self-hosted) : 실제 MechDog + 카메라 + 네트워크 측정  ← 향후 (docs/guides/ci-cd.md §10)
```

CI 통과는 P0-1 ~ P0-4 검증 결과를 대신하지 않는다.

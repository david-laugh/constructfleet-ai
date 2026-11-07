# CI/CD 가이드

| 항목 | 내용 |
|---|---|
| Workflow | [`.github/workflows/ci-cd.yml`](../../.github/workflows/ci-cd.yml) |
| 통합 브랜치 | `release` |
| Registry | GitHub Container Registry (`ghcr.io`) |
| 설계 문서 | [`blueprints/current/ci-cd-architecture.md`](../../blueprints/current/ci-cd-architecture.md), [ADR-0002](../../blueprints/decisions/ADR-0002-ci-cd-pipeline.md) |

> **CI 성공은 소프트웨어 구성과 빌드가 정상이라는 뜻이다.** 실제 MechDog 이동, 카메라 영상 수집,
> SLAM 정확도, 운송 성공률은 검증하지 않는다 (GitHub-hosted runner 에는 로봇이 연결되어 있지 않다).

## 1. 목적

1. 팀원이 Pull Request 를 올리면 저장소 구조, Compose 설정, 데이터 계약, 서비스 이미지 빌드, 컨테이너 기동을 자동 검증한다.
2. `release` 에 병합된 버전을 서비스별 Docker 이미지로 빌드해 GHCR 에 게시한다.
3. 서비스에 실제 코드와 테스트가 추가되어도 Workflow 구조를 바꾸지 않고 확장할 수 있게 한다.

## 2. 전체 흐름

```text
feature branch ──push──▶ Pull Request (→ release)
                              │
                              ▼  CI (pull_request)
        Structure ─┬─▶ Build (matrix: 서비스별) ─┐
                   │                            ├─▶ Smoke test ─┐
        Compose ───┼────────────────────────────┘               ├─▶ CI result  (required check)
        Contracts ─┴────────────────────────────────────────────┘
                              │
                     리뷰 + CI result 통과 → merge
                              ▼
                       push to release
                              │  CI 전체 재실행
                              ▼
                 CI result == success  ──▶  Publish (matrix) ──▶ ghcr.io/<owner>/dogistics/<service>:sha-<commit>
```

PR 에서는 이미지 게시 Job 이 **실행 조건에서 제외**되며, 권한도 `contents: read` 뿐이다.

## 3. Job 역할

| Job | 검사 내용 | 실패 조건 |
|---|---|---|
| `structure` | 필수 파일·폴더, `services/*/{Dockerfile,README.md,src/}`, compose 서비스 ↔ `services/` 디렉터리 일치, 빌드 context 경로, 호스트 포트 미공개, `mqtt` 의 internal 네트워크 한정. 빌드 대상 서비스 목록을 matrix 로 출력 | 구조·규칙 불일치 |
| `compose` | `docker compose config --quiet` — 기본값만으로, 그리고 `.env.example` 로 각각 검증 | Compose 문법·보간 오류 |
| `contracts` | `contracts/schemas/**` 를 JSON Schema **Draft 2020-12** 메타스키마로 검증, `schema_version` const 가 파일명과 일치하는지, 대응 예시(`contracts/examples/**`)가 스키마를 만족하는지(`date-time` 형식 포함) | 스키마 오류, 예시 불일치, 스키마 없는 예시 |
| `build` (matrix) | 서비스별 `services/<svc>/Dockerfile` 빌드 (push 없음). Dockerfile 에 `test` stage 가 있으면 실행 | 빌드 실패, 테스트 실패 |
| `smoke` | Compose 스택 기동 → 15초 관찰 → 컨테이너 종료·재시작 여부, `mqtt` healthcheck, pub/sub 왕복, 서비스명 DNS, `backend` internal, 호스트 포트 미공개 확인 → 정리 | 하나라도 실패 |
| `ci-result` | 위 Job 전체 결과 집계 | 하나라도 success 가 아님 |
| `publish` (matrix) | `release` push 에서만, `ci-result` 성공 후 서비스별 이미지 빌드·GHCR 게시 | 로그인·빌드·push 실패 |

### Scaffold Smoke Test

현재 애플리케이션 서비스는 `sleep infinity` 로 대기만 하는 **빈 컨테이너**다.
smoke Job 은 이런 서비스를 자동 감지해 결과에 **Scaffold Smoke Test** 로 표시한다.
이는 컨테이너 생성·유지와 네트워크만 확인한 것이며, **애플리케이션 Health Check 가 아니다.**
실제 서비스가 구현되면 compose 에 서비스별 `healthcheck` 를 추가하고, smoke 는 `--wait` 로 이를 기다린다.

### 테스트 현황 (현재)

| 영역 | 상태 |
|---|---|
| 데이터 계약 검증 (`tests/contract/validate_contracts.py`) | **실행됨** |
| 서비스 단위 테스트 | **없음** — 실행하지 않으며 Job Summary 에 "none defined" 로 표시 |
| 통합 테스트 (`tests/integration/`) | **없음** — 실행하지 않음 |

## 4. 실행 조건

| 이벤트 | 실행되는 Job | 이미지 게시 |
|---|---|---|
| `pull_request` (모든 대상 브랜치, 열기·업데이트) | CI 전체 | ❌ |
| `push` to `release` (PR 병합 포함) | CI 전체 + `publish` | ✅ (`ci-result` 성공 시) |
| `workflow_dispatch` (Actions 탭에서 수동) | CI 전체 | ❌ |
| 기타 브랜치 push | 없음 (PR 로 검증) | ❌ |

- 같은 PR 에 새 커밋이 push 되면 이전 실행은 취소된다. `release` 실행은 취소되지 않는다.
- `pull_request_target` 은 사용하지 않는다. Fork PR 은 읽기 전용 토큰으로 실행되고 Registry 에 접근할 수 없다.

## 5. 이미지 이름과 태그

| 항목 | 규칙 |
|---|---|
| 이름 | `ghcr.io/<owner 소문자>/dogistics/<service>` |
| 예시 | `ghcr.io/david-laugh/dogistics/localization` |
| 태그 | `sha-<40자리 commit SHA>` 하나만 |
| 사용하지 않는 태그 | `latest`, `stable`, `production`, semver — 현재 이미지는 개발용 scaffold 이며 릴리스가 아님 |
| 라벨 | `org.opencontainers.image.source` (저장소 연결), `revision`, `title`, `description` |

Semantic Versioning 과 Release 태그(`vX.Y.Z`)는 향후 [§10](#10-향후-확장) 에서 도입한다.

## 6. 실패한 Workflow 확인

1. PR 하단 **Checks** 에서 실패한 Job 의 **Details** 클릭, 또는 저장소 **Actions** 탭 → 해당 run.
2. 실패한 step 을 펼쳐 로그 확인. 검증 스크립트는 `::error::` 로 원인을 출력하므로 run 요약의 **Annotations** 에 모여 표시된다.
3. run 페이지 하단 **Summary** 에 contracts 결과표, smoke 결과표, 서비스별 테스트 현황이 기록된다.
4. 같은 검사를 로컬에서 재현한다 ([§8](#8-로컬-검증)).
5. 일시적 오류(네트워크 등)는 **Re-run failed jobs** 로 재실행.

## 7. GHCR 이미지 확인

- 웹: 저장소 메인 우측 **Packages**, 또는 `https://github.com/<owner>?tab=packages`
- Pull (패키지가 private 이면 로그인 필요):

```bash
# read:packages 권한의 토큰으로 로그인 (개인 PAT 는 로컬 pull 용으로만 사용, CI 에는 불필요)
echo "<token>" | docker login ghcr.io -u <github-username> --password-stdin
docker pull ghcr.io/<owner>/dogistics/perception:sha-<commit-sha>
```

이미지 digest 와 이름은 publish Job 의 Summary 에도 기록된다.

## 8. 로컬 검증

CI 와 같은 스크립트를 저장소 루트에서 실행할 수 있다.

```bash
# A. 구조 (Python 3.10+, Docker 필요)
python .github/scripts/check_structure.py

# B. Compose
docker compose config --quiet
docker compose --env-file .env.example config --quiet

# C. 계약 (가상환경 권장)
python -m pip install -r tests/contract/requirements.txt
python tests/contract/validate_contracts.py

# D. 서비스 이미지 빌드
docker compose build

# E. Smoke test — 별도 project 이름(dogistics-smoke)으로 기동 후 자동 정리.
#    개발용 스택(dogistics)과 컨테이너·네트워크가 분리된다 (Linux/macOS/Git Bash)
bash .github/scripts/smoke_compose.sh

# Workflow 정적 검사 (선택)
docker run --rm -v "$PWD:/repo" -w /repo rhysd/actionlint:1.7.12
```

## 9. GitHub 저장소 설정 (웹 UI, 수동)

아래 항목은 저장소 관리자가 직접 설정해야 한다. **Workflow 파일만으로 적용되지 않는다.**

| # | 위치 | 설정 | 비고 |
|---|---|---|---|
| 1 | Settings → Actions → General | Actions 허용 (`Allow all actions` 또는 GitHub·verified creator 만 허용 + `docker/*` 허용) | 사용하는 Action: `actions/checkout`, `actions/setup-python`, `docker/setup-buildx-action`, `docker/login-action`, `docker/build-push-action` |
| 2 | Settings → Actions → General → Workflow permissions | **Read repository contents and packages permissions** (기본 읽기 전용) | publish Job 은 YAML 에서 `packages: write` 를 개별 요청함 |
| 3 | 같은 화면 | "Allow GitHub Actions to create and approve pull requests" **해제** | |
| 4 | 같은 화면 → Fork pull request workflows | 외부 기여자 Workflow 실행 시 **승인 필요** | 공개 저장소일 때 |
| 5 | Settings → General → Default branch | `release` | PR 기본 대상 |
| 6 | Settings → Rules → Rulesets (또는 Branches → Branch protection) — 대상 `release` | Require a pull request before merging, 승인 1명 이상, Require review from Code Owners (`.github/CODEOWNERS`) | |
| 7 | 같은 Ruleset | Require status checks to pass → **`CI result`** 추가, "Require branches to be up to date" 권장 | Workflow 가 한 번 실행된 뒤에 목록에 나타남 |
| 8 | 같은 Ruleset | Block force pushes, Restrict deletions | |
| 9 | 첫 게시 후 Packages → 각 패키지 → Package settings | Manage Actions access 에 이 저장소가 **Write** 로 연결되었는지 확인 | `image.source` 라벨로 자동 연결되는 것이 일반적 |
| 10 | 같은 화면 → Danger Zone | Visibility: 기본 **Private** 유지 권장. 공개가 필요할 때만 Public | 팀원 접근은 Manage access 에서 추가 |
| 11 | (선택) Settings → Environments | `ghcr` 같은 Environment 를 만들고 승인자·`release` 브랜치 제한 설정 후 publish Job 에 `environment:` 추가 | 현재 YAML 에는 미적용 |

## 10. 향후 확장

### 서비스 테스트 추가 (test extension)

서비스 담당자는 자신의 `Dockerfile` 에 `test` stage 를 추가하면 CI 가 자동으로 실행한다. Workflow 수정은 필요 없다.

```dockerfile
FROM python:3.12-slim AS base
WORKDIR /app
COPY requirements.txt .
RUN pip install -r requirements.txt
COPY src/ ./src/

FROM base AS test
COPY requirements-dev.txt ./
COPY tests/ ./tests/
RUN pip install -r requirements-dev.txt && python -m pytest tests

FROM base AS runtime          # 마지막 stage = 배포 이미지
CMD ["python", "-m", "src.main"]
```

- 마지막 stage 가 기본 빌드·게시 대상이므로 runtime stage 를 맨 아래에 둔다.
- 하드웨어가 필요한 테스트는 `test` stage 에 넣지 않는다.

### 통합 테스트

`tests/integration/` 에 파일이 추가되면 smoke Job 이 경고를 출력한다(실행하지 않음).
실행 방법이 정해지면 smoke 이후에 Compose 스택을 사용하는 integration Job 을 추가하고 `ci-result` 의 `needs` 에 포함한다.

### Release / Semantic Versioning

- `vX.Y.Z` Git tag push 시 동일 이미지에 semver 태그를 추가하는 Job (예: `docker/metadata-action`)
- 이미지 서명·provenance attestation (`actions/attest-build-provenance`)

### 중앙 PC 배포

- 중앙 제어 PC 에서 `compose.yaml` 의 `build:` 대신 GHCR 이미지(`image: ghcr.io/...:sha-...`)를 사용하는 배포용 compose 파일
- 자동 배포는 하지 않고, 배포할 SHA 를 지정해 수동 `docker compose pull && up -d`

### HIL (Hardware-in-the-Loop) 테스트

실제 MechDog 이 필요한 검증(P0-1 ~ P0-4 측정)은 일반 CI 에서 하지 않는다. 향후:

- 실험실 PC 를 **self-hosted runner** (label 예: `dogistics-hil`) 로 등록
- `workflow_dispatch` 로만 실행되는 별도 HIL Workflow, Environment 승인 필수
- Fork PR 코드가 self-hosted runner 에서 실행되지 않도록 제한
- 결과는 `docs/benchmarks/` 기록 규격(`contracts/schemas/metrics/`)으로 저장

# ADR-0002: GitHub Actions 단일 Workflow 기반 CI/CD 와 GHCR 이미지 게시

| 항목 | 내용 |
|---|---|
| 상태 | Accepted (초기) |
| 날짜 | 2026-11-07 |
| 관련 문서 | [ci-cd-architecture.md](../current/ci-cd-architecture.md), [docs/guides/ci-cd.md](../../docs/guides/ci-cd.md) |

## Context

- 4명이 서비스별로 병렬 개발하고 PR 로 `release` 에 통합한다.
- 현재 서비스는 실행 코드가 없는 scaffold 이며, 테스트도 없다.
- 실제 로봇 하드웨어는 CI runner 에 연결할 수 없다.
- 중앙 제어 PC 에 배포할 이미지를 커밋 단위로 추적할 필요가 있다.

## Decision

1. **단일 Workflow** (`ci-cd.yml`) 안에서 CI Job 들과 publish Job 을 `needs` 로 연결한다. 게시 Job 은 집계 Job `ci-result` 가 성공해야만 실행된다.
2. 통합 브랜치는 **`release`** 다. `release` 로의 push 에서만 이미지를 게시하고, PR 에서는 게시하지 않는다.
3. 서비스 목록은 `compose.yaml` 과 `services/` 에서 도출해 matrix 로 사용한다 (Workflow 에 하드코딩하지 않음).
4. Registry 는 **GHCR**, 이미지 이름은 `ghcr.io/<owner>/dogistics/<service>`, 태그는 **`sha-<full commit sha>`** 만 사용한다. `latest`·`stable` 등은 쓰지 않는다.
5. 서비스 테스트는 **Dockerfile 의 `test` stage** 규약으로 연결한다 (언어·프레임워크 비종속). 테스트가 없으면 "없음"으로 보고하고 성공으로 위장하지 않는다.
6. 애플리케이션이 없는 컨테이너의 기동 확인은 **Scaffold Smoke Test** 로 명시한다.
7. 권한은 기본 `contents: read`, publish Job 만 `packages: write`. 외부 Action 은 commit SHA 로 고정한다.

## Consequences

- Required status check 를 `CI result` 하나로 지정할 수 있어 matrix 서비스가 늘어나도 Ruleset 을 바꿀 필요가 없다.
- publish 는 build Job 과 별도로 다시 빌드한다 (GitHub Actions cache 로 대부분 재사용). 빌드 산출물 전달보다 단순하지만, 이론상 base image 갱신 사이에 차이가 생길 수 있다 → 필요해지면 base image digest 고정으로 해결.
- CI 성공은 하드웨어 동작을 보장하지 않으며, HIL 검증은 별도 Workflow 로 추가해야 한다.

## Revisit when

- 서비스가 런타임 healthcheck 를 갖추게 될 때 (smoke 를 실제 health 검사로 전환)
- 마일스톤 Release 를 시작할 때 (semver 태그 도입)
- self-hosted HIL runner 를 도입할 때

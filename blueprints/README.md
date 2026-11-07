# blueprints — 설계 청사진

Dogistics 의 **현재 합의된 설계**와 **설계 변경 이력**을 관리한다.

| 폴더 | 용도 |
|---|---|
| [`current/`](current/) | 지금 유효한 아키텍처·인터페이스·마일스톤·검증 계획. 항상 최신 합의 상태를 유지한다 |
| [`daily/`](daily/) | 날짜별 설계 변경 내역 (무엇을, 왜 바꿨는지) |
| [`decisions/`](decisions/) | Architecture Decision Record (ADR) — 되돌리기 어려운 결정의 근거 |

## current/

| 문서 | 내용 |
|---|---|
| [architecture.md](current/architecture.md) | 계층 구조, 서비스 책임, 아키텍처 원칙 |
| [interfaces.md](current/interfaces.md) | 서비스 Input/Output, 메시지 Producer/Consumer, MQTT Topic 초안 |
| [initial-validation-plan.md](current/initial-validation-plan.md) | 초기 기술 검증(P0-1 ~ P0-4) 목적·의존성·산출물 |
| [milestones.md](current/milestones.md) | 마일스톤 |
| [ci-cd-architecture.md](current/ci-cd-architecture.md) | CI/CD 파이프라인 구조, 서비스 빌드·검증 관계, 권한 모델 |

## 운영 규칙

- **형상관리의 실제 기준은 Git** 이다. `daily/` 는 설계 변경의 이유와 맥락을 설명하는 보조 기록이다.
- `current/` 를 수정하는 PR 에는 같은 날짜의 `daily/` 기록을 포함한다.
- 인터페이스 변경 시 [`contracts/`](../contracts/) 와 `current/interfaces.md` 를 **같은 PR 에서** 수정한다.
- 여러 모듈에 영향을 주거나 되돌리기 어려운 결정은 `decisions/ADR-NNNN-<slug>.md` 로 남긴다.

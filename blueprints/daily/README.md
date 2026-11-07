# blueprints/daily — 설계 변경 일지

날짜별로 설계 변경 내역을 기록한다. 코드·문서의 실제 이력은 Git 이 기준이며, 이 폴더는 **왜 바뀌었는지**를 설명한다.

## 작성 규칙

- 파일명: `YYYY-MM-DD.md` (예: `2026-11-07.md`). 같은 날 여러 변경은 한 파일에 항목을 추가한다.
- 아래 템플릿을 복사해서 사용한다 ([TEMPLATE.md](TEMPLATE.md) 와 동일).
- 변경 전/후는 구체적으로 작성한다 (스키마 필드, 서비스 책임, Topic 이름 등).
- 관련 Commit 또는 PR 링크를 반드시 남긴다.

## 템플릿

```markdown
# YYYY-MM-DD 설계 변경

## 변경 1: <짧은 제목>

| 항목 | 내용 |
|---|---|
| 날짜 | YYYY-MM-DD |
| 작성자 | |
| 변경 대상 | (예: contracts/schemas/robot-pose.v1, blueprints/current/interfaces.md) |
| 영향받는 모듈 | (예: localization, world-model) |
| 관련 Commit / PR | |

### 변경 전

### 변경 후

### 변경 이유

### 미해결 사항

- [ ]
```

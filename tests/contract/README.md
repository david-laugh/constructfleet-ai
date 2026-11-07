# tests/contract

데이터 계약(`contracts/`)의 일관성을 검사한다. CI Job `contracts` 에서 실행된다.

| 파일 | 내용 |
|---|---|
| `validate_contracts.py` | 모든 `contracts/schemas/**/*.schema.json` 을 JSON Schema **Draft 2020-12** 로 검증하고, 대응 예시 `contracts/examples/**/*.example.json` 이 스키마를 만족하는지(`date-time` 형식 포함) 확인 |
| `requirements.txt` | 고정 버전 의존성 (`jsonschema`, `rfc3339-validator`) |

검사 규칙:

- `$schema` 는 `https://json-schema.org/draft/2020-12/schema`
- `properties.schema_version.const` 는 파일명과 일치 (`robot-pose.v1.schema.json` → `"robot-pose.v1"`), `schema_version` 은 required
- 예시가 없는 스키마는 `SCHEMA-ONLY` 로 보고 (데이터 검증 안 됨 — 실패는 아님)
- 스키마가 없는 예시는 실패

```bash
python -m pip install -r tests/contract/requirements.txt
python tests/contract/validate_contracts.py
```

각 서비스가 실제로 발행하는 메시지의 계약 준수 테스트는 아직 없다 (서비스 구현 후 추가).

# contracts — 서비스 간 데이터 계약

Dogistics 서비스 간에 주고받는 메시지의 **JSON Schema** (Draft 2020-12)와 예시를 관리한다.
각 서비스는 구현 언어와 무관하게 이 스키마를 기준으로 메시지를 생성·검증한다.

> 상세한 생산자/소비자 관계와 MQTT Topic 초안은 [`blueprints/current/interfaces.md`](../blueprints/current/interfaces.md) 참고.

## 구성

```text
contracts/
├── schemas/                       # 운영 메시지 (서비스 간 실제 통신)
│   ├── robot-telemetry.v1.schema.json
│   ├── object-detection.v1.schema.json
│   ├── robot-pose.v1.schema.json
│   ├── world-state.v1.schema.json
│   ├── task-assignment.v1.schema.json
│   ├── robot-command.v1.schema.json
│   ├── command-result.v1.schema.json
│   ├── site-blueprint.v1.schema.json
│   ├── navigation-status.v1.schema.json
│   ├── local-observation.v1.schema.json
│   ├── shared-world.v1.schema.json
│   ├── shared-world-event.v1.schema.json
│   └── metrics/                   # 측정·실험 기록 (운영 메시지와 분리)
│       ├── vision-metrics.v1.schema.json
│       ├── motion-metrics.v1.schema.json
│       ├── pipeline-timing.v1.schema.json
│       └── localization-metrics.v1.schema.json
└── examples/                      # schemas/ 와 동일한 경로 구조의 유효 예시
```

| Schema | 용도 | Producer | 관련 검증 |
|---|---|---|---|
| `RobotTelemetry` | 로봇 동작 상태 | robot-gateway | P0-2 |
| `ObjectDetection` | 객체 검출 결과 (픽셀 좌표 + 선택적 지도 좌표) | perception | P0-1 |
| `RobotPose` | 공유 지도 기준 위치·방향 | localization | P0-4 |
| `WorldState` | 공유 지도·로봇·객체·작업 스냅샷 | world-model | — |
| `TaskAssignment` | 작업 수준 할당 | coordinator | — |
| `RobotCommand` | 구동 명령 (ttl 포함) | coordinator | P0-2, P0-3 |
| `CommandResult` | 명령 실행 상태 | robot-gateway | P0-2, P0-3 |
| `VisionMetrics` | 프레임 수신·처리 성능 | perception | P0-1 |
| `MotionMetrics` | 이동 명령 대비 실측 | robot-gateway (+수기 측정) | P0-2 |
| `PipelineTiming` | 인식→판단→제어 단계별 시각 | 다수 서비스 | P0-3 |
| `LocalizationMetrics` | 추정 위치 vs ground truth | localization | P0-4 |
| `SiteBlueprint` | 현장 도면 (정적: 크기·구역·장애물·자재·계획 시작 위치), `map` 좌표계 정의 | dashboard | Part B 지도 |
| `NavigationStatus` | 경로 요청 응답 (이동 가능 여부·오류 코드, 실행 여부) | localization (Part B) | Part B·D 연동 |
| `LocalObservation` | 로봇 1대의 관측 셀 (free / occupied, 목록 밖 = unknown) + 관측 시점 Pose·센서·신뢰도 | 로봇 관측 처리 (현재 시뮬레이터) | Part B Shared World Model |
| `SharedWorld` | 융합 관측 층 + 동적 장애물 + 관측 불일치 + 로봇 상태표, `shared_map_version` | localization (Part B) | Part B·D 연동 |
| `SharedWorldEvent` | 공유 지도 갱신 이벤트 (반영·거부·불일치·만료) | localization (Part B) | — |

## 공통 규칙

| 항목 | 규칙 |
|---|---|
| 버전 | 모든 메시지는 `schema_version` (`<name>.v<major>`) 를 포함한다. 호환되지 않는 변경은 새 major 버전 파일을 추가한다 |
| 로봇 식별 | `robot_id` = `mechdog-NN` (예: `mechdog-01`) |
| 시각 | UTC, ISO 8601, `Z` 접미사 (예: `2026-11-07T05:30:12.120Z`) |
| 단위 | 거리 `_m`, 각도 `_rad`, 시간 간격 `_ms`, 속도 `_mps` / `_radps` — 필드명 접미사로 단위를 표기 |
| 좌표계 | 공유 지도 = `map_id` 기준 2D 평면, 오른손 좌표계, heading 은 +x 기준 반시계(CCW) 양수, 범위 (-π, π] |
| 픽셀 vs 지도 | 픽셀 좌표는 `*_px` (원점 좌상단), 지도 좌표는 `x_m`/`y_m`. 두 좌표를 같은 필드에 섞지 않는다 |
| 미측정 값 | **0 으로 채우지 않는다.** nullable 필드는 `null`, 선택 필드는 생략 |
| 영상 | 이미지/영상은 MQTT JSON 에 넣지 않는다. 별도 영상 인터페이스로 전달하고 메시지는 `frame_id` 로만 참조 |
| 명령 구분 | `TaskAssignment`(무엇을 할지) ≠ `RobotCommand`(어떻게 움직일지) |
| 명령 만료 | `RobotCommand.timestamp + ttl_ms` 이후 도착한 명령은 실행하지 않고 `CommandResult.status = expired` |
| 필수/선택 | 스키마의 `required` 가 필수 필드. 선택 필드는 description 에 `(optional)` 로 표기 |

## 예시 데이터

`examples/` 의 값은 **형식 예시**이며 실제 측정값이 아니다.

## 변경 절차

1. 스키마와 예시를 함께 수정한다.
2. [`blueprints/current/interfaces.md`](../blueprints/current/interfaces.md) 를 동시에 갱신한다.
3. [`blueprints/daily/`](../blueprints/daily/) 에 변경 이력을 남긴다.
4. 영향받는 모듈 담당자를 PR 리뷰어로 지정한다.

예시 검증 자동화(`tests/contract/`)는 아직 구현되지 않았다.

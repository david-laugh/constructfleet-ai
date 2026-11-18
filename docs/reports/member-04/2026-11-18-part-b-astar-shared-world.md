# Part B — A* 경로 계획 · 가상 4대 Shared World Model (2026-11-18)

**작성자:** 이규혁 (Part B — Exploration & Navigation)

> **범위: PC 시뮬레이션.** 실제 MechDog·카메라·SLAM·브로커는 쓰지 않았다. 모든 Pose 는 `robot-pose.v1` 의
> `source: simulated` 이고, 로봇은 경로를 따라 움직이지 않는다. 아래 경로는 **격자 계획**이지 주행 결과가 아니다.

실행: `cd services/localization; $env:PYTHONPATH="src"; python -m localization.nav sim-shared-world --seed 7`
→ `data/outputs/nav/shared_world_<시각>/index.html` (단계별 화면), `summary.json`, PNG 9 장.

## A. 기존 코드 조사 결과

| 확인 항목 | 기존 상태 (11-17, 미커밋 `nav/`) | 이번 처리 |
|---|---|---|
| Occupancy Grid | `NavGrid`: 5 cm, uint8 5 클래스 (free / turn_restricted / inflated / occupied / keep_out), 행 0 = 아래 | 그대로 사용. **`observed` 층** 추가 (관측 장애물도 같은 팽창 규칙) |
| 좌표 변환 | `world_to_cell`, `cell_to_world`, `map` 좌표계 | 그대로 |
| 팽창·회전 제한 | lethal = 몸폭/2 + 2 cm, turn = 회전 반경 14.5 cm + 2 cm (`RobotSpec` 실측·유도값) | 그대로. A* 는 turn_restricted 에 가중치, 회전 지점을 `turns` 로 보고 |
| 경로 / 도달 가능 | `NavGrid.plan()` = 8 방향 Dijkstra + 시야선 단순화. 모서리 통과 검사 없음 | **A* 로 교체** (같은 시그니처, 같은 오류 코드), 모서리 통과 금지 추가 |
| A* | 없음 | `nav/astar.py` 신규 |
| MAPF | `mapf.py`: `TimedPath`, `RobotNavState`, 충돌 검출, 예약표 (알고리즘 없음) | `RobotNavState` 재사용 → `SharedWorldModel.mapf_snapshot()` |
| Pose·버전 | `LocalizationManager`, `MapPoseObservation(source="simulated")`, `robot_pose_message`, `grid.version()` | 가상 로봇마다 그대로 사용 → 계약에 맞는 RobotPose |
| MQTT | 브리지 토픽, `LoopbackBroker` (테스트 전용 가짜 브로커), `PahoTransport` | 같은 버스·같은 JSON 으로 새 토픽 3 개 |
| 시뮬레이션 | `explore/sim.py` (초음파 탐사용, 벽 선분 세계) | 목적이 달라 재사용하지 않음. 지도는 `NavGrid` 로 통일 |

호환성: 기존 `test_nav_foundation.py` 29 개는 A* 교체 후에도 모두 통과 (`check_navigation` 응답 형식 동일, `plan` 객체에 키만 추가 — navigation-status 스키마의 `plan` 은 추가 키 허용).
`robot-pose.v1` 이 `robot_id` 를 `^mechdog-[0-9]{2}$` 로 고정하므로 과제의 `dog1..dog4` 는 **표시용 별칭**이고 메시지 ID 는 `mechdog-01..04` 다.

## B. A* 구현 결과

- **방식**: 4/8 방향 격자 A*. 대각선 이동은 양쪽 직교 이웃이 모두 통행 가능할 때만 허용 (장애물 모서리 통과 금지). 이동 비용 = 길이 × (1 + 셀 가중치), 가중치 ≥ 0 이라 octile(8)·manhattan(4) 휴리스틱이 admissible → 격자 최적 비용. 8 방향 + manhattan 조합은 거부(과대 추정).
- **가중치 (설정값)**: turn_restricted 0.5 (회전 가능한 곳 선호), unknown 0.5 (공유 지도에서 아무도 안 본 곳 — 통행은 허용, 선호하지 않음).
- **출력** (`PlanResult`): ok, error_code, reason, 셀 경로, 시야선 단순화 웨이포인트(m), 길이(m), 비용, 확장 노드 수, 사용한 지도 버전(`map_id`, `map_version`, `dynamic_revision`, `shared_map_version`), 회전 목록(위치·각도·그 셀이 제자리 회전 가능한지).
- **예외**: `OUT_OF_MAP`, `START_BLOCKED`, `GOAL_BLOCKED` (어느 클래스인지 이유에 표시), `NO_PATH`, `BAD_REQUEST` (NaN 등). 기존 `NAV_ERRORS` 안에서만 쓴다.
- **주행 가능성은 확정하지 않음**: 모든 결과에 "grid path only" 경고. 방향, 회전 시간, 측정된 좌측 드리프트(0.2 m/m), 정지 미끄러짐, 다른 로봇은 B-06 경로 추종 / MAPF 몫.

검증 (과제 4.3):

| 경우 | 결과 |
|---|---|
| T1 장애물 없음 | 직선 2 웨이포인트, 비용 = Dijkstra(휴리스틱 0) 비용 |
| T2/T3 벽 우회 | 벽 끝 위로 돌아감, 비용 = Dijkstra 최적, 확장 노드는 더 적음 |
| T4 도달 불가 | `NO_PATH` + 지도 버전 |
| T5 시작/목표가 장애물·팽창 영역 | `START_BLOCKED` / `GOAL_BLOCKED` (팽창 여유 안쪽도 거부) |
| T6 지도 밖 / NaN | `OUT_OF_MAP` / `BAD_REQUEST` |
| T7 장애물 이동 | 기존 경로가 막힘 감지 → 새 경로가 더 길고 `dynamic_revision` 1, 장애물 제거 시 원래 길이 |
| 모든 성공 경로 | 연속 셀 인접, 모서리 통과 없음, 단순화 선분도 통행 가능 셀만 지남 |

시나리오 A (데모 도면, dog1 시작 위치 (0.6, 0.2) → 구역 C (2.4, 2.55)):

| | 길이 | 비용 | 확장 노드 | 웨이포인트 |
|---|---|---|---|---|
| 도면만 | 2.968 m | 60.9 | 173 | — |
| + 상자 (운영자 입력) | 3.052 m | 63.8 | 324 | 4 |

상자를 넣은 뒤 경로가 막힌 셀을 지나는 표본 0, 상자 이전 경로는 64 표본이 상자에 걸린다 (`summary.json`).

## C. Shared World Model 설계

```
GroundTruth (시뮬레이터 전용) ──observe()──▶ 각 로봇: 자기 셀만 받음
VirtualRobot ×4 ── local-observation.v1 ──▶ dogistics/robots/{id}/nav/observation ─┐
            ── robot-pose.v1 (simulated) ─▶ dogistics/robots/{id}/pose ──────────┤
            ── navigation-status.v1 ──────▶ dogistics/robots/{id}/nav/status ────┤
                                                                                 ▼
                                       WorldModelNode → SharedWorldModel (메시지로만 입력)
                                                                                 │
          dogistics/nav/world (retain, shared-world.v1) ◀───────────────────────┤
          dogistics/nav/world/events (shared-world-event.v1) ◀──────────────────┘
VirtualRobot ◀── nav/world 수신 → 자기 경로 차단 확인 → 막혔으면 A* 재실행
```

- **분리**: `VirtualRobot` 은 GroundTruth 도 SharedWorldModel 객체도 참조하지 않는다 (테스트로 확인). 버스 메시지만 재생해서 새 모델에 넣으면 같은 공유 지도가 나온다 (`test_t6_world_model_never_reads_robot_internals`).
- **Local Map vs Shared Map**: Local = 그 로봇 센서가 본 것만 (최신 관측이 이김, 센서 1 개). Shared = 4 대 관측을 출처·시각·신뢰도와 함께 융합, `conflict` 상태 추가, 정적 도면 층은 별도(`dogistics/nav/map`).
- **관측 형식** (`local-observation.v1`): observation_id, robot_id, timestamp(+basis), map_id/map_version, frame_id = `map`, resolution_m + grid_size (셀 인덱스 정의), observer_pose (+localization_status, source), sensor, cells{free, occupied} (나머지는 unknown), objects (요약), confidence, source.
- **센서 모델**: HFOV 32.4° (**실측**, mechdog-01 보정), 거리 1.2 m·최소 0.10 m·신뢰도 0.9 (**가정**), 레이캐스트 + 가림, keep_out 은 물리 장애물이 아니므로 바닥으로 보임, 다른 로봇은 장애물로 모델링하지 않음. `ObservationNoise` (오검출·미검출 확률, 허상 영역) 로 불일치 주입 가능.

**융합 규칙** (`FusionPolicy`, 모두 설정값 → 테스트에서 바꿔 검증):

| 단계 | 규칙 |
|---|---|
| 메시지 거부 | 스키마, `MAP_MISMATCH`, `FRAME_MISMATCH` (map 이외), `GRID_MISMATCH`, `DUPLICATE` (observation_id), `STALE` (> 5 s), `FUTURE` (> 1 s), `UNLOCALIZED_OBSERVER`, `LOW_CONFIDENCE` (< 0.5, 이력에는 기록) |
| 오래된 관측 | 셀의 최신 주장보다 오래된 관측은 덮어쓰지 않음 |
| → occupied | 즉시 반영 (보수적). 단 **다른 로봇**이 2 s 안에 free 라고 했으면 `conflict` |
| → free | unknown 은 즉시. occupied/conflict 는 더 새로운 free 관측 **2 회** 후에만 해제 |
| conflict | 경로 계획에서 장애물로 취급, 양쪽 주장(로봇·관측 id·시각) 기록, 재관측 필요. 더 새로운 occupied → occupied, free 2 회 → free |
| 만료 | 동적 장애물 15 s 미확인 → 재관측 필요 표시 (여전히 막음), 60 s → **unknown** (free 아님). free 30 s → unknown. conflict 는 만료 안 됨 |
| 정적 도면 | 관측으로 지우지 않음. 도면 장애물 자리에서 free 관측 = `static_contradictions` 카운트 (도면 갱신 신호) |
| 버전 | 관측 층이 바뀔 때마다 `shared_map_version` + 1 |

**Robot State**: robot_id, pose (map 좌표, 지도 불일치면 null), localization_status, pose_source, pose_stale, last_seen, map_consistent / map_issue, current_goal (`nav/request`·`nav/status`), navigation_status, 관측 수락·거부 수와 마지막 거부 사유. 실제 SLAM 연결 시 `robot-pose.v1` 생산자만 바뀌면 되고 (source `visual_slam`), 모델 쪽 변경은 없다.

## D. 4대 로봇 시뮬레이션 결과

**시나리오 B** (seed 7 무작위 배치, 배치 검증 문제 0, 같은 seed = 같은 배치, seed 0–19 모두 유효):

| 로봇 | 위치 (x, y, yaw) | 본 free / occupied 셀 | 공유로만 알게 된 셀 | 본 물체 |
|---|---|---|---|---|
| dog1 | (2.225, 2.725, 2.50) | 41 / 0 | 434 | — (모서리 쪽) |
| dog2 | (0.825, 1.925, 1.73) | 163 / 0 | 312 | — |
| dog3 | (0.875, 2.525, −1.26) | 193 / 3 | 279 | 상자 위쪽 (도면에 없음) |
| dog4 | (1.875, 0.825, 2.35) | 103 / 6 | 366 | 상자 아래쪽 (도면에 없음) |

관측 메시지 4 개 수락, 반영 셀 509, 공유 지도: free 466 / occupied 9 / unknown 3000, `shared_map_version` 5. 공유 지도의 관측 셀 = 4 대 로컬 관측의 합집합 (테스트로 확인).

**시나리오 C** (공유 정보로 재계획, 배치 검증 문제 0):

1. dog2 (0.35, 1.35, 서쪽을 봄) 가 목표 (2.3, 1.35) 로 계획 — 공유 지도 v4, 상자 자리는 unknown → **직선 1.95 m**. 실제 세계 기준 이 경로는 상자에 64 표본 충돌.
2. dog1 (1.0, 0.85, 상자 쪽) 이 관측 → `dogistics/robots/mechdog-01/nav/observation` → 공유 지도 v5.
3. dog2 는 상자를 한 번도 보지 않았다 (상자 30 셀 모두 dog2 로컬 지도에서 unknown).
4. dog2 가 v5 스냅샷 수신 → 기존 경로 3 셀 차단 → A* 재실행 → **2.074 m** (상자 아래로 우회, 웨이포인트 (1.975, 1.075) 경유), 실제 세계 충돌 0. `nav/status` 에 `planned`, 사유 "replanned: previous path blocked (3 cells) after shared map v5", `execution: not_implemented`.
5. 중앙 모델이 같은 지도로 계획해도 2.074 m (로봇과 같은 해석).

**시나리오 D** (관측 불일치): dog3 가 free, 0.5 s 뒤 dog4 가 같은 곳에 장애물(주입한 허상)을 보고 → **conflict 3 셀**, 경로 계획에서 막힘, 양쪽 주장 기록 (`mechdog-03 free obs-…-000001`, `mechdog-04 occupied obs-…-000001`). 3 s 뒤 dog3 재관측 1 회 → 여전히 3 셀, 2 회 → 0 셀 (해제).

## E. MQTT 및 인터페이스 변경

| 토픽 | 메시지 | 비고 |
|---|---|---|
| `dogistics/robots/{id}/nav/observation` | `local-observation.v1` (신규 계약) | QoS 1, no retain |
| `dogistics/nav/world` | `shared-world.v1` (신규 계약) | QoS 1, retain |
| `dogistics/nav/world/events` | `shared-world-event.v1` (신규 계약) | QoS 1, no retain |
| 기존 `.../pose`, `.../nav/status`, `.../nav/request`, `site/blueprint` | 변경 없음 | 모델이 구독 |

- **ACL 변경 없음**: 세 토픽 모두 기존 `dogistics-pc` 의 `dogistics/nav/#`, `dogistics/robots/+/nav/#` 범위. 로봇이 직접 관측을 발행하게 될 때만 `pattern write dogistics/robots/%u/nav/observation` 추가 필요 (지금은 추가하지 않음).
- 문서: `blueprints/current/interfaces.md` §4.2, `contracts/README.md`, 예시 3 개 (실제 시뮬레이션 메시지에서 생성).
- **Part A** (대시보드): `dogistics/nav/world` 를 구독해 공유 지도·불일치·로봇 상태 표시, `events` 를 로그로. **Part C**: 지금의 `detections` → 동적 장애물 경로는 유지. 이후 검출을 셀로 투영해 `nav/observation` 으로 내면 같은 융합을 탄다 (source `camera_detection`). **Part D**: 작업 할당·상태 머신은 Part D 소관. 공유 지도와 로봇 상태표를 읽기만 하고, 목표는 기존 `nav/request` 로 보낸다.
- **실제 브로커 Pub/Sub 미시험**: 2026-11-18 PC 에서 127.0.0.1:1883/1884 응답 없음, Docker 데몬 꺼짐. 같은 JSON·토픽으로 `LoopbackBroker` (가짜 브로커) 에서만 검증했다. `WorldModelNode` 는 `PahoTransport` 와 같은 인터페이스를 쓰지만 실제 브로커 연결은 아직 확인하지 않았다.

## F. 테스트 결과

```powershell
cd services/localization
.venv\Scripts\python.exe -m pytest tests -q        # 210 passed (기존 180 + 신규 30), 약 93 s
.venv\Scripts\python.exe -m pytest tests/test_nav_shared_world.py tests/test_nav_foundation.py -q   # 59 passed
```

| ID | 테스트 | 결과 |
|---|---|---|
| T1 | 단일 A* (빈 지도·데모 도면, Dijkstra 와 비용 일치) | 통과 |
| T2 | 장애물 회피 (셀·단순화 선분·모서리) | 통과 |
| T3 | 무작위 배치 유효·재현 (seed 20 개), 잘못된 배치 검출 | 통과 |
| T4 | 관측 범위·시야각·가림, 로봇은 자기 쐐기만 앎 | 통과 |
| T5 | 관측이 버스 메시지로 전달 (4 메시지, 토픽별) | 통과 |
| T6 | 융합 = 합집합, 메시지 재생으로 같은 지도 | 통과 |
| T7 | 중복·늦게 온 관측·오래된/미래 메시지·저신뢰·미측위 관측자·도면 장애물 보호·해제 2 회·만료 → unknown | 통과 |
| T8 | 불일치 감지·기록·막음·해제, 시간창 정책 | 통과 |
| T9 | 공유 장애물로 dog2 재계획 (전: 실제 충돌, 후: 충돌 0), 무관한 갱신에는 재계획 없음 | 통과 |
| T10 | 지도 id/버전·좌표계·격자 불일치 거부, Pose 지도 불일치, 다른 버전 공유 지도 무시 | 통과 |
| 계약 | 버스의 모든 `local-observation` / `shared-world` / `shared-world-event` / `robot-pose` / `navigation-status` 메시지와 예시 3 개가 스키마 통과 | 통과 |

참고: 이전에는 `jsonschema` 가 venv 에 없어 계약 테스트 1 개가 skip 되었다. 이번에 venv 에만 설치했다 (`requirements-dev.txt` 는 바꾸지 않음 — 추가할지 결정 필요).

**한계**: 센서 거리·신뢰도는 가정값, 노이즈 없는 결정론적 관측이 기본. 로봇끼리 서로를 장애물로 보지 않음. 로봇은 움직이지 않음 (경로 추종·시간 진행 없음). 시나리오 C/D 배치는 이야기를 보장하려고 지정한 값 (무작위 배치와 같은 검증을 통과). 공유 지도는 한 프로세스 안의 가짜 브로커에서만 오갔다.

## G. 다음 단계

**MAPF**: `mapf_snapshot()` 이 이미 공유 격자(팽창 포함)·unknown 마스크·로봇별 `RobotNavState`(pose·goal·상태)·지도 버전·로봇 반경을 준다. 남은 것: 같은 시각 기준 `TimedPath` 생성 (A* 를 시공간으로 확장 = Cooperative A*), `ReservationTable` 연결, 로봇 발자국 셀 반경(`min_sep_cells`) 결정, 우선순위 규칙(Part D 와 합의). CBS 는 그 위에 충돌 분기만 추가. **독립 A* 4 개는 로봇 간 충돌을 막지 않는다** — 4 대 동시 이동은 MAPF 전까지 안전하다고 보지 않는다.

**실제 SLAM Pose 연결**: 가상 로봇의 `MapPoseObservation(source="simulated")` 를 `NavigationFoundation.feed_slam_frame` 결과로 바꾸면 `robot-pose.v1` 이 `visual_slam` 으로 나간다. 관측 쪽은 Part C 검출(`map_position`) 또는 깊이 없는 단안 카메라 한계 때문에 초음파·검출 투영을 셀로 바꾸는 생산자가 필요하다. 관측자 Pose 가 `localized/degraded` 가 아니면 모델이 거부하므로, 11-17 결론대로 **실제 Localization 이 아직 검증되지 않은 상태에서는 실물 관측이 공유 지도에 들어가지 않는다**.

**실물 검증 전 해결할 것**: (1) 실제 브로커에서 같은 Pub/Sub 재확인 (지난 메모: PC LAN IP 바인딩 확인), (2) 관측 거리·검출 신뢰도 실측, (3) Pose 오차를 셀 팽창에 반영 (지금은 관측 셀을 그대로 씀), (4) B-06 경로 추종 — 회전 지점·드리프트 보정, (5) 로봇 자신/다른 로봇을 장애물에서 제외하는 규칙, (6) 서보 오프셋 복구 등 기존 안전 체크 후에만 실물 이동.

## H. Git 변경 요약 (커밋하지 않음)

브랜치 `feature/part-b-nav-foundation`. 11-17 의 미커밋 변경은 **덮어쓰지 않았다**: `interfaces.md`, `contracts/README.md`, `services/localization/README.md` 는 해당 절 끝에 추가만 했고, `grid.py`·`messages.py`·`__main__.py` 는 필요한 부분만 고쳤다. `robot-pose` 스키마, ACL, Dockerfile, `slam/session.py` 는 손대지 않았다.

| 구분 | 파일 |
|---|---|
| 신규 | `nav/astar.py`, `nav/observation.py`, `nav/world_model.py`, `nav/multisim.py`, `nav/scenarios.py`, `nav/sim_viz.py`, `tests/test_nav_shared_world.py`, `contracts/schemas/{local-observation,shared-world,shared-world-event}.v1.schema.json` + examples, 이 보고서 |
| 수정 | `nav/grid.py` (observed 층, `plan()` → A*, `PlanResult` 필드, 저장/불러오기에 observed 층), `nav/messages.py` (토픽 3 개), `nav/__main__.py` (`sim-shared-world`), `interfaces.md` §4.2, `contracts/README.md`, `services/localization/README.md` §22 |
| 테스트 | 전체 210 통과 |

PR 에 넣을 내용: 위 표 + "A* 가 기존 Dijkstra `plan()` 을 대체 (응답 형식 호환)" + "새 MQTT 토픽 3 개, ACL 변경 없음" + "시뮬레이션 전용, 실제 브로커·로봇 미검증". 11-17 작업(nav 기반, SLAM Lost 분석)과 한 PR 로 묶을지, 커밋을 나눌지 결정 필요.

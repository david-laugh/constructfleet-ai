# 작업 보고서 — 2026-11-20 (Part B: A* Navigation 실물 적용 전 Dashboard 기반 가상 주행 검증)

| 항목 | 내용 |
|---|---|
| 작성자 | 이규혁 (Part B — Exploration & Navigation) |
| 담당 모듈 | `services/localization/src/localization/nav/dashsim/` (신규), `nav/__main__.py` (CLI 2개 추가) |
| 작업 날짜 | 2026-11-20 |
| 브랜치 | `feature/part-b-astar-dashboard-sim` (`origin/release` @ `d135237` 기준, PR #28 머지 후) |
| 관련 문서 | [11/28 실물 2대 테스트 준비 · Part D 연동](2026-11-20-part-b-1128-real-test-prep.md), [MAPPO v2 보고서](2026-11-20-part-b-mappo-v2-long-training.md) |

> **모든 결과는 PC 시뮬레이션이다.** 가상 MechDog 1–2대만 썼다. 실제 로봇, 펌웨어, MQTT 브로커, 팀 대시보드에는 어떤 명령도 보내지 않았다.
> 이 보고서의 `arrived` 는 **가상 로봇의 도착**이다. 실제 MechDog 도착 검증이 아니다.

---

## 1. 결론

1. **A\* 경로 계획부터 목표 도달 판정까지 한 화면에서 검증할 수 있다.** Part B 전용 Dashboard(`http://127.0.0.1:8096/`)를 만들었다. 한 화면에서 아래 과정이 이어진다.
   - 경로 계획: A\* 경로 → waypoint → Macro-Action
   - 실행: Safety Checker → 연속 Pose 갱신 → 재계획
   - 판정: 최종 Pose 로 도착을 판정
2. **기존 구현을 재사용했다.** env, A\* 컨트롤러, motion, collision, Shared World Model 은 수정하지 않았다. 새 코드는 Part B 폴더 안의 래퍼(서브클래스)와 화면뿐이다.
3. **시나리오 17개가 모두 기대 결과를 충족했다** (모서리 회복 규칙 켬).
   - 1대 S1–S7: 장애물 없음, 우회, 방향 전환, 지도·목표 변경, 동적 장애물, 위치 상실, 실측 오차
   - 2대 A–D: 독립 목표, 교차, 좁은 통로, Shared World 재계획, Pose 지연, 지도 지연, 지도 버전 오류, 1대 위치 상실
   - "정지해야 하는" 시나리오도 기대대로 안전 정지했다. Lost, POSE_STALE, MAP_MISMATCH 가 여기에 해당한다.
4. **재현 가능한 무작위 미션 결과** (평가용 seed, 1대 30개·2대 30개):

   | | 1대 30 미션 | 2대 30 미션 (로봇 60대) |
   |---|---|---|
   | 모서리 회복 켬 | 29/30 (96.7 %) | 57/60 (95.0 %) |
   | 기존 동작 | 26/30 (86.7 %) | 55/60 (91.7 %) |

   - 도착 오차: 평균 0.10 m, 최대 0.119 m (허용 0.12 m)
   - 실제 이동 / 계획 경로: 1.00–1.07
5. **실물 적용 전에 고쳐야 할 문제 4가지를 찾았다.**
   - (a) **기존 A\* 추종기의 모서리 무한 루프**
     - 원인: 경로는 장애물에서 0.083 m(로봇 폭/2 + 여유)만 띄운다. Safety Checker 는 길이 0.237 m 몸체로 검사한다. 그래서 같은 전진이 계속 거부되고, 재계획해도 같은 경로가 나온다.
     - S2 에서 거부 118회 후 정지했다. 무작위 1대 미션 30개 중 3개도 같은 이유로 실패했다.
     - Part B 서브클래스에 회복 규칙을 넣어 해소했다(§5.1).
   - (b) **카메라 시야 밖 장애물과의 충돌.** 시야각은 ±16° 이고 접촉 센서가 없다. 옆에 있는 숨은 장애물에 3회 충돌했다(seed 10000503).
   - (c) **먼저 도착한 로봇이 길을 막는 문제.** 도착한 로봇이 목표 위치에 그대로 서 있어 다른 로봇을 막았다. 2대 미션 30개 중 2개에서 생겼다. 비켜 주는 규칙이 없다.
   - (d) **좁은 통로 정면 대치 교착.** 폭 0.36 m 통로에서 생긴다. 독립 A\* 는 MAPF 가 아니어서 생기는 한계이고, 교착으로 감지·기록된다.
6. **Pose 신선도 검사를 추가했다.** 기존 컨트롤러는 `loc_status` 만 보기 때문에, 1.5 s 늦게 들어온 Pose 로도 계속 움직인다. Part B 서브클래스는 Pose 가 1 s 보다 오래되면 정지한다(POSE_STALE).
7. **다른 팀원의 파일은 바꾸지 않았다**(§10). Dashboard 지도 그리기 코드는 읽기 전용 복사본으로 썼다. 필요한 공용 계약 변경은 코드가 아니라 제안으로 남겼다([준비 문서](2026-11-20-part-b-1128-real-test-prep.md) §4).

## 2. 기존 코드 조사

### 2.1 팀 Dashboard (`services/dashboard`, Part A — 읽기만 함)

| 기능 | 위치 | 이번 작업에서 |
|---|---|---|
| 지도 그리기 (좌표 m, 원점 왼쪽 아래, y 위쪽 → SVG) | `static/map-core.js` (`MapCore.frame/draw/drawItem`) | **읽기 전용 복사** (`dashsim/static/map-core.js`, 헤더에 출처·커밋 `b6ae3f6`, 본문 동일함을 diff 로 확인) |
| 지도 편집 (작업구역·자재·장애물·벽·버켓·로봇 출발) | `static/editor.js`, `maps.py` (버전 저장 `data/maps/<id>/vNNN.json`) | 편집기는 복제하지 않음. 저장된 지도는 adapter 로 읽기 전용 변환 |
| 디지털 트윈 (로봇 위치·방향) | `static/twin.js` | 로봇 몸체·방향 표시 방식을 같은 스타일로 다시 작성 |
| 로봇 카드·버튼·명령 | `static/app.js`, `server.py` (aiohttp, WebSocket `/ws`, MQTT) | 복제하지 않음. 정지 명령·음성·LLM·MQTT 와 **연결하지 않음** |
| 도면 메시지 | `maps.to_message()` → `dogistics/site/blueprint` | 필드가 Part B 파서와 다름(§9) → `adapter.py` 로 변환, 계약 변경은 제안만 |

### 2.2 Part B Navigation (재사용)

| 구성 | 파일 | 확인 결과 |
|---|---|---|
| A\* | `astar.py` `plan_on_grid` (8-연결, LOS 단순화) | 그대로 사용 |
| Waypoint 추종 + 재계획 | `controllers.py` `AStarNavigationController` | 그대로 사용 (서브클래스로 2개 규칙 추가, §5) |
| 연속 좌표 이동 | `motion.py` (8개 Macro-Action, 실측 속도 9.1 / 6.8 cm/s, 11.0 / 10.1 °/s, 정지 안정 0.6 s) | 그대로 사용. 값은 `explore/config.py` `RobotSpec` 한 곳에서 온다 |
| 충돌 판정 / 실행 안전 | `collision.py` `CollisionValidator` (truth), `ExecutionSafetyChecker` (배포 가능 정보만) | 그대로 사용, 끄지 않음 |
| Shared World Model | `world_model.py`, `observation.py` (카메라 ray-casting, FOV 32.4° 실측, 거리 1.2 m 가정) | 그대로 사용 |
| 시뮬레이션 환경 | `marl/env.py` `MultiRobotNavEnv` | 그대로 사용. 목표 도달 판정은 이미 있었다(0.12 m). 단, 운영자 이벤트·로봇별 허용 오차·Pose 신선도·세션 종료 조건이 없었다 → 서브클래스로 추가 |
| 기존 시각화 | `episode_viz.py` (정적 HTML) | 재생 전용이라 조작 불가 → 이번 Dashboard 가 조작·검증 계층 |

## 3. 구현 (신규 `nav/dashsim/`)

```text
지도 (config/blueprints · Part B 테스트 지도 · Dashboard 저장 지도 → adapter)
  → SimSession ─ ScriptedNavEnv(MultiRobotNavEnv)            연속 Pose, Macro-Action, 충돌 판정, Safety Checker,
               │                                             공유 지도, 관측, + 운영자 이벤트 / 위치 오차 / Pose 지연
               └ GuardedAStarController(AStarNavigationController)   A* + 추종 + 재계획, + Pose 신선도 / 모서리 회복
  → 로봇별 도착 판정 · 종료 조건 · 결과 기록 (result.json, events.jsonl, trajectories.json)
  → FastAPI (127.0.0.1:8096) + 화면 (static/)            MQTT 없음, 실제 로봇 네트워크 접근 없음
```

| 파일 | 내용 |
|---|---|
| `session.py` | `ScriptedNavEnv`, `GuardedAStarController`, `SimSession` (plan / step / run / stop, 상태, 결과) |
| `scenarios.py` | 시나리오 17개와 기대 결과, 재현 가능한 무작위 미션, 기대 결과 검사 |
| `evaluate.py` | 일괄 평가 (`summary.json`, `robots.csv`, `index.html`, `runs/`) |
| `server.py`, `static/` | 화면과 HTTP API |
| `adapter.py` | Dashboard 지도 문서 ↔ Part B blueprint (읽기 전용) |
| `tests/test_nav_dashsim.py` | 36개 테스트 |

### 3.1 한 tick 의 처리 순서 (0.5 s)

1. 운영자 이벤트를 적용한다 (tick 사이).
2. 판단이 필요한 로봇을 고르고, 각자의 `AgentView` 를 만든다. 들어가는 정보는 청사진, 공유 지도, 자기 관측, **추정** Pose 다.
3. A\* 컨트롤러가 waypoint 를 Macro-Action 으로 바꾼다.
4. Execution Safety Checker 가 각 행동을 허용하거나 거부한다(거부되면 STOP).
5. `CollisionValidator` 가 연속 이동을 substep 단위로 나눠 실제 접촉을 확인한다. 이것만 truth 를 쓴다.
6. 연속 Pose 를 갱신하고 관측을 발행한 뒤 공유 지도를 융합한다.
7. 공유 지도 버전이 바뀌고 경로가 막혔으면 재계획한다.
8. 도착 판정: 시뮬레이터 **최종 Pose** 와 목표의 거리를 로봇별 허용 오차와 비교한다.
9. 종료 조건을 확인하고 상태와 결과를 기록한다.

### 3.2 상태와 결과

| 화면 상태 | navigation-status.v1 | 최종 상태 (`final_status`) | 조건 |
|---|---|---|---|
| PLANNING | `planned` | — | 경로만 생성. **도착 아님** (테스트 `test_planned_is_not_arrived`) |
| EXECUTING | `moving` | — | 이동 중 (거부 후 대기 포함) |
| ARRIVED | `arrived` | `arrived` | 최종 Pose 가 목표에서 허용 오차 안 |
| BLOCKED | `blocked` | `blocked` | 경로 없음 10 s, 정체 60 s, 교착, 도착 로봇에 막힘 |
| BLOCKED (진행 중) | `blocked` | `localization_lost` | Lost 15 s 지속 (정지 유지) |
| FAILED | `failed` | `failed` | POSE_STALE 15 s, 충돌 3회 |
| FAILED | `failed` | `timeout` | 최대 시간 |
| STOPPED | `failed` | `stopped` | 운영자 Stop |
| FAILED | `rejected` | `rejected` | 시작·목표가 맵 밖이거나 막힘, MAP_MISMATCH |

결과 레코드(로봇마다):
- 미션 정보: Robot ID, Mission ID, Map ID / Version
- 자세: Start / Goal / Final Pose (시뮬레이터 값), Final Pose 추정값, 추정 오차
- 도착: Goal Position Error, Goal Heading Error (목표 방향을 준 경우)
- 경로·이동: 최초·최종 계획 경로 길이, 실제 이동 거리, 시간
- 행동 횟수: Macro-Action / STOP 횟수, 재계획, 거부 후 대기, Safety 개입, 충돌 횟수·종류, waypoint 진행
- 위치 상실·Pose 지연: Lost 중 이동 거리, Lost 중 새 이동 명령 수, POSE_STALE 정지 수
- 판정: 최종 상태, 실패 원인, 목표 유효성(여유 거리 경고)

목표 유효성은 아래와 같이 따진다.
- **거부:** 맵 밖, 또는 청사진 장애물·가장자리에 너무 가까워 로봇 몸체가 들어갈 수 없는 곳이다.
- **경고:** 여유 거리가 0.32 m 보다 작은 곳이다. 실제 초음파 정지 규칙 때문에 정면으로 접근하지 못할 수 있다.

## 4. Dashboard

| 항목 | 내용 |
|---|---|
| 실행 | `python -m localization.nav sim-astar-dashboard --robots 1` (또는 `--robots 2`). Git Bash: `export PYTHONPATH=src` + `.venv/Scripts/python.exe` |
| 주소 | `http://127.0.0.1:8096/` (이 PC 에서만. 팀 대시보드 8095, localization 8090 과 겹치지 않음) |
| 결과 저장 | `services/localization/data/outputs/nav/astar_dashboard_sim/<시각>_<세션>/` (git 미추적) |
| 화면 구성 | **왼쪽**: 시나리오 선택, 지도와 로봇 수(1대/2대), 로봇별 시작 x·y·yaw, 목표 x·y, 허용 오차, Seed, 옵션(실측 이동 오차, 위치 오차, Pose 지연, 통신 지연, 모서리 회복, 최대 시간), 지도 클릭 도구, 실행 중 이벤트 / **가운데**: Navigation Control(`Generate A* Path`, `Start Simulation`, `Pause`, `Step`, `Step ×10`, `Reset`, `Stop`, 속도), Mission Map / **오른쪽**: Robot Status, Test Result / **아래**: 이벤트 기록 |
| 지도 레이어 | 청사진(작업구역·장애물), Shared World Model(occupied / unknown), 숨은·동적 장애물(SIM truth, 점선, 관측한 로봇 표시), 계획 경로, 최초 경로, 실제 궤적, 현재 waypoint, 시작·목표(허용 반경 원), 실제 Pose, 추정 Pose(점선 몸체) |
| Start / Goal 지정 | "1호기 시작 / 목표" 등의 도구를 누르고 지도를 클릭한다(새 세션이 바로 만들어짐). yaw 는 숫자로 입력한다 |
| 지도 편집 | 청사진 장애물 + : 시작 전에는 새 지도 버전으로 새 세션을 만들고, 실행 중에는 `map_update` 를 보낸다. 숨은 장애물 + 와 동적 장애물(실행 중)도 있다 |
| 1대 ↔ 2대 | `1대 / 2대` 버튼 → `설정 적용` (또는 2대 시나리오 불러오기) |
| SIMULATION 표시 | 머리말 빨간 배지와 문구, 지도 워터마크, 결과 표 `label`, 모든 `result.json` 의 `label` 필드 |

![C Shared World 재계획 (실행 중)](assets/2026-11-20-dashsim-c-shared-world.png)

시나리오 C 를 30 s 진행한 화면이다. 1호기가 먼저 본 숨은 벽(점선)이 공유 지도에 occupied(빨강)로 올라가 있다. 2호기는 벽을 직접 보기 전에 경로를 오른쪽으로 바꿨다.

![S5 동적 장애물 (종료 후 결과)](assets/2026-11-20-dashsim-s5-dynamic-result.png)

![B2 좁은 통로 교착 (재현용 실패 사례)](assets/2026-11-20-dashsim-b2-deadlock.png)

## 5. 기존 A\* 추종기에 대해 Part B 가 더한 규칙 (dashsim 서브클래스, 기존 클래스는 그대로)

### 5.1 모서리 회복 (`corner_recovery`, 기본 켬, 화면에서 끌 수 있음)

- **원인 (S2 재현):**
  - 로봇이 상자 모서리 위쪽 (1.70, 1.90) 에서 −15° 를 보고 있었다. waypoint 방향 오차가 3° 라 `FORWARD_20CM` 을 골랐다.
  - 몸체 sweep 이 상자 모서리와 겹쳐 거부됐다.
  - 기존 규칙은 "팀원 피해서 재계획" 이다. 장애물은 그대로라 같은 경로가 나오고, 같은 전진이 또 거부됐다.
  - 이것이 118회 반복된 뒤 정체로 끝났다.
- **근본 원인:** 계획 grid 의 팽창(폭/2 + 0.02 = 0.083 m)이 몸체 반길이(0.1185 m)보다 작다. 그래서 모서리를 비스듬히 지날 때 계획과 Safety 기준이 서로 맞지 않는다.
- **규칙:** `FORWARD` 가 "sweep meets known obstacle" 로 거부되면 세 가지를 한다.
  1. 로봇 0.14 m 앞에 반경 0.05 m 가상 장애물을 표시한다. 이 로봇의 계획기만 쓴다.
  2. 기존 후진 10 cm 를 실행한다.
  3. 재계획한다.
- **효과:**
  - S2: 회복 1회로 도착했다.
  - C: 2호기 도착.
  - 무작위 1대 미션: 26 → 29/30.
  - Safety 개입: 1대 무작위 329 → 3회.
- **제안:** 실물 executor 에는 둘 중 하나를 넣는 것을 검토한다.
  - 이 규칙
  - 계획 팽창을 몸체 반길이 기준으로 키우는 것
  - 기존 `AStarNavigationController` 는 MARL 비교 기준이라 이번에는 바꾸지 않았다.

### 5.2 Pose 신선도 검사 (`max_pose_age_s` = 1.0 s, 가정값)

- `AgentView.pose_age_s` 가 1.0 s 를 넘으면 STOP 하고 POSE_STALE 로 기록한다.
- D1(지연 1.5 s): 두 로봇 모두 이동 0.20 m(첫 행동)에서 멈췄다.
- D1b(0.5 s): 정상 도착했다.
- 기존 컨트롤러와 Safety Checker 는 Pose 나이를 보지 않는다. 그래서 실물에서는 지연된 SLAM Pose 로 계속 움직일 수 있다.

## 6. 시나리오 결과 (모서리 회복 켬, `sim-astar-eval`)

오차 = 최종 Pose 와 목표의 거리, 허용 0.12 m. 이동 = 실제 이동 / 최초 계획 경로 길이(m).

| 시나리오 | 로봇 | 결과 | 오차 m | 이동 / 계획 | 시간 s | 행동 | 재계획 | 개입 | 충돌 | 기대 |
|---|---|---|---|---|---|---|---|---|---|---|
| S1 장애물 없음 | 01 | arrived | 0.105 | 2.58 / 2.69 | 43.5 | 15 | 0 | 0 | 0 | ✔ |
| S2 장애물 우회 | 01 | arrived | 0.083 | 2.68 / 2.36 | 68.0 | 23 | 1 | 1 | 0 | ✔ |
| S3 방향 전환 (−90° 출발) | 01 | arrived | 0.109 | 1.69 / 1.80 | 46.0 | 15 | 0 | 0 | 0 | ✔ |
| S4 지도 v2 + 목표 변경 | 01 | arrived (변경된 목표 B) | 0.117 | 3.19 / 2.47 | 69.0 | 24 | 2 | 0 | 0 | ✔ |
| S5 동적 장애물 | 01 | arrived | 0.099 | 2.09 / 2.00 | 52.0 | 19 | 2 | 0 | 0 | ✔ |
| S6 Lost (계속) | 01 | localization_lost | — | 0.80 / 2.00 | 25.5 | 4 | 0 | 0 | 0 | ✔ 정지 |
| S6b Lost 5 s 후 복구 | 01 | arrived | 0.109 | 1.89 / 2.00 | 31.5 | 10 | 0 | 0 | 0 | ✔ |
| S7 실측 이동 오차 + 위치 오차 | 01 | arrived | 0.119 | 2.38 / 2.36 | 51.5 | 18 | 0 | 0 | 0 | ✔ |
| A 독립 목표 | 01 / 02 | arrived / arrived | 0.112 / 0.088 | 2.48 / 3.59 | 53 / 110 | 18 / 36 | 1 / 2 | 0 / 0 | 0 | ✔ |
| B 교차 | 01 / 02 | arrived / arrived | 0.092 / 0.114 | 2.74 / 3.10 | 40.5 / 81 | 14 / 25 | 0 / 1 | 0 / 1 | 0 | ✔ |
| B2 좁은 통로 정면 | 01 / 02 | blocked (DEADLOCK) | — | 1.00 / 0.80 | 26 | 5 / 4 | 1 / 3 | 0 / 1 | 0 | ✔ 교착 기록 |
| C Shared World | 01 / 02 | arrived / arrived | 0.112 / 0.097 | 1.44 / 3.08 | 48 / 93.5 | 16 / 31 | 1 / 5 | 0 / 1 | 0 | ✔ |
| D1 Pose 지연 1.5 s | 01 / 02 | failed (POSE_STALE) | — | 0.20 / 0.20 | 18.5 | 1 / 1 | 0 | 0 | 0 | ✔ 정지 |
| D1b Pose 지연 0.5 s | 01 / 02 | arrived / arrived | 0.109 | 1.89 | 28 | 10 | 0 | 0 | 0 | ✔ |
| D2 공유 지도 지연 2 s | 01 / 02 | arrived / arrived | 0.112 / 0.097 | 1.44 / 3.08 | 48 / 93.5 | 16 / 31 | 1 / 5 | 0 / 1 | 0 | ✔ |
| D3 잘못된 지도 버전 | 01 / 02 | arrived / rejected (MAP_MISMATCH) | 0.112 / — | 2.48 / — | 53 / — | 18 / — | 1 / — | 0 | 0 | ✔ |
| D4 1호기 Lost | 01 / 02 | localization_lost / arrived | — / 0.109 | 0.80 / 1.89 | 25.5 / 28 | 4 / 10 | 0 | 0 | 0 | ✔ |

### 6.1 시나리오별 확인 사항

- **S3:** −90° 로 출발해 30°·15° 회전 후 전진했고 도착했다(행동 15개).
- **S4:**
  - 12 s 에 경로 0.6 m 앞에 0.3 m 장애물이 있는 v2 를 적용했다. 재계획 사유는 "shared map v…: path blocked" 였다.
  - 35 s 에 목표를 구역 B 로 바꿨다. 재계획 사유는 "goal changed" 였고, 바뀐 목표에 도착했다.
- **S5:**
  - 8 s 에 경로 0.7 m 앞에 장애물이 나타났다. 청사진에는 없는 장애물이다.
  - 1호기 카메라가 관측했고(`first_observed_by`), 공유 지도 재계획 2회 후 충돌 없이 도착했다.
- **S6 / D4:**
  - Lost 중 새 이동 명령은 0회였다.
  - Lost 순간 이미 실행 중이던 행동만 끝까지 갔다(10.9 cm).
  - 그 뒤 15 s 동안 제자리에 정지했고, 추정 Pose 를 새로 만들지 않았다.
- **C:**
  - 숨은 벽을 1호기가 tick 7 에 먼저 관측했다. 2호기는 tick 8 에 공유 지도로 재계획했다.
  - 2호기가 벽을 직접 본 것은 tick 51 이다.
  - 정보 누출이 없는지도 확인했다. 시작 시 2호기 view 의 벽 셀은 `UNKNOWN` 이었다.
- **D2:** 통신 지연 4 tick 이면 2호기 첫 재계획이 tick 8 → 22 로 늦어진다. 이 배치에서는 2호기가 회전 중이어서 최종 결과는 같았다.
- **D3:**
  - 2호기의 v1 요청은 실행 전에 거부됐다.
  - 1호기 주행 중 v3 를 적용했다. 통신 지연 3 s 동안 이미 보내진 v2 관측 1건은 공유 지도가 MAP_MISMATCH 로 거부했다(수락 17건).
- **S7:**
  - 이동 오차는 MotionNoise 실측값을 썼다(`RobotSpec`): 전진 +9 %, 측면 0.20 m/m, 우회전 중심 이동 0.23 m/rad, 회전 ±1°.
  - 정지 미끄러짐 σ 2° 와 위치 오차 σ 2 cm / 1° 는 **가정값**이다.
  - 이 조건에서도 도착했다(오차 0.119 m).

## 7. 무작위 미션 평가 (재현 가능, `EVAL_SEEDS.start + 500 + i`)

- 미션 생성: `generate_mission` 으로 2.0–3.0 m 지도를 만든다. 청사진 장애물 2–5개, 숨은 장애물 0–2개, 목표 여유 거리 0.32 m 이상이다.
- 재현성: 같은 seed 면 같은 미션과 같은 결과가 나온다(테스트로 확인).

| 그룹 | 로봇 | 도착 | 성공률 | 평균 오차 m | 이동/계획 | 평균 시간 s | 충돌 | Safety 개입 | 재계획 | 실패 |
|---|---|---|---|---|---|---|---|---|---|---|
| 1대, 회복 켬 | 30 | 29 | 0.967 | 0.100 | 1.009 | 43.4 | 3 | 3 | 19 | COLLISION 1 |
| 2대, 회복 켬 | 60 | 57 | 0.950 | 0.100 | 1.002 | 43.4 | 3 | 36 | 172 | COLLISION 1, BLOCKED_BY_PARKED_TEAMMATE 2 |
| 1대, 기존 동작 | 30 | 26 | 0.867 | 0.099 | 0.982 | 41.1 | 3 | 329 | 341 | COLLISION 1, STALLED 3 |
| 2대, 기존 동작 | 60 | 55 | 0.917 | 0.100 | 0.988 | 42.1 | 3 | 256 | 391 | COLLISION 1, PARKED 2, STALLED 2 |

### 7.1 실패 원인 (재현 seed)

- **COLLISION (10000503, 1대·2대 같은 지도):**
  - 숨은 장애물이 경로 옆, 로봇 왼쪽 앞 54° 에 있었다. 카메라 FOV(±16°) 와 초음파 콘 밖이다.
  - 측면 접촉이 3회 반복됐다. 로봇에는 접촉 센서가 없다.
  - 시뮬레이터가 충돌 3회에서 실패로 끝낸다.
- **BLOCKED_BY_PARKED_TEAMMATE (2대 10000511, 10000515):**
  - 먼저 도착한 로봇이 목표 위치에 그대로 서 있어 다른 로봇의 회전이나 초음파를 막았다.
  - 두 로봇 사이 거리는 0.21 m, 0.43 m 였다.
- **STALLED (기존 동작만):** §5.1 의 모서리 루프다.

### 7.2 참고

- 도착 오차가 0.10–0.12 m 인 이유: 로봇이 허용 반경 0.12 m 경계에 처음 들어온 tick 에 멈추기 때문이다. Part D 시뮬레이터는 "목표 10 cm 안" 을 기준으로 쓴다. 기준을 맞추는 문제는 [준비 문서](2026-11-20-part-b-1128-real-test-prep.md) §4 에 적었다.
- 목표 방향(Heading)은 A\* 추종기가 목표에서 정렬하지 않는다. 그래서 결과에 오차만 기록하고 도착 조건에는 넣지 않았다. 필요하면 별도 정렬 단계가 있어야 한다.

## 8. 테스트

| 구분 | 결과 |
|---|---|
| 신규 `tests/test_nav_dashsim.py` | **36 passed** (4.4 s) |
| 전체 회귀 `services/localization/tests` | **288 passed** = 기존 252 + 신규 36 (작업 전 기준선 252 passed) |
| 환경 | Windows 11, Python 3.12, `.venv` (numpy 2.5.4, fastapi 0.162.2, opencv-headless 5.0.0.93), CPU |

신규 테스트가 다루는 항목:

- **시나리오:** 17개 기대 결과 전부(parametrize).
- **재현성·이동:** 같은 seed → 같은 미션·결과. 가상 이동 궤적의 마지막 점 = 최종 Pose. 실제 이동 거리 = 궤적 길이. Pose 가 grid 셀에 맞춰지지 않은 연속 좌표인지.
- **도착 판정:** `planned` ≠ `arrived`. 맵 밖·장애물 위 목표는 거부. 충돌은 검출·기록.
- **재계획·안전:** 동적 장애물 관측 후 재계획. 목표 변경과 지도 버전 변경. Lost 중 새 이동 명령 0회와 그 뒤 정지. POSE_STALE 정지. MAP_MISMATCH 거부와 이전 버전 관측 거부.
- **2대:** 교차 시 무충돌과 Safety 개입. 교착 감지·기록. Shared World 정보 누출 방지(초기 view 의 숨은 장애물 셀은 UNKNOWN, view 에 truth 없음).
- **기존 동작 재현:** 모서리 루프(기존 동작)를 다시 만들 수 있는지.
- **Adapter:** Dashboard 지도 문서 형식과 `to_message` 형식 모두 변환.
- **Dashboard API:** 화면 상태와 시뮬레이터 상태 일치(tick·Pose·이벤트 seq), 이벤트 직후 상태(Lost → BLOCKED), Stop 후 결과 저장, 잘못된 요청 400.

한계:

- 화면은 headless Chrome 캡처로만 확인했다. 클릭 도구를 실제 마우스로 누르는 E2E 테스트는 없다. 클릭이 부르는 API 는 테스트로 확인했다.
- 위치 추정은 시뮬레이터가 정확한 값을 준다. 위치 오차는 가정값 가우시안이다.
- 도착 판정은 truth Pose 를 쓴다. 실물에서는 추정 Pose 로 판정해야 한다.
- 관측은 ray-casting 이다. 실제 카메라 인식(Part C) 오류는 들어 있지 않다.

## 9. 다른 팀과 맞춰야 할 것 (코드 변경 없이 제안만)

- **도면 메시지:** Dashboard `to_message()` 와 Part B `parse_blueprint` 의 필드가 다르다.
  - 차이: zone kind `work`/`target` vs `work_zone`/`material_target`, `shape` 문자열 + `polygon` vs `shape` 객체, `version` vs `map_version`, `walls`/`bucket` 블록.
  - 지금은 Part B `adapter.py` 가 두 형식을 모두 받는다.
  - 공용 계약을 하나로 정하는 안은 [준비 문서](2026-11-20-part-b-1128-real-test-prep.md) §4.1 에 있다.
- **navigation-status.v1:**
  - `execution` 과 `error_code` 에 실행 결과 코드가 없다. 예: LOCALIZATION_LOST, TIMEOUT, COLLISION, DEADLOCK, STOPPED.
  - 도착 허용 오차 필드도 없다.
  - 제안은 준비 문서 §4.2 에 있다.

## 10. Git 변경 범위

| 구분 | 파일 |
|---|---|
| 신규 | `services/localization/src/localization/nav/dashsim/` (`__init__.py`, `adapter.py`, `session.py`, `scenarios.py`, `evaluate.py`, `server.py`, `static/index.html`, `static/style.css`, `static/sim.js`, `static/map-core.js` ← 팀 Dashboard 읽기 전용 복사), `services/localization/tests/test_nav_dashsim.py`, 이 보고서, 준비 문서, 화면 캡처 3장 |
| 수정 | `services/localization/src/localization/nav/__main__.py` (CLI `sim-astar-dashboard`, `sim-astar-eval` 추가만), `services/localization/README.md` (§24) |
| 변경 없음 | `services/dashboard/`, `services/coordinator/`, `services/perception/`, `firmware/`, `contracts/`, `config/blueprints/`, `nav/marl/` (MARL 학습·env), `controllers.py`, `astar.py`, `motion.py`, `collision.py`, `world_model.py` |

확인 명령은 `git diff --stat origin/release` 와 `git status` 이다. 결과는 PR 본문에 적는다.

## 11. 다음 단계

1. 11/28 전에 모서리 회복 규칙과 Pose 신선도 검사를 실물 executor(B-06)에 넣을지 정한다. 대안은 계획 팽창을 몸체 반길이 기준으로 바꾸는 것이다. 정한 뒤 기존 MARL 비교와의 관계를 기록한다.
2. "도착 로봇 비켜 주기"(yield)나 도착 위치 배치를 Part D 와 협의한다. 2대 실패 2건의 원인이다.
3. 측면 사각지대 대응을 정한다. 예: 회전 스캔 후 출발, 측면 여유 거리 확대, 초음파 각도 확인.
4. 실물 2대 테스트 절차는 [준비 문서](2026-11-20-part-b-1128-real-test-prep.md)를 따른다.

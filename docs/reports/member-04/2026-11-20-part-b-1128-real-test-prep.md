# 11/28 실물 MechDog 2대 사전 테스트 준비 · Part D 연동 (Part B, 2026-11-20)

| 항목 | 내용 |
|---|---|
| 작성자 | 이규혁 (Part B — Exploration & Navigation) |
| 근거 | [A* Dashboard 가상 주행 검증](2026-11-20-part-b-astar-dashboard-sim.md) 결과 + 저장소 코드 읽기 (`firmware/mechdog/dogistics_bridge/dgbridge.py` v0.4.0, `contracts/schemas/*.json`, `services/coordinator/sim/process_flow.py`) |
| 범위 | 문서와 제안만 썼다. 다른 팀의 코드·계약·펌웨어는 바꾸지 않았다 |

> 아래 "시뮬레이션 검증" 은 가상 로봇 결과다. "실기 검증" 칸이 비어 있는 항목은 실제 MechDog 에서 확인되지 않은 것이다.

---

## 1. 시뮬레이션 → 실물 교체 요소

| 가상 시뮬레이션 (현재) | 실물 적용 시 | 교체 지점 (Part B) | 상태 |
|---|---|---|---|
| Simulated Pose (`env.robots[*].est`, 정확값 또는 가정 오차) | stella_vslam 사전 지도 Relocalization → `LocalizationManager` → robot-pose.v1 | `AgentView.pose`, `loc_status`, `pose_age_s` 를 만드는 쪽 | 인터페이스 있음. **실제 보행 중 위치 정확도는 미검증** |
| Virtual Motion (`motion.py`, 연속 보간) | 로봇 브리지 `forward / turn / backward` (MQTT robot-command.v1 `move` / `turn`) + `command_result` | Macro-Action 실행기(B-06). **미구현**: `nav_status.execution = "not_implemented"` | 미구현 |
| Simulated Sensor (ray-casting 카메라, 초음파 모델) | 카메라 인식(Part C detections) · 초음파 · IMU | `observation_message` 생산자, `simulate_sonar` → 텔레메트리 초음파 | 관측 메시지 계약 있음, 실기 연결 미검증 |
| In-Memory Message Bus (env `_post/_deliver`) | 실제 MQTT 브로커 (`dogistics/robots/{id}/nav/*`, `dogistics/nav/world`) | `mqtt_node.py` (serve-mqtt) | 노드 있음, **실제 브로커 실행 미시험** (README §20) |
| Simulation Collision Validator (truth) | 없음 (실물은 실제로 부딪힘) → 초음파 정지 + 운영자 정지 + 실측 검증 | 평가 전용 | 실물에는 truth 없음 |
| Simulated Goal Arrival (truth Pose 와 목표 거리) | **추정 Pose** 로 판정 + 실측(줄자·바닥 표시)으로 따로 확인 | `SimSession._end_conditions` → 실물 executor | 실물 판정 로직 미구현 |

## 2. 실물 테스트 전 확인 사항 (구현 여부 / 시뮬레이션 / 실기)

| 항목 | 구현 | 시뮬레이션 검증 | 실기 검증 | 비고 |
|---|---|---|---|---|
| RobotPose ↔ Map 좌표 정합 (slam→map 정렬) | 있음 (`localization.py`, 초기 Pose 앵커) | — | **미검증** | 사전 지도 Relocalization 이 우선 경로. 보행 중 Tracking Lost 문제 (11-17 보고서) |
| SLAM Tracking Lost 시 정지 | 있음 (컨트롤러 STOP + Safety Checker 이동 차단) | ✔ S6·D4: Lost 중 새 이동 명령 0회, 실행 중 행동만 마침 | 미검증 | 실물에서는 브리지 heartbeat 끊김(1.5 s)도 정지 사유 |
| Pose 지연 시 정지 | dashsim 서브클래스만 (`max_pose_age_s` 1.0 s, 가정) | ✔ D1 (1.5 s 지연 → 정지), D1b (0.5 s → 이동) | 미검증 | **기존 컨트롤러에는 없음** → 실물 executor 에 넣어야 함 |
| Macro-Action ↔ 펌웨어 명령 차이 | 매핑 미구현 | — | 미검증 | 아래 §2.1 |
| **후진 명령 시간 제한** | 펌웨어 `max_back_ms` = 1000 ms | — | — | 시뮬 `BACKWARD_10CM` = 10 cm / 6.8 cm/s ≈ **1.47 s → 브리지가 거부** (`100 <= ms <= 1000`). 실물 후진은 최대 약 6.8 cm. Macro-Action 을 `BACKWARD_6CM` 로 줄이거나 2회로 나눠야 함 |
| 로봇별 속도·회전 오차 | MotionNoise (실측값, `RobotSpec`) | ✔ S7 (오차 켬, 도착) | mechdog-01 만 측정 | 2호기 속도·회전 미측정. 서보 오프셋이 리플래시 후 0 이 된 이력이 있어(11-11) 이동 전 확인 필요 |
| 초음파 안전 제한 | 펌웨어: 15 cm + 1.5 cm 정지, 거리 예산, **near lock** | 시뮬: 정지 거리만 모델 | 펌웨어 단독 검증 (11-11) | **near lock 은 시뮬에 없음**: 30 cm 안에서 측정된 뒤 60° 이상 회전하기 전에는 전진 거부. 장애물 옆을 지나는 A* 경로가 실물에서 멈출 수 있음 |
| MQTT 연결 끊김 | 브리지: heartbeat 1.5 s 끊기면 정지 | — (in-memory bus) | 브리지 단독 확인 | PC 측 executor 가 heartbeat 를 보내야 함. 브로커 IP 변경 시 재설정 필요 |
| 명령 발행 성공 ≠ 실행 결과 | 계약 있음 (command-result.v1) | — | 미검증 | executor 는 `command_result` 의 실제 완료·거부(초음파 정지, 시간 제한)를 받아 다음 행동을 정해야 함 |
| 2대 Robot ID · IP 충돌 | `mechdog-01/02` 고정 ID | ✔ 2대 시나리오 | 미검증 | 브리지 `robot_id`, 카메라 와이파이 IP 가 둘 다 192.168.5.1 일 수 있음 (Dashboard README: 카메라는 그 로봇 와이파이에 붙어야 보임) |
| 실제 Goal 도착 오차 | 시뮬 0.10–0.12 m (허용 0.12) | ✔ | 미검증 | Part D 는 "10 cm 안" 기준 (§4.3) |
| 측면 사각지대 | 없음 | ✔ 충돌로 검출 (seed 10000503) | — | 카메라 FOV ±16°, 초음파 전방만. 출발 전 회전 스캔 권장 |
| 도착 로봇이 길을 막음 | 없음 | ✔ 2대 30개 중 2건 | — | 도착 위치에서 비켜 주는 규칙 또는 Part D 배치 조정 |
| 장애물 모서리 루프 | dashsim 만 (corner recovery) | ✔ 기존 동작 S2 실패 → 회복 켬 성공 | — | 실물 executor 에 반영 필요 |

### 2.1 Macro-Action → 브리지 명령 (제안, 미구현)

| Macro-Action (시뮬) | 브리지 (v0.4.0) | 주의 |
|---|---|---|
| FORWARD_10CM / 20CM | `forward(seq, step_mm=50, ms≈1100 / 2200)` (시간 기반, 9.1 cm/s 실측) | 개루프. 실제 거리는 +9 % 과주행 · 측면 0.1–0.2 m/m 밀림. 초음파 예산이 더 짧게 끊을 수 있음 |
| TURN_LEFT/RIGHT_15/30DEG | `turn(seq, ±deg)` (자이로 정지, lead 2°) | 우회전 시 몸 중심 0.23 m/rad 이동 (실측) |
| BACKWARD_10CM | `backward(seq, 50, ms ≤ 1000)` | **최대 약 6.8 cm**. 후방 센서 없음 |
| STOP | `stop()` + settle 600 ms | |

## 3. Part D 연동 — 이벤트 흐름

Part D 는 기존처럼 `nav/request` 로 목표를 보낸다. Part D 코드는 바꾸지 않는다.

```text
Part D ── dogistics/robots/{id}/nav/request ──▶ Part B
          {request_id, task_id, goal{x_m, y_m, map_id, map_version}}
Part B:  ① 요청 검사 (지도 있음, map_id/map_version 일치, Pose localized·신선, 목표가 맵 안·통행 가능)
            실패 → nav/status rejected (BAD_REQUEST / MAP_MISMATCH / OUT_OF_MAP / GOAL_BLOCKED)
                 → nav/status failed  (UNLOCALIZED / POSE_STALE)
         ② A* Path Planning (공유 지도 기준)
            실패 → nav/status failed (NO_PATH)
            성공 → nav/status planned   execution = "not_implemented" (현재) / "executing" (B-06 이후)
         ③ Macro-Action 실행 (B-06, 미구현) : waypoint → 행동 → 브리지 명령 → command_result
            ── 실행 중 → nav/status moving   (주기 또는 상태 변화 시)
         ④ Pose 갱신 (robot-pose.v1) → 다음 waypoint, 공유 지도 변경 시 재계획
            ── 막힘 → nav/status blocked (재계획 중 / 대기), Lost → blocked (UNLOCALIZED)
         ⑤ Goal Verification : 추정 Pose 와 목표 거리 ≤ 허용 오차, 정지 완료(settle 후)
            ── 성공 → nav/status arrived   execution = "done"
            ── 실패 → nav/status failed    (사유: 시간 초과 / 위치 상실 / 정지 명령 / 교착 …)
Part D ◀─ dogistics/robots/{id}/nav/status ── Part B
```

### 3.1 Part D 가 기다려야 할 이벤트

- **다음 공정 단계로 넘어가는 조건은 `status == "arrived"` 와 `execution == "done"` 이다.**
- `planned` 는 "경로가 있다" 는 뜻이지 도착이 아니다. 현재 Part B 서비스는 `planned` 만 보내고 실행하지 않는다(`execution = "not_implemented"`).
- Part D 시뮬레이터(`process_flow.py` P1-03a)는 `planned` 를 받은 뒤 이동을 스스로 처리한다. 실물 통합에서는 `arrived` 를 기다려야 한다.
- `blocked` 는 일시 상태일 수 있다(재계획·대기). 그래서 Part D 는 `blocked` 를 받자마자 실패로 처리하지 말고, 시간 제한(예: 60 s)을 두는 것을 권장한다.
- `failed` / `rejected` 는 최종 상태다. 재요청할지, 운영자에게 알릴지는 Part D 가 정한다.
- 이번 시뮬레이션의 `arrived` 는 가상 로봇의 도착이다. 11/28 실물 테스트에서는 같은 메시지를 실제 추정 Pose 로 판정해 보내야 한다. 실측 오차는 따로 기록한다.

## 4. 계약 변경 제안 (코드로 바꾸지 않음 — 담당 팀 합의 필요)

### 4.1 site-blueprint.v1 형식 통일 (Part A ↔ Part B)

Dashboard `maps.to_message()` 와 Part B `parse_blueprint` 의 형식이 다르다.

| 항목 | Dashboard 메시지 | Part B 파서 / 예시 파일 |
|---|---|---|
| 버전 | `version` | `map_version` |
| 구역 종류 | `work`, `target` | `work_zone`, `material_target`, `earthwork`, `plank_storage`, `start_area`, `keep_out` |
| 모양 | `shape: "rect"` + `polygon: [[x,y],...]` + `center` | `shape: {type, cx_m, cy_m, width_m, height_m, yaw_rad}` / `{type: polygon, points_m}` |
| 벽·버켓 | `walls`, `bucket` 블록 | 없음 (장애물로 표현) |
| 좌표계 표기 | `frame` 문자열 | `coordinate_frame` 객체 |

- **제안:** `contracts/schemas/site-blueprint.v1.schema.json` 을 기준으로 하나를 고친다. 아니면 `site-blueprint.v2` 로 두 형식을 함께 허용한다.
- **현재:** Part B `dashsim/adapter.py` 가 두 형식을 모두 읽는다. 다만 실제 `serve-mqtt` 경로(`NavigationFoundation.load_blueprint` → `parse_blueprint`)는 Dashboard 메시지를 **거부한다**(2026-11-20 확인: `map_version must be an integer >= 1`). 11/28 전에 형식을 맞추거나 이 경로에 adapter 를 붙여야 한다.

### 4.2 navigation-status.v1 실행 결과 표현

- **현재 스키마:** `status` 는 idle / planned / moving / arrived / blocked / failed / rejected 이다. `error_code` 에 실행 결과 사유가 없다. `execution` 은 not_implemented / executing / done 이다.
- **제안 1 (`error_code` 추가):** `LOCALIZATION_LOST`, `TIMEOUT`, `COLLISION`(접촉 감지 또는 운영자 보고), `DEADLOCK`, `STOPPED`(운영자 정지), `BLOCKED_BY_ROBOT`.
- **제안 2 (선택 필드 추가):** `goal_tolerance_m`, `position_error_m` (도착 시 추정 Pose 기준).
- **제안 3:** `execution` 에 `"failed"` 를 추가하거나, `status=failed` 와 `execution=done` 의 조합 규칙을 문서화한다.

### 4.3 도착 허용 오차 정렬

- 현재 값:
  - Part B 내비게이션 기본값: `goal_tolerance_m = 0.12`
  - Part D 공정 시뮬레이터: "목표 10 cm 안"
- 제안: `nav/request` 에 `tolerance_m` 를 넣어 Part D 가 정한다. 아니면 팀 기본값을 하나로 정한다.
- 시뮬레이션에서는 허용 반경 경계에서 멈추므로, 도착 오차가 허용값 바로 아래에 몰린다(0.10–0.12 m).

## 5. 11/28 당일 순서 (제안)

1. **사전 점검:**
   - 브로커 IP 확인
   - 2대 브리지 연결과 `robot_id` 확인
   - 서보 오프셋 확인(리플래시 이력)
   - 배터리 확인
2. **지도·Localization:**
   - Dashboard 에서 현장 지도를 적용한다.
   - Part B 가 지도를 받았는지(`blueprint/status accepted`) 확인한다.
   - 각 로봇의 사전 지도 Relocalization Pose 를 바닥 표시와 비교한다(오차 기록).
3. **가상 리허설:**
   - 같은 지도와 목표로 `sim-astar-dashboard` 를 돌려 경로·시간·위험 구간을 확인한다.
   - 장애물 옆 30 cm 안쪽 구간은 near lock 위험이 있으니 표시해 둔다.
4. **1대 실물:**
   - 짧은 직선(S1 형태) → 회전 후 전진(S3) → 장애물 우회(S2) 순서로 한다.
   - 매 행동마다 `command_result` 와 Pose 를 기록한다.
   - 운영자는 정지 버튼을 늘 대기한다.
5. **2대 실물:**
   - 독립 목표(A)를 먼저 한다. 교차(B)는 속도를 낮추고 사람이 개입할 수 있을 때만 한다.
   - 좁은 통로 정면 대치(B2)는 시뮬레이션에서 교착이 재현되므로 실물로는 하지 않는다.
6. **기록:** 같은 결과 형식(검증 보고서 §3.2 결과 레코드)으로 남긴다. 시뮬레이션 결과와 실측을 나란히 비교한다.

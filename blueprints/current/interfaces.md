# Interfaces — 서비스 Input / Output 및 메시지 흐름

| 항목 | 내용 |
|---|---|
| 상태 | Draft (초기 합의안) |
| 데이터 계약 | [`contracts/schemas/`](../../contracts/schemas/) |
| 관련 문서 | [architecture.md](architecture.md), [initial-validation-plan.md](initial-validation-plan.md) |

> 아래 Topic·흐름은 **설계 초안**이다. MechDog 펌웨어/SDK 가 어떤 통신 방식을 지원하는지는 아직 확인되지 않았으며,
> 로봇이 MQTT 를 직접 사용한다고 가정하지 않는다. 로봇과의 통신은 `robot-gateway` 가 전담한다.

## 1. 메시지 흐름 개요

```text
 MechDog x4
   │  ▲   (SDK / 펌웨어 프로토콜 — TBD)
   ▼  │
 robot-gateway ──── RobotTelemetry, CommandResult ────────────▶ world-model, coordinator
   ▲
   └──────────────── RobotCommand ──────────────────────────── coordinator

 MechDog camera ══ Video Interface (MQTT 아님, 방식 TBD) ══▶ perception   ── ObjectDetection ──▶ world-model
                                                         ══▶ localization ── RobotPose ───────▶ world-model

 world-model ── WorldState ──▶ coordinator ── TaskAssignment ──▶ world-model
```

- **Control path**: coordinator → `RobotCommand` → robot-gateway → MechDog → `CommandResult` / `RobotTelemetry`
- **Perception path**: 카메라 영상 → (영상 인터페이스) → perception / localization → `ObjectDetection` / `RobotPose` → world-model
- **Planning path**: world-model → `WorldState` → coordinator → `TaskAssignment` / `RobotCommand`

## 2. 서비스별 Input / Output

| Service | Input | Output | 비고 |
|---|---|---|---|
| `robot-gateway` | `RobotCommand`, 로봇 응답(SDK 원시 데이터) | `RobotTelemetry`, `CommandResult`, (P0) `MotionMetrics`, `PipelineTiming` 일부 | 로봇별 명령 변환, ttl 검사, 통신 지연 측정. 로봇 연결용 `robot-lan` 네트워크 사용 |
| `perception` | 카메라 프레임 (영상 인터페이스) | `ObjectDetection`, (P0) `VisionMetrics`, `PipelineTiming` 일부 | 픽셀 좌표 검출. 지도 좌표 추정은 선택 |
| `localization` | 카메라 프레임, (선택) `RobotTelemetry`/`CommandResult` 의 이동 정보 | `RobotPose`, (P0) `LocalizationMetrics` | VO/Visual SLAM, 좌표계 정렬 |
| `world-model` | `RobotTelemetry`, `RobotPose`, `ObjectDetection`, `TaskAssignment`, `CommandResult` | `WorldState` | 중복 관측 통합, 탐색 영역·객체 수량 관리 |
| `coordinator` | `WorldState`, `CommandResult` | `TaskAssignment`, `RobotCommand`, (P0) `PipelineTiming` 일부 | 작업 할당, 경로 계획, 판단 지연 측정 |
| `mqtt` | — | — | 메시지 전달만 담당 (Mosquitto) |

## 3. 메시지별 Producer / Consumer

| Message | Schema | Producer | Consumers | 발행 시점 (초안) |
|---|---|---|---|---|
| RobotTelemetry | `robot-telemetry.v1` | robot-gateway | world-model, coordinator | 주기 발행 (주기 TBD) |
| ObjectDetection | `object-detection.v1` | perception | world-model | 검출 발생 시 |
| RobotPose | `robot-pose.v1` | localization | world-model, coordinator | 추정 갱신 시 |
| WorldState | `world-state.v1` | world-model | coordinator | 상태 변화 시 / 주기 (TBD) |
| TaskAssignment | `task-assignment.v1` | coordinator | world-model, robot-gateway(참조용) | 할당·재할당 시 |
| RobotCommand | `robot-command.v1` | coordinator | robot-gateway | 제어 주기마다 (주기 TBD, P0-3) |
| CommandResult | `command-result.v1` | robot-gateway | coordinator, world-model | 상태 전이 시 |
| VisionMetrics | `metrics/vision-metrics.v1` | perception | 실험 기록 | 실험 세션 중 |
| MotionMetrics | `metrics/motion-metrics.v1` | robot-gateway + 수기 측정 | 실험 기록 | 실험 세션 중 |
| PipelineTiming | `metrics/pipeline-timing.v1` | perception, coordinator, robot-gateway (단계별 기록 병합) | 실험 기록 | 실험 세션 중 |
| LocalizationMetrics | `metrics/localization-metrics.v1` | localization | 실험 기록 | 실험 세션 중 |
| SiteBlueprint | `site-blueprint.v1` | dashboard (Part A) | Part B 지도, Part D 공정 엔진 | 도면 변경 시 (retain, `map_version` 증가) |
| NavigationStatus | `navigation-status.v1` | Part B navigation (localization 서비스) | Part D, dashboard | `nav/request` 응답·상태 변화 시 |

## 4. MQTT Topic 네이밍 (초안)

규칙: `dogistics/v1/<scope>/<id>/<message>` — 소문자, `-` 구분, 버전 prefix 포함.

| Topic | Message | QoS (초안) | Retain |
|---|---|---|---|
| `dogistics/v1/robots/{robot_id}/telemetry` | RobotTelemetry | 0 | no |
| `dogistics/v1/robots/{robot_id}/pose` | RobotPose | 0 | no |
| `dogistics/v1/robots/{robot_id}/detections` | ObjectDetection | 1 | no |
| `dogistics/v1/robots/{robot_id}/task` | TaskAssignment | 1 | yes (최신 작업) |
| `dogistics/v1/robots/{robot_id}/command` | RobotCommand | 1 | **no** (만료된 명령 재전달 방지) |
| `dogistics/v1/robots/{robot_id}/command/result` | CommandResult | 1 | no |
| `dogistics/v1/world/state` | WorldState | 1 | yes |
| `dogistics/v1/metrics/{metric_kind}` | *Metrics / PipelineTiming | 0 | no |
| `dogistics/v1/robots/all/heartbeat` | 중앙 PC 생존 신호 (내용 `{timestamp, seq}`, 수신 측은 도착만 사용) | 0 | no |
| `dogistics/v1/robots/all/emergency-stop` | 전체 로봇 즉시 정지 (내용 무관) | 1 | **no** |

- 위 Topic 은 **중앙 PC 내부 서비스 간** 통신용이다. MechDog 펌웨어가 이를 지원한다고 가정하지 않는다.
- **P0-3 실험 (2026-11-10, 미합의)**: 로봇이 와이파이로 브로커에 직접 접속해 `command` 를 구독하고 `command/result` 를 발행하는 구성을 시험했다.
  `heartbeat`(1 s 주기, 2 s 끊기면 로봇 로컬 정지)와 `emergency-stop` 은 이 실험에서 추가했다. 로봇의 `command/result` 발행은 QoS 0 이다
  (MicroPython `umqtt.simple` 의 QoS 1 발행이 제어 루프를 막음). 채택 여부는 [daily 2026-11-10](../daily/2026-11-10.md) 참고.
- QoS/Retain 값은 P0-3 측정 결과를 반영해 조정한다.

### 4.1 브리지 형식 토픽 — Part B (2026-11-17)

2026-11-15 팀 결정에 따라 새 토픽은 `v1` 없는 브리지 형식(`dogistics/robots/<id>/...`, `dogistics/<scope>/...`)을 쓴다.
위 4장 `dogistics/v1/...` 표는 아직 바꾸지 않았다 (다른 파트 토픽 정리는 별도 PR). Part B 가 쓰는 토픽:

| Topic | Message | 방향 | QoS | Retain |
|---|---|---|---|---|
| `dogistics/site/blueprint` | SiteBlueprint | dashboard → Part B, D | 1 | yes |
| `dogistics/site/blueprint/status` | 도면 수락·거부 (`blueprint-status.v1`, 스키마 미등록 내부 메시지) | Part B → 모두 | 1 | yes |
| `dogistics/nav/map` | 내비게이션 격자 + 버전 (`nav-map.v1`, 스키마 미등록) | Part B → 모두 | 1 | yes |
| `dogistics/robots/{robot_id}/pose` | RobotPose | Part B → 모두 | 0 | no |
| `dogistics/robots/{robot_id}/nav/request` | 경로 요청 (Part D 초안 형식: `request_id`, `goal{map_id,x_m,y_m,heading_rad}`) | Part D → Part B | 1 | no |
| `dogistics/robots/{robot_id}/nav/status` | NavigationStatus | Part B → Part D, dashboard | 1 | no |
| `dogistics/robots/{robot_id}/detections` | ObjectDetection (`doll` + `map_position` → 동적 장애물) | Part C → Part B | 1 | no |

- 좌표계 `map`: 원점 = 대시보드에서 본 현장 왼쪽 아래 모서리, x 오른쪽, y 위쪽, m, heading 은 +x 기준 반시계 rad (Part D `process_flow.py` 와 같음).
- RobotPose 는 위치를 모르면 `x_m`/`y_m` = null 이고 `localization_status` 로 이유를 구분한다 (`unlocalized`, `assumed_initial`, `stale`, `lost`, `map_mismatch`).
  공정 엔진은 `tracking_status == "tracking"` 일 때만 도착 판정에 쓴다.
- 로봇 LAN 브로커 권한: `infra/mqtt/acl.robot-lan` 의 `dogistics-pc` 사용자에 위 토픽을 추가했다.
- `{robot_id}` 와 메시지 본문의 `robot_id` 는 반드시 일치해야 한다.

### 4.2 Shared World Model 토픽 — Part B (2026-11-18)

| Topic | Message | 방향 | QoS | Retain |
|---|---|---|---|---|
| `dogistics/robots/{robot_id}/nav/observation` | LocalObservation (`local-observation.v1`) — 로봇 1대의 관측 셀 (free / occupied, 나머지 unknown) | 로봇 관측 처리 (현재 PC 시뮬레이터) → Part B | 1 | no |
| `dogistics/nav/world` | SharedWorld (`shared-world.v1`) — 융합된 관측 층 + 동적 장애물 + 불일치 + 로봇 상태표 | Part B → 로봇 계획기, Part D, dashboard | 1 | yes |
| `dogistics/nav/world/events` | SharedWorldEvent (`shared-world-event.v1`) — 관측 반영·거부, 불일치 감지, 만료 | Part B → dashboard, 로그 | 1 | no |

- 관측 셀은 `map` 좌표계 격자 인덱스 `[iy, ix]` 이고, `map_id`·`map_version`·`resolution_m`·`grid_size` 가 수신 측과 다르면 거부된다 (`MAP_MISMATCH` / `GRID_MISMATCH`).
- 정적 도면 층은 `dogistics/nav/map` 에만 있다. `dogistics/nav/world` 는 관측 층(`unknown` / `free` / `occupied` / `conflict`)과 `shared_map_version` 을 싣는다.
- Part D 는 공유 지도를 읽기만 한다 (작업 할당·상태 머신은 Part D 소관, Part B 는 중복 구현하지 않음). 로봇 상태표의 `current_goal` 은 `nav/request`, `navigation_status` 는 `nav/status` 에서 채운다.
- ACL: 세 토픽 모두 기존 `dogistics-pc` 의 `dogistics/nav/#`, `dogistics/robots/+/nav/#` readwrite 범위 안이라 **변경 없음**. 로봇이 직접 관측을 발행하게 되면 그때 `pattern write dogistics/robots/%u/nav/observation` 한 줄만 추가한다 (아직 추가하지 않음).

### 4.3 Navigation Mode 선택 — Part B (2026-11-19, 제안·미구현 토픽)

Part B 는 같은 Mission Map·Shared World Model 위에서 두 Navigation 전략을 제공한다: `astar` (독립 A* + 경로 추종 규칙, 기본값) 와 `marl` (QMIX 학습 정책, 학습 Checkpoint 필요).
현재 선택 방법은 PC 쪽 설정·CLI 뿐이다: `services/localization/config/navigation/navigation.v1.json` 의 `default_mode`, 또는 `python -m localization.nav simulate --navigation-mode astar|marl`.

Part A 대시보드에서 고를 수 있도록 다음 인터페이스를 **제안**한다. 이번 작업에서 대시보드 코드는 바꾸지 않았고 토픽도 아직 구독하지 않는다.

| Topic | 내용 | 방향 | QoS | Retain |
|---|---|---|---|---|
| `dogistics/nav/config` (제안) | `{"navigation_mode": "astar"\|"marl", "checkpoint": "<id>"\|null, "fallback": null\|"astar", "requested_by": "...", "timestamp": "..."}` | dashboard → Part B | 1 | yes |
| `dogistics/nav/config/status` (제안) | 적용 결과 `{"navigation_mode", "applied": bool, "error": str\|null, "checkpoint", "fallback_from": str\|null}` | Part B → dashboard | 1 | yes |

- `marl` 인데 Checkpoint 가 없거나 환경과 맞지 않으면 **오류로 거부**한다. A* 로 바꾸는 것은 `fallback: "astar"` 를 명시했을 때만이며, 그때도 `fallback_from` 으로 알린다.
- 두 토픽 모두 기존 ACL `dogistics/nav/#` 범위라 ACL 변경은 필요 없다.
- `navigation-status.v1` 의 `plan` 객체에 `mode` 등 키를 추가할 수 있다(스키마가 추가 키 허용). 모드 정보를 `nav/status` 에 넣는 것은 Part D 와 합의 후 정한다.

## 5. 영상 인터페이스 (MQTT 외부)

| 항목 | 상태 |
|---|---|
| 스트리밍 방식 (MJPEG/HTTP, RTSP, UDP, SDK 전용 등) | **미확인** — P0-1 에서 확인 |
| 해상도·FPS·코덱 | **미확인** |
| 프레임 식별자 | 수신 측에서 `frame_id = <robot_id>-frame-<seq>` 형식으로 부여 (초안) |
| 촬영 시각 | 로봇이 제공하지 않으면 `capture_timestamp = null`, 서버 수신 시각만 기록 |
| 소비자 | perception, localization — 각자 직접 수신할지, gateway 가 중계할지 **TBD** |

직접 수신으로 결정되면 `perception`/`localization` 도 `robot-lan` 네트워크에 연결해야 한다 (`compose.yaml`).

## 6. 제어 명령 vs 작업 명령

| 구분 | Message | 의미 | 생명주기 |
|---|---|---|---|
| 작업 명령 | `TaskAssignment` | 무엇을 할지 (탐색, 관측 지원, 운송 …) | 초~분 단위, 상태: pending → assigned → in_progress → completed/failed |
| 제어 명령 | `RobotCommand` | 어떻게 움직일지 (move, turn, stop …) | ms~초 단위, `ttl_ms` 로 만료, 상태: accepted → executing → completed/failed/expired |

`RobotCommand.task_id` 로 제어 명령이 어느 작업에 속하는지 연결한다.

### RobotCommand.action 어휘 (초안, P0-2 에서 확정)

| action | parameters | 비고 |
|---|---|---|
| `stop` | `{}` | 정상 정지 |
| `emergency_stop` | `{}` | 즉시 정지. 로봇 로컬 안전 정지와 별개로 중앙에서도 발행 가능 |
| `move` | `distance_m` (+전진/−후진), `speed_mps?` | SDK 가 거리 지정 이동을 지원하는지 미확인 |
| `turn` | `angle_rad` (+좌/−우), `angular_speed_radps?` | 제자리 회전 지원 여부 미확인 |
| `set_posture` | TBD | 자세 변경 |
| `run_preset_action` | `preset_name` | SDK 내장 동작 |

## 7. 안전 관련 인터페이스 원칙

- gateway 는 `ttl_ms` 가 지난 명령을 실행하지 않는다.
- gateway–로봇 통신 단절 시 로봇이 로컬에서 정지해야 한다 (펌웨어 지원 여부 확인 필요, `firmware/mechdog`).
- `emergency_stop` 은 다른 어떤 명령보다 우선한다.

## 8. Open Issues

- [ ] MechDog 통신 방식 (Wi-Fi TCP/UDP, BLE, Serial, SDK API) 확인 — Wi-Fi + MQTT 직접 접속 동작 확인 (P0-3, 2026-11-10), USB 시리얼 게이트웨이 (P0-2). 채택 미정
- [ ] 영상 수신 주체(직접 vs gateway 중계) 결정
- [ ] 로봇 촬영 시각 제공 여부 및 시계 동기화 방법
- [ ] Telemetry / Command 주기 결정 (P0-3 결과)
- [ ] 다중 로봇 지도 정렬 방식 (공통 기준 마커 등) 결정 (P0-4 결과)

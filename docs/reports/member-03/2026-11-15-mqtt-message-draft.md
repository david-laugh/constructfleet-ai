# MQTT 메시지 규격 초안 — 공사 현장 협동 공정

> **초안입니다. 각자 자기 파트 메시지를 확인해 주세요.** 이름·필드·토픽 모두 바뀔 수 있습니다.

작성: 이수민 (Member 03, 작업 계획 + 시스템 통합) · 2026-11-15 · 팀장님 리뷰(PR #14 댓글) 반영 2026-11-18
같이 보는 문서: [공정 상태 머신 설계 초안](2026-11-15-process-state-machine.md)

## 1. 저장소에 이미 있는 것 (확인한 사실)

팀 공통 형식은 [blueprints/current/interfaces.md](../../../blueprints/current/interfaces.md) 와 [contracts/schemas/](../../../contracts/schemas/) 에 있다. 토픽은 `dogistics/v1/<범위>/<id>/<메시지>` 규칙이고, 로봇 이름은 `mechdog-01` 형식, 시각은 UTC ISO 8601(끝이 `Z`) 이다. 이미 정해진 토픽은 로봇 상태 `robots/{id}/telemetry`(RobotTelemetry), 위치 `robots/{id}/pose`(RobotPose), 인식 결과 `robots/{id}/detections`(ObjectDetection), 작업 지시 `robots/{id}/task`(TaskAssignment, 마지막 값 유지), 명령 `robots/{id}/command`(RobotCommand), 명령 결과 `robots/{id}/command/result`(CommandResult), 현장 상태 `world/state`(WorldState), 중앙 생존 신호 `robots/all/heartbeat`, 전체 비상정지 `robots/all/emergency-stop` 이다.

이와 별개로 팀장님 로봇 브리지(`firmware/mechdog/dogistics_bridge`)와 실제 로봇용 브로커 설정(`infra/mqtt`, 1884 포트, 비밀번호와 권한 목록)은 `dogistics/robots/<id>/telemetry|status|command|command_result` 를 쓴다. 이쪽은 `v1` 이 없고 명령 모양(FORWARD, TURN_LEFT, 세션 번호·부팅 번호 확인)도 다르다. 브로커 권한 목록이 이 토픽만 허용하므로 지금 실제 로봇은 `dogistics/v1/...` 를 쓸 수 없다.

인식 결과 `object-detection.v1` 은 검출 1개당 메시지 1개다. 필수 필드는 `detection_id`, `robot_id`(찍은 로봇), `frame_id`, `timestamp`, `object_class`(자유 글자), `bounding_box`(픽셀), `confidence` 이고, 선택으로 `image_size`, `map_position`(지도 좌표, 모르면 null), `detector_id` 가 있다. 박여름님의 `ball_bench.py` 가 이 형식으로 `dogistics/v1/robots/{id}/detections` 에 보낸다.

## 2. 이 초안의 기본 방향 (제안)

토픽 형식은 팀장님 브리지 형식(`dogistics/robots/<id>/...`, `v1` 없음)으로 통일한다 (2026-11-15 팀장님 결정). 로봇 본체와는 브리지가 이미 쓰는 `telemetry`, `status`, `command`, `command_result` 를 그대로 쓰고(명령은 FORWARD·TURN_LEFT 등 브리지 형식), 이 문서에서 새로 제안하는 메시지도 같은 규칙으로 이름을 붙인다. 로봇 하나에 관한 메시지는 `dogistics/robots/{id}/<메시지>`, 현장 전체에 관한 메시지는 `dogistics/<범위>/<메시지>` 다. 형식이 하나라 어댑터는 두지 않는다. 브로커 권한 목록(`infra/mqtt/acl.robot-lan`)에 새 토픽을 넣는 방법은 아래 2-1, 예전 `dogistics/v1/...` 토픽과의 호환은 2-2 에 정리했다.

### 2-1. 브로커 권한(ACL) — 사용자별로 나누기 (제안)

팀장님 요청은 "로봇별로 Publish/Subscribe 권한을 구분하고, 다른 로봇의 제어 토픽에 직접 Publish 하지 못하게"다. 지금 권한 목록은 로봇 사용자(`mechdog-0N`)가 `pattern ... dogistics/robots/%u/...` 로 **자기 토픽만** 쓰고 읽게 되어 있어 이 요구를 이미 지킨다. 새 토픽은 모두 PC 쪽 프로그램끼리 주고받는 것이고 로봇 펌웨어는 브리지 토픽 네 개만 쓰므로, **로봇 사용자 줄은 바꾸지 않는다.**

바꿀 곳은 PC 쪽이다. (2026-11-18 PR #17 에서 Part B 토픽이 `dogistics-pc` 사용자에 readwrite 로 추가됐다. 아래 사용자 나누기는 아직 반영 안 된 제안이다.) 지금은 PC 사용자가 `dogistics-pc` 하나여서 PC 프로그램 아무거나 모든 로봇에 명령을 보낼 수 있다. 프로그램(파트)마다 사용자를 나누고 필요한 것만 쓰게 하는 것을 제안한다.

| 사용자 | 누가 | 쓰기(publish) | 읽기(subscribe) |
|---|---|---|---|
| `mechdog-0N` (지금 그대로) | 로봇 펌웨어 | 자기 `telemetry`, `status`, `command_result` | 자기 `command` |
| `dogistics-coordinator` | 공정 엔진 (Part D) | `robots/+/command`, `robots/+/task`, `robots/+/task/status`, `robots/+/approval/ack`, `robots/+/nav/request`, `process/state`, `process/approval`, `vision/check/request` | `robots/+/telemetry`·`status`·`command_result`·`pose`·`nav/status`, `vision/check/result`, `site/#` |
| `dogistics-dashboard` | 대시보드 (Part A) | `site/order`, `site/blueprint`, `site/result/ack`, `robots/+/command` (비상정지·해제용) | `robots/+/telemetry`·`status`·`command_result`·`pose`, `process/#`, `vision/check/result` |
| `dogistics-vision` | 비전 (Part C) | `robots/+/detections`, `vision/check/result` | `vision/check/request`, `robots/+/pose`, `robots/+/vision/frame` |
| `dogistics-localization` | 위치·경로 (Part B) | `robots/+/pose`, `robots/+/nav/status` | `robots/+/nav/request`, `robots/+/telemetry`, `robots/+/vision/frame` |
| `dogistics-pc` (지금 그대로) | 팀장님 도구 (브리지 시험, 카메라 브리지) | 지금과 같음 | 지금과 같음 |

(토픽 앞의 `dogistics/` 는 생략. `robots/+/task/status`·`approval/ack` 는 로봇을 맡은 PC 쪽 실행기가 보내므로 공정 엔진 사용자로 둔다.)

- `robots/+/command` 를 쓸 수 있는 사용자는 공정 엔진과 대시보드 둘뿐이다. 대시보드는 비상정지(`EMERGENCY_STOP`)와 해제(`CLEAR_ESTOP`)만 보내야 하지만, Mosquitto 권한 목록은 토픽까지만 막고 메시지 안의 `action` 은 못 막는다. 그래서 대시보드 코드에서 지키고, 필요하면 대시보드 전용 토픽(`robots/+/estop`)을 따로 두는 것도 가능하다 (브리지 변경 필요, 팀장님 판단).
- 로봇 4대에 같은 묶음 명령을 보내는 것도 로봇별 `command` 토픽에 한 대씩 보낸다. 전체 토픽(`robots/all/...`)은 두지 않는다.

### 2-2. 예전 토픽(`dogistics/v1/...`)과 호환

메시지 **내용(contracts 스키마)은 바꾸지 않고 토픽 이름만** 바꾼다. 그래서 스키마 버전(`object-detection.v1` 등)은 그대로다.

| 예전 (interfaces.md) | 새 토픽 | 비고 |
|---|---|---|
| `dogistics/v1/robots/{id}/telemetry` | `dogistics/robots/{id}/telemetry` | 브리지 텔레메트리 형식 (RobotTelemetry 와 필드 다름, 따로 맞춤 필요) |
| `dogistics/v1/robots/{id}/pose` | `dogistics/robots/{id}/pose` | 내용 그대로 |
| `dogistics/v1/robots/{id}/detections` | `dogistics/robots/{id}/detections` | 내용 그대로 |
| `dogistics/v1/robots/{id}/task` | `dogistics/robots/{id}/task` | 내용 그대로 |
| `dogistics/v1/robots/{id}/command` | `dogistics/robots/{id}/command` | 브리지 명령 형식으로 바뀜 |
| `dogistics/v1/robots/{id}/command/result` | `dogistics/robots/{id}/command_result` | 브리지 형식 |
| `dogistics/v1/world/state` | `dogistics/world/state` | 내용 그대로 |
| `dogistics/v1/robots/all/heartbeat` | 없앰 | 브리지 `HEARTBEAT` 를 로봇별 `command` 로 5 Hz |
| `dogistics/v1/robots/all/emergency-stop` | 없앰 | 로봇별 `command` 로 `EMERGENCY_STOP` |

호환 방법(제안): 예전 토픽으로 다시 보내 주는 중계는 두지 않는다. 보내는 쪽은 새 토픽으로 바로 바꾸고, 받는 쪽은 바꾸는 기간 동안 두 토픽을 같이 받아도 된다 (대시보드가 지금 `pose` 를 두 토픽 다 받는 것처럼). 모든 파트가 바꾼 뒤에는 예전 토픽 구독을 지운다. `interfaces.md` 와 `contracts/` 설명은 같은 PR 에서 같이 고친다 (README 규칙). 공통 토픽 명세와 권한 목록은 통신 파트가 관리하고, 각 파트는 자기 코드만 바꾼다 (팀장님 결정).

새 메시지의 공통 필드는 네 가지로 제안한다. `schema_version`(예: `process-state.v1`), `message_id`(메시지마다 고유, 중복 받음 판별용), `timestamp`(보낸 시각, UTC), 그리고 로봇에 관한 메시지면 `robot_id` 다. 상태를 나타내는 메시지는 `status` 필드를 둔다. 이미 있는 형식은 자기 ID 필드(`detection_id`, `command_id`, `task_id`)를 그대로 쓰고 바꾸지 않는다.

QoS 는 기존 규칙을 따른다. 계속 흐르는 상태(위치, 로봇 상태)는 0, 한 번만 오는 사건(승인, 결과, 지시)은 1 이다. "지금 값"이 중요한 메시지(도면, 공정 상태)는 브로커에 마지막 값을 남긴다(retain).

## 3. 비전 결과 (박여름님) — object-detection.v1 확장

검출 1개 메시지의 내용(`object-detection.v1`)은 그대로 두고, 토픽만 브리지 형식에 맞춰 `dogistics/v1/robots/{id}/detections` 에서 `dogistics/robots/{id}/detections` 로 바꾼다 (`ball_bench.py` 의 `--mqtt-prefix` 를 `dogistics` 로 주면 됨). `object_class` 값은 세 가지로 정하는 것을 제안한다. `ball`(잔재), `container`(자재), `doll`(작업자·장애물) 이다. 공 색깔은 같은 클래스로 묶는다.

공정 엔진이 필요한 것은 검출 하나하나가 아니라 "구역 안에 공이 몇 개인지", "자재가 어느 등급인지", "자재가 도착했는지" 같은 판정이다. 그래서 판정 메시지 하나(`VisionCheck`)를 새로 제안한다. 카메라를 한 번에 한 대만 받을 수 있는 문제 때문에, 중앙이 "어느 로봇 카메라로 무엇을 확인할지" 요청하고 비전이 그 카메라에 붙어 판정을 돌려주는 요청·응답 구조로 잡았다.

요청 토픽은 `dogistics/vision/check/request`(중앙 → 비전, QoS 1), 결과 토픽은 `dogistics/vision/check/result`(비전 → 중앙, QoS 1) 다. `check_type` 은 다섯 가지다. `debris_count`(구역 안 ball 개수와 위치, P2-04b·P3-04·P6-01a), `material_size`(container 크기 등급, P4-02), `material_arrival`(container 가 목표 구역 안인지, P5-06), `path_clear`(이송 경로 위에 doll 이 없는지, P5-03) 이다. P0-02b 의 현장 물체 확인은 `object_inventory` 로 container·doll 목록을 돌려준다.

```json
{ "schema_version": "vision-check-request.v1", "message_id": "vreq-0012",
  "timestamp": "2026-11-20T05:00:00.000Z", "check_type": "debris_count",
  "camera_robot_id": "mechdog-03", "zone_id": "earthwork", "frames_required": 3 }
```

```json
{ "schema_version": "vision-check-result.v1", "message_id": "vres-0012",
  "request_id": "vreq-0012", "timestamp": "2026-11-20T05:00:02.400Z",
  "camera_robot_id": "mechdog-03", "check_type": "debris_count", "zone_id": "earthwork",
  "status": "ok", "frames_used": 3, "consecutive_agree": 3,
  "debris_count": 2,
  "positions": [ { "x_m": 0.42, "y_m": 1.10 }, { "x_m": 0.80, "y_m": 1.35 } ],
  "detection_ids": ["det-mechdog-03-000451-0", "det-mechdog-03-000451-1"] }
```

결과의 `status` 는 `ok`(판정 완료), `uncertain`(연속 판정이 엇갈림), `no_view`(카메라 연결 실패나 화면에 구역이 안 보임) 중 하나다. 판정 종류마다 붙는 필드는 이렇다. `debris_count` 는 `debris_count` 와 `positions`, `material_size` 는 `object_id`, `size_class`(`small`·`medium`·`large`), `required_laborers`(1·2·3), 근거로 `bbox_width_px`·`bbox_height_px`, `material_arrival` 은 `object_id`, `target_zone_id`, `in_zone`(참/거짓), `path_clear` 는 `clear`(참/거짓)와 보인 doll 의 `detection_ids`, `object_inventory` 는 `objects`(클래스와 위치 목록)다. 근거가 된 개별 검출은 `detection_ids` 로 이어 둔다.

`positions` 처럼 지도 좌표가 필요한 값은 관측 로봇의 위치가 있어야 계산된다. 비전 쪽이 위치 메시지를 직접 받아 계산할지, 중앙이 픽셀 좌표를 받아 계산할지는 박여름님·이규혁님과 정해야 한다. "3번 연속 같은 결과"를 비전에서 셀지 중앙에서 셀지도 같이 정한다. 이 초안은 비전에서 세고 `consecutive_agree` 로 알려 주는 쪽으로 썼다.

## 4. 위치와 경로 (이규혁님)

위치는 기존 `robot-pose.v1` 을 `dogistics/robots/{id}/pose` 로 그대로 쓴다. 공정 엔진은 `x_m`, `y_m`, `heading_rad`, `tracking_status`(tracking 이어야 도착 판정에 씀)만 본다.

**2026-11-18 이규혁님 구현(PR #17)에 맞춤.** 요청 `dogistics/robots/{id}/nav/request`(Part D → Part B, QoS 1)와 상태 `dogistics/robots/{id}/nav/status`(Part B → Part D·A, QoS 1, 스키마 `navigation-status.v1`)가 들어갔다. 지금 요청에서 쓰는 필드는 `request_id`, `task_id`(선택), `goal`(`map_id`, `x_m`, `y_m`; `map_id` 가 지금 지도와 다르면 거절)이다. 상태의 `status` 는 `idle`, `planned`(경로 있음), `moving`, `arrived`, `blocked`, `failed`(위치·경로 문제), `rejected`(요청 형식·지도 문제)이고, `error_code`(예: `NO_MAP`, `BAD_REQUEST`, `MAP_MISMATCH`, `POSE_STALE`, `UNLOCALIZED`), `reason`, `plan`, `current_pose`, `goal_pose`, `execution` 이 붙는다. **아직은 "갈 수 있는지"만 답하고 실제 이동은 안 한다** (`planned` + `execution` 미구현, Part B B-06). 그 밖에 도면 접수 결과 `dogistics/site/blueprint/status`, 지도 `dogistics/nav/map`, 공유 지도 `dogistics/nav/world`·`nav/world/events` 가 생겼다.

공정 엔진은 이 형식 그대로 보낸다. 아래는 처음에 제안했던 내용이고, 아직 구현에 없는 것(`heading_rad`, 허용 오차, `group_id`, `remaining_m`·`eta_s`)은 필요해질 때 이규혁님과 맞춘다.

(처음 제안) 경로 생성과 도착은 형식이 없어서 제안한다. 요청은 `dogistics/robots/{id}/nav/request`(중앙 → 경로, QoS 1), 상태는 `dogistics/robots/{id}/nav/status`(경로 → 중앙, QoS 1) 다. 요청에는 `request_id`, `goal`(`map_id`, `x_m`, `y_m`, `heading_rad`), 허용 오차 `tolerance_m`·`tolerance_rad`, 선택으로 `group_id`(판대기 밀기처럼 여러 대가 같이 가는 묶음)를 둔다. 상태의 `status` 는 `planned`(경로 생성됨), `moving`, `arrived`(허용 오차 안 도착), `blocked`, `failed` 이고, 선택으로 `remaining_m`, `eta_s`, `reason` 을 둔다. 이송·판 밀기처럼 여러 대를 같이 움직일 때는 같은 `group_id` 로 묶어, 경로 쪽이 구간마다 같이 출발시키는지 중앙이 구간마다 명령하는지를 이규혁님과 정한다.

## 5. 작업 지시와 작업 상태 (공정 엔진)

로봇별 역할 지시는 기존 `task-assignment.v1` 을 쓴다. 스포터는 `task_type: "observe"`, 레이버러는 `"transport"`, 판대기 작업은 `"transport"` 에 `cooperating_robot_ids` 로 함께 가는 로봇을 넣는다. 구역 변경으로 작업을 바꿀 때는 `supersedes_task_id` 를 쓴다. 판대기 작업과 스포터·레이버러 역할을 구분하는 `role` 필드가 없어서, 추가할지(`role`: `spotter`·`laborer`·`plank`) 또는 `task_type` 만으로 구분할지 정해야 한다.

로봇의 작업 진행 보고는 PR #11 설계 메모에서 제안한 `task-status.v1`(`dogistics/robots/{id}/task/status`)을 이어서 쓴다. 공사 시나리오에 맞게 상태 값을 `accepted`, `moving`, `waiting`, `arrived`, `aligned`(정렬 완료), `done`, `blocked`, `failed`, `low_battery` 로 바꾸는 것을 제안한다.

## 6. 공정 상태와 승인 신호 (공정 엔진)

공정 상태는 `dogistics/process/state`(중앙 → 모두, QoS 1, 마지막 값 유지)로 상태가 바뀔 때마다 보낸다. 대시보드는 이것만 보면 지금 어느 단계인지 그릴 수 있다.

```json
{ "schema_version": "process-state.v1", "message_id": "ps-0087",
  "timestamp": "2026-11-20T05:01:10.000Z", "process_id": "run-2026-11-20-01",
  "state_id": "P5-03", "previous_state_id": "P5-02c", "zone_id": "B",
  "status": "running", "reason": null,
  "roles": { "mechdog-02": "spotter", "mechdog-01": "laborer", "mechdog-04": "laborer" },
  "zones_done": ["A"], "retry_count": 0 }
```

`status` 는 `running`, `paused`(비상정지 등), `waiting_operator`(관리자 판단 필요), `failed`, `done` 이다.

스포터 승인 신호는 비전 클래스에서 빼는 방향이므로 MQTT 메시지로 둔다. 토픽은 `dogistics/process/approval`(QoS 1)이고, 필드는 `approval_id`, `kind`(`start_transport` 또는 `transport_done`), `zone_id`, `spotter_robot_id`, `laborer_robot_ids`, 근거가 된 비전 결과 `vision_result_id` 다. 레이버러(실제로는 각 로봇을 맡은 PC 쪽 실행기)의 확인 응답은 `dogistics/robots/{id}/approval/ack` 로 `approval_id` 와 `status`(`ack` 또는 `reject`)를 보낸다.

## 7. 관리자 지시와 도면 (이성민님)

도면은 `dogistics/site/blueprint`(대시보드 → 중앙, QoS 1, 마지막 값 유지)로 제안한다. 필드는 `blueprint_id`, `map_id`, 지도 크기, `zones`(구역 A·B·C, 토공 구역, 판대기 보관 위치 각각의 `zone_id`, 종류, 꼭짓점 좌표), `plank`(보관 위치 좌표, 방향, 길이), `materials`(자재마다 `object_id`, 좌표, 아는 경우 `size_class`), `obstacles`(장애물 좌표와 크기)다. 이성민님이 이미 정한 도면 JSON 이 있으면 그걸 따른다.

관리자 지시는 `dogistics/site/order`(대시보드 → 중앙, QoS 1)로 하나로 묶는다. `order` 값은 `start`, `approve`(P1-05b 같은 사람 승인), `pause`, `resume`, `abort`, `zone_change` 다. `zone_change` 에는 `from_zone_id`, `to_zone_id`, `reason` 을 붙인다. 음성 지시(STT + LLM)도 이 메시지로 바꿔 보내므로 공정 엔진은 입력 경로를 몰라도 된다.

성민님 대시보드(`services/dashboard/dashboard/server.py`)가 이미 이 토픽으로 보내고 있어, 필드를 그 형식에 맞춘다. `source` 는 `button` 또는 `voice`, `text` 는 음성이면 알아들은 원문(버튼이면 null)이다. 공정 엔진은 `source`·`text` 를 기록만 하고 판단에는 `order` 만 쓴다.

```json
{ "schema_version": "site-order.v1", "message_id": "so-12",
  "timestamp": "2026-11-20T05:00:00.000Z",
  "order": "start", "source": "voice", "text": "작업 시작" }
``` 결과 저장 응답(P6-02b)은 `dogistics/site/result/ack` 로 제안한다.

## 8. 비상정지

비상정지는 브리지 명령 `EMERGENCY_STOP` 을 4대 각각의 `dogistics/robots/{id}/command` 로 보낸다 (브리지는 이 명령을 세션 확인 없이 먼저 실행함). 로봇 쪽 자체 안전장치(초음파, 통신 끊김 시 정지)도 따로 멈춘다. 대시보드의 정지 버튼·음성 "정지"는 공정 엔진을 거치지 않고 대시보드가 4대에 `EMERGENCY_STOP` 을 바로 보낸 뒤 `site/order` `pause` 를 보낸다 (성민님 대시보드 구현, 더 빠름). 공정 엔진은 `pause` 를 받으면 일시정지 상태로 가고 새 이동 명령을 보내지 않는다. 공정 엔진이 스스로 비상정지가 필요하다고 판단할 때(로봇 이탈 등)는 공정 엔진이 직접 `EMERGENCY_STOP` 또는 `STOP` 을 보낸다. 다시 움직이려면 로봇별 `CLEAR_ESTOP` 과 관리자 `resume` 이 둘 다 필요하다.

## 9. 카메라 네트워크

팀장님 방향(PR #14 댓글): 각 MechDog 에서 카메라 스트리밍 주소를 열고, PC 가 그 스트림에 접속해 필요한 프레임을 가져와 추론한다. 처음에는 로봇별로 돌아가며 받아도 되고, 네트워크·PC 성능에 따라 동시 수신으로 넓힌다. 실제 수신율과 지연은 따로 잰다. 카메라 프레임은 MQTT 토픽이 아니므로 2-1 권한 목록과 상관없다 (지금 권한 목록의 `robots/+/vision/frame` 은 팀장님 카메라 브리지용).

아래는 그 전에 정리한 상황과 후보다 (참고로 남김).

로봇 카메라(ESP32-S3)가 각자 AP 를 띄우므로, 무선랜 하나인 PC 는 한 번에 한 대만 받는다 (박여름님 계획서. 저장소 문서에는 없음). 내 P0-3 실험의 카메라 1대는 AP 주소가 192.168.5.1 이었다. 나머지 3대도 같은 주소인지는 확인 필요. 해결 후보는 다음과 같고, 어느 것이 되는지는 확인이 필요하다.

- 카메라를 공유기에 손님(STA)으로 붙이기: 가장 깔끔하지만 카메라 펌웨어 설정을 바꿀 수 있는지 확인 필요 (Hiwonder 제공 여부, 펌웨어를 새로 굽는 것이 팀 규칙상 되는지).
- PC 에 USB 무선랜 동글을 더 꽂아 카메라마다 하나씩 붙이기: 네 카메라 주소가 같다면 어느 동글로 받을지 지정해야 한다 (윈도우에서 되는지 확인 필요).
- 카메라 한 대씩 시간 나눠 받기: 상태 머신이 비전이 필요한 상태마다 카메라 한 대만 쓰도록 되어 있어 기능상 가능하다. 카메라를 바꿔 붙는 데 걸리는 시간을 재야 한다.
- 로봇마다 작은 보드(예: 라즈베리파이)를 두어 카메라를 받아 공유기로 넘기기: 장비가 더 든다.

## 10. 팀장님 리뷰 반영과 남은 확인

반영: 토픽 브리지 형식 통일 동의 (2장), 권한은 사용자별로 나눔 (2-1), `interfaces.md`·`contracts/` 는 브리지 형식으로 고치고 호환 여부 명시 (2-2), 카메라는 로봇 스트리밍 방식 (9장), 판대기·승인 신호 비전 제외 확정 (3장, 6장).

남은 확인:
- 2-1 의 PC 쪽 사용자 나누기를 이대로 할지, 대시보드 비상정지용 토픽을 따로 둘지.
- 브리지 텔레메트리와 `robot-telemetry.v1` 스키마의 필드가 달라서 어느 쪽에 맞출지.
- 통신 파트(공통 토픽 명세·권한 목록 관리)가 누구인지.

## 11. 팀원별로 맞춰야 할 것

- 박여름님: 검출 토픽을 `dogistics/robots/{id}/detections` 로 바꾸기, `object_class` 세 값, `vision/check` 요청·결과 구조와 다섯 가지 판정, "3번 연속"을 어디서 셀지, 지도 좌표 계산을 어디서 할지.
- 이규혁님: `nav/request`·`nav/status` 모양, 여러 대 동시 이동(`group_id`) 처리 위치, 위치 메시지 주기와 정확도.
- 이성민님: 도면 JSON(`site/blueprint`), 대시보드가 `process/state` 로 무엇을 보여 줄지. `site/order` 는 대시보드 형식(`source`·`text` 포함)에 맞췄다. 대시보드 MQTT 사용자를 `dogistics-dashboard` 로 나누는 것 (2-1).

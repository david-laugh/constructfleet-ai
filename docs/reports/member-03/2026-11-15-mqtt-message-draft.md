# MQTT 메시지 규격 초안 — 공사 현장 협동 공정

> **초안입니다. 각자 자기 파트 메시지를 확인해 주세요.** 이름·필드·토픽 모두 바뀔 수 있습니다.

작성: 이수민 (Member 03, 작업 계획 + 시스템 통합) · 2026-11-15
같이 보는 문서: [공정 상태 머신 설계 초안](2026-11-15-process-state-machine.md)

## 1. 저장소에 이미 있는 것 (확인한 사실)

팀 공통 형식은 [blueprints/current/interfaces.md](../../../blueprints/current/interfaces.md) 와 [contracts/schemas/](../../../contracts/schemas/) 에 있다. 토픽은 `dogistics/v1/<범위>/<id>/<메시지>` 규칙이고, 로봇 이름은 `mechdog-01` 형식, 시각은 UTC ISO 8601(끝이 `Z`) 이다. 이미 정해진 토픽은 로봇 상태 `robots/{id}/telemetry`(RobotTelemetry), 위치 `robots/{id}/pose`(RobotPose), 인식 결과 `robots/{id}/detections`(ObjectDetection), 작업 지시 `robots/{id}/task`(TaskAssignment, 마지막 값 유지), 명령 `robots/{id}/command`(RobotCommand), 명령 결과 `robots/{id}/command/result`(CommandResult), 현장 상태 `world/state`(WorldState), 중앙 생존 신호 `robots/all/heartbeat`, 전체 비상정지 `robots/all/emergency-stop` 이다.

이와 별개로 팀장님 로봇 브리지(`firmware/mechdog/dogistics_bridge`)와 실제 로봇용 브로커 설정(`infra/mqtt`, 1884 포트, 비밀번호와 권한 목록)은 `dogistics/robots/<id>/telemetry|status|command|command_result` 를 쓴다. 이쪽은 `v1` 이 없고 명령 모양(FORWARD, TURN_LEFT, 세션 번호·부팅 번호 확인)도 다르다. 브로커 권한 목록이 이 토픽만 허용하므로 지금 실제 로봇은 `dogistics/v1/...` 를 쓸 수 없다.

인식 결과 `object-detection.v1` 은 검출 1개당 메시지 1개다. 필수 필드는 `detection_id`, `robot_id`(찍은 로봇), `frame_id`, `timestamp`, `object_class`(자유 글자), `bounding_box`(픽셀), `confidence` 이고, 선택으로 `image_size`, `map_position`(지도 좌표, 모르면 null), `detector_id` 가 있다. 박여름님의 `ball_bench.py` 가 이 형식으로 `dogistics/v1/robots/{id}/detections` 에 보낸다.

## 2. 이 초안의 기본 방향 (제안)

토픽 형식은 팀장님 브리지 형식(`dogistics/robots/<id>/...`, `v1` 없음)으로 통일한다 (2026-11-15 팀장님 결정). 로봇 본체와는 브리지가 이미 쓰는 `telemetry`, `status`, `command`, `command_result` 를 그대로 쓰고(명령은 FORWARD·TURN_LEFT 등 브리지 형식), 이 문서에서 새로 제안하는 메시지도 같은 규칙으로 이름을 붙인다. 로봇 하나에 관한 메시지는 `dogistics/robots/{id}/<메시지>`, 현장 전체에 관한 메시지는 `dogistics/<범위>/<메시지>` 다. 형식이 하나라 어댑터는 두지 않는다. 다만 로봇용 브로커 권한 목록(`infra/mqtt/acl.robot-lan`)이 지금은 브리지 토픽 네 개만 허용하므로, 아래 새 토픽을 권한 목록에 추가해야 한다 (팀장님 파일).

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

경로 생성과 도착은 형식이 없어서 제안한다. 요청은 `dogistics/robots/{id}/nav/request`(중앙 → 경로, QoS 1), 상태는 `dogistics/robots/{id}/nav/status`(경로 → 중앙, QoS 1) 다. 요청에는 `request_id`, `goal`(`map_id`, `x_m`, `y_m`, `heading_rad`), 허용 오차 `tolerance_m`·`tolerance_rad`, 선택으로 `group_id`(판대기 밀기처럼 여러 대가 같이 가는 묶음)를 둔다. 상태의 `status` 는 `planned`(경로 생성됨), `moving`, `arrived`(허용 오차 안 도착), `blocked`, `failed` 이고, 선택으로 `remaining_m`, `eta_s`, `reason` 을 둔다. 이송·판 밀기처럼 여러 대를 같이 움직일 때는 같은 `group_id` 로 묶어, 경로 쪽이 구간마다 같이 출발시키는지 중앙이 구간마다 명령하는지를 이규혁님과 정한다.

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

관리자 지시는 `dogistics/site/order`(대시보드 → 중앙, QoS 1)로 하나로 묶는다. `order` 값은 `start`, `approve`(P1-05b 같은 사람 승인), `pause`, `resume`, `abort`, `zone_change` 다. `zone_change` 에는 `from_zone_id`, `to_zone_id`, `reason` 을 붙인다. 음성 지시(STT + LLM)도 최종적으로 이 메시지로 바꿔 보내면 공정 엔진은 입력 경로를 몰라도 된다. 결과 저장 응답(P6-02b)은 `dogistics/site/result/ack` 로 제안한다.

## 8. 비상정지

비상정지는 브리지 명령 `EMERGENCY_STOP` 을 4대 각각의 `dogistics/robots/{id}/command` 로 보낸다 (브리지는 이 명령을 세션 확인 없이 먼저 실행함). 로봇 쪽 자체 안전장치(초음파, 통신 끊김 시 정지)도 따로 멈춘다. 대시보드의 비상정지 버튼은 `site/order` 로 공정 엔진에 오고, 공정 엔진이 4대에 `EMERGENCY_STOP` 을 보낸다. 비상정지 뒤 다시 움직이려면 관리자 `resume` 과 로봇별 `CLEAR_ESTOP` 이 둘 다 필요하다.

## 9. 카메라 네트워크 (확인 필요)

로봇 카메라(ESP32-S3)가 각자 AP 를 띄우므로, 무선랜 하나인 PC 는 한 번에 한 대만 받는다 (박여름님 계획서. 저장소 문서에는 없음). 내 P0-3 실험의 카메라 1대는 AP 주소가 192.168.5.1 이었다. 나머지 3대도 같은 주소인지는 확인 필요. 해결 후보는 다음과 같고, 어느 것이 되는지는 확인이 필요하다.

- 카메라를 공유기에 손님(STA)으로 붙이기: 가장 깔끔하지만 카메라 펌웨어 설정을 바꿀 수 있는지 확인 필요 (Hiwonder 제공 여부, 펌웨어를 새로 굽는 것이 팀 규칙상 되는지).
- PC 에 USB 무선랜 동글을 더 꽂아 카메라마다 하나씩 붙이기: 네 카메라 주소가 같다면 어느 동글로 받을지 지정해야 한다 (윈도우에서 되는지 확인 필요).
- 카메라 한 대씩 시간 나눠 받기: 상태 머신이 비전이 필요한 상태마다 카메라 한 대만 쓰도록 되어 있어 기능상 가능하다. 카메라를 바꿔 붙는 데 걸리는 시간을 재야 한다.
- 로봇마다 작은 보드(예: 라즈베리파이)를 두어 카메라를 받아 공유기로 넘기기: 장비가 더 든다.

## 10. 팀장님께 확인할 것

- 토픽을 브리지 형식으로 통일함에 따라, 로봇용 브로커 권한 목록(`infra/mqtt/acl.robot-lan`)에 새 토픽(`pose`, `detections`, `task`, `task/status`, `nav/*`, `approval/ack`, `process/*`, `vision/*`, `site/*`)을 추가해 줄 수 있는지.
- 팀 문서 `blueprints/current/interfaces.md` 의 토픽 목록과 `contracts/` 설명이 아직 `dogistics/v1/...` 이므로, 브리지 형식으로 바꾸는 것을 누가 언제 할지 (README 규칙상 둘을 같은 PR 에서 수정).
- 카메라 네트워크를 위 후보 중 무엇으로 갈지.
- 판대기·승인 신호를 비전에서 빼는 것 확정.

## 11. 팀원별로 맞춰야 할 것

- 박여름님: 검출 토픽을 `dogistics/robots/{id}/detections` 로 바꾸기, `object_class` 세 값, `vision/check` 요청·결과 구조와 다섯 가지 판정, "3번 연속"을 어디서 셀지, 지도 좌표 계산을 어디서 할지.
- 이규혁님: `nav/request`·`nav/status` 모양, 여러 대 동시 이동(`group_id`) 처리 위치, 위치 메시지 주기와 정확도.
- 이성민님: 도면 JSON(`site/blueprint`), 관리자 지시(`site/order`), 대시보드가 `process/state` 로 무엇을 보여 줄지, 음성 지시를 `site/order` 로 바꿔 보내는 것.

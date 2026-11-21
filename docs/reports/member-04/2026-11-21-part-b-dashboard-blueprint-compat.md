# 작업 보고서 — 2026-11-21 (Part B: Dashboard Blueprint 호환 — 팀 대시보드 지도를 Navigation 이 받음)

| 항목 | 내용 |
|---|---|
| 작성자 | 이규혁 (Part B — Exploration & Navigation) |
| 담당 모듈 | `services/localization/src/localization/nav/blueprint_compat.py` (신규), `nav/service.py`, `nav/blueprint.py`, `nav/messages.py`, `nav/dashsim/adapter.py` |
| 작업 날짜 | 2026-11-21 |
| 브랜치 | `feature/part-b-blueprint-compat` (`origin/release` @ `21797b7` 기준) |
| 관련 문서 | [A* Dashboard 가상 주행](2026-11-20-part-b-astar-dashboard-sim.md), [11/28 실물 준비](2026-11-20-part-b-1128-real-test-prep.md) |

> 실제 MQTT 브로커, 로봇, 팀 대시보드에는 아무것도 보내지 않았다. 검증은 모두 PC 안(루프백 버스 포함)에서 했다.
> 팀 대시보드 코드(`services/dashboard`)는 **읽기만** 했다. 테스트 픽스처는 대시보드 자신의 함수로 만들었다.

---

## 1. 결론

1. **팀 대시보드가 보내는 지도를 Part B Navigation 이 받는다.**
   - 예전: "현재 지도 적용" 메시지를 `serve-mqtt` 경로가 `map_version must be an integer >= 1` 로 거부했다.
   - 지금: 같은 메시지를 `accepted` 로 받는다. 1.2 m × 1.8 m 지도에서 5 cm Grid(24 × 36 셀)를 만든다.
2. **변환은 한 곳에 모았다.**
   - 새 모듈 `nav/blueprint_compat.py` 를 실제 서비스(`NavigationFoundation.load_blueprint`)와 A* 시뮬레이션 Dashboard(`dashsim/adapter.py`)가 같이 쓴다.
   - 시뮬레이션은 이 모듈에 의존하지만, 실제 서비스는 dashsim 에 의존하지 않는다.
3. **예전 어댑터의 결함 3개를 고쳤다.**
   - 호퍼·Stockpile 누락 → 실제 막힘 부분만 점유로 반영한다.
   - 가장자리 벽 변환 실패 → 지도 밖 두께만 잘라 내고 안쪽은 막힘으로 남긴다.
   - 블레이드 형상 차이 → 대시보드 `footprint` 를 그대로 쓴다.
4. **애매한 입력은 고치지 않고 거부한다.** 형식 혼합, 값 누락, 모르는 kind·frame, `blueprint_id`·`footprint` 불일치가 해당한다(오류 15종 테스트). 거부해도 현재 지도는 바뀌지 않는다.
5. **테스트**: 신규 39개 포함 전체 327개 통과(작업 전 288개). 기존 시뮬레이션 테스트도 모두 그대로 통과한다.

## 2. 기존 문제의 원인

`dashboard/maps.py:195-228` `to_message()` 는 계약(`contracts/schemas/site-blueprint.v1`)과 다른 구조를 보낸다. Part B 파서(`nav/blueprint.py`)는 계약 형식만 받는다.

| 항목 | 대시보드 메시지 | Part B·계약 |
|---|---|---|
| 지도 버전 | `version` | `map_version` (필수) |
| 좌표계 | `frame` 문자열 | `coordinate_frame` 객체 (필수) |
| 구역 kind | `work`, `target` | `work_zone`, `material_target`, … |
| 모양 | `shape: "rect"` (문자열) + `polygon` 목록 | `shape: {type, cx_m, …}` 객체 |
| 추가 블록 | `walls`, `bucket`, `hoppers`, `storages` | 없음 (무시됨) |

- 실제 경로: `nav serve-mqtt` → `NavMqttNode` → `handle_blueprint` → `parse_blueprint`. 변환기는 dashsim 안에만 있었고 이 경로에 연결되지 않았다.
- 변환기 자체도 결함이 있었다.
  - 호퍼·Stockpile: 처리 분기가 없어 통째로 사라졌다. 실물 상자를 지나는 경로가 "성공"했다.
  - 가장자리 벽: 두께 절반이 지도 밖으로 나가 변환 전체가 실패했다.
  - 블레이드: 문서 경로에서 옛 형상(깊이 0.3 × 폭)을 썼다.

## 3. 변경한 파일

| 파일 | 변경 |
|---|---|
| `nav/blueprint_compat.py` (신규) | 형식 판별(`detect_format`), 대시보드 메시지·저장 문서 → Part B 변환, 엄격한 검증 |
| `nav/service.py` | `load_blueprint` 가 정규화 후 파싱. 거부 상태에 `version`·`input_format` 표시 |
| `nav/blueprint.py` | `Blueprint.input_format` 필드. `content_hash` 에서 `timestamp` 제외(같은 버전 재적용 허용) |
| `nav/messages.py` | `blueprint-status` 에 `input_format` 추가 |
| `nav/dashsim/adapter.py` | 자체 변환 코드를 지우고 공통 모듈 사용 (시뮬레이션 동작 유지) |
| `tests/test_nav_blueprint_compat.py` (신규) | 39개 테스트 |
| `tests/fixtures/dashboard/*.json` (신규) | 대시보드 함수로 만든 1.2 × 1.8 m 지도 문서와 발행 메시지 |
| `README.md` §24 표, §25 | 사용법 |

수정하지 않은 영역: `services/dashboard`, `coordinator`, `perception`, `firmware`, `contracts`, `infra/mqtt`, MARL 코드, 컨트롤러, A* 플래너.

## 4. 변환 전후 구조 (테스트 픽스처 기준)

변환 전 (대시보드 발행 메시지, 일부):
```json
{"schema_version": "site-blueprint.v1", "blueprint_id": "foam-1121090000@v1", "map_id": "foam-1121090000",
 "version": 1, "frame": "origin bottom-left, x right, y up, metres, heading ccw from +x",
 "width_m": 1.2, "height_m": 1.8,
 "zones": [{"zone_id": "work-01", "kind": "work", "shape": "rect",
            "polygon": [[0.2, 0.95], [1.0, 0.95], [1.0, 1.25], [0.2, 1.25]], "center": [0.6, 1.1]}],
 "hoppers": [{"hopper_id": "hopper-01", "x_m": 0.3, "y_m": 0.65, "heading_deg": 90.0, "width_m": 0.24,
              "footprint": [[0.52, 0.55], [0.52, 0.75], [0.08, 0.75], [0.08, 0.55]]}], "…": "…"}
```

변환 후 (Part B 형식, 일부):
```json
{"schema_version": "site-blueprint.v1", "blueprint_id": "foam-1121090000@v1", "map_id": "foam-1121090000",
 "map_version": 1, "coordinate_frame": {"frame_id": "map", "origin": "bottom_left", "x_axis": "right",
 "y_axis": "up", "units": "m"}, "width_m": 1.2, "height_m": 1.8,
 "zones": [{"zone_id": "work-01", "kind": "work_zone",
            "shape": {"type": "polygon", "points_m": [[0.2, 0.95], [1.0, 0.95], [1.0, 1.25], [0.2, 1.25]]}}],
 "obstacles": [{"obstacle_id": "hopper-01-box-left", "kind": "hopper_box",
                "shape": {"type": "rect", "cx_m": 0.13, "cy_m": 0.65, "width_m": 0.2, "height_m": 0.1,
                          "yaw_rad": 1.570796}},
               {"obstacle_id": "wall-01-seg1", "kind": "wall",
                "shape": {"type": "polygon", "points_m": [[0.0, 0.0], [1.2, 0.0], [1.2, 0.01], [0.0, 0.01]]}}],
 "robot_starts": [{"robot_id": "mechdog-01", "x_m": 0.3, "y_m": 0.25, "heading_rad": 1.5708}],
 "stations": [{"station_id": "hopper-01", "kind": "hopper", "passage_width_m": 0.24,
               "blocking_parts": ["hopper-01-box-right", "hopper-01-box-left"]}],
 "source": {"input_format": "dashboard_message", "converter": "nav/blueprint_compat.py", "warnings": ["…"]}}
```

- 좌표계는 두 쪽이 같다: 원점 왼쪽 아래, x 오른쪽, y 위쪽, m, heading +x 기준 반시계. 값 변환이 없다. 다른 `frame` 문자열이 오면 오류다.
- 원은 대시보드가 보낸 24각형을 그대로 쓴다. 중심·반지름을 다시 계산하면 반올림 1 mm 때문에 가장자리 원이 지도 밖으로 판정될 수 있어서다.

## 5. 1.2 m × 1.8 m 지도 결과

픽스처: 외곽 벽 1개(4구간), 로봇 출발 2개, 작업·목표 구역, 기둥(사각), 돌(원 r 0.05), 자재, 호퍼, Stockpile, 블레이드. 대시보드 `validate` 는 경고 1개("로봇 출발 2/4 대")만 냈다.

| 항목 | 결과 |
|---|---|
| 상태 | `accepted`, `input_format: dashboard_message` |
| Grid | 24 × 36 = 864 셀, 0.05 m, 원점 (0, 0), 아래→위 행 순서 |
| 셀 분류 | free 155 · turn_restricted 297 · inflated 204 · occupied 208 · keep_out 0 |
| 버전 | 같은 버전 재적용 수락(Grid 유지), v2 수락, v1 되돌리기 거부, 같은 버전·다른 내용 거부 |

통행 가능 셀(free + turn_restricted)은 452개(52 %)다. 벽 붙은 가장자리 0.083 m 띠와 장애물 팽창 때문에 제자리 회전이 자유로운 셀은 18 % 뿐이다.

## 6. 호퍼 · Stockpile · 벽 · 블레이드

| 항목 | 처리 | 근거 |
|---|---|---|
| 호퍼 | 양옆 상자 2개(진행 방향 0.2 m × 0.1 m)만 막힘. 상자 사이 0.24 m 통로는 바닥. 통로 중심선이 통행 가능 셀임을 확인 | member-01 11-20 보고서: 로봇이 상자 사이로 들어가 막대 밑을 지나는 통과형. 걸침대·병은 머리 위 |
| Stockpile | ㄷ 자 벽 3개만 막힘. 벽 두께 0.02 m 는 **가정**(대시보드에 두께 없음). 벽은 대시보드 footprint 안쪽에 둔다. 입구와 안쪽은 바닥 | 대시보드: 터진 쪽으로 로봇이 와서 붓는다 |
| 외곽 벽 | 구간 사각형을 지도 경계로 잘라 냄(구간별 경고 4개). 안쪽 0.01 m 두께는 막힘으로 유지. 끝점이 지도 밖이면 오류 | 실제 벽을 생략하거나 통행 가능으로 바꾸지 않는다 |
| 벽 없는 폼보드 끝 | blueprint 장애물이 아님. Grid `boundary_is_obstacle` 이 가장자리 0.083 m 를 통행 불가(inflated)로 둔다 | 물리 벽과 실험장 경계를 구분 |
| 블레이드 | 메시지 `footprint`(0.06 m × 0.3 m) 그대로. pose 로 다시 계산한 모양과 2 mm 넘게 다르면 오류 | 대시보드 형상 정의가 바뀌면 조용히 틀리지 않게 |

호퍼·Stockpile 은 `stations` 로도 남긴다(진입 방향, 통로·입구 폭, footprint). 적재·하역 위치로 가는 Goal 을 만들 때 쓸 수 있다.

## 7. A* 경로 계획과 테스트

| 경로 | 결과 | 길이 | 장애물까지 최소 거리 |
|---|---|---|---|
| 1호기 (0.3, 0.25) → 작업 구역 (0.75, 1.1) | 성공 (호퍼 통로 통과) | 1.106 m | 0.100 m |
| 1호기 → 목표 구역 (0.32, 1.55) | 성공 | 1.367 m | 0.100 m |
| 2호기 (0.9, 0.25) → (0.7, 1.55) | 성공 (블레이드·벽 때문에 왼쪽으로 돌아감) | 2.155 m | **0.059 m** |
| (0.6, 0.3) → (0.6, 0.9), 직선이 기둥을 지남 | 성공, 기둥을 돌아감 | 1.002 m | 0.095 m |
| 1호기 → 자재 위 (0.34, 1.09) | `GOAL_BLOCKED` 로 거부 | — | — |

- 모든 경로를 0.5 cm 간격으로 검사했다. 막힘 footprint 안으로 들어가는 점이 없다.
- 서비스 경로: 대시보드 지도에서 `check_navigation` 이 `planned` 를 돌려준다(`execution: not_implemented`). 다른 `map_id` 요청은 `MAP_MISMATCH` 로 거부한다.
- **알려진 한계 (고치지 않음):** 5 cm Grid A* 가 보장하는 여유는 `lethal_radius 0.083 − 셀 대각선 절반 0.035 = 0.048 m` 다.
  - 로봇 폭 절반은 0.063 m 다.
  - 2호기 경로는 돌에서 0.059 m 까지 붙었다. 경로 마지막 구간이 셀 중심이 아니라 실제 Goal 좌표로 이어지기 때문이다.
  - 실물에서는 몸체 옆면이 수 mm 차이로 닿을 수 있다.
  - 이 한계는 테스트(`test_known_limit_clearance_can_drop_below_half_the_robot_width`)로 기록했다. 실제 경로 검사기 작업에서 다룰 항목이다.

테스트:
- 신규 `tests/test_nav_blueprint_compat.py` 39개 통과.
- 전체 `services/localization` 회귀: 작업 전 288개 통과 → 작업 후 **327개 통과**(288 + 신규 39). 실패 0.

## 8. 실제 MQTT 연결 시 남는 제약

- `nav serve-mqtt` 는 실제 브로커에서 아직 실행해 보지 않았다(루프백 버스로만 확인).
- 대시보드는 `site/blueprint/status` 와 `nav/map` 을 구독하지 않는다. 거부 사유가 대시보드 화면에 나오지 않는다(Part A 협의).
- 인증 브로커(1884)의 ACL 은 `dogistics/site/blueprint`, `site/blueprint/status`, `nav/#` 를 PC 사용자에게 허용한다. Part B 의 Blueprint 수신과 상태 발행은 막히지 않는다.
- 포즈가 없으면 `check_navigation` 은 `UNLOCALIZED` 로 실패한다. 이번 작업은 지도까지만 정상화했다.
- 대시보드 형식 자체는 여전히 계약과 다르다. 장기적으로는 대시보드가 계약 형식을 보내거나, 계약에 대시보드 형식을 추가하는 결정이 필요하다(Part A·계약 담당 협의).

## 9. 다음 단계

1. 실행기: Macro-Action → 로봇 펌웨어 명령(dgmqtt), `command_result` 처리, `nav/status` 의 `moving`/`arrived`.
2. 포즈 소스: `serve-mqtt` 에 추측항법 또는 SLAM 입력.
3. 경로 여유: 실제 footprint 기준 여유 검사(위 0.048 m 한계).
4. Stockpile 벽 두께·호퍼 상자 크기 실측값으로 교체(Part A 와 확인).
5. 적재·하역 Goal: `stations` 정보로 진입 지점 생성(Part D 협의).

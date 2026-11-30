# 다중 로봇 구조 점검과 호퍼 협동 작업 재정비

- 작성자: 이규혁
- 작성일: 2026-11-30
- 근거:
  - 저장소 코드 감사
  - 호퍼 실험 10~19회차 기록 (`docs/scenarios/hopper-alignment-alternatives.md` 2판)
  - 이번 작업의 측정과 테스트
- 범위:
  - 로봇별 위치추정, 공유 지도, 경로 계획, 상태 머신, 호퍼 작업, 관찰자(spotter)의 책임을 점검한다.
  - 기존 코드를 재사용하면서 호퍼 작업을 고친다.
- 표시:
  - **[실물]**: 로봇이나 카메라로 확인함
  - **[모의]**: 테스트·모의 시험으로만 확인함
  - **[미확인]**: 아직 확인하지 않음

---

## A. 현재 구조의 문제점 (감사 결과)

### A-1. 다중 로봇 기반 기능 현황

| # | 항목 | 상태 | 근거 |
|---|---|---|---|
| 1 | 로봇별 SLAM 인스턴스 | **부분 구현** | stella_vslam 엔진은 한 번에 세션 하나다(`slam/api.py:48-63`). 로봇은 프로세스마다 `LOC_ROBOT_ID` 하나로 정한다(`config.py:24`). 두 대를 동시에 돌리려면 엔진·서버 묶음이 두 벌 필요한데, 준비된 것이 없다. |
| 1′ | 로봇별 위치 관리 (LocalizationManager, AprilTag) | **구현됨** | `nav/localization.py:218-300`에 로봇마다 별도 상태와 Sim2 정합이 있다. `apriltag/fusion.py:458`에 로봇마다 `TagLocalizer`가 있다. 실시간 CLI는 한 대만 등록한다. |
| 2 | 로봇별 카메라·센서·위치 분리 | **구현·통합됨 (설정)** | `config/fleet/robots.json`에서 로봇마다 MQTT, 카메라, 보정값을 분리한다. 2호기 카메라 보정값과 서보 오프셋은 1호기 값을 **복사**한 것이다(실측 아님). |
| 3 | 지도 공유 (Shared World Model) | **구현됐으나 실물과 미통합** | `nav/world_model.py`는 여러 로봇의 2D 관측 칸을 합치고 충돌·출처를 처리한다. 그러나 시뮬레이터(multisim, dashsim, marl)에서만 생성된다. 실시간 서비스는 없다(`services/world-model/src`가 비어 있음). |
| 3′ | 지도 좌표계 정합 | **부분 구현** | 공유 지도는 모든 관측이 이미 blueprint `map` 좌표계라고 가정한다(`world_model.py:182`). 로봇마다 SLAM→map Sim2가 있다. 두 로봇의 stella_vslam 3D 지도를 서로 맞추는 코드는 **없다**. Part B 2D 지도 재추정(`apriltag/reestimate.py`)은 한 로봇, 오프라인이다. |
| 4 | 공유 지도를 쓰는 경로 계획 | **부분 구현** | A*가 공유 지도를 쓰는 것은 시뮬레이터에서만이다. `nav/twin.py`는 한 로봇이 자기 SLAM 지도로 계획한다. 로봇 사이 충돌 회피(MAPF)는 자료구조만 있다(`mapf.py:1`). 코디네이터는 "돌고 직진"만 한다(`process_mqtt.py:370-402`). |
| 5 | 협업 필요 판단 (코디네이터) | **시뮬레이터에 구현, 실물 미검증** | `coordinator/sim/process_flow.py`가 `spotter`, `laborer` 역할을 배정한다. 자재 크기로 1대·2대를 정한다(`site_link.py:16,31`). **호퍼 작업 단계는 없다.** 위치·비전·배터리는 아직 가짜 값이다(`process_mqtt.py:14`). |
| 6 | 관찰자 사용 단계 | **수정함** | 11-30 전에는 진입 단계에서만 "되면 쓰는 힌트"였다. 지금은 아래 D 참고. |
| 7 | 호퍼 제어가 샘플맵 좌표에 종속되는가 | **아니다 (확인)** | `hopper_run.py`는 맵, blueprint, site 코드를 불러오지 않는다. 마커 0·8·9와 `geometry.json`만 쓴다. 이를 지키는 테스트를 추가했다(`test_hopper_run_has_no_map_coordinates`). |
| 8 | 관찰자 관측과 작업 로봇 위치의 결합 | **수정함** | 관찰자 값은 호퍼 로컬 좌표의 좌우 오차다. 작업 로봇의 SLAM이나 전역 위치를 덮어쓰지 않는다. |
| 9 | 지도 바꾸기 | **구현됨** | 대시보드 `MapStore`에서 크기를 정해 새 지도를 만든다. 300×270 cm도 코드 수정 없이 만들 수 있다. 단, 코디네이터는 현장을 3.0 m 정사각형으로 본다(`process_flow.py:77`). |
| 10 | 배터리 | **미구현 (펌웨어)** | Arduino 펌웨어가 `battery_mv: null`을 보낸다(`dg_net.cpp:65`, 핀 미확인). 임의 값을 만들지 않았다. |

### A-2. 19회차 반복 (상태 전이 관점)

**출발점(A) 정렬 반복에서 같은 명령이 되풀이된 이유**

1. **도착 판정 좌표계가 섞여 있었다.** A까지의 몸 기준 직선거리(앞뒤와 좌우를 합친 값) 하나로 `≤ 3 cm`를 판정했다.
2. **방향 판단이 가까운 거리에서 무의미했다.** 7.3 cm 거리, 그것도 거의 순수한 옆 방향일 때 몸 기준 방향은 −88°로 튄다. 그런데 이 값 하나로 "물러났다 다시 다가가기"(20 cm 후진)를 골랐다.
3. **물러난 뒤 측정 품질이 떨어졌다.** 다리가 하나만 보였다. 한쪽 다리 + 간격/2로 잡은 M은 몸이 축과 나란하다고 가정하므로, 측정이 오히려 더 틀어졌다.
4. **진행 여부를 보지 않았다.** 오차가 7 → 23 → 40 → 38 → 49 cm로 커져도 실패로 판단하지 않았다.
5. **같은 명령 반복을 막지 않았다.** 후진 횟수에 따로 제한이 없었다. 진입 전 단계 수(`max_hops`)만 있었다.
6. **횟수를 넘기면 그 자리에서 진입했다.** `max_hops`(6)를 넘기면 루프를 빠져나와 정렬된 것으로 치고 들어갔다(`aligned = True`). 실패가 성공으로 바뀌는 상태 전이다.
7. **출발점 기준과 진입 기준이 하나였다.** 작업 구역에 도착했는지와 다리 사이로 들어가도 되는지를 같은 3 cm로 판단했다.

### A-3. 잘못 결합된 책임

- `hopper_run.main()` 하나가 정렬 탐색, 재관측, 이동 보정, 진입, 작동, 후진, 관찰자 사용을 모두 담당한다. 판단 규칙이 동작 코드 사이에 흩어져 있어서 테스트할 수 없었다.
- 관찰자 영상을 측정할 때마다 HTTP 스트림을 새로 열었다. 2호기는 사진 한 장에 2.5초(P95 5초)가 걸렸다.

---

## B. 정리한 전체 구조

```text
               [각 로봇: 독립 위치추정 — 그대로 유지]
 mechdog-01 카메라/IMU/초음파 ─▶ SLAM·AprilTag 위치(로봇 01) ─┐
 mechdog-02 카메라/IMU/초음파 ─▶ SLAM·AprilTag 위치(로봇 02) ─┤
                                                             ▼
                                Shared World Model (map 좌표계, 2D 관측 칸)
                                [시뮬레이터에서만 통합 — 실물 미통합]
                                                             │
                 코디네이터 상태 머신 (process_flow: spotter / laborer 역할)
                    │ 호퍼 작업 배정                         │
                    ▼                                        ▼
       작업 로봇: 자기 위치로 A* 이동              관찰 로봇: 자기 위치로 A* 이동
       → staging_pose(호퍼)                         → spotter_pose(호퍼)
                    │                                        │
                    └──────────▶ 호퍼 로컬 좌표계 (HLF) ◀─────┘
                                 origin = 입구 가운데, +u = 호퍼 안쪽, +v = 오른쪽
                                 geometry.json (다리 간격, 벽~입구, 작동부 깊이)
                                                             │
     hopper_run (작업 로봇 실행)                hopper_spotter (관찰 로봇 측정)
       StagingPolicy  ── 출발점 도착 판단         LatestFrames: 연결 유지, 최신 사진만
       SpotterGate    ── 관찰자 준비 확인    ◀── calibrate: 두 다리(+마커 0)로 축
       AssistPolicy   ── 구역별 관측 선택    ◀── observe → RelativeObservation
       EntryGate      ── 낮추기 전 ±2 cm             (좌우 오차, 신뢰도, 시각)
       PhaseTracker   ── 단계 기록·반복 방지
                    │
          MechDog MQTT (Arduino 0.4.3-a4: 걷기·회전·자세, 초음파·자이로 안전 기능 그대로)
```

**책임 구분 (`services/localization/src/localization/robot/`)**

| 구성 | 입력 | 출력 | 오류 |
|---|---|---|---|
| 전역 이동 (기존 SLAM/AprilTag/A*) | 지도, 자기 위치 | `staging_pose`, `spotter_pose` 도착 | 코디네이터 소관 |
| 작업 좌표 확인 (`hopper_run.observe`, `geometry.json`) | 작업 로봇 카메라, 마커 0·8·9 | 몸 기준 입구 가운데 M, 축 n | 마커 안 보임 → 다시 보기 → `RECOVERY_REQUIRED` |
| 협동 관측 (`hopper_spotter`) | 관찰자 카메라, 작업 로봇 거리 s | `RelativeObservation` (좌우 오차, 신뢰도, 시각) | 시간 초과, 몸통 안 보임 → `valid=False` |
| 짧은 이동 판단 (`hopper_local`) | 오차, 관측 | 회전·전진·후진 한 번, 또는 멈춤 | 진행 없음, 반복, 관측 없음 → 오류 단계 |
| 호퍼 작동 (`hopper_run`) | 진입 완료 | 자세 0 mm, 2초 유지, 낮춤, 후진 | 작동 센서 없음 → `actuation: unverified` |

---

## C. 기존 코드 재사용 결과

| 기능 | 처리 | 비고 |
|---|---|---|
| stella_vslam, LocalizationManager, Sim2, AprilTag 위치 보정 | 그대로 | 호퍼 작업에서는 건드리지 않음 |
| Shared World Model, A*, PathFollower | 그대로 | 실물 통합은 이번 범위 밖 (아래 "남은 일") |
| MQTT 로봇 링크 (`mqtt_link.py`) | 그대로 | 관찰 로봇은 원격 측정 읽기만 함 |
| `LiveMjpegSource` (SLAM 쪽 연결 유지·재연결) | 그대로 재사용 | 그 위에 최신 사진 1장 보관을 추가 (`camera/latest.py`, **신규**) |
| `hopper_spotter.py` (주황 몸통, 다리 마커, 축) | **수정** | 두 다리만으로 축 잡기, 관측 누적, IP 우선 연결, 연결 유지, 몸통 폭으로 거리 교차 확인, `observe()` |
| `hopper_run.py` | **수정** | 판단 부분을 `hopper_local`로 교체, 관찰자 준비 확인과 진입 정렬 추가, 단계 기록 |
| `hopper_local.py` | **신규** | 순수 판단 로직 (I/O 없음, 테스트 가능) |
| `spotter_static_check.py` | **신규** | T8 정지 상태 정확도 확인 (로봇 이동 없음) |
| Camera Bridge (`services/camera-bridge`, 사진을 MQTT로) | 유지, 호퍼에는 안 씀 | 측정에서 병목은 카메라→PC Wi-Fi였다. 사진(10~15 KB)을 MQTT로 다시 보내도 빨라지지 않는다. 결과만(~300 B) 보내는 형식을 정의함 (`RelativeObservation`, 토픽 `dogistics/robots/<worker>/assist`) |
| 코디네이터 상태 머신 | **수정 안 함** | 다른 파트 파일. 역할 이름(`spotter`/`laborer`)을 맞추고 호퍼 하위 단계를 정의만 함 (아래 D-3) |
| Arduino 펌웨어 | **수정 안 함** | 보행, 안전, 초음파 멈춤 그대로 |

---

## D. 호퍼 진입 개선

### D-1. 출발점(staging)과 진입 정렬 분리

| | 출발점 도착 (`StagingPolicy`) | 진입 정렬 (`EntryGate`) |
|---|---|---|
| 목적 | 작업 구역에 들어왔는가 | 다리 사이로 들어가도 되는가 |
| 기준 | 축 방향 앞뒤 ±10 cm, 좌우 ±8 cm (후보, 실물 확인 필요) | 좌우 ±2 cm, 방향 ±4° (**완화하지 않음**, 작동부 허용 오차 측정 뒤 확정) |
| 판단 좌표 | 호퍼 로컬 좌표 (앞뒤·좌우 분리) | 관찰자가 잰 좌우 오차 |
| 실패 | `RECOVERY_REQUIRED` (진입하지 않음) | 곧게 20 cm 물러났다 다시 (최대 2번), 그래도 안 되면 `ALIGNMENT_FAILED` |

### D-2. 반복 방지 규칙 (`StagingPolicy`, `PhaseTracker`)

- **히스테리시스**: 한 번 도착으로 판정하면 다시 접근 단계로 돌아가지 않는다.
- **물러나기는 최대 1번**이고, 두 다리가 모두 보일 때만 한다. 가까운 거리(12 cm 안)에서 A가 축 기준 옆에 있으면 물러나지 않고 `near_but_outside`로 멈춘다.
- **진행 없음**: 오차가 2 cm 이상 줄지 않는 걸음이 2번 이어지면 `no_progress`로 멈춘다.
- **같은 명령 반복**: 같은 동작·같은 방향(5° 단위)이 3번이면 `same_command_repeated`로 멈춘다.
- **관측 상실**: 다시 봐도 다리가 안 보이는 경우가 2번을 넘으면 `observation_lost`로 멈춘다.
- **횟수 초과**: 최대 걸음 수를 넘기면 `max_steps`로 멈춘다. 예전에는 이때 진입했다.
- **단계 기록 (`PhaseTracker`)**
  - 단계는 앞으로만 간다. 예외는 정렬에서 출발점으로 한 번 돌아가는 것뿐이다.
  - 같은 단계는 2번까지만 들어간다.
  - 오류 단계에 들어가면 그 실행은 끝난다. 다음 행동은 코디네이터가 정한다.

19회차 실제 로그 값을 그대로 넣은 회귀 테스트 결과:
- 두 번째 확인(좌우 7.3 cm, 앞뒤 0.2 cm)에서 **도착**으로 판정한다.
- 좌우 허용을 5 cm로 엄격하게 해도 물러나기는 1번 이하이고, 4번 판단 안에 끝난다.

### D-3. 호퍼 하위 단계

```text
MISSION_ASSIGNED → GLOBAL_NAVIGATION            (코디네이터)
→ HOPPER_DETECTED → SPOTTER_ASSIGNED → STAGING_APPROACH
→ SPOTTER_READY → LOCAL_ALIGNMENT → HOPPER_ENTRY → HOPPER_ACTUATION → HOPPER_RETREAT
→ TASK_COMPLETED                                (명령 완료. 실제 작동은 unverified)
오류: OBSERVATION_STALE · ALIGNMENT_FAILED · CAMERA_UNAVAILABLE · SPOTTER_UNAVAILABLE ·
      SAFETY_STOP · ACTUATION_FAILED · RECOVERY_REQUIRED
```

- **SPOTTER_READY가 STAGING_APPROACH 뒤에 오는 이유**: 시야 계산상, 작업 로봇이 출발점보다 뒤(u < −0.45 m)에 있으면 관찰자 쪽에서 다리를 가린다. 그래서 작업 로봇이 출발점에 도착한 뒤에 관찰자 준비를 확인한다.
- **기록 방식**: `hopper_run`은 단계마다 `{"kind": "phase", ...}`를 로그에 남긴다.
- **코디네이터 연결 (아직 안 함)**: 코디네이터(`process_flow.py`)에는 호퍼 단계가 없다. 이 단계들을 코디네이터의 하위 단계로 넣는 일은 코디네이터 담당과 맞춰야 한다. 새 상태 머신을 따로 만들지 않았다.

### D-4. 구역별 관측 정책 (`AssistPolicy`)

| 구역 | 관찰자 새 값 (≤ 4초, 신뢰도 ≥ 0.5) | 작업 로봇 자기 마커 | 둘 다 없음 |
|---|---|---|---|
| 출발점 접근 | 사용 | **주 관측** (작업 로봇 자기 위치) | 다시 보기 |
| 진입 (출발점 → 낮추는 지점) | **주 관측** | 보조 | **멈춤** (`SPOTTER_UNAVAILABLE` / `OBSERVATION_STALE`) |
| 안쪽 (기어가기) | 사용 | 사용 | 마지막 20 cm 안에서만 1번 그냥 진행, 그 밖에는 멈추고 빠져나옴 (`SAFETY_STOP`) |

- 협동 모드(`--spotter-policy required`)에서는 관찰자가 준비되지 않으면 작업 로봇이 출발점에서 기다린다(최대 60초). 그 뒤에는 `SPOTTER_UNAVAILABLE`로 멈춘다.
- 진입 중 관찰자를 잃어도 단독 진입으로 바꾸지 않는다. 작업 로봇이 자기 마커를 볼 때만 그 마커로 계속한다.
- 예전처럼 마커가 하나도 안 보이는 채로 기어가는 것(17회차)은 마지막 20 cm에서 1번만 허용한다.

### D-5. 관찰자 (2호기)

**자리**: 시야 계산 결과(`spotter_visibility`, 가로 시야 32°, 다리 간격 38 cm, 1호기 폭 20 cm 가정)에 따라 **호퍼 축 위, 입구에서 1.0~1.1 m 뒤**에 둔다.
- 축 위에서는 두 다리가 ±10° 안에 들어온다. 1호기가 출발점(−0.45 m)보다 안쪽에 있으면 다리를 가리지 않는다.
- 옆으로 25~30 cm 비키면(2판 권고) 1호기가 출발점에서 다리 8을 가린다. 그래서 2판 권고를 고쳤다.
- 마커 0은 1호기에 가려진다. 축은 두 다리로 잡는다(`legs_only`).

**영상** [실물, 40초 측정, 두 카메라 동시, 로봇 정지]

| | 요청마다 새 연결 | 연결 유지 (`LatestFrames`) |
|---|---|---|
| 1호기 | 한 장 1.30초 (P95 2.94초) | 3.94장/초, 간격 P50 0.25초 / P95 0.67초, 재연결 0 |
| 2호기 | 한 장 2.54초 (P95 4.96초), 실패 1 | 0.86장/초, 간격 P50 1.16초 / P95 1.69초, 재연결 0, 새 사진 대기 P50 0.52초 / P95 2.66초 |

- **판단**: 연결 유지로 나아졌지만 2호기는 카메라→PC Wi-Fi 자체가 느리다. 10 cm 걸음마다 사진 2장을 쓰면 1걸음에 약 2~3초를 기다린다. 걸음당 새 관측 1개는 확보할 수 있다.
- **아직 안 한 것**: 2호기를 PC 가까이 두었을 때의 비교는 하지 않았다.

**측정 신뢰도**
- 1호기 몸통 폭으로 관찰자가 거리를 따로 추정해, 1호기가 아는 입구 거리와 비교한다. 차이가 10 cm를 넘으면 신뢰도를 낮춘다.
- 이를 위한 몸통 폭(`body_w_m`)은 T8에서 잰다. 지금은 비교하지 않는다.
- 주황 영역의 가운데를 몸 중심으로 본다. 뒤에서 보면 대략 맞지만, 비스듬하거나 낮은 자세일 때의 차이는 T8에서 확인해야 한다 [미확인].

---

## E. 지도 재사용성

- **호퍼 로컬 좌표계 (HLF)**
  - 원점은 입구 가운데, +u는 호퍼 안쪽, +v는 오른쪽이다.
  - 맵의 호퍼 항목 `pose {x, y, heading_deg}`의 heading은 "로봇이 지나가는 방향"(`maps.py:13`)이고, 이것이 +u가 된다.
  - `hopper_pose_from_map_item`이 맵 항목을 HLF로 바꾼다. **가정**: 맵 항목의 (x, y)가 입구 가운데다. 호퍼 중심이면 `entrance_offset_m`을 넣는다 [미확인].
- **지도에서 바로 계산하는 위치**
  - `staging_pose`: 작업 로봇 출발점
  - `spotter_pose`: 관찰자 자리 (기본 축 위 1.05 m 뒤)
  - 둘 다 호퍼 기준 상대 위치로만 정의한다. 샘플맵 좌표는 쓰지 않는다.
- **지도만 바뀐 경우 (같은 호퍼)**
  - 맵에 호퍼 항목의 위치와 방향만 넣는다.
  - `geometry.json`, 제어 코드, 판단 기준은 그대로 쓴다. 재측정이 필요 없다.
  - 테스트: 1.2×1.8 m 샘플과 3.0×2.7 m 가상 맵에서 같은 로컬 결과가 나오는 것을 확인했다(`test_same_geometry_on_any_map`).
- **하드웨어가 바뀐 경우 (다시 재야 함)**
  - 마커 위치나 크기, 다리 간격, 작동부 위치가 바뀌면 `geometry.json`을 다시 잰다(`hopper_run --fresh`).
  - 로봇 카메라를 바꾸면 그 로봇의 카메라 보정만 다시 한다.
  - 서보를 바꾸면 그 로봇의 서보 오프셋만 다시 잰다.
  - 이 값들은 로봇마다 `robots.json`에 따로 있다.
- **코디네이터 주의**: 코디네이터는 현장을 3.0 m 정사각형으로 본다(blueprint가 있으면 `max(W, H)`). 300×270 cm 맵에서 다른 문제는 없을 것으로 보지만, 실제로 확인하지 않았다.

---

## F. 테스트

| 구분 | 결과 |
|---|---|
| 기존 회귀 (localization 전체) | **526 통과** (새 테스트 19개 포함), 3분 9초 |
| camera-bridge | 13 통과 |
| T3 지도 변경 | 통과 [모의]: 샘플·가상 맵에서 같은 로컬 오차. `hopper_run`에 맵 좌표가 없음을 확인 |
| T5 19회차 반복 | 통과 [모의]: 실제 로그 값으로 도착 판정. 엄격한 기준에서도 4번 안에 끝남. 예전 판정 방식이 물러나기를 고르는 것도 재현 |
| T6 관찰자 실패 | 통과 [모의]: 오래된 값, 시간 초과, 낮은 신뢰도, 관찰자 없음, 안쪽에서 관측 없음 → 멈춤·대기 |
| T7 협동 흐름 (모의 작업 로봇) | 통과 [모의]: 오른쪽 쏠림(0.6 rad/m)과 회전 부족(93%)을 넣은 운동 모델 40번 모두 `TASK_COMPLETED`, 마지막 좌우 오차 최대 1.6 cm. 관찰자가 진입 중 끊기면 다리 앞에서 멈춤. 이 흐름을 만들다가 판단 결함 1개(출발점 바로 앞에서 직진 대신 멈춤)를 찾아 고쳤다 |
| T4 관찰자 영상 | 측정함 [실물]: 위 D-5 |
| T8 정지 상태 정확도 | **도구만 준비** (`spotter_static_check`). 실측 전이라 2 cm 목표는 통과로 보지 않는다 |
| T1, T2 (로봇별 SLAM 동시 실행, 공유 지도 실물) | **하지 않음**: SLAM 엔진이 한 세션만 지원하고 공유 지도는 실시간 서비스가 없다 |
| 실물 협동 진입 | **하지 않음** (사용자 승인 후) |

---

## G. 변경 사항 (커밋 안 함)

- 브랜치: `feature/part-b-apriltag-map-localization`
- **추가**
  - `services/localization/src/localization/robot/hopper_local.py`
  - `services/localization/src/localization/camera/latest.py`
  - `services/localization/src/localization/robot/spotter_static_check.py`
  - `services/localization/tests/test_hopper_local.py`
  - 이 문서
- **수정**
  - `hopper_run.py`, `hopper_spotter.py` (둘 다 아직 git에 없는 파일)
  - `docs/scenarios/hopper-alignment-alternatives.md` (관찰자 자리 권고를 축 위로 고침)
- **다른 파트 영향**: 없음. 코디네이터, 대시보드, 펌웨어, 공유 지도 코드는 수정하지 않았다.
- **`hopper_run` 옵션**
  - 새 옵션: `--spotter-policy required|hint`, `--spotter-wait-s`, `--spot-max-age`, `--entry-corrections`, `--gate-back`, `--staging-axial-tol`, `--staging-lat-tol`
  - `--hop-tol`은 남겨 두었지만 쓰지 않는다.
- **`hopper_run` 종료 코드**
  - 0: 끝남
  - 5: 시간 안에 정렬 못 함
  - 6: 관찰자 쓸 수 없음 / 준비 안 됨 (출발점에서 멈춤)
  - 7: 출발점 또는 진입 정렬 실패
  - 8: 진입 중 관측 없음 → 멈춤 또는 빠져나옴
- **바뀐 단독 모드 동작**: 마커가 하나도 안 보이는 채로 기어가기를 마지막 20 cm에서 1번만 허용한다. 단독 모드에서는 진입 정렬(±2 cm)을 확인할 관측이 없어서 `not_applied`로 기록한다.

---

## H. 실제 실험 가이드

1. **준비**
   - PC 핫스팟 `HiwonderESP`를 켠다 (2.4 GHz, WPA2).
   - 두 로봇을 충전하고 켠다. 배터리 전압은 원격 측정에 안 나오니 충전 상태를 직접 확인한다.
   - 브로커 172.30.1.70:1885가 살아 있어야 한다.
2. **카메라 확인 (움직임 없음)**
   ```
   cd services/localization
   PYTHONPATH=src python -m localization.camera.latest --robot mechdog-01 --robot mechdog-02 --seconds 20
   ```
   2호기 fps가 0.5 미만이면 2호기를 PC 쪽으로 옮긴다.
3. **관찰자 자리**
   - 2호기를 호퍼 축 위, 입구에서 1.0~1.1 m 뒤에 둔다.
   - 머리는 출발점과 입구 사이 가운데를 본다.
   - 1호기는 축에서 벗어난 곳에 두거나 출발점(입구 45 cm 앞)에 둔다.
4. **T8 정지 상태 정확도** (로봇 이동 없음, 사람이 1호기를 손으로 놓음)
   ```
   PYTHONPATH=src python -m localization.robot.spotter_static_check --true-lateral-cm 0 --true-s-cm 45 --label centre
   ... (좌우 ±3, ±6, ±10 cm, 방향 ±10°, --posture crouch, 다리 사이 일부 진입)
   PYTHONPATH=src python -m localization.robot.spotter_static_check --summary
   ```
   모든 위치에서 오차가 2 cm 안이어야 협동 진입으로 넘어간다. 안 되면 원인(축, 몸통 중심, 거리)을 먼저 고친다.
5. **협동 진입** (사용자 승인 후)
   ```
   PYTHONPATH=src PYTHONIOENCODING=utf-8 python -m localization.robot.hopper_run --host 172.30.1.70 --robot-id mechdog-01 --spotter mechdog-02
   ```
   로그에서 볼 것:
   - `phase`
   - `check` (decision, axial_cm, lateral_cm)
   - `spotter_gate`
   - `assist`
   - `entry_gate`
   - `fail`
6. **실패·비상정지**
   - 스크립트는 모든 오류 단계에서 `link.stop()`을 보내고 멈춘다.
   - 사람이 멈출 때는 프로세스를 끈 뒤 STOP을 보낸다.
   - 오류 단계에 들어가면 다시 시도할지는 사람(나중에는 코디네이터)이 정한다. 스크립트가 스스로 반복하지 않는다.
7. **실제 미션맵 적용**
   - 대시보드에서 새 맵을 만들고 호퍼 항목의 위치와 방향을 넣는다.
   - 호퍼가 같은 물건이면 `geometry.json`을 그대로 쓴다.
   - `staging_pose`와 `spotter_pose`가 각 로봇의 이동 목표가 된다.
   - 첫 실행 때 `--no-enter`로 출발점 도착까지만 확인한다.

---

## 남은 일 (구현 완료와 구분)

1. **T8 실측**: 2 cm 목표 확인, `body_w_m` 확보, 낮은 자세와 비스듬한 자세 확인.
2. **실물 협동 진입**: 위 순서로 진행한다.
3. **2호기 보정**: 카메라 보정과 서보 오프셋을 실측한다. 지금은 1호기 값을 복사해 쓰고 있다.
4. **코디네이터 연결**: 호퍼 하위 단계 추가, `staging_pose`·`spotter_pose`로 두 로봇 이동 배정. 코디네이터 담당과 맞춰야 한다.
5. **다중 로봇 SLAM 동시 실행**: 엔진을 두 벌 띄우는 구성이 필요하다.
6. **공유 지도 실시간 서비스**: 공유 지도는 지금 시뮬레이터에서만 돌고, 실물 로봇 관측을 받는 서비스가 없다.
7. **배터리 전압**: 펌웨어 핀을 확인한 뒤 원격 측정에 넣는다.
8. **작동 확인 센서**: 호퍼가 실제로 작동했는지 지금은 사진으로 사람이 확인한다.

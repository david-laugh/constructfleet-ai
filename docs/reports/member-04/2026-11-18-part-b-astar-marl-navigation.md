# 작업 보고서 — 2026-11-18 (Part B: A* / MARL 이중 Navigation · QMIX·COMA·MAPPO 비교 실험 준비)

| 항목 | 내용 |
|---|---|
| 작성자 | 이규혁 (Part B — Exploration & Navigation) |
| 담당 모듈 | `services/localization/src/localization/nav/` (`motion.py`, `collision.py`, `mission.py`, `controllers.py`, `episode.py`, `evaluate.py`, `episode_viz.py`, `marl/`) |
| 작업 날짜 | 2026-11-18 |
| 브랜치 | `feature/part-b-marl-navigation` (기준: `release` b39bb7b — A* PR #17 병합 후). **원격 미푸시** |
| 선행 보고서 | [11-17 지도·Localization 인터페이스](2026-11-17-part-b-map-localization-interface.md), [11-18 A*·Shared World Model](2026-11-18-part-b-astar-shared-world.md) |

> **모든 결과는 PC 시뮬레이션이다.** 실제 MechDog·카메라·SLAM·MQTT 브로커는 쓰지 않았다. 가상 로봇의 이동·충돌·센서는 시뮬레이터 모델이며, 시뮬레이션 성공을 실기 검증으로 보지 않는다.
> **결과 보고서:** 비교 학습·평가 결과는 [2026-11-18-part-b-marl-comparison-results.md](2026-11-18-part-b-marl-comparison-results.md) 에 있다.
> **이 보고서의 범위:** 3 알고리즘 × 3 seed 비교 학습(11:02 UTC 시작)을 **시작하기 전까지**의 작업. 그 학습의 최종 결과와 A* / QMIX / COMA / MAPPO 평가 비교는 학습이 끝난 뒤 별도 보고서로 낸다. §10 의 수치는 **학습 도중의 검증값**이다.
> 표기: **실측** = 실기 측정값(출처 표기), **가정** = 측정하지 않은 값, **검증값** = 학습 중 검증 지도에서 잰 값(최종 평가 아님).

---

## 1. 요약

1. A* 와 MARL 을 같은 시스템에서 고르는 이중 Navigation 구조를 만들었다. 공통 입력은 `AgentView` (Ground Truth 없음), 공통 출력은 Macro-Action 결정이다. 선택은 `--navigation-mode astar|marl --marl-algorithm qmix|coma|mappo` 또는 설정 파일로 한다. Checkpoint 가 없거나 맞지 않으면 **오류**를 낸다. A* 로 넘어가는 것은 `--fallback astar` 를 명시했을 때뿐이다.
2. 가상 MechDog 4대가 **연속 좌표·yaw** 로 움직이는 시뮬레이터를 만들었다. 속도·회전 속도·정지 안정 시간은 실측값이고(후진 6.8 cm/s 포함, 출처 §4.1), 4대가 같은 시계(0.5 s 틱)를 쓴다. 행동마다 걸리는 시간이 다르다.
3. 충돌 검사를 둘로 나눴다.
   - **Simulator Collision Validator:** Ground Truth 를 쓰며 보상·평가 전용이다.
   - **Execution Safety Checker:** 배포 가능한 정보만 쓴다(지도, 공유 지도, 동료가 공유한 Pose, 초음파). 펌웨어의 초음파 정지 규칙을 따라 하며, 펌웨어 자체는 바꾸지 않았다.
4. Dec-POMDP 환경을 만들었다. PettingZoo ParallelEnv 형태의 API 이고 새 의존성은 없다. 관측 537 차원, Global State 442 차원, 공통 보상(잠재함수 기반)이다. 관측에 Ground Truth 가 새지 않는지 테스트로 확인했다.
5. **A\* Baseline** (독립 A* + 같은 Safety Checker): 학습에 쓰지 않은 지도 30개에서 4대 모두 도착 86.7%, 개별 목표 96.7%, 충돌 0 이었다. 구현 중 controller 버그 3개를 찾아 고쳤다(§6.3).
6. **QMIX 파일럿**(seed 3개, 2,400 에피소드 이하)은 A* 보다 훨씬 낮았다. 4대 시나리오에서 4대 모두 도착은 0~1%, 개별 목표는 5~15% 였다. 이 파일럿은 후진 9.1 cm/s 가정으로 학습했다.
7. 확장 지시에 따라 **COMA·MAPPO** 를 추가했다. 세 알고리즘이 같은 환경·보상·안전 규칙·Checkpoint 형식·평가 파이프라인을 쓴다. 비교 기준은 **같은 환경 step 예산**(알고리즘당 seed 별 75만 step)이고, 학습 seed 3개씩 9개 실행이 진행 중이다.
8. 테스트는 **252개 통과**했다(기존 210 + 신규 42).

## 2. Git 상태

- 시작 시점에는 A* 브랜치(`feature/part-b-astar-shared-world`)가 PR #17 로 `release` 에 이미 병합되어 있었다. 그래서 MARL 브랜치를 `release` 에서 만들었고, **Stacked PR 이 아니다**.
- 이력 재작성이나 강제 푸시는 없다. 다른 팀원 코드도 수정하지 않았다(대시보드·펌웨어 미변경).

| 커밋 | 내용 |
|---|---|
| `ce4e1cf` | 이동 모델, 충돌 검사(Validator / Safety Checker), 미션맵 생성 |
| `4bd98ed` | Dec-POMDP 환경, A*/MARL 공통 Controller, A* Baseline |
| `9574159` | QMIX(CTDE), Curriculum, Checkpoint, 분산 추론 |
| `63a42ea` | `simulate` / `evaluate-nav` CLI, 동일 조건 평가, 에피소드 시각화 |
| `15c9a5e` | 학습 설정 파일(사용자 직접 학습) |
| `2a9e8c0` | 후진 속도 실측값 6.8 cm/s, 설정 파일 `motion` 블록 |
| `51c71ca` | 문서(Part A 모드 선택 인터페이스 제안, README §23), 학습 곡선 |
| `bc4ad0c` | 비교 실험용 환경 보강(시나리오 A–E, 통신량·실패 원인, 장애물 제거), A* Goal 변경 재계획 수정 |
| `391b34d` | 공통 MARL 인터페이스(Registry·Checkpoint·실행 정책) + QMIX 이식 |
| `d6735d9` | COMA |
| `7978c7c` | MAPPO + 알고리즘 테스트 |
| `94d4a89` | 시각화: Mode → Algorithm 선택, 안전 개입 표시 |

## 3. 기존 코드 재사용

| 재사용 | 어떻게 |
|---|---|
| `NavGrid` (5 cm 격자, 로봇 크기 팽창) | Blueprint 지도, A* 계획, 목표 이격 검사 |
| `astar.py` (11-18) | A* Baseline 의 경로 생성 (그대로) |
| `SharedWorldModel`, `planning_view` (11-18) | 두 모드 공통 공유 지도. 관측은 `local-observation.v1` 메시지 형식 그대로 융합 |
| `observation.py` (레이캐스트 센서, Ground Truth 분리) | 가상 카메라 관측. 노이즈 없을 때 벡터화(결과 동일 확인, 3.6배 빠름) |
| `multisim.place_robots` | 무작위 배치 |
| `RobotSpec` (`explore/config.py`, 실측 값과 출처) | 이동 속도·회전·정지 안정 시간, 몸체 크기 |
| `mapf.py` | 이번에는 쓰지 않음 (시간 예약 기반 MAPF 는 다음 단계) |

PyTorch 는 서비스 이미지에 넣지 않고 선택 의존성(`requirements-marl.txt`, `torch==2.15.0` CPU)으로 분리했다. PettingZoo / Gymnasium 은 도입하지 않았다(§5.6).

## 4. 시뮬레이터

### 4.1 이동 모델 (`motion.py`)

| Macro-Action | 내용 | 소요 시간 (+ 정지 안정 0.6 s) |
|---|---|---|
| STOP | 제자리 0.5 s | 0.5 s |
| FORWARD_10CM / 20CM | 현재 yaw 방향 직진 | 1.70 / 2.80 s |
| BACKWARD_10CM | 후진 | **2.07 s** |
| TURN_LEFT_15 / 30DEG | 제자리 좌회전 | 1.96 / 3.33 s |
| TURN_RIGHT_15 / 30DEG | 제자리 우회전 | 2.09 / 3.57 s |

| 값 | 출처 |
|---|---|
| 전진 9.1 cm/s | **실측** `move(50, 0)`, `docs/reports/member-01/2026-11-09-p0-2-speed-and-turn.md` (= `firmware/mechdog/config/calibration.json` fwd50) |
| 후진 6.8 cm/s | **실측** `move(-50, 0)`, 같은 보고서 (back50). 처음에는 전진과 같다고 **가정**(9.1)했다가 사용자 요청으로 실측값으로 바꿨다(`2a9e8c0`) |
| 좌 11.0 / 우 10.1 °/s | **실측** `move(0, ±30)`, 같은 보고서 |
| 정지 안정 0.6 s | **실측** 361–563 ms 의 최댓값을 올림 |
| 행동 목록(10/20 cm, 15/30°) | **가정**. 학습용 값이고 로봇 명령과 1:1 대응이 아니다 |

- 오차 모델(`MotionNoise`)은 기본 꺼짐이다. 같은 보고서의 실측 현상(직진 1 m 당 옆 밀림 약 0.10–0.16 m, 우회전 35° 당 중심 13–15 cm 밀림, 전진 과주행 +9%)을 설정값으로 켤 수 있다.
- **실기와 맞지 않는 점:** 후진 10 cm 는 2.07 s 걸려 펌웨어의 후진 최대 1,000 ms(`max_back_ms`)를 넘는다. 실제 명령으로 바꿀 때는 나눠 보내야 한다. 펌웨어 명령은 거리(cm)가 아니라 `step_mm` + `duration_ms`(전·후진), `angle_deg`(회전, 1–90°, 자이로 정지)이다(§12).

### 4.2 시간 모델

- 공통 시계는 0.5 s 틱이다. 각 로봇은 진행 중인 행동을 가지고, 행동이 끝난 로봇만 다음 행동을 고른다.
- 진행 중인 로봇은 action mask 에 그 행동 하나만 남는다. 즉 모든 로봇의 행동이 동시에 끝나지 않는다.
- 행동 중 자세는 연속 보간한다(이동 → 정지 안정 구간 순서).

### 4.3 충돌 검사 (`collision.py`)

- 몸체 237 × 126 mm(실측)를 몸 축 위의 반지름 63 mm 원 두 개로 근사했다. 회전하면 두 원도 같이 돌아서, 회전 중 몸체 쓸림(sweep)도 잡힌다.
- 장애물까지 거리는 가장 가까운 점유 셀의 사각형까지 정확히 잰다. 처음에는 셀 중심값을 써서 5 cm 격자 오차가 있었고, 테스트에서 발견해 고쳤다.

| 구분 | 쓰는 정보 | 하는 일 |
|---|---|---|
| **Collision Validator** (시뮬레이터 전용) | Ground Truth 전체, 4대의 실제 Pose | 틱마다 공통 하위 시각(기본 5개)에서 로봇–정적/동적 장애물·경계·로봇–로봇 접촉을 판정한다. 경로 교차와 동시 진입도 여기서 잡는다. 접촉한 로봇은 직전 안전 위치에서 멈춘다. 보상·평가에만 쓴다 |
| **Execution Safety Checker** | 자기 Pose 추정, Blueprint, 공유 지도 + 자기 관측, 동료가 공유한 Pose 와 진행 중 행동, 전방 초음파 값 | 행동을 실행하기 전에 쓸림 경로를 검사해서 막는다. 막힌 행동은 STOP 으로 바뀌고 개입 횟수로 센다. 같은 결정 라운드에서 먼저 확정된 동료의 공간도 피한다. 위치를 잃었으면 직진·후진을 막는다 |

- 초음파 규칙은 펌웨어(`dgbridge.py`)를 **따라 할 뿐 대체하지 않는다**:
  - `sonar − 1.5 cm < 15 cm + 이동 거리` 이면 전진을 막는다.
  - 10 cm 미만은 무효다(실측 사각지대).
  - 보정 범위 10–76.2 cm 는 실측, 빔 반각 12.5° 는 가정이다.
- 이 규칙 때문에 몸 중심은 정면 벽에 약 0.28 m 보다 가까이 갈 수 없다. 그래서 미션 생성에서 목표를 벽·장애물에서 0.32 m 이상 떨어뜨렸다.

## 5. Dec-POMDP (`marl/env.py`)

### 5.1 Agent / Action
- Agent 는 `mechdog-01`–`04` 이다. 1단계 학습은 1대만 쓰고 나머지 칸은 비활성으로 마스킹한다.
- Action 은 §4.1 의 8개 Macro-Action 이고, 모든 알고리즘이 같다.

### 5.2 Observation (537 차원, 실행 정책 입력)

`AgentView` → 벡터. 실제 로봇(또는 로봇 대신 계산하는 PC)이 얻을 수 있는 정보만 쓴다.

| 부분 | 차원 | 내용 |
|---|---|---|
| 자기 기준 지도 창 | 4 × 11 × 11 | 로봇 방향으로 돌린 1.1 m 창(0.1 m 간격): 막힘(Blueprint + 공유 지도 점유·불일치 + 자기 관측 점유), Unknown, 동료 몸체, 지도 밖 |
| 자기 상태 | 21 | yaw (cos/sin), 위치(3 m 정규화), Localization 상태 one-hot, 행동 진행 중 여부·남은 시간, Pose 나이, 이전 행동 one-hot, 도착 여부 |
| Goal | 5 | 로봇 기준 상대 위치·거리·방향 |
| 동료 3대 | 3 × 8 | 공유 Pose(지연 반영) 상대 위치·방향, 도착 여부, 정보 나이 |
| 지도 메타 | 4 | 공유 지도 나이, 창 안 불일치 여부, Unknown 비율, 초음파 거리 |

- 지도 크기와 무관한 형태다(자기 기준 창 + 3 m 정규화). 그래서 2.0–3.0 m 의 다른 크기 지도에 같은 정책을 쓸 수 있다.
- 정보 누출 방지(테스트 `test_partial_observation_no_ground_truth_leak`): 아무도 보지 않은 장애물을 바꿔도 관측 벡터는 그대로이고, Global State 만 바뀐다.

### 5.3 Global State (442 차원, 학습 시 Mixer / Critic 전용)
- 3 m 틀을 20 × 20(0.15 m)으로 나눈 실제 점유
- 4대의 실제 Pose·Goal·도착·활성·행동 중·위치 상실 여부
- 진행 시간, 공유 지도 커버리지

### 5.4 Reward (공통, 계수는 설정값)

| 항목 | 기본값 |
|---|---|
| 진행 | 잠재함수 Φ = −(실제 지도 위 측지 거리 [m]) × 2, 보상 = Φ' − Φ |
| 목표 도착 | +5 (로봇당 한 번) |
| 모두 도착 | +10 |
| 충돌 (Validator) | −5 / 회 |
| 안전 개입 (위험 제안) | −0.5 / 회 |
| 시간 | −0.01 / 틱 / 미도착 로봇 |
| 회전 | −0.01 / 회 |
| 좌우 번갈아 회전 | −0.1 |
| 후진 | −0.02 |

검증 테스트(`test_reward_waiting_or_spinning_never_beats_reaching_the_goal`) 결과, 같은 미션에서 보상은 **계속 회전 < 계속 대기 < 목표로 이동** 순이다. 대기 보상은 시간 패널티의 합과 정확히 같아서, 제자리 대기로 보상을 얻을 수 없다. 진행 보상은 할인 없는 잠재함수 차이로 정의했다. 할인 형태(γΦ' − Φ)는 정지 상태에서 양의 보상을 만들기 때문이다.

### 5.5 전이·종료
- **전이:** 결정 → Safety Checker(막히면 STOP) → 이동 → Validator → 도착 판정(0.12 m, 도착하면 그 자리에 정지·주차) → 이벤트(동적 장애물 추가·제거, Goal 변경) → Localization(끊김 옵션) → 관측·상태 메시지 → 버스 지연 → Shared World Model 융합 → 스냅샷 배포.
- **종료:** 모두 도착 / 최대 틱 초과(truncation) / 해결 불가(측지 거리 무한) / 충돌 한도(옵션). 로봇별 도착 상태도 따로 기록한다.

### 5.6 PettingZoo 를 쓰지 않은 이유
- 저장소에 강화학습 의존성이 없다.
- 필요한 것은 배열 입출력, action mask, Macro-Action 진행 상태뿐이다.
- 그래서 API 모양(`reset` / `step` / `agents` / `possible_agents` / `observation_space` / `action_space` / `state`)만 맞췄다. 나중에 얇은 래퍼로 PettingZoo 를 붙일 수 있다.

## 6. A* Baseline (`controllers.py`)

### 6.1 정의
**독립 A\* + 같은 Safety Checker**. 로봇마다 공유 지도 + 자기 관측으로 A* 경로를 만들고, waypoint 를 Macro-Action 으로 바꾼다:
- 방향 오차가 10° 를 넘으면 회전(22.5° 이상이면 30°)
- 남은 거리가 17 cm 이상이면 20 cm 전진, 아니면 10 cm 전진
- 자기 초음파 값으로 펌웨어가 허용하는 보폭만 고름

### 6.2 명시 규칙 (시간 조정 없음 = MAPF 아님)
- 공유 지도 버전이 바뀌어 경로가 막히면 재계획한다.
- 동료 때문에 막히면 4번 대기한 뒤 동료를 임시 장애물로 놓고 재계획한다.
- 초음파 때문에 막히면 반향 지점을 장애물로 표시하고 다음 waypoint 로 넘어간다.
- 회전이 알려진 장애물 때문에 막히면 10 cm 후진한 뒤 다시 회전한다.
- Goal 이 바뀌면 재계획한다.

### 6.3 구현 중 찾아 고친 문제
1. **대기 교착:** 막힌 뒤 STOP 만 반복하면서 대기 카운터가 줄지 않았다. 데모에서 2,311번 대기했다.
2. **목표 위치:** 벽에서 0.2–0.28 m 안쪽의 목표는 펌웨어 초음파 규칙상 정면으로 다가갈 수 없다. 미션 생성에 0.32 m 이격 조건을 넣었다.
3. **Goal 변경 무시:** 바뀐 Goal 대신 옛 경로를 따라갔다(`bc4ad0c` 에서 수정).

### 6.4 결과 (학습에 쓰지 않은 평가 지도 30개, 후진 9.1 cm/s 시점)
- 4대 모두 도착 **86.7%**, 개별 목표 **96.7%**, 충돌 0.
- 데모 현장: 4대 모두 도착(341틱 = 170 s), 충돌 0, 안전 개입 193회.

남은 실패 유형:
- 도착해 멈춘 동료 두 대 사이에 끼어 회전이 막힘
- 좁은 틈에서 막힘 → 재계획이 반복됨

## 7. QMIX 파일럿 (확장 지시 전)

### 7.1 구조
- 공유 파라미터 Agent Q-Network: 537 + 4(agent id) → 256 → 128 → 8
- Monotonic Mixing Network: Hypernetwork, Global State 입력
- Replay 4만, Target Network(400 update 마다), Double-Q, ε-greedy
- Semi-MDP 전이: 결정 시점만 기록하고 γ^k 로 할인한다
- 실행 시에는 Agent Network 만 로드한다

### 7.2 학습
- 기본 Curriculum 4단계(600 / 800 / 600 / 400 에피소드 이하), seed 0·1·2, 각 약 60분(CPU 4 threads)
- 1단계 통과: seed 1·2 만
- 2–4단계: 모두 미통과. 2단계 검증 성공 0.2–0.45 에서 정체
- 4단계(동적·노이즈)에서 개별 목표 도달률이 약 0.5 → 0.03–0.20 으로 **떨어졌다** (이전 단계 능력 망각으로 보임)

### 7.3 평가 (학습에 쓰지 않은 평가 지도 각 30개, final Checkpoint 3개 평균 ± 표준편차)

| 시나리오 (파일럿 이름) | 방법 | 4대 모두 도착 | 개별 목표 | 충돌/에피소드 | 이동 거리 [m] |
|---|---|---|---|---|---|
| 1대 (S1) | A* | 0.97 | 0.97 | 0 | 0.94 |
| 1대 (S1) | QMIX | 0.22 ± 0.14 | 0.22 ± 0.14 | 0 | 0.31 |
| 4대, 지도 앎 (S2) | A* | 0.83 | 0.94 | 0 | 6.07 |
| 4대, 지도 앎 (S2) | QMIX | 0.00 | 0.15 ± 0.06 | 0 | 1.83 |
| 부분 관측 (S3) | A* | 0.77 | 0.93 | 0 | 6.43 |
| 부분 관측 (S3) | QMIX | 0.00 | 0.11 ± 0.06 | 0 | 1.63 |
| 동적·노이즈 (S4) | A* | 0.43 | 0.83 | 0 | 6.90 |
| 동적·노이즈 (S4) | QMIX | 0.01 ± 0.02 | 0.13 ± 0.07 | 0.35 ± 0.33 | 1.67 |
| 고밀도 미학습 지도 (S5) | A* | 0.63 | 0.89 | 0 | 7.43 |
| 고밀도 미학습 지도 (S5) | QMIX | 0.00 | 0.05 ± 0.02 | 0.20 ± 0.28 | 0.85 |
| 데모 현장 | A* | 1.00 | 1.00 | 0 | 12.36 |
| 데모 현장 | QMIX | 0.00 | 0.00 | 0 | 0.63 |

**해석:** QMIX 정책은 거의 움직이지 않는다. 4대 합계 이동 거리가 1–2 m 로, A* 의 6–7 m 와 큰 차이가 난다. 학습 에피소드의 40–94% 가 최대 길이에서 잘렸다. 시간이 모자란 것인지 정책 자체의 한계인지는 이 실험으로 구분할 수 없다.

## 8. 사용자 직접 학습 지원
- `config/navigation/qmix-train.v1.json` 하나로 학습 조건을 정한다:
  - 단계별 에피소드 수·에피소드 길이(`max_ticks`)·통과 기준·`stop_on_pass`
  - 환경·미션 조건
  - 알고리즘 하이퍼파라미터
  - 이동 모델(`motion`, 출처 `_sources` 포함)
- 모르는 키는 학습 시작 전에 거부한다.
- 기본값은 파일럿보다 길게 잡았다: 에피소드 2,000 / 4,000 / 3,000 / 2,000, 길이 200 / 300 / 300 / 300 s. 예상 시간은 seed 당 약 10–12 시간이다.
- 사용법은 README §23.1 에 있다.

## 9. 확장: QMIX · COMA · MAPPO 비교 구조

### 9.1 공통 인터페이스 (`marl/base.py`)
- **학습기 프로토콜:** `act` (자기 행만 사용 = 분산) / `record` / `end_episode` / `policy` / `save` / `load`.
- **Algorithm Registry:** `make_learner("qmix"|"coma"|"mappo")`.
- **공통 Checkpoint:** `dogistics-marl.v1` 에 algorithm, 환경 spec, 알고리즘·환경 설정, 학습 상태, 모델 크기를 넣는다. 파일럿의 `dogistics-qmix.v1` 도 읽는다.
- **실행 정책:** 세 알고리즘 모두 분산 네트워크가 같은 `AgentNet`(관측 + agent id → 행동별 점수)이다. 그래서 `DecentralizedPolicy` 하나로 실행하고, Mixer·Critic 은 로드하지 않는다. 사용 가능한 행동 중 점수가 가장 높은 것을 고른다.
- **버퍼:** QMIX 는 Off-policy Replay, COMA·MAPPO 는 On-policy Rollout 으로 따로 구현했다. 환경 API 와 평가는 공유한다.
- **안전 개입 기록:** 전이에 제안 행동(`act`)과 실제 실행 행동(`executed`), 개입 여부(`intervened`)를 함께 저장한다. 학습에는 **제안 행동**을 쓰고, 그 결과(막혀서 STOP 이 된 다음 상태와 −0.5 패널티)를 전이에 반영한다. 세 알고리즘이 똑같이 처리한다.

### 9.2 CTDE 구현

| 알고리즘 | 학습 시(중앙) | 실행 시(분산) |
|---|---|---|
| QMIX | Agent Q × Mixing Network(Global State Hypernetwork), TD | 자기 관측 → Q → argmax |
| COMA | 중앙 Critic Q(s, o_i, **u_−i**, id) → 에이전트 i 의 모든 행동 Q. **Counterfactual Advantage** A_i = Q(s,u) − Σ_a π_i(a) Q(s,(u_−i, a)) (사용 불가 행동은 π=0). Target Critic TD(λ=0.8) | 자기 관측 → 정책 logits → argmax |
| MAPPO | 중앙 Value Critic V(s), Semi-MDP GAE(λ=0.95), PPO Clip 0.2, Entropy 0.01, Value clip, 5 epoch × mini-batch 256 | 자기 관측 → Categorical 정책 → argmax |

- 세 알고리즘 모두 **실제로 결정한 에이전트만** 정책 손실에 넣는다. 진행 중인 행동·도착·비활성 로봇은 빠진다.
- COMA Critic 입력에서 자기 행동을 빼는지, Counterfactual 기준값이 직접 계산한 값과 같은지, 사용 불가 행동이 제외되는지를 테스트로 확인했다.
- MAPPO 의 Actor 출력은 Categorical(8 행동)이다. 연속 행동(실제 회전각·거리)으로 넓히려면 출력층과 log-prob 만 Gaussian 으로 바꾸면 된다. 이번 비교에서는 바꾸지 않았다.

### 9.3 하이퍼파라미터 (세 알고리즘 모두 Actor/Agent 256-128, 같은 관측)

| | QMIX | COMA | MAPPO |
|---|---|---|---|
| 분산 네트워크 파라미터 | 172,680 | 172,680 | 172,680 |
| 중앙 네트워크 파라미터 | 95,489 (Mixer) | 325,896 (Critic) | 179,457 (Critic) |
| 학습률 | 5e-4 | Actor 3e-4 / Critic 5e-4 | 3e-4 / 5e-4 |
| γ | 0.99 (Semi-MDP γ^k) | 0.99 | 0.99 |
| 데이터 | Replay 4만, batch 64, 3 결정마다 1 update | 8 에피소드 → Critic 2 epoch(mini-batch 512) + Actor 1 step | 8 에피소드 → 5 epoch × mini-batch 256 |
| 탐색 | ε 1.0 → 0.05 (6만 결정), 단계 시작 시 재시작 | 확률 정책 | 확률 정책 + Entropy 0.01 |

이 값은 문헌의 일반적 기본값이다. 공정성을 위해 **이번 환경에 맞춰 알고리즘별로 조정하지 않았다**.

### 9.4 학습 예산 (`comparison_curriculum`)
- **주 기준: 같은 환경 step 예산.** 알고리즘·seed 당 단계 1–4 = 15만 / 25만 / 20만 / 15만 step, 합계 75만 step(0.5 s 틱 = 시뮬레이션 약 104 시간).
- 단계 통과 기준을 넘어도 예산을 끝까지 쓴다(`stop_on_pass=false`).
- 함께 기록하는 값: 에피소드 수, gradient update 수, wall-clock, 계산 환경(CPU, torch 2.15.0+cpu, 2 threads), 모델 크기, 학습 seed, 학습 곡선.
- 미션 seed 를 세 가지로 나눴다: 학습(`< 900000`), 검증(`900000+`), 최종 평가(`10000000+`).

### 9.5 평가 시나리오 (`evaluate.py`, 모든 방법 동일 미션)

| 시나리오 | 조건 |
|---|---|
| A_single | 1대, 정적 지도, 알려진 장애물, 무작위 Goal |
| B_crossing | 4대, 알려진 지도, 출발→목표 선분이 교차하는 로봇 쌍 2개 이상 |
| C_partial | 4대, 제한 FOV, 숨은 장애물 1–2개, 공유 지도 |
| D_dynamic | Goal 재할당, 동적 장애물 추가 **및 제거**, 통신 지연, 관측 노이즈, 위치 끊김 |
| E_generalize | 학습에 없던 지도 크기(2.25 / 2.75 m), 장애물 5–8개, 숨은 장애물 1–3개 |
| demo | site-demo 도면 + 숨은 상자 |
| B / C _nosafety | 같은 미션에서 Safety Checker 를 끔: **정책 자체의 충돌** 측정 |

- 지표: 개별 목표 도달률, 4대 모두 도착률, 충돌, 안전 개입, 성공 시간, 이동 거리, 목표까지 틱, 공유 지도 커버리지, 관측 불일치, **통신량**(메시지 수·셀 수·추정 kB), 실패 원인.
- 실패 원인은 휴리스틱으로 나눈다: `collided`, `stuck_or_idle`(30 s 동안 이동 < 2 cm), `timeout_near_goal`(< 0.5 m), `timeout_far`, `unsolvable`, `collision_limit`.

### 9.6 시각화
- 비교 HTML 에서 **Navigation Mode(A* / MARL) → MARL Algorithm(QMIX / COMA / MAPPO)** 를 고른다.
- 표시 항목: Checkpoint 경로·학습량, 실제 지형 / 공유 지도 / 로컬 지도, 로봇 방향·Goal·궤적·A* 경로, 현재 행동, 실제 충돌(HIT), 안전 개입(VETO, 제안 행동 표시), 도착.
- 프레임은 JPEG 이고 실행당 최대 60장이다. 4개 방법을 담아도 약 13 MB.
- Checkpoint 가 없으면 페이지를 만들지 않고 오류로 끝난다.

## 10. 진행 중: 비교 학습 (11:02 UTC 시작, 이 보고서 작성 시점 = 3–4단계)

**학습 도중의 검증값**(검증 지도 20개, greedy 정책, 해당 단계 조건)이며 **최종 평가가 아니다**. "통과"는 학습 중 한 번 이상 기준을 넘었다는 뜻이고, 이후에도 예산 끝까지 학습했다.

| 알고리즘 | 1단계 (1대) | 2단계 (4대, 지도 앎) 마지막 검증 | 3단계 (부분 관측) 최근 검증 | 2단계 끝 update 수 |
|---|---|---|---|---|
| MAPPO | 3 seed 모두 통과 (0.80–0.90) | 성공 0.50–0.65, 목표 0.81–0.90 | 성공 0.45–0.60, 목표 0.83–0.86 | 약 2,900–3,200 |
| QMIX | seed 1·2 통과, seed 0 미통과 | 성공 0.25–0.35, 목표 0.50–0.76 | 성공 0.05–0.20, 목표 0.30–0.53 | 약 57,000–58,000 |
| COMA | 3 seed 모두 0.0 | 0.0 / 0.0 | 0.0 / 0.0 | **141–142** |

**COMA 가 0 인 이유(현재 판단):** 버그로 보이지 않는다. 1단계에서 학습 보상이 −7.0 → −0.9 로 오르고 학습 에피소드 성공률이 0.17 까지 올랐다. 하지만 이 설정에서는 Actor 를 8 에피소드마다 1번만 업데이트하므로(원 논문 방식), 같은 환경 step 동안 Actor update 가 MAPPO 의 약 1/20, QMIX update 의 약 1/400 이다. 즉 **같은 환경 상호작용 예산에서 표본 효율이 낮은 것**이다. 공정성을 위해 학습 중 설정을 바꾸지 않았다. COMA 의 update 를 늘린 추가 실험은 별도 조건으로 해야 한다.

## 11. 센서 데이터 조사 (실제 MechDog 연동 준비, 코드·보고서만 조사)

| 항목 | 실제 데이터 | 수신 위치 / 형식 / 주기 | 실측 정확도 (출처) | MARL Observation 연결 | 미확인 |
|---|---|---|---|---|---|
| 카메라 | 있음 (별도 ESP32-S3, HTTP MJPEG) | `robot/camera_mqtt_bridge.py`, 320×240 JPEG, 공칭 8 fps, 실측 7.4–9.5 fps | 보정 RMS 0.50 px, HFOV 32.4° (mechdog-01). 주점·외부 파라미터는 가정 | 현재 시뮬레이션 레이캐스트 관측 자리에 들어갈 원천 (SLAM / Part C 검출 → 셀) | 4대 동시 수신 (모두 192.168.5.1), mechdog-02–04 내부 파라미터 없음 |
| IMU roll/pitch | 있음 | `dgbridge.py` `read_angle()`, 200 ms, 텔레메트리 5 Hz | 측정 없음 | 낮음 (평지) | 정확도 |
| 자이로 yaw | 있음 | 20 ms 적분, `yaw_deg` (+좌, 누적), 텔레메트리 5 Hz | 자이로 정지 회전 8/8 ±1° (같은 자이로로 잰 값), 손 측정 90° → 95.6°, SLAM 14.3° vs 자이로 12.5° | Pose yaw 보조, 회전 완료 판정 | 장시간 드리프트, 외부 각도기 검증 |
| 초음파 | 있음 (전방만) | `sonar_cm` (보정식), 100 ms, 400 ms 넘으면 stale | 20.5 cm vs 줄자 20.4–20.5 cm, 보정 10–76.2 cm, 5.5 cm 에서 거짓값 | Safety Checker·관측 메타에 이미 시뮬레이션 값으로 들어감 | 76.2 cm 초과, 빔 각도(가정 12.5°) |
| SLAM Pose | 부분 (PC 의 stella_vslam) | `dogistics/robots/<id>/pose` (robot-pose.v1), 5 Hz | 실기 LIVE 11-11: 회전 중 Lost (35/1,101 프레임). 사전 지도 재위치 18/18 (재생) | `AgentView.pose` / `loc_status` 를 그대로 대체 | 미터 스케일, 도면 정렬(E5), 보행 중 LIVE |
| 로봇 상태 | 있음 | 텔레메트리 5 Hz (state, action, estop, near_lock, rssi …), status (online/offline LWT) | 진단 도구 4.71 Hz | 행동 진행·정지 상태 | 이동 중 링크 끊김 원인 |
| 배터리 | 있음 | `battery_mv`, 1 Hz | 대기 6.99–7.47 V 관측 | 미사용 | mV→% |
| MQTT | 있음 | `telemetry` / `status` / `command` / `command_result` + PC 쪽 `pose`, `nav/#` | 11-12 Wi-Fi 보고서의 RTT·손실 | 공유 지도·동료 상태 전달 경로 | 4대 동시 부하 |
| 이동 명령 | 있음 | `FORWARD`/`BACKWARD` (`step_mm` 10–80, `duration_ms`; 전진 ≤ 3000, 후진 ≤ 1000), `TURN_LEFT/RIGHT` (`angle_deg` 1–90, 자이로 정지), `STOP`, `EMERGENCY_STOP` 등. 세션·시퀀스·TTL 검사 | 전진 과주행 0.4–0.8 cm, 반복 ±1 cm (control_timing 펌웨어) | Macro-Action → 명령 변환 필요 (거리 → step·시간, 후진 분할) | `robot-command.v1` 계약(SI 단위)과 펌웨어 형식(mm·deg) 불일치. mechdog-02–04 이동 값은 복사값 |

펌웨어 초음파 정지(15 cm + 1.5 cm, 이동 예산, 30 cm 근접 잠금, 무효·stale 이면 거부)는 그대로 두었다. 이 장치는 측면·후방·단차·얇은 물체를 막지 못한다.

## 12. 실제 MechDog 연동 시 필요한 것 (지금은 하지 않음)
1. Macro-Action → 펌웨어 명령 변환: 거리 → `step_mm`·`duration_ms`(실측 속도), 후진 1,000 ms 제한에 맞게 나누기, 회전은 `angle_deg`.
2. `robot-command.v1` 계약과 펌웨어 형식 맞추기 (Part C/D 와 합의).
3. 실제 Localization: 지금은 시뮬레이션 Pose 가 항상 정확하다. 실기에서는 SLAM 이 회전 중 Lost 된다(11-17). 학습 환경의 `loc_dropout`·오차 모델을 실측 분포로 맞춰야 한다.
4. 이동 오차 모델 켜기(옆 밀림 0.10–0.16 m/m, 우회전 중심 이동)와 mechdog-02–04 개별 보정.
5. 로봇 간 시간 조정(MAPF / 예약표): 독립 A* 와 독립 실행 정책 모두 동시 이동의 안전을 보장하지 않는다.
6. 정책 실행 위치: 펌웨어가 ESP32 MicroPython 이라 로봇에서 신경망을 돌리기는 현실적이지 않다. 중앙 PC 실행(`execution_site: central_pc`)이 기본이다.

## 13. 테스트

```text
cd services/localization
.venv\Scripts\python.exe -m pytest tests -q        # 252 passed (2026-11-18, 학습 9개 실행 중 측정)
```

| 파일 | 수 | 내용 |
|---|---|---|
| 기존 (11-18 까지) | 210 | 회귀 |
| `test_nav_motion_env.py` | 17 | 이동·시간 모델, 충돌(정적·동적·경계·회전 쓸림·로봇 간·교차), Safety Checker 정보 범위, 초음파, 미션, 환경 shape·mask, 정보 누출, 보상, 종료, 공유 지도 지연, A* 데모, 모드 선택 오류, 후진 실측값 |
| `test_nav_qmix.py` | 10 | Mixer 단조성, Semi-MDP 버퍼, Checkpoint·재개, 분산 실행, 재현성, spec 불일치, 설정 파일 |
| `test_nav_cli_eval.py` | 4 | 평가 미션 분리, 집계, CLI 모드 기록·오류, 명시적 fallback 기록 |
| `test_nav_marl_algos.py` | 11 | Registry, 같은 환경 step 예산, 마스킹, COMA Critic·Counterfactual 기준값, GAE 수식, 제안/실행 행동 기록, 알고리즘 검사·재개, 평가 그룹, CLI 알고리즘 선택, 파일럿 Checkpoint 호환 |

테스트는 기능·인터페이스가 명세대로 동작하는지를 확인한다. 정책 성능이나 실기 동작을 보증하지 않는다.

## 14. 실행 방법

```powershell
cd services/localization
.venv\Scripts\python.exe -m pip install -r requirements-marl.txt --index-url https://download.pytorch.org/whl/cpu
$env:PYTHONPATH="src"
python -m localization.nav simulate --navigation-mode astar                                    # A*
python -m localization.nav simulate --navigation-mode marl --marl-algorithm mappo --checkpoint <final.pt>
python -m localization.nav simulate --navigation-mode astar,marl --checkpoint <qmix.pt> --checkpoint <coma.pt> --checkpoint <mappo.pt>
python -m localization.nav train-marl --algorithm coma --budget comparison --seed 0           # 비교 예산
python -m localization.nav train-marl --config config/navigation/qmix-train.v1.json --algorithm mappo   # 직접 설정
python -m localization.nav evaluate-nav --checkpoint <ck1> --checkpoint <ck2> ... --episodes 30
```

결과 위치(로컬, git 제외 `data/`):
- 비교 학습: `data/outputs/nav/marl/compare_<algo>_seed<N>/` (`final.pt`, `<stage>.pt`, `metrics.json`, `curriculum.json`)
- 파일럿: `data/outputs/nav/qmix/`
- 파일럿 평가: `data/outputs/nav/evaluation/final/`

## 15. 한계와 다음 단계
- **최종 비교는 아직 없다.** 9개 학습이 끝나면 평가(A–E, demo, Safety 끈 B·C)와 학습 곡선·예산 표·실패 분석을 다음 보고서로 낸다.
- 학습량이 작다. 알고리즘·seed 당 75만 환경 step 이고, 일반적인 MARL 벤치마크보다 훨씬 적다. 결과는 "이 예산에서의 비교"로만 읽어야 한다.
- Recurrent(GRU) 정책은 쓰지 않았다. 부분 관측 기억은 Shared World Model 에 맡겼다.
- 실제 MechDog 의 이동 오차·Localization 실패·통신 끊김은 기본 학습 조건에 들어 있지 않거나(오차 모델 꺼짐) 단순화되어 있다(끊김 확률 0.5%).
- 시뮬레이션 지형의 경계는 벽으로 가정했다(초음파 반향). 실제 미니맵 경계가 벽이 아니면 Safety 규칙과 목표 이격 조건을 다시 정해야 한다.
- Part A 대시보드 모드 선택은 인터페이스만 제안했다(`interfaces.md` §4.3). 코드는 바꾸지 않았다.

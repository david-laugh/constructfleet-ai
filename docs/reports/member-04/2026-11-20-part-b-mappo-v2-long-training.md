# 작업 보고서 — 2026-11-20 (Part B: MAPPO 장기 학습 v2 · 학습 로그 · 시뮬레이션 확인)

| 항목 | 내용 |
|---|---|
| 작성자 | 이규혁 (Part B — Exploration & Navigation) |
| 담당 모듈 | `services/localization/src/localization/nav/` (`__main__.py`, `marl/train.py`), `services/localization/config/navigation/` |
| 작업 날짜 | 2026-11-20 |
| 브랜치 | `feature/part-b-marl-navigation` |
| 선행 보고서 | [A* / QMIX / COMA / MAPPO 동일 조건 비교 결과](2026-11-18-part-b-marl-comparison-results.md) (§9 "다음 실험 후보는 MAPPO") |

> **모든 결과는 PC 시뮬레이션이다.** 실제 MechDog·카메라·SLAM·MQTT 브로커는 쓰지 않았다.
> **이 보고서의 시뮬레이션 비교(§5)는 시나리오마다 미션 1개다.** 경향을 보는 용도이며 통계가 아니다. 성공률 수치는 학습 중 검증(미션 20개, §4)을 기준으로 읽는다.

---

## 1. 결론

1. **MAPPO 를 11-18 대비 약 7.5배 긴 예산으로 3 seed 학습했다.**
   - seed 당 약 5.6–5.8 M 환경 step, 32,500 에피소드였다.
   - 3 seed 를 동시에 돌렸고 걸린 시간은 9.8–10.7 시간이다.
   - 세 seed 모두 오류 없이 끝났고 `final.pt` 가 저장됐다.
2. **1–3 단계는 학습이 잘 됐다.**
   - 3 단계(4대, 숨은 장애물, 공유 지도) 마지막 검증: 4대 모두 도착률 0.70–0.85, 개별 도착률 0.91–0.96.
3. **4 단계(동적 장애물·노이즈·목표 변경)는 13,500 에피소드 동안 거의 늘지 않았다.**
   - 4대 모두 도착률(검증, argmax): 평균 0.10–0.13, 마지막 0.1–0.2.
   - 개별 도착률은 0.60–0.64 에서 움직이지 않았다(§4.2).
4. **로그의 `PASSED` 는 마지막 성능이 아니다.**
   - 단계 중 검증이 **한 번이라도** 기준을 넘으면 `PASSED` 로 기록된다(`train.py`, `stop_on_pass: false`).
   - 4 단계 `PASSED` 는 초반 한두 번의 0.4 이상 값 때문이다.
5. **학습 성공률과 검증 성공률이 크게 다르다.** 4 단계 끝 2,700 에피소드 기준으로 학습은 0.49–0.51, 검증은 0.10–0.14 다.
   - 학습은 확률 샘플링으로 행동을 고르고(`explore=True`), 검증과 실제 배치 컨트롤러는 argmax 로 고른다.
   - 개별 도착률은 학습 0.84–0.86, 검증 0.63–0.64 로 차이가 작다.
   - 차이의 대부분은 "4대 중 1대가 끝까지 도착하지 못함"에서 나온다.
   - argmax 정책이 교착에서 빠져나오지 못하는 것이 원인으로 보인다. **아직 가설이다**(§6).
6. **실제 배치에서 쓰는 argmax 성능은 아직 A\* 를 넘지 못한다.**
   - 미션 7개(시나리오 5개 + D_dynamic 추가 1개 + 데모)를 시뮬레이션했다. A* 는 1대 미션과 4대 미션 6개 중 5개를 성공했다.
   - MAPPO 는 세 seed 모두 1대 미션만 성공했다. 4대 미션은 seed 1 이 B_crossing·C_partial, seed 2 가 C_partial 만 성공했다. seed 0 은 4대 미션을 하나도 성공하지 못했다.
   - 실패는 대부분 "3/4 도착 후 시간 초과" 였고, 충돌은 모든 실행에서 0 이었다.
7. **학습 로그 기능을 추가했다**(§3). 장시간 학습 중에도 파일만 읽어서 진행률·남은 시간·성능을 확인할 수 있다.

## 2. 실험 조건

| 항목 | 내용 |
|---|---|
| 설정 파일 | `config/navigation/mappo-train.v2.json` (이번에 추가) |
| 알고리즘 | MAPPO (공유 파라미터 Actor + 중앙 Critic). hidden [256,128], critic [256,256], lr 3e-4 / critic 5e-4, γ 0.99, GAE λ 0.95, clip 0.2, PPO epoch 5, minibatch 256, update 당 8 에피소드, entropy 0.01 |
| 이동 모델 | 실측값. 전진 9.1 cm/s, 후진 6.8 cm/s, 좌/우 회전 11.0 / 10.1 °/s, 정지 안정 0.6 s. 이동 노이즈 끔 |
| 환경·보상·Safety Checker | 11-18 비교와 같음 (`MultiRobotNavEnv`, 8개 Macro-Action) |
| Seed | 0, 1, 2 (seed 마다 프로세스 1개, 4 threads, CPU, 동시 실행) |
| 검증 | 100 에피소드마다 고정 검증 미션 20개(seed 900000+i, 학습에 쓰지 않음), argmax 정책 |

커리큘럼 (`stop_on_pass: false`, 모든 단계가 예산을 끝까지 씀):

| 단계 | 조건 | 에피소드 | 최대 길이 | 통과 기준 |
|---|---|---|---|---|
| stage1_single | 1대, 지도 완전, 장애물 0–2 | 4,000 | 400 틱 (200 s) | 0.8 |
| stage2_four_known | 4대, 지도 완전 | 6,000 | 600 틱 (300 s) | 0.6 |
| stage3_partial_shared | 4대, 숨은 장애물 0–2, 공유 지도 | 9,000 | 600 틱 | 0.5 |
| stage4_dynamic_noisy | + 동적 장애물 0–2, 통신 지연 1 틱, 위치 손실 0.5%, 관측 노이즈, 목표 변경 30% | 13,500 | 600 틱 | 0.4 |

## 3. 코드 변경 — 학습 로그

`train-marl` 이 콘솔 출력과 진행 기록을 출력 폴더에 남긴다. 설정 파일 `log` 블록으로 조정한다(없으면 기본값). `--resume` 으로 이어서 학습하면 같은 파일 뒤에 이어 쓴다.

| 키 | 기본값 | 내용 | CLI |
|---|---|---|---|
| `file` | `train.log` | 콘솔 출력 전체(UTC 시각 포함). 중단 시 `STOPPED: <예외>` + Traceback + 재개 명령 | `--log-file` (`""` = 끔) |
| `progress_every` | 20 | N 에피소드마다 최근 N개 요약 한 줄: 보상·성공률·도착 대수·충돌·틱·손실·ep/s | `--progress-every` (0 = 끔) |
| `episodes_jsonl` | `episodes.jsonl` | 에피소드·검증·단계 종료마다 JSON 한 줄을 바로 기록. NaN 은 `null` 로 써서 유효한 JSON 을 유지 | `--episodes-jsonl` (`""` = 끔) |

- `LogConfig` (`marl/train.py`): 설정 검증을 맡는다. 모르는 키는 거부하고, `progress_every` 가 음수면 오류를 낸다.
- `train()`: 인자 `progress_every`, `episodes_jsonl` 을 추가했다. 기본값이 꺼짐이라 기존 호출(테스트·비교 스크립트)은 동작이 바뀌지 않는다.
- `training_config_template()`: 만드는 템플릿에 `log` 블록과 설명(`_help`)을 넣는다.
- README §23.1 에 로그 표와 실시간 확인 명령을 추가했다.

이번 학습에서는 이 로그만 읽어서 남은 시간을 추정했다. 4 단계 초반 속도는 약 38.5 ep/분, 후반은 약 30 ep/분이었다. 같은 에피소드 수에서 환경 step 수는 비슷했으므로, step 당 처리 시간이 늘어난 것이다(원인 미확인).

## 4. 학습 결과

### 4.1 단계별 검증 (argmax, 미션 20개)

"마지막" = 단계 끝 검증, "평균" = 단계 중 모든 검증의 평균. 성공 = 4대 모두 도착(1 단계는 1대).

| 단계 | seed 0 마지막 / 평균 | seed 1 마지막 / 평균 | seed 2 마지막 / 평균 | 개별 도착률 (마지막, 0/1/2) |
|---|---|---|---|---|
| stage1_single | 0.95 / 0.89 | 1.0 / 0.94 | 0.95 / 0.89 | 0.95 / 1.0 / 0.95 |
| stage2_four_known | 0.65 / 0.69 | 0.55 / 0.64 | 0.45 / 0.60 | 0.91 / 0.86 / 0.80 |
| stage3_partial_shared | 0.70 / 0.57 | 0.85 / 0.73 | 0.85 / 0.70 | 0.91 / 0.95 / 0.96 |
| stage4_dynamic_noisy | **0.10 / 0.12** | **0.20 / 0.13** | **0.10 / 0.10** | 0.69 / 0.69 / 0.64 |

| seed | 총 환경 step | 학습 시간 |
|---|---|---|
| 0 | 5,803,086 | 10.7 h |
| 1 | 5,610,572 | 9.8 h |
| 2 | 5,653,333 | 10.1 h |

### 4.2 4 단계 추이 (검증 평균, 2,700 에피소드 구간)

| 구간 (에피소드) | seed 0 성공 / 개별 | seed 1 성공 / 개별 | seed 2 성공 / 개별 |
|---|---|---|---|
| 1–2,700 | 0.17 / 0.65 | 0.18 / 0.68 | 0.13 / 0.63 |
| 2,701–5,400 | 0.12 / 0.63 | 0.09 / 0.59 | 0.06 / 0.55 |
| 5,401–8,100 | 0.07 / 0.57 | 0.11 / 0.62 | 0.10 / 0.59 |
| 8,101–10,800 | 0.12 / 0.59 | 0.13 / 0.60 | 0.10 / 0.59 |
| 10,801–13,500 | 0.14 / 0.63 | 0.13 / 0.64 | 0.11 / 0.64 |

- 4 단계 동안 검증 성능은 개선되지 않았다. 중반에 조금 떨어졌다가 끝에서 시작 수준으로 돌아왔다.
- 4 단계 예산(약 3.5 M step, 전체의 60%)은 argmax 성능으로 이어지지 않았다.

### 4.3 학습(샘플링) vs 검증(argmax) — 4 단계 마지막 2,700 에피소드

| seed | 학습 성공률 | 학습 도착 대수 / 4 | 학습 충돌/에피소드 | 검증 성공률 | 검증 개별 도착률 |
|---|---|---|---|---|---|
| 0 | 0.49 | 3.37 | 1.08 | 0.14 | 0.63 |
| 1 | 0.49 | 3.41 | 0.31 | 0.13 | 0.64 |
| 2 | 0.51 | 3.42 | 0.50 | 0.11 | 0.64 |

두 숫자는 아래가 다르다. 미션 분포·환경·안전 계층·성공 정의는 같다.

| | 학습 로그 `succ` | 검증 `val success` |
|---|---|---|
| 행동 선택 | Categorical 샘플링 (`mappo.py` `act(explore=True)`) | argmax (`InMemoryPolicy.act`, 배치 컨트롤러와 같음) |
| 미션 | 매번 무작위 | 고정 20개 |
| `goals` 단위 | 도착 **대수** (0–4) | 도착 **비율** (0–1) |

## 5. 시뮬레이션 확인 (`simulate`, 시나리오별 평가 미션 1개)

학습이 끝난 `final.pt` 3개와 A* 를 같은 미션·환경·Safety Checker 로 돌렸다. 최대 400 틱(200 s)이다. 표 값은 도착 대수 / 걸린 틱이고, ✅ 는 전원 도착이다.

| 시나리오 (미션) | 조건 | A* | seed 0 | seed 1 | seed 2 |
|---|---|---|---|---|---|
| A_single (sim-10000001) | 1대, 지도 완전 | ✅ 1/1 (43) | ✅ 1/1 (54) | ✅ 1/1 (58) | ✅ 1/1 (64) |
| B_crossing (sim-10000001) | 4대, 경로 교차 | ✅ 4/4 (179) | 3/4 | ✅ 4/4 (203) | 3/4 |
| C_partial (sim-10000001) | 4대, 숨은 장애물, 공유 지도 | ✅ 4/4 (116) | 3/4 | ✅ 4/4 (94) | ✅ 4/4 (99) |
| D_dynamic (sim-10000001) | 4 단계 조건 | ✅ 4/4 (272) | 3/4 | 3/4 | 2/4 |
| D_dynamic (sim-10000000) | 4 단계 조건 | 3/4 | — | 2/4 | 3/4 |
| E_generalize (sim-10000001) | 넓은 지도, 장애물 많음 | ✅ 4/4 (160) | 3/4 | 3/4 | 3/4 |
| demo (site-demo, 직접 배치한 목표) | 공유 지도 | ✅ 4/4 (342) | — | 2/4 | 1/4 |

- 모든 실행에서 충돌은 0 이었다.
- MAPPO 의 실패는 거의 모두 "1대가 끝까지 도착하지 못해 시간 초과" 였다.
- 데모 미션에서 seed 2 는 4대가 200 s 동안 합쳐서 2.5 m 만 움직였다. A* 는 12.4 m 였다. 로봇이 제자리에 머무는 모습이 화면에서 보인다.
- C_partial 에서는 seed 1·2 가 A* 보다 빨리 끝났다(94·99 틱 vs 116 틱).
- 화면: `services/localization/data/outputs/nav/simulate_mappo_v2_<시나리오>_s1/index.html`, `simulate_mappo_v2_D_dynamic_s0/`, `simulate_mappo_v2_demo/`. `data/` 는 git 에 포함되지 않는다.

## 6. 분석

1. **Decentralized Execution 과 목표가 다른 경우.**
   - 학습 미션은 로봇마다 다른 목표를 준다. 목표끼리는 최소 0.35 m 떨어져 있다(`mission.py`).
   - 각 로봇의 관측에는 자기 목표만 들어간다. 추정 Pose 기준의 상대 위치·거리·방향이다(`marl/env.py`).
   - 4 단계는 에피소드 중 목표 변경(30%)도 포함한다.
   - 따라서 목표가 서로 달라도 실행 구조상 문제는 없다. 다만 학습 분포 밖의 목표에 대한 일반화는 보장하지 않는다. 벽 근처(clearance 0.32 m 미만), 더 넓은 지도 등이 그런 경우다.
2. **4 단계 정체 원인 후보 (미확인).**
   - (a) 동적 장애물·관측 노이즈·목표 변경이 한꺼번에 들어와 난이도가 뛰었다.
   - (b) entropy 0.01 이 정책 분포를 넓게 유지한다. 그래서 샘플링 성능과 argmax 성능이 벌어진다.
   - (c) 4대 전원 성공 기준은 1대 교착에 매우 민감하다.
   - 3 단계 마지막 체크포인트와 `final.pt` 를 같은 4 단계 미션에서 비교하지 않았다. 그래서 4 단계 학습이 3 단계 성능을 해쳤는지는 아직 모른다.
3. **입력 경로 확인 필요.**
   - 학습은 `env` 관측을, 검증·배치는 `AgentView → encoder` 를 쓴다.
   - 현재는 두 경로의 차원 수만 비교한다. 값이 같은지는 확인하지 않았다.

## 7. 한계

- 시뮬레이션 비교는 시나리오당 미션 1개다. 11-18 비교와 같은 통계(`evaluate-nav`, 시나리오별 다수 미션)는 아직 돌리지 않았다.
- 11-18 MAPPO(75만 step)와 같은 평가 미션으로 직접 비교하지 않았다. "학습을 늘려서 좋아졌다"고 말할 근거는 아직 없다.
- 4 단계 후반의 속도 저하 원인(CPU 경쟁, 발열 등)은 확인하지 않았다.
- 실제 로봇에서의 위치 추정(prior-map relocalization)은 아직 검증되지 않았다. 목표 상대 좌표는 위치 추정이 맞아야 의미가 있다.

## 8. 다음 단계

1. `evaluate-nav` 로 세 seed `final.pt` 와 A* 를 시나리오별 30개 미션에서 평가한다. 11-18 MAPPO 체크포인트도 같은 미션에 넣는다.
2. 같은 4 단계 미션에서 두 가지를 비교한다.
   - `stage3_partial_shared.pt` vs `final.pt`: 4 단계 학습의 효과
   - `final.pt` 의 argmax vs 샘플링: §4.3 차이의 원인
3. 교착 대응을 정한다. 2번 결과에 따라 아래 중 하나를 고른다.
   - 정체 감지 시 샘플링이나 A* 로 일시 전환
   - entropy 감소 스케줄
   - 4 단계를 하위 단계로 나눈 커리큘럼
4. `AgentView → encoder` 와 학습 관측이 같은 상태에서 같은 값을 내는지 확인하는 테스트를 추가한다.

## 9. 실행·재현

Git Bash 기준이다. `.venv` 의 Python 을 써야 한다. 시스템 `python` 에는 numpy 가 없다.

```bash
cd services/localization
export PYTHONPATH=src
PY=.venv/Scripts/python.exe
M=data/outputs/nav/marl

# 학습 (seed 마다 창 하나) -> data/outputs/nav/marl/mappo-train.v2_mappo_seed<N>/
$PY -m localization.nav train-marl --config config/navigation/mappo-train.v2.json --seed 0
# 재개
$PY -m localization.nav train-marl --config config/navigation/mappo-train.v2.json --seed 0 --resume $M/mappo-train.v2_mappo_seed0/latest.pt
# 진행 확인
tail -f -n 20 $M/mappo-train.v2_mappo_seed0/train.log

# 시뮬레이션 화면 (A* + 세 seed)
$PY -m localization.nav simulate --navigation-mode astar,marl \
  --checkpoint $M/mappo-train.v2_mappo_seed0/final.pt \
  --checkpoint $M/mappo-train.v2_mappo_seed1/final.pt \
  --checkpoint $M/mappo-train.v2_mappo_seed2/final.pt \
  --mission random --scenario D_dynamic --seed 1 --out data/outputs/nav/simulate_mappo_v2_D_dynamic_s1
# --scenario: A_single | B_crossing | C_partial | D_dynamic | E_generalize | demo (+ --mission demo)
```

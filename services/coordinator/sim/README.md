# 로봇 없이 시험하기 (P0-3 시뮬레이터)

실제 MechDog 없이 PC 에서 로봇 코드(`firmware/mechdog/control_timing/mqtt_robot.py`)와
`control_timing.py` 를 MQTT 로 주고받으며 시험한다.

| 파일 | 하는 일 |
|---|---|
| `fake_robot.py` | `mqtt_robot.py` 를 CPython 에서 그대로 실행. MicroPython 전용 부분(시간, 와이파이, MechDog 동작, IMU, 초음파, 소켓)만 흉내 낸다 |
| `fake_perception.py` | perception(`ball_bench.py --mqtt-host`)과 같은 형식으로 공 검출·PipelineTiming 을 10 fps 로 보냄 (정해진 궤적) |
| `fake_perception_kick.py` | 위와 같고, 로봇 명령에 반응함 (전진하면 공이 가까워지고, 차면 공이 멀리 감) |
| `process_flow.py` | 공정 상태 머신(P0~P6) 흐름 테스트. 가짜 로봇 4대·가짜 비전·가짜 경로로 한 프로세스 안에서 돎 (MQTT 불필요). `python process_flow.py check` 로 시나리오 11개를 돌려 기대 결과와 비교, `run <시나리오>` 로 전이 하나하나 출력 (`--drift` 면 이동 오차 넣음), `drift --runs 50` 으로 오차 넣은 정상 흐름을 여러 번 돌려 집계. 토공은 기본이 로봇마다 블레이드(팀장님 결정 11-18), `--earthwork plank` 면 긴 판 하나. `bladecmp` 로 긴 판 하나 vs 로봇마다 블레이드 토공 비교, `bladefit` 로 블레이드 폭·대형 정하기, `plankfix` 로 판대기 쏠림 대책 비교 (`--push-comp none|fleet|feedback|both` 로 대책을 켜고 돌릴 수도 있음). `--parallel` 이면 두 구역 동시 진행 허용 (`--cam-fov`, `--cam-range` 로 스포터 카메라 화각·판정 거리). 기록은 `data/process_sim/` |
| `process_cases.py` | 상태 전이 시험. 46개 상태 모두에 대해 "조건이 맞으면 다음 상태로, 안 맞으면 정해진 실패 처리로" 가는지 하나씩 확인 (94가지, 블레이드 기본 + `[긴 판]` 전용 상태). 정상 흐름을 그 상태까지 돌린 뒤 현장을 바꿔(통신 끊김, 배터리, 잔재 남음, 자재 안 보임, 길 막힘 …) 한 번 실행. `python process_cases.py`, `python process_cases.py P4` |
| `process_plan.py` | 상태 머신을 13단계로 묶고, 흐름을 한 번 돌려 단계마다 로봇 4대에게 줄 기본 행동(TURN·FORWARD·BACKWARD·DOCK·PUSH_STEP·OBSERVE·ROLE·ACK·STOP)을 표로 뽑음. `python process_plan.py stages`, `python process_plan.py plan [--scenario 이름]`, `python process_plan.py opt` (출발 위치·두 구역 동시 진행 비교), `plan --parallel --cam-range 1.8` (동시 진행 행동표). 기록은 `data/process_plan/` (md·csv·json) |
| `process_mqtt.py` | 위 상태 머신의 로봇 이동을 MQTT 브리지 명령으로 보냄. 브로커(Mosquitto)와 `bridge_robot.py` 4대를 자동으로 띄움. `python process_mqtt.py run normal` (지금 브리지 설정), `--bridge-cfg '{"stop_cm": -100, "near_cm": 0}'` (초음파 거절을 끈다고 가정), `--speed 5` 배속. 기록은 `data/process_sim_mqtt/` |
| `bridge_robot.py` | 가짜 MechDog 1대. 팀장님 로봇 코드(`dgbridge.py` + `dgmqtt.py`)를 `localization.robot.mpy_sim` 으로 그대로 실행하고, 몸(속도·초음파·자이로)과 현장(판대기·자재·다른 로봇)만 흉내 냄 |

## 준비

- `pip install paho-mqtt`, Mosquitto
- umqtt.simple 원본: [micropython-lib `umqtt/simple.py`](https://github.com/micropython/micropython-lib/blob/master/micropython/umqtt.simple/umqtt/simple.py) 를 `<폴더>/umqtt/simple.py` 로 저장
- 로봇 설정: `ct_config.example.json` 을 복사해 `broker_host` 를 `127.0.0.1`, `broker_port` 를 브로커 포트로

## 실행 예

```
mosquitto -p 18830
python -I fake_robot.py ../../../firmware/mechdog/control_timing/mqtt_robot.py <umqtt 폴더> <설정.json>
python -I fake_perception_kick.py 18830 60
python ../src/control_timing.py follow --port 18830 --kick kick-left --kicks 2
```

`fake_robot.py` 의 로그에 로봇이 받은 명령(`run ... forward ...`, `preset left_foot_kick`)이 찍힌다.

# 로봇이 USB 명령을 안 받을 때

`firmware/mechdog/control_timing/robot_repl.py COM5` — 로봇 프로그램이 접속 재시도 등으로 막혀 `mpremote` 가
"could not enter raw repl" 로 실패할 때, 보드를 리셋한 직후 Ctrl+C 를 보내 REPL(`>>>`)을 확보한다. 그 뒤 `mpremote ... resume cp ...` 가 된다.

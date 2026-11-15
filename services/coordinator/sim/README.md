# 로봇 없이 시험하기 (P0-3 시뮬레이터)

실제 MechDog 없이 PC 에서 로봇 코드(`firmware/mechdog/control_timing/mqtt_robot.py`)와
`control_timing.py` 를 MQTT 로 주고받으며 시험한다.

| 파일 | 하는 일 |
|---|---|
| `fake_robot.py` | `mqtt_robot.py` 를 CPython 에서 그대로 실행. MicroPython 전용 부분(시간, 와이파이, MechDog 동작, IMU, 초음파, 소켓)만 흉내 낸다 |
| `fake_perception.py` | perception(`ball_bench.py --mqtt-host`)과 같은 형식으로 공 검출·PipelineTiming 을 10 fps 로 보냄 (정해진 궤적) |
| `fake_perception_kick.py` | 위와 같고, 로봇 명령에 반응함 (전진하면 공이 가까워지고, 차면 공이 멀리 감) |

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

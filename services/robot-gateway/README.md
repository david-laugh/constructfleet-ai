# robot-gateway

> **상태: v0.1 (2026-11-10).** 로봇 1대, USB 시리얼 연결. `move` / `turn` / `stop` 실행과 `CommandResult` 응답.
> 컨테이너(Dockerfile)는 아직 대기 명령만 실행한다 (USB 장치 연결 설정 전).

| 항목 | 내용 |
|---|---|
| 주관 | Member 01 |
| 초기 검증 | P0-2 이동·회전 가능 범위 (주관), P0-1 영상 수신 경로 (협력), P0-3 명령 송신·응답 시간 (협력) |
| 장기 기능 영역 | Robot Motion & Navigation, Real-Time Control Pipeline |
| Compose 서비스 | `robot-gateway` (`backend` + `robot-lan` 네트워크) |

## 책임

- MechDog 연결 및 로봇별 개별 제어
- `RobotCommand` → MechDog SDK/펌웨어 명령 변환
- 로봇 상태·응답 수집 → `RobotTelemetry`, `CommandResult`
- 명령 만료(`ttl_ms`) 검사, 중복·순서(`sequence`) 처리
- 제어 주기와 통신 지연 측정
- 시스템에서 **로봇과 직접 통신하는 유일한 서비스**

## Input / Output

| 방향 | Message | 상대 |
|---|---|---|
| In | `RobotCommand` | coordinator |
| In | SDK/펌웨어 응답 (원시) | MechDog |
| Out | `RobotTelemetry` | world-model, coordinator |
| Out | `CommandResult` | coordinator, world-model |
| Out (실험) | `MotionMetrics`, `PipelineTiming` (command_sent / robot_response) | 실험 기록 |

## 초기 검증 작업 (P0-2)

측정 계획: [`docs/benchmarks/motion-capability.md`](../../docs/benchmarks/motion-capability.md)

- [x] MechDog 통신 방식·SDK 명령 범위 확인 (`firmware/mechdog` 와 함께) — USB 시리얼 v0.1, `move(step, turn)` 속도 명령
- [x] 지원 명령 목록 작성 → `RobotCommand.action` 어휘 확정 (v0.1: move, turn, stop, emergency_stop)
- [ ] 전진·후진·회전·좁은 통로 방향 전환 측정 — 전진·후진·회전 완료, 좁은 통로는 v1.0
- [ ] 정지·명령 전환 반응, 통신 단절 시 거동 확인 — 정지 반응 완료 (출발 약 80 ms, 안정 약 0.5 s), 통신 단절은 v1.0
- [x] 명령 송신·응답 시각 제공 방법 정리 (P0-3 담당자에게 공유) — PC 왕복 85 ms, [능력 명세표 v0.1](../../docs/benchmarks/mechdog-capability-spec.md) §7
- [ ] 영상 획득 경로 확인 (P0-1 담당자와 함께)

## 사용법 (v0.1)

로봇 준비 (한 번): `firmware/mechdog/src/gw_robot.py` 를 로봇 `:main.py` 로, `config/calibration.json`, `src/logger.py` 를 함께 올린다
(자세한 명령은 `gw_robot.py` 머리말). 전원을 켜면 로봇이 서서 명령을 기다린다 (눈 LED 파랑).

```bash
cd services/robot-gateway/src
pip install pyserial
python -m gateway.server COM5            # 포트를 한 번만 열고 유지 (127.0.0.1:8765)
python -m gateway.client status          # 다른 터미널
python -m gateway.client forward 50      # cm
python -m gateway.client turn -90        # deg, + 좌회전
python -m gateway.client stop
python -m gateway.client cmd '{"schema_version":"robot-command.v1", ...}'   # RobotCommand → CommandResult 목록
```

| action | 변환 | 응답 |
|---|---|---|
| `move` (`distance_m`) | 보정표 속도로 실행 시간 계산 → `move(step, turn)`. 전진은 step 100 + IMU 방향 유지, 후진은 step −50 | `accepted` → `executing` → `completed` / `failed(safety_stop)` |
| `turn` (`angle_rad`) | `move(0, ±30)` → IMU yaw 가 목표 − 2° 에 닿으면 정지 | 〃 / `failed(timeout)` |
| `stop`, `emergency_stop` | `move(0, 0)`. 실행 중 명령은 `cancelled` | `completed` |
| `set_posture`, `run_preset_action` | 미지원 | `rejected(unsupported_action)` |

- `timestamp + ttl_ms` 가 지난 명령은 실행하지 않고 `expired`.
- 실행 중에 새 `move`/`turn` 이 오면 앞 명령은 `superseded`.
- `timestamp_source` 는 `gateway_observed` (로봇 응답 줄을 받은 PC 시각).
- 성능·오차: [`motion-capability.md`](../../docs/benchmarks/motion-capability.md) §8, [11/10 보고서](../../docs/reports/member-01/2026-11-10-p0-2-gateway-and-error.md)

**주의 (실측으로 확인)**
- 시리얼 포트를 닫았다 다시 열면 로봇 응답이 끊길 수 있다 → 항상 `gateway.server` 로 한 번만 연다.
- 응답이 없을 때 mpremote 로 강제 접속하면 로봇이 재부팅된다. 로봇 프로그램 교체는 `<seq> exit` 후 `mpremote resume cp`.
- 옆 밀림(직진 1 m 당 왼쪽 약 16 cm, 우회전 90° 당 약 26 cm)은 v0.1 에서 보정하지 않는다.

## 디렉터리

```text
robot-gateway/
├── Dockerfile   # 잠정 base: python:3.12-slim, CMD = sleep infinity
├── README.md
└── src/gateway/
    ├── link.py      # USB 시리얼 연결, 응답 수집
    ├── commands.py  # RobotCommand v1 → 실행 → CommandResult v1
    ├── server.py    # 포트 유지 + TCP 명령 서버
    ├── client.py    # 명령 한 줄 보내기
    └── __main__.py  # 단발 CLI (포트를 매번 염 — 시험용)
```

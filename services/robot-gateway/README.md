# robot-gateway

> **상태: 미구현.** 컨테이너는 대기 명령만 실행하는 개발용 빈 컨테이너다.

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

- [ ] MechDog 통신 방식·SDK 명령 범위 확인 (`firmware/mechdog` 와 함께)
- [ ] 지원 명령 목록 작성 → `RobotCommand.action` 어휘 확정
- [ ] 전진·후진·회전·좁은 통로 방향 전환 측정
- [ ] 정지·명령 전환 반응, 통신 단절 시 거동 확인
- [ ] 명령 송신·응답 시각 제공 방법 정리 (P0-3 담당자에게 공유)
- [ ] 영상 획득 경로 확인 (P0-1 담당자와 함께)

## 디렉터리

```text
robot-gateway/
├── Dockerfile   # 잠정 base: python:3.12-slim, CMD = sleep infinity
├── README.md
└── src/         # 구현 코드 위치 (현재 비어 있음)
```

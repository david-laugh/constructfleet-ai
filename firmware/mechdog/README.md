# firmware/mechdog

> **상태: SDK 분석 중.** SDK 사용법 정리는 [`sdk/README.md`](sdk/README.md) (예제 코드 기준, 실기 미확인). 로봇 측 코드는 아직 없다.

Hiwonder MechDog 각 로봇의 펌웨어, SDK 연동 파일, 로봇별 설정을 관리할 위치.

| 항목 | 내용 |
|---|---|
| 주관 | Member 01 |
| 초기 검증 | P0-2 이동·회전 가능 범위 ([motion-capability.md](../../docs/benchmarks/motion-capability.md)) |
| 연동 서비스 | `services/robot-gateway` |

## 확인 필요 사항

| 항목 | 상태 |
|---|---|
| 펌웨어 / SDK 버전, 개발 언어 | Hiwonder MicroPython (`HW_MechDog`). 버전 미확인 |
| 중앙 PC 와의 통신 방식 (Wi-Fi TCP/UDP, BLE, Serial 등) | 미확인 |
| 제공 동작 명령 및 파라미터 | 예제 기준 정리 완료 ([sdk/README.md](sdk/README.md)), 실기 미확인 |
| 상태 보고 항목 (동작 상태, 배터리, 실행 완료 신호) | 미확인 |
| 카메라 모듈 및 스트리밍 방식 | 미확인 (P0-1 과 공동 확인) |
| 통신 단절 시 로컬 안전 정지 구현 가능성 | 미확인 |
| 로봇 시계 / 타임스탬프 제공 여부 | 미확인 (P0-3) |

## 예정 구조 (초안)

```text
firmware/mechdog/
├── README.md
├── sdk/        # 벤더 SDK 사용 방법, 버전 기록 (라이선스 확인 후 포함 여부 결정)
├── config/     # 로봇별 설정 (mechdog-01 ~ 04). 비밀번호·Wi-Fi 정보는 커밋 금지
└── src/        # 커스텀 펌웨어 / 로봇 측 스크립트 (필요 시)
```

Wi-Fi SSID/비밀번호 등 인증 정보는 저장소에 커밋하지 않는다.

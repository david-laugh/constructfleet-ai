# Member 01 이성민 — 보고서 목차

| 기간 | 담당 | 모듈 |
|---|---|---|
| 11-07 ~ 11-11 | **P0-2** 이동·회전 가능 범위 측정 | `firmware/mechdog`, `services/robot-gateway` |
| 11-15 ~ | **Part A** Dashboard + 음성 인식(STT + LLM) | `services/dashboard` |

브랜치: `dogistics-mechdog-delivery/sungmin-lee` → `release` PR

---

## 1. P0-2 이동·회전 가능 범위 (11-07 ~ 11-11, PR #2)

| 날짜 | 보고서 | 내용 | 핵심 결과 |
|---|---|---|---|
| 11-07 | [계획·SDK 분석](2026-11-07-p0-2-plan-and-sdk-analysis.md) | SDK 실기 확인, yaw 측정 방법, 로거 | `move(step, turn)` 은 속도 명령 · gyro z 적분으로 yaw 측정 가능 |
| 11-08 | [실험장·로봇 규격](2026-11-08-p0-2-field-and-dimensions.md) | 1 m × 2 m 실험장(줄자 방식), 카메라 장착 규격, 속도 측정 스크립트 | 부팅 시 서지 않는 문제 → `stand.py` 로 해결 |
| 11-09 | [속도·회전](2026-11-09-p0-2-speed-and-turn.md) | 전진·후진·회전 39회 측정, 보정표, 반응 지연 | 전진 9.1 / 15.6 cm/s · 후진 6.8 cm/s · 회전 약 10–11 °/s · 직진 중 4초에 4–7 cm 옆 밀림 |
| 11-10 | [게이트웨이·오차](2026-11-10-p0-2-gateway-and-error.md) | robot-gateway v0.1 (USB 시리얼, IMU 보정), 명령 대비 오차 13회 | 30 cm 정확 · 100 cm 는 +7%, 옆 16 cm · 90° 회전 ±2° · PC 왕복 85 ms |
| 11-11 | [능력 명세표](2026-11-11-p0-2-capability-spec.md) | 측정 결과를 팀원용 한 장으로 정리 | → [`docs/benchmarks/mechdog-capability-spec.md`](../../benchmarks/mechdog-capability-spec.md) |

관련 자료: 보정표 [`firmware/mechdog/config/calibration.json`](../../../firmware/mechdog/config/calibration.json), 측정 기록 [`docs/benchmarks/motion-capability.md`](../../benchmarks/motion-capability.md) §8

## 2. Part A Dashboard + 음성 (11-15 ~)

| 날짜 | 보고서 | 내용 | PR |
|---|---|---|---|
| 11-15 | [작업 계획 명세서](2026-11-15-part-a-dashboard-voice-cleaning-plan.md) | 개발 목표, 제약(실측 근거), 작업 A-01 ~ A-09, 일정, 타 파트 연동, 완료 기준 | #15 |
| 11-16 | [작업 계획 v2](2026-11-16-part-a-dashboard-voice-plan.md) | 1대 → 4대 구조, 명령과 메시지, 준비운동·배터리 경고·카메라, 단계별 계획 | #16 (대시보드 1차 구현 포함) |
| 11-18 | [대시보드·음성 시험](2026-11-18-part-a-dashboard-voice-test.md) | 배포, 음성 지연 측정, 로봇별 음성 명령("2호기 멈춰"), 넘어짐 경고, Gemini LLM, 실제 로봇 연결 | #23 |
| 11-20 | [호퍼 적재소·지도](2026-11-20-hopper-station-and-map.md) | 호퍼 방식 결정과 시제품 실측, 지도에 호퍼·Stockpile Area 추가, 버켓 → I 자 블레이드 | #30 |
| 11-22 | [음성 시험 동작·실제 로봇](2026-11-22-voice-scenario-robot-test.md) | 시험 동작 모드(음성 → 로봇 순서, 멈춤·재개), 개인 와이파이 시험, 회전 중 와이파이 끊김 분석, 낮은 포복 실험 준비 | #36 |
| 11-27 | [도면 지도·휴대폰 화면](2026-11-27-drawing-map-and-mobile.md) | 호퍼 높이 규칙(로봇 최고점 14.8 cm), 시험 동작 16단계 실기, 컨셉 도면 3개(데이터센터·파빌리온·웨어하우스), 도면 입력, 작업 계획 4가지, 휴대폰 화면 | #48 |
| **12-04** | [**결과보고서 (5개 목차)**](2026-12-04-part-a-dashboard-voice-final-result-report.md) | P0-2 + Part A 전체를 기술 개요 · PoC · 설계 · 문제 해결 · 결과와 한계로 정리 | 이번 PR |

공유용 페이지 (가짜 로봇 데모, 실제 로봇과 연결 안 됨)
- 대시보드 데모: https://leesm3528-netizen.github.io/mechdog-dashboard-demo/ (11-27: 파빌리온 도면 위 가짜 로봇, 휴대폰으로 열면 휴대폰 화면)
- 호퍼 적재소 (영상·설계 초안): https://leesm3528-netizen.github.io/mechdog-dashboard-demo/hopper/

## 3. 정정할 내용

- 11-18 보고서의 mechdog-01 MQTT 끊김 원인 "배터리 부족(추정)"은 틀렸을 가능성이 크다. 끊기기 직전 기록이 배터리 8.0 V, 신호 −54 dBm 으로 정상이었다. 원인은 아직 모른다 (조사 중).

## 4. 남은 일 (11-27 기준)

- [ ] 팀 CI 실패 해결 — `services/dashboard` 를 팀 구조 규칙에 맞춤 (`src/`, `Dockerfile`, `compose.yaml` 등록)
- [ ] 현장 지도 메시지 형식을 팀 계약(`site-blueprint.v1`)과 맞추기 — Part B 와 방향 합의
- [ ] 대시보드에 지도 수신 결과(`site/blueprint/status`) 표시
- [ ] 호퍼 상자·Stockpile Area 실측값 반영, 받침 18.5 cm 재시험, 30 cm 이상 걸침대
- [ ] 버켓 바닥 올리기 + 호퍼 높이 실측, 낮은 포복 실험, 와이파이 끊김 재현, 시험 동작 거리 실측
- [ ] 작업 진척 표시 형식을 Part D 와 맞추기, 정지 구역·타설 지점 겹침 규칙을 Part B 와 정하기
- [ ] **팀 시연 전 mechdog-01 부팅 파일을 팀 dg_main 으로 되돌리기**
- [ ] mechdog-01 MQTT 끊김 원인, 로봇 응답 지연, 실제 넘어짐 시험, Gemini 대기 시간 단축

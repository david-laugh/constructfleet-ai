# dashboard — 현장 관제 대시보드 + 음성 명령

> 상태: **1차 구현 (2026-11-17).** 로봇 상태·배터리 경고·카메라·명령 버튼·음성 명령(규칙 + LLM).
> 가짜 로봇 4대로 시험 완료, **실제 로봇 미시험.** 계획: `docs/reports/member-01/2026-11-16-part-a-dashboard-voice-plan.md`

| 항목 | 내용 |
|---|---|
| 담당 | Member 01 이성민 (Part A) |
| 화면 | `http://localhost:8095/` (Chrome — 음성 인식 때문) |
| 로봇 연결 | MQTT 만 사용 (팀 로봇 브리지 `firmware/mechdog/dogistics_bridge`). USB 게이트웨이 사용 안 함 |

## 구조

```
[Chrome: 화면 + 마이크(Web Speech API ko-KR)]
   │ WebSocket /ws
[dashboard.server (aiohttp)] ── Claude API (규칙에 안 맞는 문장만)
   │ MQTT (paho)
[브로커] ⇄ 로봇 브리지 · 공정 엔진(Part D)
[로봇 카메라 MJPEG] ── 브라우저가 직접 표시
```

## 토픽

| 방향 | 토픽 | 내용 |
|---|---|---|
| 받음 | `dogistics/robots/<id>/telemetry` | 배터리 `battery_mv`, 정지 상태 `estop`, 초음파 등 (5 Hz) |
| 받음 | `dogistics/robots/<id>/status` | 연결 online/offline, `session_id`, `boot_id` (retained) |
| 받음 | `dogistics/robots/<id>/command_result` | 대시보드가 보낸 명령(`dash-…`) 응답을 기록에 표시 |
| 받음 | `dogistics/process/state` | 공정 단계 P0–P6 표시 |
| 보냄 | `dogistics/robots/<id>/command` | `EMERGENCY_STOP` (정지), `CLEAR_ESTOP` (재개) |
| 보냄 | `dogistics/site/order` | `start` / `approve` / `pause` / `resume` (Part D 초안, 계약 확정 시 맞춤) |

## 명령

| 버튼 / 음성 | 하는 일 | 확인 |
|---|---|---|
| 정지 (Space 키, "정지·멈춰·스톱·그만") | 모든 로봇에 `EMERGENCY_STOP` + `site/order pause` | **없음, 즉시** |
| 일시정지 ("일시정지·잠깐 대기") | `site/order pause` | 없음 |
| 로봇 상태 ("상태·배터리") | 기록창에 요약 (보내는 것 없음) | 없음 |
| 작업 시작 / 승인 / 재개 | `site/order` (재개는 로봇별 `CLEAR_ESTOP` 도) | 화면에서 실행 버튼 또는 Enter |
| 준비운동 | 아직 동작 안 함 — 브리지에 내장 동작 명령 추가 필요 (`robots.json` `warmup_enabled`) | 화면 확인 |

- 음성: 마이크 버튼을 누르고 있는 동안 듣는다 (V 키를 누르고 있어도 됨). 손을 떼면 해석한다. "정지"는 손을 떼기 전에 바로 보낸다.
- 해석 순서: 규칙(`dashboard/voice.py` RULES) → 안 맞으면 LLM → 6개 명령 중 하나가 아니면 **아무것도 안 보냄**.
- "잠깐 멈춰"처럼 '멈'이 들어가면 안전하게 정지로 본다.

## 설정 `robots.json`

```json
{"robots": [{"robot_id": "mechdog-01", "name": "1호기", "camera_url": "http://192.168.5.1:81/stream"}],
 "battery_v": {"ok": 7.4, "low": 7.0}, "stale_s": 10, "warmup_enabled": false}
```

- 로봇을 늘릴 때는 `robots` 에 줄만 더한다 (mechdog-02~04). 코드는 그대로.
- 배터리 색: 7.4 V 이상 초록, 7.0–7.4 V 노랑 "주의", 7.0 V 미만 빨강 깜빡임 "교체!" (임시값). `stale_s` 초 동안 응답이 없으면 회색 "연결 끊김".
- 카메라는 노트북이 그 로봇 카메라 와이파이에 붙어 있어야 보인다. 1차는 고른 1대만 표시.

## 실행

```
pip install -r requirements.txt
```

**로봇 없이 시험 (가짜 로봇 4대)** — 터미널 3개:
```
"C:\Program Files\mosquitto\mosquitto.exe" -p 1883
python fake_robots.py --count 4 --drain 0.01 --process     # 전압이 서서히 내려가 경고 색 확인, 공정 단계 10 s 마다 진행
python -m dashboard.server --no-llm
```
가짜 로봇 4대를 보려면 `robots.json` 에 mechdog-02~04 를 잠시 추가한다.

**실제 로봇 (팀 브로커 LAN 리스너)**:
```
set DASHBOARD_MQTT_PASSWORD=<pc 사용자 비밀번호>
python -m dashboard.server --host <PC LAN IP> --user <pc 사용자>
```
브로커·로봇 브리지 실행과 비밀번호는 `infra/mqtt/README.md`, `services/localization` (`mqtt-secrets`) 을 따른다. 비밀번호는 명령줄이 아니라 환경변수로 넘긴다.

**LLM 켜기**: `ANTHROPIC_API_KEY` 환경변수를 설정하고 실행. 모델 기본값 `claude-opus-5-5` (effort low),
`DASHBOARD_LLM_MODEL` 로 바꿀 수 있다. 거절 시 서버 측 대체 모델(`fallbacks: "default"`)을 쓴다. 키가 없으면 규칙만 쓴다.

## 시험

```
python -m pytest -q tests
```

## 아직 안 된 것

- 실제 mechdog-01 연결 시험 (정지 버튼 → 로봇 정지 시간 측정)
- 준비운동 (브리지 `run_preset_action` 협의)
- LLM 실제 호출 시험, 음성 인식률 측정
- 4대 동시 카메라, 도면 편집기, LED·행동 의사소통

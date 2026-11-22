# dashboard — 현장 관제 대시보드 + 음성 명령

> 상태: **1차 구현 (2026-11-17).** 로봇 상태·배터리 경고·카메라·명령 버튼·음성 명령(규칙 + LLM).
> 가짜 로봇 4대 + 실제 mechdog-01 (정지·재개) 시험 완료. 계획: `docs/reports/member-01/2026-11-16-part-a-dashboard-voice-plan.md`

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
- **로봇별 명령**: "2호기 멈춰", "이호기 일시정지", "1호기랑 3호기 멈춰" → 말한 로봇만 `EMERGENCY_STOP` (나머지는 계속),
  `site/order pause` 에 `robot_ids` 를 붙여 보낸다. "2호기 재개" → 그 로봇만 `CLEAR_ESTOP` (확인 후). "3호기 상태" → 그 로봇만 요약.
  로봇 이름을 **먼저** 말한다 ("멈춰"가 먼저 들리면 말하는 도중 전체 정지로 바로 보낸다). 로봇 이름이 없으면 전체.
- 로봇 이름은 "1호기" = "1번" = "일번" = "1번 로봇" = "로봇 1번" 모두 같다. 음성 인식이 자주 잘못 적는 "1억이"·"1역이"·"1호이" 도
  1호기로 받는다. 횟수·때를 뜻하는 "두 번", "한번", "이번에", "1번째" 는 로봇 번호로 보지 않는다 (→ 전체).
- 끊긴 로봇에 보낸 명령은 기록에 "연결 안 됨: N호기" 로 따로 적는다 (보낸 대수가 아니라 **연결된** 대수를 센다).

## 넘어짐 경고
텔레메트리 `roll_deg`·`pitch_deg` 중 하나가 **45° 이상으로 연속 2번**(약 1초) 들어오면 화면 위에 노란 ⚠ **WARNING** 표지판이 뜨고,
로봇 카드에 "⚠ 넘어짐" 표시, 기록에 경보가 남는다. 30° 아래로 2번 들어오면 "다시 섰음" 으로 풀린다.
'확인' 을 누르면 지금 넘어진 로봇의 표지판만 숨긴다 (다른 로봇이 넘어지면 다시 뜬다). 기준 각도는 `robots.json` 의 `"fall_deg"` 로 바꾼다.
자동으로 정지 명령을 보내지는 않는다 (경고만).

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

**시연장에서 팀원도 보기 (같은 와이파이)**: `--web-host 0.0.0.0` 을 붙여 실행하고 팀원은 `http://<노트북 IP>:8095/` 로 연다.
Windows 방화벽에서 8095 포트(개인/사설 네트워크) 허용이 한 번 필요하다. 로그인이 없어 접속한 누구나 정지·재개를 누를 수 있으므로
시연장 와이파이에서만 쓴다. 음성 인식(마이크)은 `localhost` 로 연 노트북 Chrome 에서만 된다 (브라우저 보안 규칙).

**공유용 데모 (인터넷 주소)**: 로봇 없이 화면만 보여 줄 때는 claude.ai 아티팩트로 올린 데모를 쓴다. 같은 화면 코드에 가짜 로봇 4대·예시 지도를
브라우저 안에서 돌린다 (실제 로봇·카메라·팀 프로그램과 연결 안 됨, 지도는 새로고침하면 처음으로 돌아감).

**LLM 켜기**: `ANTHROPIC_API_KEY` 환경변수를 설정하고 실행. 모델 기본값 `claude-opus-5-5` (effort low),
`DASHBOARD_LLM_MODEL` 로 바꿀 수 있다. 거절 시 서버 측 대체 모델(`fallbacks: "default"`)을 쓴다. 키가 없으면 규칙만 쓴다.

## 시험

```
python -m pytest -q tests
```

**실제 로봇 (2026-11-17, mechdog-01):** 팀 브리지 0.4.0 으로 MQTT 연결, 대시보드에 배터리 8.02 V·초음파·연결 상태 표시,
정지 버튼 → 로봇 `estop` 표시, 재개 → 해제 확인. 로봇은 서 있는 상태에서만 시험 (걷는 중 정지는 미시험).

Docker 없이 Windows 에서 연결한 방법:
- 브로커: 설치된 `mosquitto.exe` + `infra/mqtt/acl.robot-lan` 에 아래 "팀원 연결" 토픽을 더한 ACL. mosquitto 가 한글 경로를
  못 읽어서 passwd·acl·conf 를 영문 경로(예: `C:\Users\<사용자>\.dogistics-broker\`)에 둔다. 비밀번호 해시는 `mosquitto_passwd.exe -U`.
- 로봇: `pip install mpy-cross==1.21.0` 후 `python -m localization.robot mqtt-setup --port COM5 --host <PC IP>`.
  `install-boot` 는 팀장님 로봇의 공장 파일 해시만 받으므로, 다른 로봇은 그 로봇의 공장 main.py 백업을 `factory_main.py` 로,
  `dg_main.py` 를 `main.py` 로 직접 써 넣었다.
- 와이파이 정보 `services/localization/data/secrets/wifi.json` 은 git 에 올리지 않는다 (개인 와이파이).

## 시험 동작 모드 (`--scenario`) — 음성으로 로봇 1대 움직여 보기

공정 엔진(Part D)이 붙기 전에 **음성 → 로봇 → 움직임**이 끝까지 되는지 보는 임시 기능이다. 켜면 "작업 시작" 이 공정 지시 대신
`scenario.json` 의 동작 순서를 로봇 1대에 차례로 보낸다. 로봇 쪽은 Member 03 의
[`firmware/mechdog/control_timing/mqtt_robot.py`](../../firmware/mechdog/control_timing/README.md) 를 그대로 쓴다 (토픽 `dogistics/v1/robots/...`).

| 말 | 하는 일 | 확인 |
|---|---|---|
| 작업 시작 | 순서 처음부터 (기본: 엎드려 기어감 → 일어서 호퍼 열기 → 받기 → 지나감 → 돌아서 → 엎드려 돌아옴 → 일어서 → 뒷다리로 서서 붓기 → 네 발) | 없음 |
| 잠깐 멈춰 / 정지 / 일시정지 | 그 자리에서 멈춤 (로봇에 `stop`) | 없음 |
| 다시 시작해 / 재개 | 멈춘 단계부터 **남은 만큼** (이동·회전·대기는 지난 시간으로 어림, 자세·내장 동작은 처음부터) | 없음 |
| 취소 / 처음으로 | 순서를 끝냄 | 없음 |
| 엎드려 · 일어서 · 앞으로 · 뒤로 · 왼쪽 · 오른쪽 · 부어 · 앉아 · 인사해 | 짧은 동작 하나 (`scenario.json` 의 `quick`). 순서가 진행/멈춤 중이면 안 받음 | 없음 |

- 시험 모드에서는 시작·재개·짧은 동작도 **말하면 확인 없이 바로** 움직인다. 멈춤은 언제나 바로.
- 동작 순서·거리·시간은 `scenario.json` 에서 고친다 (코드 수정 없음). 단계: `posture`(몸 높이 mm), `move`(m, `crouched` 면 낮춘 자세 속도 0.73 배로 보정),
  `turn`(°, 90° 씩 나눔), `wait`(s), `action`(내장 동작 이름).
- 대시보드가 0.5 s 마다 하트비트를 보낸다. 대시보드가 꺼지면 로봇은 2 s 안에 스스로 멈춘다.
- 화면 음성 칸 아래 "시험 동작" 상자에 지금 단계가 보이고, 기록 창에 단계마다 한 줄씩 남는다.

**로봇 준비** (`mqtt_robot.py` 올리는 법은 위 링크 README). 로봇의 `ct_config.json` 에서 내장 동작 허용 목록만 늘린다:
```json
"presets": ["left_foot_kick", "right_foot_kick", "stand_four_legs", "stand_two_legs", "sit_dowm", "go_prone", "scrape_a_bow"]
```
(안 늘리면 "부어" 단계에서 로봇이 `rejected` 로 답하고 순서가 멈춘다.)

**실행** — 로봇과 같은 브로커(로봇이 붙을 수 있는 LAN 리스너)에 붙인다:
```
python -m dashboard.server --host <브로커 IP> --port 1884 --scenario scenario.json
```
**개인 시험 (팀 프로그램 없이, 집 와이파이)**: `tools/scenario_robot.py` 가 로봇을 직접 움직인다 (로봇 저장공간에 아무것도 안 씀).
```
python tools/scenario_robot.py install      # (USB 1회) 로봇 /main.py 를 개인 부팅(tools/robot/sc_main.py)으로: 켜지면 스스로 와이파이 + 명령 서버
python tools/scenario_robot.py wifi         # 대시보드(같은 PC 브로커 127.0.0.1:1883)와 로봇을 이어 줌 (로봇을 네트워크에서 찾음)
python -m dashboard.server --scenario scenario.json
python tools/crawl_sweep.py                 # 낮은 포복 찾기: 몸 높이 × 발 드는 높이 × 보폭 (정면 60–70 cm 앞에 벽)
```
- 와이파이 정보는 `services/localization/data/secrets/wifi.json`(git 제외)에서 읽어 로봇 `/sc_wifi.json` 에 넣는다.
- 팀 부팅 파일은 로봇에 `/dg_main.py` 로 남는다. **팀 작업 전에는 로봇에 `/sc_disable` 파일을 만들어 팀 부팅으로 되돌린다.**
- 부팅 파일 없이 이번 한 번만: `scenario_robot.py wifi-setup` (USB), USB 로만: `scenario_robot.py usb`.

**로봇 없이 연습**: `python tools/fake_scenario_robot.py --port 1884` (같은 방식으로 답하는 가짜 로봇, `--default-presets` 면 설정 안 고친 로봇 흉내).

## 팀원 연결 (공정 엔진·경로·인식 프로그램이 붙는 곳)

대시보드는 아래 메시지만 맞으면 다른 프로그램 내용과 관계없이 표시·전달한다. 코드 수정 없이 붙는다.

| 누가 | 보내거나 받는 것 | 대시보드에서 |
|---|---|---|
| 공정 엔진 (Part D) | `dogistics/process/state` 보냄 (`state_id` 가 `P2-03` 처럼 `P0`–`P6` 로 시작) | 상단 단계 막대 |
| 공정 엔진 (Part D) | `dogistics/site/order` 받음 (`order`: start / approve / pause / resume, `source`: button / voice, `text`) | 버튼·음성 지시 |
| 로봇 브리지 | `dogistics/robots/<id>/telemetry`, `status`, `command_result` | 로봇 카드 |
| 경로·인식 (Part B, C) | 아직 표시 안 함 — 위치·검출 표시가 필요하면 토픽을 알려 주세요 | — |

브로커 ACL 의 `dogistics-pc` 사용자에 `dogistics/process/state`, `dogistics/site/#` 읽기·쓰기를 추가해야 한다
(팀 `acl.robot-lan` 에는 아직 없음).

## 지도 편집 · 지도 관리 · 디지털 트윈

- **지도 편집** (머리의 [관제 | 지도 편집]): 작업구역·자재·장애물·목표 시공 구역(사각형·다각형·원), 벽·경계선(선), 버켓(위치·입구 방향·폭),
  로봇 출발 위치(로봇별·방향)를 직접 그린다. 5 cm 맞춤, 꼭짓점 끌기, 화살표 이동, R 회전, Delete, Ctrl+Z/Y, Ctrl+S.
  PNG 는 선택 사항인 배경으로만 쓴다.
- **지도 관리**: 지도를 여러 개 두고, 저장할 때마다 버전(v1, v2 …)이 남는다. 예전 버전을 열어 볼 수 있다.
  **현재 지도로 적용**하면 검사(지도 밖·구역 겹침·장애물 안 출발/자재·로봇 중복)를 통과한 버전만
  `dogistics/site/blueprint` (retained, `site-blueprint.v1`) 로 공정 엔진·경로 프로그램에 보낸다.
  저장 위치 `services/dashboard/data/maps/` (git 제외). 코드: `dashboard/maps.py`.
- **현장 트윈** (관제 화면 가운데 [현장 트윈 | 카메라]): 현재 지도 위에 로봇 위치·방향·배터리·정지를 실시간으로 그린다.
  위치는 `dogistics/robots/<id>/pose` 또는 `dogistics/v1/robots/<id>/pose` (RobotPose). 위치가 없으면 출발 위치에 점선으로 표시.
- 좌표: m, 원점은 지도 왼쪽 아래, x 오른쪽·y 위쪽, 방향은 +x 기준 반시계 (RobotPose 와 같음).
- 팀 브로커 ACL 의 `dogistics-pc` 에 `dogistics/site/blueprint` 쓰기, `dogistics/robots/+/pose` 읽기가 필요하다.

## 음성 지연 측정

마이크로 말할 때마다 음성 칸 아래에 지연 시간이 나오고 `data/latency.jsonl` 에 한 줄씩 남는다 (git 제외).

| 구간 | 뜻 |
|---|---|
| 총 | 말을 끝낸 순간(브라우저 `speechend`, 없으면 손 뗀 순간)부터 결과까지. 사람이 '실행'을 누르는 시간은 뺀다 |
| 확정 | 말 끝 → STT 최종 문장 (Chrome 음성 인식, 인터넷 왕복 포함) |
| 해석 | 문장을 서버에 보내고 명령을 받기까지 (규칙 약 1 ms, LLM 은 수백 ms 이상) |
| 로봇 응답 | 정지·재개를 보내고 첫 로봇의 `command_result` 까지 |
| 마이크 열림 · 첫 글자 | 누름 → 마이크 켜짐, 말 시작 → 첫 중간 글자 |

"정지"처럼 말하는 도중 바로 보낸 경우는 **말 시작부터** 잰다. 요약: `python tools/latency_report.py` (명령별 중앙값·p90·최대).
시험 방법 예: 명령마다 10회씩, 조용한 곳 / 로봇 소음 곳을 나눠 말하고 요약표를 보고서에 붙인다.

## 아직 안 된 것

- 걷는 중 정지 시험, 정지 버튼 → 로봇 정지 시간 측정
- 준비운동 (브리지 `run_preset_action` 협의)
- LLM 실제 호출 시험, 음성 인식률 측정
- 4대 동시 카메라, 도면 편집기, LED·행동 의사소통

## LLM (Gemini 또는 Claude)
규칙에 없는 말만 LLM 으로 6개 명령 중 하나로 분류한다 (정지는 항상 규칙). 종류는 `--llm gemini|claude`,
비우면 **Gemini 키가 있으면 Gemini**, 아니면 Claude.

- Gemini 키: 환경변수 `GEMINI_API_KEY`, 또는 `data/secrets/gemini.json` 에 `{"api_key": "..."}` (git 에 안 올라감)
- 모델: `DASHBOARD_LLM_MODEL` (Gemini 기본 `gemini-3.5-flash-lite` (실측 0.8~1.7 s, flash 계열은 기한 초과가 잦았음), 생각 LOW·온도 0·JSON 스키마 출력)
- 켜려면 `--no-llm` 을 빼고 실행. 화면 배지에 "LLM 켜짐 (모델)" 이 보이면 된다.

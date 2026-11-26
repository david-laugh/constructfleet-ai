# localization

> **상태: Phase A/B 구현.** 제자리 회전 기반 방향(Yaw) 추정, 360° 파노라마 스캔, ArUco 방위·조건부 거리 추정, 웹 대시보드.
> **Visual SLAM 은 PoC 단계 (§14):** stella_vslam 엔진 컨테이너 + 브라우저 SLAM Map Viewer. 공개 데이터셋에서는 지도 생성을 확인했고, **MechDog 녹화 영상으로는 쓸 만한 지도가 만들어지지 않았다** (병진 이동 부족). 자체 이동 기반 VO 는 없고, `RobotPose` 는 발행하지 않는다.

| 항목 | 내용 |
|---|---|
| 주관 | Member 03 |
| 초기 검증 | P0-4 로봇 현재 위치 추정 — 이번 단계: 회전 추정·360° 환경 스캔 |
| Compose 서비스 | `localization` (`backend`; 카메라 접근 시 override 로 `robot-lan` 추가) |
| 대시보드 | `http://localhost:8090/` (호스트 실행 또는 override 사용 시) |

## 1. 역할

- MechDog 카메라 영상 수신 (LIVE) / 녹화 재생 (REPLAY)
- 특징점 추적과 회전 전용 모델로 카메라 Yaw 추정 (스캔 시작 방향 기준)
- 추정 Yaw 로 360° 원통 파노라마 구성, 관측/미관측 방위 표시
- ArUco 마커 방위 추정, 보정 정보가 있을 때만 거리 추정
- Visual SLAM PoC: stella_vslam 결과(카메라 궤적·Keyframe·3D Map Point) 시각화 — 자체 회전 추정과 별도 표시 (§14)
- 향후: 공유 지도 좌표계 정렬, `RobotPose` 발행

## 2. 이번 단계 구현 범위 (정확한 명칭)

| 기능 | 상태 | 설명 |
|---|---|---|
| 카메라 입력 LIVE | 구현 | ESP32-S3 MJPEG(`:81/stream`) 직접 파싱, 타임아웃·재연결, 원본 JPEG 보존. `/control` 은 호출하지 않음 (읽기 전용) |
| 카메라 입력 REPLAY | 구현 | 녹화 디렉터리 또는 영상 파일을 LIVE 와 동일한 파이프라인으로 처리, 속도·반복·일시정지 |
| 녹화 | 구현 | 원본 JPEG + PC 수신 시각(wall/monotonic) + 보드 `X-Timestamp` |
| 특징점 추적 | 구현 | ORB(최대 1000) + ratio test, 키프레임 매칭, 인라이어 비율·잔차 측정 |
| **회전 추정 (Rotation-only orientation estimation)** | 구현 | 시선 벡터 2점 RANSAC + Kabsch(SVD). 누적 Yaw, 키프레임 DB 재위치추정 |
| **방향 기반 360° 파노라마** | 구현 | 추정 Yaw 로 원통 투영 배치. 영상 간 추가 정합(스티칭 최적화)이나 3D 복원은 하지 않음 |
| 루프 폐합 검출 (Detection) | 구현 | 300° 이상(로봇 스캔 270°) 회전 후 시작 방향 화면 재인식, 회전 모델 인라이어로 기하 검증 |
| 루프 폐합 보정 (Correction) | 구현 | 폐합 오차를 키프레임 사슬에 누적 회전량 비례로 분배 (로봇 스캔: 측정 Yaw ÷ 루프 배율). **Raw Yaw 는 따로 보존**, 파노라마는 보정 Yaw 로 다시 그림 |
| 키프레임 재관측 | 구현 | 같은 방향을 다시 보면 새 키프레임 대신 기존 키프레임에 연결. 인라이어 + Yaw 일치(±2°) 둘 다 필요 — 특징이 같아도 Yaw 가 다르면 병합하지 않음 |
| 정지 Yaw drift 측정 | 구현 | 영상 정지(움직임 게이트) 구간의 Yaw 변화. 회전 누적 오차와 분리 |
| 움직임 구분 | 구현 | 프레임별 `stationary / rotating_in_place / translation_suspected / moving_unestimated`. 시차 의심 프레임은 파노라마에 그리지 않음 |
| 초음파 관측 모델·통합 | 구현 | 샘플마다 방위·거리 σ, 로봇 위치(스캔 시작, 미추정)+불확실성, 움직임 상태. 같은 장애물 반복 관측은 통합, 같은 방향 다른 거리는 충돌로 따로 보존 |
| ArUco 방위 | 구현 | 스캔 좌표계 방위 (CCW +) |
| ArUco 거리 | 조건부 | 체커보드 보정 파일 + 마커 실측 크기가 모두 있을 때만 `aruco_pnp`. 아니면 `distance_m = null`, `bearing_only` |
| 지면 기반 거리 (방법 B) | 미구현 | 카메라 장착 높이·Pitch 실측값 없음 |
| 이동 기반 VO (자체) | 미구현 | 제자리 회전만으로는 시차가 없어 깊이·스케일 복원 불가 |
| Visual SLAM (stella_vslam) | PoC | §14. 공개 데이터셋 검증 완료, MechDog 녹화는 초기화 실패/부분 추적. 지도 단위는 임의 스케일 |
| 로봇 회전 스캔 | 조건부 | 호스트 실행 + `LOC_ROBOT_SERIAL_PORT=COM8` + 로봇에 `rotscan.py`. 15 s 카운트다운 후 로봇이 스스로 스텝 회전 (개루프), 회전량은 카메라로 측정 (§6.1) |
| `RobotPose` 발행 | 인터페이스 구현 (2026-11-17) | §20. 위치를 모르면 `x_m`/`y_m` = null + `localization_status`. **실제 로봇의 절대 위치 추정은 미검증** (스케일·정렬 절차 없음) |

## 3. 실제 MechDog 연결 (2026-11-09 확인)

| 항목 | 확인 내용 |
|---|---|
| 카메라 | ESP-S3-EYE 보드, GC2145 센서, ESP32 CameraWebServer 계열 펌웨어, AP 모드 `192.168.5.1` |
| 영상 | `http://192.168.5.1:81/stream` MJPEG, 320×240, 약 8 fps |
| 설정 조회 | `http://192.168.5.1/status` (읽기 전용 GET. 녹화 메타데이터에 스냅샷 저장) |
| 촬영 시각 | **제공되지 않음.** 스트림 `X-Timestamp` 는 보드 가동 시간이고 분해능이 1 s 다. `capture_timestamp` 는 항상 `null` 이며, 분석에는 PC 수신 시각을 쓴다 |
| 제어 보드 | `COM8` (CH340) = MechDog 메인 보드, MicroPython 1.21 REPL. 출고 `main.py`(BLE 앱 제어)는 그대로 둔다 |
| 회전 명령 | `mechdog.move(step_mm, angle_deg)` (제자리 회전은 문서에 없음 → 작은 보폭 + 회전각). 실험용 `rotscan.py` 로 실행 ([firmware/mechdog/localization_rotscan](../../firmware/mechdog/localization_rotscan/README.md)). 최종 운용은 robot-gateway `RobotCommand(turn)` 경로로 옮긴다 |

PC 를 MechDog 카메라 AP(Wi-Fi)에 연결한 상태에서 사용한다. 해상도·화질 변경(`/control`)은 카메라 설정 변경이라 이 서비스에서 호출하지 않는다.

## 4. 실행 방법

### 4.1 호스트 실행 (Windows, 저장소 루트의 `.venv`)

```powershell
# 저장소 루트에서 1회
python -m venv .venv
.venv\Scripts\python -m pip install -r services/localization/requirements-dev.txt

# services/localization 에서
cd services/localization
$env:PYTHONPATH = "src"
..\..\.venv\Scripts\python -m localization serve --autostart live     # http://localhost:8090/
```

| 명령 (`python -m localization ...`) | 용도 |
|---|---|
| `serve [--autostart live\|replay:<name>]` | 대시보드 / API 서버 |
| `probe --seconds 10` | 스트림 해상도·수신 FPS 확인 (읽기 전용) |
| `record --seconds 30 --prefix mechdog-01_scan` | LIVE 녹화 |
| `analyze <recording> [--marker-size-m 0.15]` | 녹화를 하나의 스캔으로 오프라인 분석하고 결과 저장 |
| `calibrate --source live --cols 9 --rows 6 --square-m 0.025` | 체커보드 보정 → `data/calibrations/<robot_id>.json` |
| `patterns --out data/patterns` | 인쇄용 ArUco(DICT_4X4_50) / 체커보드 PNG |
| `synth --name synthetic_rot360` | **시뮬레이션** 360° 시퀀스 생성 (정답 Yaw 포함) |
| `evaluate <recording> [--reference-total-deg 340 --reference-source ...] [--panorama-dir d] [--out f.json]` | 같은 녹화로 **수정 전(legacy)/후(improved)** 비교: 정지 drift, Yaw, 키프레임·재관측, 루프 폐합, 파노라마 정합 오차, 움직임 구분 |
| `evaluate-range <scan_id>` | 저장된 로봇 스캔의 초음파 지도 수정 전/후 비교 (그린 점 수, 통합 장애물, 충돌, 다음 바퀴 거리 일치) |

설정은 환경변수로 한다. 전체 목록은 [`.env.example`](.env.example) 참고. 주요 변수: `LOC_CAMERA_URL`, `LOC_AUTOSTART`, `LOC_ARUCO_MARKER_SIZE_M`, `LOC_ASSUMED_HFOV_DEG`.

### 4.2 Docker

기본 `compose.yaml` 에서 localization 은 internal `backend` 네트워크에만 있고 포트도 공개하지 않는다 (CI 규칙). 그래서 카메라에 접근할 수 없다.
실제 카메라를 쓰려면 localization 전용 override 를 함께 지정한다. 공통 `compose.yaml` 과 다른 서비스 설정은 변경하지 않는다.

```bash
# 저장소 루트에서
docker compose -f compose.yaml -f services/localization/compose.localization.yaml up -d --build localization
# 대시보드: http://localhost:8090/   (127.0.0.1 에만 바인딩)
docker compose -f compose.yaml -f services/localization/compose.localization.yaml logs -f localization
docker compose -f compose.yaml -f services/localization/compose.localization.yaml stop localization
```

override 가 하는 일: `robot-lan` 네트워크 추가(Docker Desktop NAT 를 거쳐 호스트 Wi-Fi 의 `192.168.5.1` 에 접근), `127.0.0.1:8090` 포트 공개, `./services/localization/data` → `/app/data` 볼륨 연결.
환경변수 값은 루트 `.env` (Git 미추적) 에 둔다.

- **코드 변경 반영:** `src/` 는 bind mount 이므로 `docker compose ... restart localization` 만 하면 된다. `requirements.txt` 나 `Dockerfile` 을 바꿨을 때만 `--build` 가 필요하다.
- **테스트 이미지:** `docker build --target test services/localization` (CI 의 `test` 스테이지 규약).

## 5. 웹 대시보드

| 패널 | 내용 |
|---|---|
| 입력 제어 | LIVE/REPLAY 선택, URL, 녹화 선택·속도·반복, 시작/정지/일시정지, LIVE 녹화 |
| Camera View | 주석 영상(특징점, 인라이어 흐름, 마커), 해상도, 수신/처리 FPS, 프레임 ID, 지연, 드롭 프레임, 촬영 시각 = unavailable |
| 360° Scan View | 원형 표시: 시작 방향, 현재 방향, 관측 방위, 회전 진행률 + 상태머신 상태, 누적 Yaw, 루프 폐합 오차, 명령 회전각(현재 "명령 없음") |
| Panoramic View | 방향 기반 원통 파노라마, 미관측 영역 빗금 처리, 주요 특징점 |
| Surrounding Map | 로봇 중심 극좌표. 거리 측정된 마커는 점으로, `bearing_only` 는 **방향선만** 표시. 초음파는 통합된 장애물을 방위 ±σ × 거리 ±σ 띠로, 충돌은 빨간 테두리, 원시 샘플은 작은 점. 방위 크기 미검증이면 통합하지 않고 점선만. 원점은 실험 기준 좌표 |
| Localization Metrics | Yaw(보정 후에는 raw yaw 도 함께), 특징점/매칭/인라이어, 처리시간·지연 그래프와 상태 표. 값이 없으면 `N/A` |
| Localization Diagnostics | Raw / 보정 Yaw, 정지 Yaw drift(현재 구간·누적), Keyframe 수, 재관측 Keyframe·Landmark, Loop Closure **Detection / Correction 상태 분리**, Panorama Alignment Error(같은 바퀴 / 다음 바퀴 겹침, 합성 제외 수, Yaw 크기 검사), 초음파 유효성·불확실성·통합, 정지·제자리 회전·이동 의심 구분, 내부 파라미터 출처와 Yaw 크기 검증 여부. 측정하지 못한 값은 `N/A` + 이유 |
| Intrinsics · Ranging | 내부 파라미터 출처(`assumed`/`calibrated`/`synthetic`), 거리 추정 활성 여부와 이유 |
| Robot Control | 회전 버튼 (비활성) + 비활성 이유 |
| 구현 상태 / 저장된 스캔 | 기능별 구현 상태, 스캔 결과 불러오기 |

합성 데이터를 재생하면 화면 상단과 영상에 **`SYNTHETIC — 시뮬레이션 데이터`** 가 표시된다.

## 6. 360° 스캔 절차

상태머신: `IDLE → CAMERA_READY → SCAN_READY → ROTATING → FRAME_CAPTURE → ORIENTATION_UPDATE → (반복) → SCAN_COMPLETE → VISUALIZATION`.
`SAFE_STOP` 조건: 사용자 중단, 카메라 끊김, 추적 실패 10 s 지속, REPLAY 가 360° 전에 끝남. 처리 중 예외가 나면 `ERROR`.

현재 사용 가능한 모드는 **`external_rotation`** 뿐이다. 로봇에 명령을 보내지 않는다.

1. 대시보드에서 LIVE 를 시작하고 Tracking 이 `tracking` 인지 확인한다 (질감이 있는 장면일 것).
2. `360° 스캔 시작` 을 누른다. 시작 방향이 Yaw 0° 가 된다.
3. 로봇을 **사람이 직접** 제자리에서 천천히 돌린다 (권장: 8 fps 기준 프레임당 5° 이하, 한 바퀴 30 s 이상). 또는 녹화를 REPLAY 하면서 `시작 시 자동 스캔` 을 켠다.
4. 누적 회전 360° 에 도달하거나, 시작 화면을 다시 인식하고(루프 폐합) coverage 가 100% 가 되면 `SCAN_COMPLETE` 가 된다. 결과는 자동 저장된다.
5. 중단한 스캔도 `결과 저장` 으로 부분 결과를 남길 수 있다.

명령 회전각(`commanded_rotations`)과 영상 추정 Yaw 는 별도 필드에 기록한다. 명령값을 측정값으로 취급하지 않는다.

### 6.1 로봇 자동 회전 스캔 (`commanded_stepwise`, 호스트 실행 전용)

```powershell
cd services/localization; $env:PYTHONPATH="src"; $env:LOC_ROBOT_SERIAL_PORT="COM8"
..\..\.venv\Scripts\python -m localization serve --autostart live
```

1. 로봇을 USB 로 연결하고 넓은 바닥(반경 50 cm 이상 비움)에 세운다. Robot Control 패널이 `사용 가능` 인지 확인한다.
2. **1스텝 시험**: `1스텝 시험 (15초 후)` → 15 s 안에 USB 를 빼고 물러난다 → 로봇이 1 스텝 회전 → 카메라로 측정한 `°/step` 이 표시되고 360° 스텝 수가 자동 제안된다.
3. USB 를 다시 연결하고 `로봇 자동 회전` 이 체크된 상태에서 `360° 스캔 시작` → 15 s 카운트다운 → 선을 빼고 물러난다.
4. 카메라 기준 360° 도달(또는 루프 폐합) 시 `SCAN_COMPLETE`. 로봇의 계획 스텝이 끝나면 `commanded_steps_finished` 로 종료되고 결과에 `commanded_vs_measured` 가 기록된다.
5. USB 분리 후에는 PC 에서 로봇을 멈출 수 없다. 비상 시 **로봇 전원 스위치**. 로봇 쪽에도 총 시간 상한·초음파 장애물 정지·배터리 하한(기본 7.0 V, 정지 상태에서 측정)이 있다.

로봇 스캔에서 PC 가 하는 일:

- **Yaw 기준:** 버튼을 누른 순간이 아니라 회전 시작 약 2 초 전 화면 (카운트다운 중 선을 빼며 생긴 흔들림 배제).
- **정지 프레임 추적 (`orientation/stepwise.py`):** 걷는 동안(약 1.2 s)의 흔들리고 번진 프레임은 추정하지 않고 Yaw 를 유지한다.
  스텝 사이 정지 프레임만 직전 정지 화면과 비교한다 (ORB + 회전 RANSAC, 원통 투영 위상상관으로 교차 확인·약한 질감 보조).
- 추적이 잠시 실패해도 스캔을 끝내지 않는다 (로봇은 개루프로 계속 돈다). 로봇 계획 시간이 끝나면 `commanded_steps_finished`.
- **자동 녹화:** 로봇 스캔은 항상 `data/recordings/<robot_id>_rotscan_<UTC>` 에 원본 프레임을 저장한다 (`scan_result.json` 의 `recording`).
- `°/step` 은 정지 구간 간 Yaw 변화의 중앙값 (선 분리 시 흔들림 같은 이상값에 강함).
- 한 정지 화면이 매칭되지 않으면 그 화면을 보관했다가 다음 정지 화면과 비교하고, 빠진 스텝은 측정 중앙값으로 메운다
  (`method="bridge"`, `bridged_steps` 로 표시 — 측정값이 아니다).
- **각도 크기 주의:** 보정 파일이 없으면 화각 60° 가정이라 Yaw 크기가 초점거리 오차만큼 틀린다. 실기 22 스텝에서 측정 361° 였지만
  눈으로는 한 바퀴를 못 돌았다 (끝 화면이 시작 화면과 겹치지 않음). 그래서 미보정 로봇 스캔은 **"측정 360°" 로 끝내지 않고**
  시작 방향 화면을 다시 볼 때(루프 폐합)만 완료하며, 그때 `scale = 측정/실제` 와 `implied_hfov_deg` 를 계산해 °/step 을 보정한다.
  **기본 40 스텝 (약 1.5 바퀴)** 으로 일부러 넘겨 돌린다. 360° 이후의 모든 정지 화면을 첫 바퀴의 같은 방향 화면과 비교해
  쌍마다 배율을 구하고 **중앙값**을 쓴다 (`loop_closure.pairs`, `scale_min/max`, `implied_hfov_deg`, `corrected_total_yaw_deg`, `overshoot_deg`).
  미보정 로봇 스캔은 루프 폐합 후에도 끝내지 않고 로봇 계획이 끝날 때까지 쌍을 모은다.

**초음파 거리 지도 (rotscan 0.3.0):** 로봇이 매 스텝 정지 구간 중간에 초음파 거리(`_SONER_DISTANCE`, cm, 3회 중앙값)를 재서 로그에 남긴다.
스캔 후 USB 를 다시 꽂으면 PC 가 로그를 자동으로 가져와(또는 대시보드 `로봇 거리 로그 가져오기`) 같은 시각의 카메라 방위(배율 보정)와 짝지어
`scan_result.json` 의 `range_map` 과 `ranges.jsonl` 에 저장한다. Surrounding Map 에 거리 점·경계선과 그 방향의 카메라 색 부채꼴로 그린다.
서버 재시작 등으로 실시간 짝짓기가 끊겼으면 같은 버튼이 로봇 로그의 실행 태그로 저장된 스캔을 찾아 **녹화를 다시 분석해** 복원한다 (`mapping/range_rebuild.py`).
**방위 기준:** 걸으며 도는 회전에서는 가까운 물체의 시차 때문에 카메라 Yaw 가 크게 부풀 수 있다 (실기 40 스텝: 카메라 707°, 눈으로 360° 미만).
`실제 총 회전` 을 입력하면 방위를 `스텝 번호 × 총각 ÷ 스텝 수` 로 다시 계산한다 (`bearing_mode="uniform_steps"`, 입력값 출처 기록).
**1 바퀴 넘게 돌면 자동:** 같은 방향은 한 바퀴 뒤 같은 초음파 거리를 주므로, `|d(k) − d(k+P)|` 평균이 최소인 P = 한 바퀴 스텝 수 (`turn_period`).
카메라 각도와 무관해 무늬 없는 벽 앞에서도 동작한다. 실기 54 스텝(좁은 공간, 카메라 추적 실패): P = 41.9 스텝 (같은 방향 평균 차 5.0 cm, 다른 이동량 대비 1.7 배 작음)
→ 스텝당 8.6°, 총 464° (≈ 1.3 바퀴). 직전 40 스텝 실험의 "360° 에 약간 못 미침" 관찰과 일치 (40 × 8.6 ≈ 344°).
로봇 로그는 로봇 메모리 한계(한 번에 약 200 항목 repr 시 MemoryError) 때문에 20 항목씩 나눠 읽는다.
제약: 초음파·카메라 방향 일치 가정(미보정), 빔 폭 약 15–30°, 원점 = 스캔 시작 위치(걸으며 도는 동안의 이동 미반영), 3 cm 미만·4 m 이상은 무효 처리.

Docker Desktop(Windows)은 COM 포트를 컨테이너에 넘기지 못하므로 로봇 제어는 호스트 실행에서만 활성화된다 (컨테이너에서는 `사용 불가` 표시).

## 7. 카메라 보정

1. `python -m localization patterns --out data/patterns` 로 체커보드(`chessboard_9x6_inner.png` = 10×7 칸, 내부 코너 9×6)를 만들어
   **100 % 배율**로 인쇄하고 평평한 판(골판지·클립보드)에 붙인 뒤, 칸 한 변을 자로 잰다.
2. 촬영 (권장: 녹화 후 오프라인 보정, 재현 가능):
   `python -m localization calib-capture --cols 9 --rows 6 --seconds 180`
   - 모든 프레임이 `data/recordings/<robot>_calib_<UTC>/` 에 원본 JPEG 로 저장되고, 2 초마다 진행 상황이 출력된다:
     `full-board`(보드 전체 검출 프레임) · `views`(서로 다른 자세) · `cover`(화면 4×3 칸 중 코너가 닿은 비율) · `scale`(보드 크기 범위) · `tilt-bins`(기울기 다양성) · `missing`(아직 비어 있는 칸).
     보드 일부만 보이면 `(only a 5x4 part visible ...)` 가 함께 출력된다.
   - **로봇은 움직이지 않는다. 보드를 움직인다.** 카메라 설정도 바꾸지 않는다 (`/status` 읽기만).
   - GC2145 320×240 의 수평 화각은 약 30–37° 로 좁다 (2.4 cm 칸이 22.5 cm 거리에서 약 58 px, §15.1 참고). 9×6 보드(24 × 16.8 cm) 전체가 보이려면 **약 45–80 cm** 떨어져야 한다.
   - 화면 네 모서리와 가운데에 보드가 각각 오도록, 가까이·멀리, 좌우·상하로 20–40° 기울여서, 자세마다 1 초 정도 멈춘다 (모션 블러 방지).
   - 목표: views ≥ 20, cover ≥ 0.75, tilt-bins ≥ 4, scale 범위 ≥ 0.15. 도달하면 자동 종료.
3. 보정: `python -m localization calibrate --source <calib 녹화 이름> --cols 9 --rows 6 --square-m <실측 m>`
   - `cv2.calibrateCameraExtended`, k3 고정(좁은 렌즈에서 불안정, `--k3` 로 해제). 자세별 재투영 오차가 중앙값의 3 배를 넘는 뷰는 한 번 제외 후 재계산한다.
   - 보고: 전체 RMS 재투영 오차, 자세별 오차, 파라미터 표준편차, 보드 거리·기울기 범위, 화면 커버리지, 합격 판정.
   - **합격 기준** (모두 만족해야 `data/calibrations/<robot_id>.json` 으로 설치): RMS < 1.0 px, 뷰 ≥ 15, 커버리지 ≥ 0.75, 기울기 범위 ≥ 20°, fx 상대 표준편차 < 2 %.
     불합격이면 `<robot_id>_REJECTED.json` 으로만 저장되고 사용되지 않는다 (`--force` 로 강제 가능). 원본/왜곡 보정 비교 이미지 `*_undistort_preview.jpg` 도 저장된다.
4. 결과는 `data/calibrations/<robot_id>.json` 에 저장된다 (`camera_matrix`, `distortion_coefficients`, `image_size`, `rms_reprojection_px`, `report`). 다음 기동부터 자동으로 사용되고, SLAM 실행 시 stella_vslam `Camera` 설정(fx, fy, cx, cy, k1, k2, p1, p2, k3)으로 그대로 들어간다 (`engine_config.yaml` 에 기록).

보정 파일이 없으면 `LOC_ASSUMED_HFOV_DEG`(기본 60°)로 fx 를 **가정**한다. 이 경우 Yaw 크기에 초점거리 오차만큼의 비례 오차가 생기고, 거리 추정은 비활성화된다.
루프 폐합 오차는 가정한 초점거리가 맞는지 점검하는 데 쓸 수 있다.

## 8. 거리 추정 방식과 제약

- **방법 A (ArUco, 구현):** 보정 파일과 `LOC_ARUCO_MARKER_SIZE_M`(인쇄된 검은 사각형 한 변 실측값)이 모두 있을 때 `solvePnP(IPPE_SQUARE)` 로 거리를 계산한다.
  대시보드 Landmark 표에 줄자로 잰 거리를 입력하면 오차가 계산된다.
  - 320×240 에서는 마커가 작게 찍힌다. 합성 시험 결과 10 cm 마커는 0.5–1.5 m 에서 약 3–4% 오차를 보였다. **15–20 cm 마커를 권장**한다.
- **방법 B (지면 평면, 미구현):** 카메라 높이와 Pitch 실측값이 필요하다. 보행 중 Pitch 변동도 고려해야 한다.
- **방법 C (ToF/Depth/LiDAR):** 하드웨어가 없으므로 구현하지 않았다.
- 단안 카메라의 순수 회전 영상에는 시차가 없어서 **마커 외 물체의 거리는 복원할 수 없다.** 해당 관측은 `distance_m = null`, `distance_source = "bearing_only"` 로 남긴다.

## 9. 결과 저장 위치 (`data/`, Git 미추적)

```text
data/
├── recordings/<name>/     meta.json, frames.jsonl, frames/*.jpg  (source_kind: real_camera | synthetic)
├── calibrations/<robot_id>.json
├── outputs/scans/<scan_id>/
│   ├── scan_result.json             ScanResult (synthetic 여부, coverage, loop closure, tracking quality, 제약사항)
│   ├── orientation.jsonl            프레임별 OrientationEstimate
│   ├── landmark_observations.jsonl  프레임별 LandmarkObservation
│   └── panorama.jpg / panorama_raw.jpg
└── patterns/                        인쇄용 마커/체커보드
```

## 10. 데이터 형식과 계약

내부 메시지(`localization.*.v0`)는 스캔 결과 파일에만 기록하고 MQTT 로 발행하지 않는다.

| 메시지 | 주요 필드 |
|---|---|
| CameraFrame | `robot_id`, `frame_id`(`<robot_id>-frame-<seq>`), `receive_timestamp`, `capture_timestamp=null`, `frame_width/height`, `image_source` |
| OrientationEstimate | `estimated_yaw_rad`(wrap), `cumulative_yaw_rad`, `relative_rotation_rad`, `tracking_status`(계약 enum 과 동일), `confidence`, `yaw_reference="scan_start_direction"` |
| LandmarkObservation | `landmark_id`, `bearing_rad`, `distance_m`(nullable), `distance_source`(`aruco_pnp`/`bearing_only`), `confidence` |
| ScanResult | `scan_id`, `start/end_timestamp`, `coverage_percent`, `panorama_path`, `landmark_count`, `tracking_quality`, `synthetic` |

**`RobotPose` 를 아직 발행하지 않는 이유:** 계약상 `RobotPose` 는 공유 지도(`map_id`) 기준 위치·방향이다.
제자리 스캔은 스캔 시작 방향 기준의 상대 Yaw 만 주고, 위치는 측정하지 않는다. 지도 좌표 정렬도 정해지지 않았다.
지금 발행하면 실험 좌표값이 지도 위치처럼 보이게 된다.
**계약 변경 제안 (팀 검토 필요):** `contracts/` 에 `orientation-estimate.v1` / `landmark-observation.v1` 추가, 또는 `RobotPose` 에 `frame: map | local_scan` 필드 추가. `contracts/` 는 이번 작업에서 수정하지 않았다.

## 11. 테스트

```bash
cd services/localization
../../.venv/Scripts/python -m pytest -q tests        # Windows 호스트
docker build --target test services/localization     # 컨테이너 (저장소 루트에서)
```

| 테스트 | 데이터 | 내용 |
|---|---|---|
| `test_rotation.py` | 합성 | Yaw 부호·크기, 30% 이상치 RANSAC, 360° 누적 + 루프 폐합, 끊김 후 재위치추정, 무질감 프레임 → `lost` & Yaw `None` |
| `test_camera_io.py` | 합성 바이트 | MJPEG 분할 청크 파싱, 녹화→재생 왕복(원본 시각 보존), 카메라 미접속 오류 보고 |
| `test_ranging.py` | 합성 | PnP 거리 정확도, 미보정·마커 크기 미설정 시 거리 `null` |
| `test_calibration.py` | 합성 | 체커보드 보정으로 fx 복원 |
| `test_scan.py` | — | 상태머신 전이, 카메라 끊김/추적 실패 → SAFE_STOP, 회전 명령 비활성, coverage |
| `test_engine_api.py` | 합성 | REPLAY → 엔진 → 스캔 결과 파일 end-to-end, HTTP API (경로 조작 차단, LIVE 전용 녹화, 회전 409) |
| `test_robot_scan.py` | 가상 시계 / 합성 | rotscan.py 스텝 순서·장애물·배터리 정지·범위 검증, 로봇 스캔 기준 시점·자동 녹화·추적 실패 시 비중단, REPL 명령 생성 |
| `test_stepwise.py` | 합성 + 실기 녹화(있을 때만) | 흔들림·모션블러 사이 정지 프레임 추적, 실기 16 스텝 녹화 회귀 (`data/` 없으면 skip) |
| `test_slam.py` | 가짜 엔진(같은 TCP 프로토콜) | 녹화 타임스탬프(수신 시각·단조 증가 보정), 엔진 설정·override, TUM 내부 파라미터 축소, Umeyama/ATE, 판정 규칙(실패를 성공으로 표시하지 않음·SUSPECT), Keyframe 기선 비율, 엔진 미접속 실패 보고, 추적 안 된 프레임 포즈 미보간, HTTP API |
| `test_diagnostics.py` | 합성 / 구성 샘플 | 정지 시 키프레임 난립 방지, 되돌아올 때 키프레임 재관측, 같은 특징·다른 Yaw 병합 거부, 초점거리 10 % 오차에서 루프 폐합 보정(raw 보존), 정지 drift 측정, 파노라마 정합 오차 부호·다음 바퀴 중복 제외, 초음파 중복 통합·충돌·미검증 방위 비통합 |

**합성 테스트 통과는 실제 MechDog 의 회전 추정 성능을 뜻하지 않는다.** 실기 검증은 §12 의 측정값만 해당한다.

## 12. 측정 결과 (2026-11-09)

| 구분 | 조건 | 결과 |
|---|---|---|
| 실기 · 카메라 수신 | `probe` 10 s | 320×240, 8.36 fps, 프레임 간격 중앙값 117 ms / p95 167 ms / 최대 259 ms |
| 실기 · LIVE 처리 (호스트) | 대시보드 서버 | 수신 8.24 fps = 처리 8.24 fps, 수신→처리 지연 약 9.5 ms, 드롭 0 |
| 실기 · LIVE 처리 (Docker) | override 사용 | 수신 8.68 fps = 처리 8.68 fps, 지연 약 8.6 ms, 드롭 0 |
| 실기 · 정지 영상 추적 | 로봇 정지, 20 s 녹화 170 프레임 | tracking 169/170 (첫 프레임은 initializing), 인라이어 중앙값 222, 인라이어 비율 0.77, 잔차 0.92 px, Yaw 변동 범위 0.07°, 처리 9.7 ms/프레임 (오프라인 67 fps) |
| 시뮬레이션 · 360° 회전 | 합성 260 프레임, 피치·롤 흔들림 0.6° | Yaw 오차 RMS 0.13°, 최대 0.22°, 루프 폐합 오차 0.17°, 마커 방위 오차 ≤ 0.3° |
| 시뮬레이션 · ArUco | 10 cm 마커, 0.5–1.5 m | 거리 오차 약 3–4% |
| 실기 · 로봇 16 스텝 (1차 구현) | `step 10 mm, angle 25, move 1.2 s, settle 1.2 s`, 녹화 `mechdog-01_rotscan_20261109T034605Z` | 로봇은 16 스텝 완료. 프레임 단위 추정기는 추적 20 %, 누적 56° 에서 끊김 (흔들림·번짐으로 키프레임 사슬 단절) |
| 실기 · 같은 녹화 오프라인 재분석 (정지 프레임 추적) | 위 녹화, 가정 화각 60° | 16 스텝 + 선 분리 흔들림 1회 모두 추적, **스텝당 13.6–20.7°, 중앙값 17.7°**, 누적 약 281° (기준 대비 265°). 각도 크기는 가정 화각 기준 (보정 전) |
| 실기 · 로봇 22 스텝 (정지 프레임 추적 1차) | 같은 파라미터, 녹화 `mechdog-01_rotscan_20261109T035656Z` | LIVE 는 3번째 스텝(ORB 인라이어 24)에서 거부되어 33.9° 에서 멈춤. 수락 조건 완화 + 끊긴 스텝 메우기 후 오프라인 재분석: **21 스텝 측정 + 1 스텝 메움(중앙값 16.0°), 누적 360.8°** |

**아직 검증하지 못한 항목 (12.1 이후에도 유효):** 실제 MechDog 회전 각도의 절대 정확도(보정 전이라 화각 가정 오차가 비례로 들어감, 기준 각도 필요), 정지 프레임 추적의 LIVE 360° 완주, 보행 흔들림 영향, 실제 카메라 보정, 실측 마커 거리 정확도, 반복 구조 환경.

### 12.1 문제 진단과 수정 전/후 비교 (2026-11-09, 저장된 녹화 재분석)

재현: `python -m localization evaluate <recording> [--reference-total-deg ...]`, `python -m localization evaluate-range <scan_id>`.
결과 JSON: `data/outputs/eval/*.json` (Git 미추적). legacy = 수정 전 동작을 그대로 재현하는 프로필.

**진단 (원인)**

| 의심 문제 | 실제 원인 (데이터로 확인) |
|---|---|
| 1. Yaw 불안정 | (a) **정지 상태 노이즈는 작다**: 정지 녹화 σ 0.011°, 로봇 스텝 사이 정지 σ 0.006°. (b) 단, 질감이 약해 인라이어가 40–80 이면 **정지 중에도 매 프레임 키프레임을 새로 만들어** Yaw 가 random walk (특징 120개 조건: 키프레임 170개, 0.89°/min). (c) 보행 진동은 기존 정지 프레임 추적으로 이미 회피 (프레임 단위 추정기는 같은 녹화에서 추적 2 %). (d) **가장 큰 오차는 회전 크기**: 40 스텝 로봇 스캔에서 카메라 707° vs 실제 약 323–344° (**약 2.1 배**). 근거 3가지가 서로 독립: 정지 화면 41장을 이어 봐도 시작 화면(모니터)이 다시 나오지 않음, 54 스텝 녹화에서 같은 모서리가 44.5 스텝 뒤 다시 보임(8.1°/step), 초음파 주기 41.9 스텝(8.6°/step) |
| 1-(d) 원인 | 가정 화각 60° 가 실제보다 넓을 가능성(회전 일관성 자기보정: f ≈ 470–550 px → HFOV 약 32–38°, 조건이 나빠 **추정일 뿐**)과 걸으며 도는 동안의 횡이동 시차(Essential matrix 해가 "회전 20°" / "회전 3° + 횡이동" 으로 갈림 = 회전/이동 모호성). 소나 거리와 스텝 Yaw 의 상관은 없음(R² 0.01). 둘 다 같은 방향(과대)으로 작용하며, **보정·기준 각도 없이 분리 불가** |
| 2. 중복 관측 통합 부족 | 키프레임은 시간 순으로만 추가되고 같은 방향을 다시 봐도 기존 키프레임과 연결하지 않음. 파노라마는 모든 겹침을 무조건 합성 → 707° 스캔에서 2번째 "바퀴" 화면(병·상자·책장)이 1번째(모니터·의자) 위에 겹쳐 그려짐. 특징점 점은 중복 누적(6000개 상한) |
| 3. Loop Closure 보정 없음 | 일반 추정기는 오차를 `closure_error_deg` 로 보고만 함. 로봇 스캔은 배율을 계산하지만 거리 지도 방위에만 쓰고 Yaw·파노라마에는 적용하지 않음. **실기 녹화에는 카메라로 추적 가능한 실제 루프가 없음** (40 스텝은 실제 1바퀴 미만, 54 스텝은 무질감 벽으로 추적 3 %) |
| 4. 초음파 지도 왜곡 | 방위가 2.1 배 과대한 카메라 Yaw 일 때 707° 에 펼쳐져 360° 로 접힘 → 서로 다른 물체가 같은 방위에 겹침. 2° 구간마다 "마지막 바퀴가 덮어씀", 외곽선이 바퀴를 가로질러 연결. 불확실성(빔 폭, 방위 크기, 로봇 이동) 정보 없음. 무효값 6553.5 cm(무반사)와 범위 밖이 구분 없이 버려짐 |
| 5. 내부 파라미터 | `data/calibrations/` 비어 있음 → 모든 실기 결과가 가정 화각 60°. 위 1-(d) 의 배율 오차 후보 |

**수정 전/후 (같은 녹화)**

| 녹화 · 지표 | legacy | improved |
|---|---|---|
| 정지 20 s, ORB 120 (약한 질감 조건) · 키프레임 생성 | 170 | **1** |
| 〃 · 정지 \|drift\| | 0.894 °/min | **0.003 °/min** |
| 〃 · 정지 최대 변동 / σ | 0.368° / 0.102° | 0.111° / 0.020° |
| 정지 20 s, ORB 1000 · 정지 drift / σ | 0.079 °/min / 0.011° | 동일 (문제 없음) |
| 로봇 40 스텝 · 스텝 사이 정지 σ / 최대 변동 (10 s) | 0.006° / 0.084° | 동일 (정지 노이즈는 문제 아님) |
| 〃 · 최종 Yaw (기준 340°, 운영자) | 707.3° (×2.08) | 707.3° — **보정 안 함** (검증된 루프 없음) |
| 〃 · 다음 바퀴 겹침 24회: 일치 / 충돌 / 검증불가 | 14 / 0 / 10 (자기 자신과 섞인 뒤 비교) | 1 / 3 / 20 → **Yaw 크기 검사 `inconsistent`** |
| 〃 · 파노라마에 합성된 미검증 중복 | 24 | **0** (23 제외, 빈 열만 채움) |
| 〃 · 같은 바퀴 정합 오차 중앙값 / p90 | 0.19° / 1.96° | 0.23° / 1.17° |
| 〃 · 파노라마 특징점 | 1560 | 388 (중복 제거) |
| 합성 360° (정답 있음) · 최종 Yaw 오차 | +0.158° | **−0.010°** (보정 0.205° 적용, raw 는 +0.19° 그대로 보존) |
| 〃 · Yaw RMS (보정 Yaw) | 0.146° | 0.102° |
| 〃 · 키프레임 / 재관측 | 51 / 0 | 47 / 3 |
| 합성 · 가정 초점거리 10 % 오차, 실제 369° 회전 (테스트) | 405.2° (+36.2°, 폐합 오차 35.2° 보고만) | **369.2° (+0.2°)**, raw 405.5° 보존 |
| 초음파 54 스텝 (소나 주기 방위, 1.3 바퀴) · 지도 점 | 39 점 (5 점 덮어씀) | **21 장애물** (18 샘플 통합, 충돌 5) |
| 〃 · 다음 바퀴 같은 방향 쌍 거리 일치 | — | 34 / 36 (94 %) |
| 초음파 40 스텝 (운영자 340°) · 지도 점 | 38 점 | 21 장애물 (17 통합, 충돌 12 — 방위 σ 가 커서 같은 방향 판정 범위가 넓음) |

**실기 루프 폐합 (로봇 54 스텝, 녹화 `mechdog-01_rotscan_20261109T074500Z`, 스캔 `scan-20261109T074500496Z-8e02`)** — 사람 실측 없이 로봇 자동 회전(15 s 카운트다운)으로 얻은 첫 실기 루프:

| 지표 | legacy | improved |
|---|---|---|
| 루프 폐합 검출 | 검출 (보고만) | 검출 + **보정 적용** (쌍 2개, 측정/실제 배율 2.094, 범위 2.076–2.111) |
| 최종 Yaw | 850.6° | **405.7°** (54 스텝 ≈ 1.13 바퀴, 약 7.5°/step), raw 850.6° 보존 |
| 루프 배율로 본 화각 | — | 30.8° (가정 60°) — **보정값 아님**, 회전 일관성 자기보정 추정 32–38° 와 같은 방향 |
| 파노라마 같은 바퀴 정합 오차 중앙값 / p90 | 0.12° / 0.92° (850° 를 2.4 번 겹쳐 그림) | 0.21° / 0.45° (보정 Yaw + 초점거리 × 배율로 투영). 보정 Yaw 를 가정 초점거리로 투영하면 9.4° (수정 전 결함, 수정함) |
| 다음 바퀴 겹침 합성 | 38 회 전부 합성 | 10 회 중 미검증 7 회 제외, Yaw 크기 검사 `consistent` |
| 초음파 다음 바퀴 같은 방향 거리 일치 | — | 17 쌍 중 3 쌍. 소나 주기성도 불명확 (최소 평균차 13.6 cm). **걸으며 도는 동안 로봇이 약 15–20 cm 이동한 것으로 판단** (위치 σ 추정 0.15 m 와 일치) → 통합하지 않고 충돌 20 개로 보존 |

이 결과로 2.1 배 Yaw 과대가 실기 루프로 직접 확인됐고, 초점거리 × 배율 투영에서 파노라마가 다시 정합되므로 **가정 화각 오차가 주원인이라는 해석과 일치**한다 (증명은 아님: 체커보드 보정 필요).

해석: 실기에서 **정지 drift 는 원래 작았고** 약한 질감에서의 키프레임 난립만 고쳤다. **회전 크기 오차(약 2 배)는** 실제 1 바퀴를 넘긴 로봇 스캔(위 표)에서만 루프 폐합으로 보정된다. 1 바퀴 미만인 녹화(40 스텝)는 검증 가능한 루프가 없어 보정하지 않는 것이 맞는 동작이다. 대신 그 오차를 이제 탐지해 표시한다 (Yaw 크기 검사 `inconsistent`, 내부 파라미터 `UNVERIFIED`).
루프 폐합 보정은 합성 데이터와 실기 54 스텝 스캔에서 확인했다.

## 13. 향후 확장

1. **실기 회전 검증:** 바닥 각도 눈금 위에서 손으로 90°/180°/360° 회전 → 녹화 → `analyze` 로 추정값과 비교.
2. **회전 명령 연동:** robot-gateway 의 `turn` 명령과 `CommandResult` 가 검증되면 `commanded_stepwise` 모드를 활성화한다 (명령 대비 추정 비교 포함).
3. **이동 기반 VO:** Essential matrix + 스케일 (ArUco / 이동 명령 / 지면 평면).
4. **Visual SLAM:** PoC 완료 (§14). 다음 단계는 §14.8.
5. **위치 오차 개선:** 루프 폐합으로 drift 분배, 번들 조정, IMU 접근 가능 시 융합.
6. **Multi-Robot / Shared World Model:** 공통 ArUco 기준 마커로 `map_id` 정렬 → `RobotPose` 발행 → world-model 연동.

## 14. Visual SLAM PoC (stella_vslam) — 2026-11-09

목표: **실제 SLAM 엔진이 만든** 카메라 궤적·Keyframe·3D Map Point 를 보고 로봇이 환경을 어떻게 인식하는지 확인한다.
초음파 Surrounding Map·파노라마는 SLAM 지도가 아니며 SLAM 화면에 섞지 않는다. 엔진이 내지 않는 값은 만들지 않는다 (추적 안 된 프레임의 포즈는 `null`, 보간 없음).

### 14.1 엔진 선정

| 항목 | ORB-SLAM3 (Monocular) | stella_vslam | 결정 |
|---|---|---|---|
| 유지보수 | 마지막 push 2024-07 | 마지막 push 2026-08 | stella |
| 라이선스 | GPLv3 (팀 서비스 이미지에 GPL 의무) | BSD-2-Clause (`LICENSE`, `LICENSE.original`, `LICENSE.fork`) | stella |
| Viewer | Pangolin (OpenGL/X11). Windows Docker 에서는 X 서버(VcXsrv/WSLg) 필요 | Pangolin / iridescence / SocketViewer (socket.io + protobuf + Node.js) | 둘 다 쓰지 않음 → 브라우저 Viewer 직접 구현 |
| 지도 데이터 접근 | `Atlas` 가 `System` 의 private 멤버. 맵 포인트 전체를 꺼내려면 소스 수정 필요 | 공개 API: `map_publisher::get_keyframes/get_landmarks`, `frame_publisher::get_tracking_state`, keyframe `graph_node::get_loop_edges` | stella |
| 단안 초기화 | 병진 시차 필요 | 병진 시차 필요 (같음) | — |

**SocketViewer 를 쓰지 않은 이유:** socket.io-client-cpp·protobuf 3.6·Node 서버를 추가로 빌드·운영해야 하고, 보여 줄 정보(포즈·Keyframe·Landmark)는 위 공개 API 로 직접 얻을 수 있다.
대신 헤드리스 C++ 서버 `dogistics_slam_server` 가 엔진 값을 JSON 으로 내보내고, 기존 FastAPI 서버가 Canvas 기반 Viewer 로 그린다 (외부 라이브러리 없음 → PC 가 MechDog AP 에 붙어 인터넷이 없어도 동작).

### 14.2 구조

```text
[TUM / MechDog 녹화 / MechDog LIVE MJPEG]                      (localization 컨테이너 또는 호스트 Python)
   slam/frames.py  입력·전처리·타임스탬프 (독립 모듈)
        │ JPEG/PNG 원본 바이트 + 타임스탬프  (TCP, [u32 len][type][payload])
        ▼
slam-engine 컨테이너: dogistics_slam_server ── stella_vslam (monocular, g2o, FBoW ORB vocabulary)
        │ 줄 단위 JSON: frame(상태·pose_wc) / event(lost·relocalized·loop_closure·map_reset) / map(Keyframe·Landmark) / annotated
        ▼
   slam/session.py  실행 상태·판정·결과 저장 ── slam/api.py  /slam/ Viewer, /api/slam/*
                                              └─ slam/adapter.py → 기존 대시보드 "Visual SLAM" 카드 (별도 표시)
```

| 파일 | 내용 |
|---|---|
| `slam_engine/Dockerfile` | Ubuntu 22.04, Eigen 3.3.7, g2o `20230223_git`, stella_vslam `e445b545` (고정), FBoW ORB vocabulary. 런타임 스테이지는 공유 라이브러리가 빠지면 빌드 실패 (`ldd` 검사). 이미지 약 676 MB |
| `slam_engine/src/main.cc` | 연결 1개 = SLAM 세션 1개. `feed_monocular_frame` 반환값(**camera→world**)을 그대로 보냄. Lost→Tracking = `relocalized`, Tracking/Lost→Initializing = `map_reset`, 새 loop edge = `loop_closure` (엔진 그래프 기준) |
| `src/localization/slam/` | `frames.py`(입력), `configs.py`(엔진 YAML), `client.py`(TCP), `session.py`(실행·판정·저장), `evaluation.py`(Sim(3) ATE), `api.py`, `adapter.py`, `viewer/` |
| `compose.slam.yaml` | `slam-engine` 서비스 추가 + `localization` 에 `LOC_SLAM_ENGINE=slam-engine:7100`. 공통 `compose.yaml` 은 수정하지 않음 |

**라이선스 (이미지 안 `/opt/licenses`):** stella_vslam BSD-2-Clause · g2o BSD (단, CSparse 를 쓰는 `csparse_extension` 은 LGPL-2.1+ 이며 공유 라이브러리로 링크. GPL 인 g2o_viewer/apps 는 빌드하지 않음) · FBoW / ORB vocabulary MIT · Eigen MPL-2.0 · OpenCV 4.5 (Ubuntu 패키지) · yaml-cpp MIT.

### 14.3 실행 방법

```bash
# 저장소 루트에서. 첫 빌드는 g2o·stella_vslam 컴파일로 16 스레드 기준 약 10–15 분
docker compose -f compose.yaml -f services/localization/compose.localization.yaml \
               -f services/localization/compose.slam.yaml up -d --build localization slam-engine
# 대시보드 http://localhost:8090/  (Visual SLAM 카드)   ·   SLAM Map Viewer http://localhost:8090/slam/
```

호스트 Python 으로 실행할 때 (엔진만 Docker):

```powershell
docker build -t dogistics/slam-engine:dev services/localization/slam_engine
docker run -d --name dogistics-slam-engine -p 127.0.0.1:7100:7100 dogistics/slam-engine:dev
cd services/localization; $env:PYTHONPATH="src"          # LOC_SLAM_ENGINE 기본값 127.0.0.1:7100
..\..\.venv\Scripts\python -m localization serve           # → http://localhost:8090/slam/
..\..\.venv\Scripts\python -m localization slam-sources    # 사용 가능한 입력
..\..\.venv\Scripts\python -m localization slam-run tum:rgbd_dataset_freiburg1_xyz            # 오프라인 실행 + ATE
..\..\.venv\Scripts\python -m localization slam-run recording:<녹화이름> [--hfov-deg 34]       # MechDog 녹화
..\..\.venv\Scripts\python -m localization slam-run live [--url http://192.168.5.1:81/stream]  # LIVE
..\..\.venv\Scripts\python -m localization slam-derive-tum rgbd_dataset_freiburg1_xyz --scale 0.5 --every 4   # MechDog 유사 축소본
```

공개 데이터셋 준비 (Git 미추적, `data/datasets/`): TUM RGB-D `rgbd_dataset_freiburg1_xyz` (448 MB) 와 루프 검증용 `rgbd_dataset_freiburg3_long_office_household` (1.5 GB, depth 불필요)
를 `https://cvg.cit.tum.de/rgbd/dataset/freiburg{1,3}/<이름>.tgz` 에서 받아 압축을 푼다.
`slam-run --set Section.key=value` 로 stella_vslam 설정을 바꿀 수 있고, 실제로 쓴 설정은 실행마다 `engine_config.yaml` 에 남는다.

**입력·타임스탬프·내부 파라미터 (실행마다 `run.json` 에 기록):**

| 입력 | 타임스탬프 | 내부 파라미터 |
|---|---|---|
| TUM | `rgb.txt` 촬영 시각 | TUM 공개 보정값 (축소본은 fx·fy·cx·cy 비례 축소) |
| MechDog 녹화 / LIVE | **PC 수신 시각** (ESP32 는 촬영 시각을 주지 않음, §3). 같거나 역행하면 1 µs 보정 | `data/calibrations/<robot_id>.json` 이 있으면 보정값, 없으면 **가정 HFOV (기본 60°)** — Viewer 에 경고 표시 |
| LIVE | 최신 프레임만 처리. 엔진이 느리면 이전 프레임은 버리고 `live_dropped_frames` 로 셈 (지연 누적 방지) | 위와 같음 |

320×240 설정: `Preprocessing.min_size 200`, `Feature.num_levels 6`, FAST 12/5 (§14.4 측정 근거). stella_vslam 에는 최대 특징점 수 설정이 없다 (특징점 밀도는 `min_size` 로 정해진다).

### 14.4 검증 결과

모든 수치는 실제 stella_vslam 실행 결과다 (`data/outputs/slam/<run_id>/run.json`). stella_vslam 은 멀티스레드라 **같은 입력도 실행마다 결과가 조금씩 다르다**. 그래서 반복 실행 범위를 적었다.
ATE 는 단안이라 Sim(3)(Umeyama, 스케일 포함) 정렬 후 계산한다. 정렬 배율이 1 이 아니라는 것 자체가 **SLAM 단위가 미터가 아니라는 증거**다 (fr3: 2.32–2.36 m/단위).

**공개 데이터셋 (완료 기준 1)**

| 데이터 | 실행 | 결과 |
|---|---|---|
| TUM fr1_xyz 640×480, 798 프레임 | 3 회 | 3/3 **OK**. 초기화 프레임 6 / 7 / 90, Tracking 709–793 프레임, 지도 리셋 0. Keyframe 20–22, Map Point 1029–1098. **Keyframe ATE 0.76 / 1.03 / 0.88 cm** (GT 경로 7.9 m). Tracking 프레임 엔진 처리 중앙값 6.5 ms (p95 8.4 ms) |
| 〃 프레임 단위(온라인) 궤적 | 3 회 | ATE 2.5–6.4 cm, 최대 약 21 cm. 오차는 처음 약 150 프레임에 몰림: 이 구간 포즈는 초기 지도 스케일로 추정됐고 (구간 배율 1.04 vs 이후 1.52–1.60) 이후 최적화가 스케일을 바꿈. 최종 Keyframe 궤적은 일관됨. **온라인 포즈는 최적화 전 값**이라는 점을 결과 파일에 명시 |
| TUM fr3_long_office_household, 2585 프레임 (책상 한 바퀴) | 2 회 | 2/2 **OK**, 리셋 0. Keyframe 135 / 137, Map Point 4399 / 4461. **Loop Closure 2/2 검출** (frame 2271: KF 8↔153, frame 2278: KF 6↔156). Keyframe ATE **2.11 / 3.08 cm** (GT 경로 20–21 m) |
| fr1_xyz, 400–429 프레임을 검은 화면으로 교체 (렌즈 가림 모의, **변형 데이터**) | 2 회 | 2/2: frame **401 에서 Lost**, 가림이 끝난 frame **431 에서 Relocalization**, 지도 리셋 없음. Keyframe ATE 0.85 / 0.91 cm |
| Docker compose 경로 (localization 컨테이너 → slam-engine) | 1 회 | OK, Keyframe ATE 1.23 cm |

**MechDog 조건 재현 (정답 있는 공개 데이터 축소본): fr1_xyz → 320×240, 4 프레임마다 1 장 (7.5 fps), JPEG q80, 200 프레임.** 파이프라인 자체가 저해상도·저 FPS 에서 동작하는지 확인했다 (설정별 2 회).

| 설정 | 결과 |
|---|---|
| `min_size 400`, FAST 20/7 (처음 설정) | FAILED (초기화 안 됨) / PARTIAL (frame 43 초기화). 다른 시점 1 회는 frame 184 초기화 |
| `min_size 400`, `num_levels 8` | PARTIAL ×2 (frame 184 에서야 초기화) |
| `min_size 200` | OK ×2 (frame 13 / 2), ATE 1.9 / 1.0 cm |
| **`min_size 200`, FAST 12/5 (채택)** | **OK ×2 (frame 2 / 3 초기화), Tracking 198–199/200, ATE 1.3 / 1.2 cm**, Tracking 프레임 엔진 처리 중앙값 4.0 ms |

**MechDog 실기 녹화 (완료 기준 2)** — 보정 파일이 없어 가정 HFOV 60° 와, 루프 배율로 추정한 34° (§12.1, 역시 가정) 두 가지로 실행했다. 결과: `data/outputs/eval/slam_mechdog_final.jsonl`.

| 녹화 (프레임) | 내용 | 60° | 34° |
|---|---|---|---|
| static_005944 (170) | 로봇 정지 | **SUSPECT** (Tracking 154, 기선 비율 0.1 %) | **SUSPECT** (기선 2.4 %) |
| docker_010831 (68) | 정지 (Docker 수신 시험) | SUSPECT (기선 3.5 %, 리셋 2) | FAILED |
| 020130 (14), 080917 (21) | 짧은 녹화 | FAILED | FAILED |
| rotscan_034605 (458), 035656 (539) | 로봇 스텝 회전 | FAILED (잠깐 초기화 후 리셋) | FAILED |
| rotscan_043318 (186), 045734 (1249) | 〃 (무질감 벽 포함) | FAILED (초기화 없음) | FAILED |
| rotscan_044139 (1070) | 〃 | PARTIAL: Tracking 133 (12 %), Lost 76, **리셋 8** | PARTIAL: Tracking 122, 리셋 6 |
| rotscan_074500 (1411) | 〃 1.1 바퀴 | SUSPECT: Tracking 63, Lost 799 | PARTIAL: Tracking 93 (7 %), Lost 796, 리셋 3 |

해석:
- **MechDog 녹화로는 쓸 만한 SLAM 지도가 만들어지지 않았다.** 입력에 병진 이동이 거의 없기 때문으로 판단한다 (정지 녹화와 제자리 회전 스캔뿐). 같은 해상도·FPS 의 공개 데이터 축소본은 2–3 프레임 만에 초기화되므로 해상도·FPS·JPEG 만으로는 설명되지 않는다.
- **정지 영상에서도 엔진은 "Tracking" 을 보고했다** (잡음에 의한 퇴화 초기화). 엔진 상태만으로 성공을 판정하면 안 되므로 `SUSPECT` 판정을 추가했다 (아래 규칙).
- Loop Closure·Relocalization 은 MechDog 녹화에서 한 번도 일어나지 않았다 (공개 데이터에서만 확인).
- 라벨은 실행마다 바뀔 수 있다 (예: docker_010831 은 SUSPECT ↔ FAILED). 결론(실패)은 반복 실행에서 같았다.

**판정 규칙 (`session._outcome`, 엔진이 보고한 상태로만 계산):**
`OK` = 전체 프레임 80 % 이상 + 초기화 후 90 % 이상 Tracking, 지도 리셋 0, 최종 지도 있음, **Keyframe 기선 비율 ≥ 5 %** ·
`SUSPECT` = Tracking 이지만 기선 비율 < 5 % (Keyframe 중심 분포 범위 ÷ 첫 Keyframe 에서 Map Point 까지 거리 중앙값. 퇴화 초기화 의심, 형상 신뢰 불가) ·
`PARTIAL` = 초기화됐지만 기준 미달 · `FAILED` = 초기화 실패 또는 최종 지도 비어 있음.
기준값(80 / 90 / 5 %)은 이번 데이터로 정한 실무 기준이다 (공개 데이터 기선 비율 57–225 %, 정지 영상 0.1–3.5 %).

### 14.5 SLAM Map Viewer (`/slam/`, 완료 기준 3·4)

| 표시 | 출처 |
|---|---|
| Tracking State (Initializing / Tracking / Lost) 배지, Lost 시 빨간 배너 + 마지막 추적 포즈를 회색 점선으로 | `frame_publisher::get_tracking_state`, 마지막으로 포즈가 나온 프레임 |
| 현재 Camera Pose (빨강), Camera Trajectory (초록, 온라인 포즈. 저장된 실행은 최종 Keyframe 궤적) | `feed_monocular_frame` 반환값 |
| Keyframes (파란 frustum) + spanning tree, Loop edge (보라) | `map_publisher::get_keyframes`, `graph_node` |
| 3D Map Points (회색) / 현재 local map 점 (주황) | `map_publisher::get_landmarks` |
| 이벤트: tracking_lost, relocalized, loop_closure, map_reset, initialized | 상태 전이·loop edge 변화 (엔진 기준) |
| 입력 FPS / 처리 FPS / 카메라 수신 FPS / LIVE 드롭 / 엔진 처리 시간 | Python 측 측정, 엔진 `engine_ms` |
| 엔진 프레임 | stella_vslam `frame_publisher::draw_frame` (특징점·지도 점 매칭) |
| 판정, Keyframe 기선 비율, 내부 파라미터 출처(가정이면 경고), 타임스탬프 출처 | `run.json` 과 같은 값 |
| 저장된 실행 목록 → 최종 지도 보기 (`/slam/?run=<run_id>` 링크 가능) | `data/outputs/slam/<run_id>/` |

축 길이·좌표는 항상 "SLAM 단위 (미터 아님)" 로 표시한다. 좌표계는 첫 Keyframe 기준이며 스캔 좌표계·공유 지도와 정렬되지 않았다.
확인 방법: 헤드리스 Edge 로 실행 중 화면을 캡처해 Tracking, Lost (frame 401–430), Relocalization (431), Loop Closure (fr3 저장 실행) 표시를 확인했다.

### 14.6 기존 Dashboard 연동 (완료 기준 5)

- 기존 대시보드(`/`)는 그대로 두고 **Visual SLAM 카드**만 추가했다 (`/api/slam/summary`, `slam/adapter.py`): 엔진 연결, 실행·입력, Tracking State, 판정, SLAM 위치(임의 단위), Keyframe/Map Point, Relocalization/Loop/리셋, FPS, 내부 파라미터 출처.
- 카드 머리에 "자체 회전 추정과 별개", "단안: 임의 스케일(미터 아님)", 좌표계 설명을 항상 표시한다. 3D SLAM 지도는 `/slam/` 에만 그리고 초음파 Surrounding Map 과 섞지 않는다.
- `RobotPose` 로 변환·발행하지 않는다 (`publishes_robot_pose: false`). 구현 상태 표의 `visual_slam` 은 `poc`.

### 14.7 결과 파일 (`data/outputs/slam/<run_id>/`)

`run.json` (입력·타임스탬프·내부 파라미터·상태별 프레임 수·판정·기선 비율·이벤트 수·ATE), `frames.jsonl` (엔진 프레임 메시지 전부), `events.jsonl`,
`map_final.json` (정상 종료 시 최종 지도) 또는 `map_last.json`, `keyframe_trajectory_final.txt` / `frame_trajectory_online.txt` (TUM 형식, SLAM 단위), `engine_config.yaml`.

### 14.8 한계와 다음 단계

- (2단계 갱신: 실제 LIVE 수신은 §15.5 에서 확인됨, 지도 생성은 실패. MechDog 결과의 `--speed 0` 문제와 실시간 재실행 결과는 §15.2–15.3.)
- **검증하지 못한 것 (1단계 당시):** 실제 MechDog 카메라 **LIVE** (작업 중 카메라 AP 에 연결되지 않음). LIVE 코드 경로는 로컬 MJPEG 모의 스트림(축소 공개 데이터, 8 fps)으로만 확인했다: 수신 8.02 fps = 처리 8.0 fps, 드롭 0, OK.
  **병진 이동이 포함된 MechDog 녹화**는 없다 (로봇 이동 제어는 이번 범위 밖). MechDog 카메라 체커보드 보정도 아직 없다.
- 다음 검증 순서 제안: ① §7 체커보드 보정 → ② 로봇을 **손으로 들고** 20–50 cm 옆으로 천천히 옮기며 녹화 (`record --seconds 30`) → `slam-run recording:<이름>` → ③ 성공하면 LIVE.
- 단안 SLAM 의 스케일은 초기화 때 임의로 정해지고 실행마다 다르다. 미터 단위가 필요하면 ArUco 마커(§8) 같은 기준 길이가 필요하다.
- 엔진은 한 번에 세션 하나만 처리한다. 지도 저장/불러오기(stella `save_map_database`)는 아직 연결하지 않았다.
- `docker build --target test services/localization` 은 이번 변경과 **무관한 기존 문제**로 실패한다: `tests/test_robot_scan.py` 가 빌드 컨텍스트 밖의 `firmware/` 를 `parents[3]` 로 찾다가 수집 단계에서 `IndexError`. 이 파일을 뺀 나머지는 같은 이미지에서 49 passed, 2 skipped (녹화 필요 테스트). 호스트에서는 전체 65 passed.

## 15. MechDog 실기 검증 2단계 (2026-11-09/10)

목표: 실제 MechDog 카메라로 SLAM 지도가 만들어질 수 있는 조건을 실험으로 확인한다. 엔진·Viewer 는 그대로 두었고, §14 결과는 보존했다 (기존 `data/outputs/slam/*` 삭제 없음).
로봇 제어·펌웨어·카메라 설정 변경은 하지 않았다 (카메라 `/status` 는 읽기만 함).

### 15.1 카메라 보정 — 완료 (주점은 가정)

- 도구: `calib-capture` (라이브 녹화, 비프 신호, PC 미리보기 `http://127.0.0.1:8091/`), `calibrate` (재투영 오차·표준편차·자세 다양성·짝/홀 절반 반복성·다른 회차 hold-out 오차, 합격 판정, 왜곡 보정 미리보기). 절차는 §7.
- 합성 체커보드 (정답 fx 540, fy 538, 왜곡 포함) 로 도구를 검증했다: fx·fy 3 % 이내, 주점 6 px 이내, RMS < 1 px (`tests/test_slam_experiment.py`).
- 촬영 기록 (GC2145 320×240, 9×6 내부 코너, 칸 2.4 cm, 카메라 설정 변경 없음):

| 회차 | 녹화 | 자세 | 보드 거리 / 기울기 중앙값 | 결과 |
|---|---|---|---|---|
| 0 | (삭제) | 0 | 약 22.5 cm 고정, 보드 일부만 보임 | 사용 불가 |
| 1 | `calib_20261109T220949Z` | 137 | 71–100 cm / 9° (멀고 정면) | fx 660, **불합격**: 짝/홀 절반 fx 차 10.2 %, 주점 차 26.8 px. OpenCV 표준편차(fx 0.6 %)는 이 불안정을 드러내지 못했다 → 반복성 검사 추가 |
| 2 | `calib_20261109T221704Z` | 19 | 44–78 cm / 25° | fx 522, 불합격 (주점 차 23.4 px). 촬영 도구가 15 초 만에 자동 종료됨 → 자동 종료 기본값 해제 |
| 3 | `calib_20261109T221930Z` | 177 (사용 161) | 44–80 cm / 13° (최대 61°), 기울기 17 종 | fx 551, 짝/홀 fx 차 0.96 %, 주점 차 11.6 px (기준 8 px) → 주점 미결정 |

- 주점 판단: 3 회차로 학습하고 다른 회차에 적용한 hold-out 오차는 주점 자유 0.233 / 0.291 px, **영상 중심 고정 0.228 / 0.288 px** (2 / 1 회차). 고정해도 일반화가 나빠지지 않으므로, 이 데이터로는 주점을 중심과 구별할 수 없다고 판단하고 **중심(160, 120)에 고정**했다 (`--fix-principal-point`, 파일 `note` 와 `report.quality.assumptions` 에 "가정"으로 기록).
- **설치된 보정 (`data/calibrations/mechdog-01.json`)**: fx 551.0, fy 555.2 (±1.2), cx 160, cy 120 (가정), k1 −0.122, k2 0.588 (±0.11), p1 0.0047, p2 −0.0061, k3 0 → **수평 화각 32.4°**. RMS 0.50 px (161 뷰), 짝/홀 fx 차 0.8 %, hold-out 중앙값 0.23 px (2 회차) / 0.29 px (1 회차). 합격 기준 8 개 모두 통과.
  명령: `calibrate --source mechdog-01_calib_20261109T221930Z --square-m 0.024 --max-views 300 --fix-principal-point --validate mechdog-01_calib_20261109T221704Z --validate mechdog-01_calib_20261109T220949Z`
- 회차·방법에 따른 fx 범위는 522–551 px (화각 32.2–34.2°). 첫 대략치(약 540 px, 33°)와 일치하고, 처음 기본 가정 60° 는 틀렸다.
- 보정 이후 MechDog SLAM 실행은 이 값을 자동으로 쓴다 (`camera: calibrated`). `--hfov-deg` 를 주면 가정값으로 실행된다.

### 15.2 실험 도구

| 명령 | 내용 |
|---|---|
| `slam-label <녹화> --type A\|B\|C --motion "..."` | 녹화에 실험 유형 기록 (`experiment.json`). A = 정지/제자리 회전, B = 몸체를 손으로 지지하고 병진 이동, C = 실제 보행 |
| `slam-diagnose <source> [--hfov-deg\|--calibration]` | **엔진과 무관한** 입력 진단: 선명도, 밝기, FAST 특징점, 프레임 간격, 정지 프레임, 2-뷰 시차 (`data/outputs/slam_diagnostics/`) |
| `slam-compare <source...> --variant name:hfov=33;Section.key=value --repeats N --speed 1` | 녹화 × 설정 × 반복 일괄 실행, 표 저장 (`data/outputs/slam_experiments/<name>/batch.json, table.md`) |

**2-뷰 시차 진단 (`slam/diagnostics.py`):** 프레임 쌍 (i, i+4/8/16) 마다 ORB 매칭 → RANSAC Essential → 삼각측량을 한다. stella_vslam 초기화 기본값(고정 커밋 `module/initializer.cc`: `parallax_deg_threshold 1.0°`, `min_num_triangulated_pts 50`) 을 그대로 적용해, **두 장으로 초기화할 수 있는 쌍의 비율**(`init_feasible`)을 센다.
- 정지 쌍(특징점 이동 중앙값 < 2 px)은 제외한다. 이 처리가 없으면 정지 녹화에서 잡음 때문에 가짜 "시차 0.2–0.4°" 와 가능 쌍이 나왔다.
- **Essential 분해의 삼각측량 각도는 순수 회전에서 믿을 수 없다.** 합성 순수 회전에서 4.4° 가 나왔다. 그래서 주 지표를 **회전 제거 잔차**로 했다: 매칭된 시선 벡터를 최적의 순수 회전(Kabsch)으로 맞춘 뒤 남는 각도. 합성 데이터 검증 결과 순수 회전 0.09–0.15°, 병진 1.0–2.2°.

**실험 설계 수정 — 재생 속도:** §14 의 MechDog 실행과 첫 비교는 `--speed 0` (엔진이 받는 대로 최대 속도) 이었다. 이 조건에서는 공개 데이터 축소본 fr3 QVGA 도 8/8 PARTIAL 이었고, 같은 지점(frame 72–75, 159–176, 254)에서 Lost 됐다.
같은 데이터를 **실시간(`--speed 1`)** 으로 넣으면 2/2 OK, Lost 0 이었다. 지도 작성 스레드가 Tracking 을 따라오지 못한 결과로 판단한다. 그래서 **아래 MechDog 결과는 모두 실시간 재생**이다 (실제 LIVE 와 같은 조건).

### 15.3 결과 (실측)

**기준 (공개 데이터, 320×240 / 7.5 fps 축소본, 실시간, TUM 공개 내부 파라미터)** — `slam_experiments/stage2_controls_realtime`

| 데이터 | 판정 | 초기화 프레임 | Tracking | Lost / 리셋 | KF / MP | 기선 비율 |
|---|---|---|---|---|---|---|
| fr1_xyz QVGA (200) | OK, OK | 2, 2 | 99 % | 0 / 0 | 17–19 / 731–754 | 0.68 |
| fr3_long_office QVGA (647) | OK, OK | 7, 8 | 99 % | 0 / 0 | 143–144 / 4185–4210 | 2.6 |

**MechDog 유형 A (정지·제자리 회전), 실시간, 가정 HFOV 60° / 33°** — `slam_experiments/stage2_A_realtime`, `stage2_settings_realtime`

| 녹화 (프레임) | 60° | 33° |
|---|---|---|
| static_005944 (170) | SUSPECT (Tracking 95 %, 기선 0.2 %) | SUSPECT (82 %, 기선 2.3 %) |
| docker_010831 (68, 정지) | SUSPECT (기선 0.3 %) | SUSPECT (기선 2.4 %) |
| 020130 (14), 080917 (21) | FAILED (초기화 없음) | FAILED |
| rotscan_034605 (458), 035656 (539) | FAILED (초기화 후 리셋, 최종 지도 없음) | FAILED |
| rotscan_043318 (186), 045734 (1249) | FAILED (초기화 없음) | FAILED |
| rotscan_044139 (1070) | FAILED (리셋 6) | PARTIAL ×2 (Tracking 16–18 %, 리셋 4–8, KF 18–30) |
| rotscan_074500 (1411) | FAILED (리셋 11) | FAILED / PARTIAL (Tracking 6–9 %, 리셋 2–10) |

엔진 처리 속도는 문제가 아니다: 프레임당 0.7–2.7 ms (374–1371 fps 상당), 입력 7.1–9.2 fps.

**추적 설정 변경 (33°, 실시간, rotscan_044139 / 074500)**

| 설정 | 044139 | 074500 |
|---|---|---|
| 기본 (FAST 12/5, min_size 200) | PARTIAL, Tracking 18 %, 리셋 8 | PARTIAL, 6 %, 리셋 2 |
| 초기화 완화 (`parallax_deg_threshold 0.5`, `min_num_triangulated_pts 30`) | PARTIAL, 14 %, 리셋 7 | PARTIAL, 5 %, 리셋 2 |
| 특징점 증가 (FAST 7/3, min_size 120) | PARTIAL, 11 %, 리셋 2 | PARTIAL, 16 %, 리셋 2 |

설정을 바꿔도 Tracking 은 5–18 % 에 머물렀다. 가장 큰 지도(074500, 특징점 증가, KF 29)는 Keyframe 경로가 장면 깊이의 1.1 배인 거의 직선(선형도 0.80)으로 재구성됐다. 제자리 회전에서 카메라 실제 경로는 회전축 오프셋(수 cm)의 원호다. 이 지도의 형상도 믿을 수 없다.

**엔진과 무관한 입력 진단 (gap 8 프레임 ≈ 1 초, 33° 기준; 60° 도 결론 같음)** — `data/outputs/slam_diagnostics/`

| 입력 | 초기화 가능 쌍 | 회전 제거 잔차 (시차) | 쌍당 회전 | 정지 쌍 | 선명도 | FAST 특징점 |
|---|---|---|---|---|---|---|
| fr1_xyz QVGA (기준) | 31 % (gap 4: 41 %) | 1.10° | 10.7° | 4 % | 1013 | 1243 |
| fr3_long_office QVGA (기준) | 58 % (gap 4: 71 %) | 1.01° | 10.9° | 0 % | 848 | 935 |
| MechDog static / docker / 020130 | 0 % | — | 0° | **100 %** | 657–703 | 415–792 |
| MechDog rotscan 034605·035656·043318·044139·074500 | **0–4 %** | **0.19–0.20°** | 0.7–5.6° | 24–51 % | 282–468 | 278–384 |
| MechDog rotscan_045734 | 0 % | — | — | 93 % | **19** | **11** |
| MechDog 080917 (21) | 0 % | — | — | 50 % | **49** | **77** |
| **MechDog B (손 병진, 아래)** | **1 %** | **0.23°** | 3.5° | 0 % | 1698 | 1515 |

**MechDog 유형 B — 몸체를 손으로 지지하고 수평 이동 (`recording:mechdog-01_B_20261109T223401Z`, 40 초, 278 프레임, 6.9 fps, 실측 보정, 실시간)** — `slam_experiments/stage2_B1`

| 실행 | 판정 | 초기화 | Tracking | Lost / 리셋 / Reloc / Loop | KF / MP | 기선 비율 |
|---|---|---|---|---|---|---|
| 1 | **OK** | frame 4 | 99 % | 0 / 0 / 0 / 0 | 43 / 1427 | 1.11 |
| 2 | **OK** | frame 7 | 98 % | 0 / 0 / 0 / 0 | 43 / 1257 | 0.74 |

지도 구조의 일관성 확인 (엔진 상태 외):
- **두 실행의 궤적이 같은 모양이다.** 공통 272 프레임을 Sim(3) 정렬하면 잔차가 궤적 범위의 중앙값 4.8 %, 최대 13.5 % 다 (실행 간 배율 0.586: 단안 스케일이 실행마다 다름).
- **재구성된 이동이 영상 내용과 맞다.** 주축 위치는 frame 87 까지 한쪽으로 이동하고, frame 160 부근에서 출발점으로 돌아온 뒤, 반대쪽으로 더 이동한다 (frame 247 최대). 영상도 책장 → 복귀 → 오른쪽 책상·의자 순서다.
  Keyframe 중심은 거의 한 축(범위 x 0.63–1.06, y 0.04–0.05, z 0.06–0.14 단위)에 놓이고, 처음과 끝 사이 회전은 8–9° 다. 즉 "회전이 작은 수평 이동"으로 재구성됐다.
- **확인하지 못한 것:** 실제 이동 거리를 재지 않았다. 안내(왼쪽 30–50 cm 왕복)보다 이동이 컸을 수 있다 (오른쪽으로 더 이동한 구간). Loop Closure·Relocalization 은 발생하지 않았다 (Lost 가 없었음).
- 영상 기반 회전 비교는 결론을 내지 못했다. 8 프레임 쌍 회전 중앙값이 영상 기반 3.8°, SLAM 1.4–2.0° 이고, 상관계수는 −0.06 / 0.65 다.
  화각 32° 에서는 수평 이동과 요(yaw) 회전이 영상에서 거의 같게 보여, 영상 기반 "회전"이 이동분까지 흡수하기 때문이다.

**MechDog 유형 C — 실제 보행 (`recording:mechdog-01_C_20261109T224503Z`, 40 초, 292 프레임, 7.3 fps, 실측 보정, 실시간)** — `slam_experiments/stage2_C1`
사용자가 로봇 자체 리모컨으로 앞뒤 직진 (이 소프트웨어는 명령하지 않음). 옆걸음은 불가.

| 실행 | 판정 | Tracking | 이벤트 | KF / MP |
|---|---|---|---|---|
| 1 | **PARTIAL** | 23 % | 초기화 85 → 리셋 99 → 초기화 133 → 리셋 145 → 초기화 253 (끝까지 Tracking) | 16 / 363 |
| 2 | **PARTIAL** | 16 % | 초기화 134 → 리셋 138 → 초기화 251 (끝까지 Tracking) | 13 / 332 |

- 영상 내용: 물병·스툴이 있는 곳으로 약 50 cm 이내까지 다가가고, frame 106 이후 시야가 오른쪽으로 크게 돈다 (보행 중 방향이 틀어짐). 사용자 설명은 "앞뒤로 움직였다".
- 프레임 사이 움직임 (ORB 매칭 기준, 연속 프레임):

| 구간 | 특징점 이동 중앙값 / p90 | 매칭 중앙값 / p10 |
|---|---|---|
| C 정지 (1–80, 100–135) | 0 px / 6–9 px | 459–604 / 183–348 |
| **C 보행 (85–100, 135–250)** | **8–15 px / 19–24 px** | **56–199 / 32–73** |
| C 끝 (251–291, Tracking 유지) | 7.7 px / 23.5 px | 248 / 74 |
| B 손 이동 (OK, 전 구간) | 4.1–5.5 px / 8.5–11.2 px | 343–631 / 289–544 |

- 보행 구간은 B 보다 프레임 간 이동이 2–3 배 크고 들쭉날쭉하다 (p90 이 2 배). 매칭은 2–10 배 적다. 프레임 간격(115–134 ms)은 B 와 같다.
- 선명도는 보행 중 낮아지지만 (중앙값 681, 걸을 때 330–420, 정지 750–1300), Tracking 된 프레임(532–617)과 안 된 프레임(505–518)의 차이는 작다. 즉 **흐림 자체보다 "프레임 사이 큰 움직임 + 매칭 감소"** 가 직접 원인으로 보인다.
- 그래도 초기화는 됐다 (보행으로 병진이 생김). 초기화 직후 4–14 프레임 만에 지도가 리셋되는 것이 문제다.

### 15.4 실패 원인 구분 (근거)

1. **시차 부족 — 주원인 (A/B 비교 실험으로 확인).** 카메라·실측 보정·설정·실시간 재생을 같게 하고 움직임만 바꿨다.
   - 정지: SUSPECT (거짓 Tracking, 기선 비율 0.2–2.4 %)
   - 제자리 회전: FAILED / PARTIAL (Tracking 0–18 %, 리셋 1–11)
   - **손으로 수평 이동 (B): OK 2/2** (Tracking 98–99 %, 리셋 0)
   - 결론은 가정 HFOV 60° / 33° / 실측 보정에서 같았다.
   - **정정:** 처음에는 엔진과 무관한 2-뷰 진단(초기화 가능 쌍, 회전 제거 잔차)도 근거로 들었다. 그러나 이 진단은 성공한 B 녹화에도 "시차 부족" (1 %, 0.23°) 을 냈다.
     좁은 화각(32°)에서는 수평 이동이 회전처럼 보이고, 진단은 고정 간격(4–16 프레임) 쌍만 보기 때문이다. 따라서 이 진단은 **이 카메라에서 성공/실패를 예측하지 못하며**, 원인 판단의 근거에서 뺐다 (공개 데이터 기준 비교용으로만 남김).
2. **추적 설정 — 원인 아님 (확인).** 초기화 문턱 완화와 특징점 증가로 바꿔도 Tracking 5–18 %, 리셋 2–8 로 결과가 같았다. 같은 설정으로 같은 해상도·FPS 의 기준 데이터는 99 % OK 다.
3. **영상 품질 — 부분 원인 (확인).**
   - rotscan_045734 (선명도 19, 특징점 11, 정지 쌍 93 %: 무질감 벽이나 어두운 장면)과 080917 (선명도 49, 특징점 77)은 품질만으로도 실패한다.
   - 나머지 녹화의 특징점 수(278–384)는 기준(935–1243)의 1/3 수준이지만 매칭은 쌍당 53–125 개로 초기화 최소량(50)을 넘는다. 이들의 실패는 품질보다 시차로 설명된다.
   - 입력 FPS(7.1–9.2) 와 프레임 간격은 기준 데이터(7.4–7.5)와 같은 수준이다. 실시간 재생에서 저 FPS 자체는 문제가 아니었다.
   - **보행 (C): 주원인.** 보행 진동으로 프레임 간 움직임이 손 이동(B)의 2–3 배가 되고, 매칭이 2–10 배 줄어든다. 그 결과 초기화 직후 4–14 프레임 만에 지도가 리셋된다 (PARTIAL 16–23 %).
     7 fps 에서는 프레임 사이 간격이 약 130 ms 라 진동을 그대로 받는다. 흐림 지표만으로는 성공/실패 프레임이 구분되지 않았다.
4. **카메라 보정 — 원인 아님 (확인).** §14 의 60° 결과는 틀린 초점거리(실측 32.4°)로 실행된 것이다. 그러나 실측 보정값(왜곡 포함)을 넣어도 결과는 같았다 (`slam_experiments/stage2_calibrated_a`, `_b`):
   - rotscan_044139: FAILED, Tracking 7 %, 리셋 7
   - rotscan_074500: FAILED, Tracking 5 %, 리셋 9
   - rotscan_034605: FAILED, Tracking 6 %, 리셋 2
   - static_005944: SUSPECT, 기선 비율 2.3 %
   - 엔진과 무관한 진단: 초기화 가능 쌍 0–3 %, 회전 제거 잔차 0.20–0.21°
5. **실험 조건 (재생 속도) — 수정함.** 최대 속도 재생은 정상 데이터도 실패시켰다 (§15.2). 이후 결과는 모두 실시간이다.

### 15.5 LIVE 검증 (2026-11-09 21:30 UTC, PC 가 MechDog AP 에 연결됨: 192.168.5.2)

| 항목 | 결과 |
|---|---|
| **영상 수신** | **성공.** `http://192.168.5.1:81/stream` 320×240 MJPEG, 15 초 측정 9.3–9.5 fps (간격 중앙값 109 ms, p95 125–140 ms). LIVE SLAM 60 초 동안 555 프레임, 카메라 수신 8.9–9.3 fps = 엔진 처리 8.9–9.3 fps, **드롭 0**, 엔진 0.9 ms/프레임 |
| **SLAM 지도 생성** | **실패 (FAILED).** 555 프레임 모두 Initializing, Keyframe 0. 로봇은 정지 상태였고, 화면은 약 22 cm 앞 체커보드(반복 무늬)만 보였다. 시차가 없으므로 예상된 결과다. 이 경우 엔진이 거짓 Tracking 을 보고하지 않았다 |
| Viewer | `http://localhost:8090/slam/` 에서 FAILED / Initializing, 입력 9.0 / 처리 9.0 fps, 빈 지도가 정상 표시됨 |

**LIVE 2 — 실측 보정 + 손 병진 (유형 B 동작), 2026-11-09 22:41 UTC, `slam-20261109T224145Z-live`**

| 항목 | 결과 |
|---|---|
| **영상 수신** | **성공.** 60 초 동안 421 프레임, 카메라 수신 6.3–7.5 fps = 처리 fps, **드롭 0**, 엔진 4.2 ms/프레임 |
| **SLAM 지도 생성** | **성공 (OK).** frame 14 에서 초기화, 이후 100 % Tracking (전체 97 %), Lost 0, 지도 리셋 0. 최종 Keyframe 38, Map Point 1250, 기선 비율 0.69 |
| 지도 구조 | Keyframe 중심이 한 축에 놓임 (선형도 0.90, 주축 표준편차 0.249 vs 다른 축 0.017 / 0.012 단위). 손으로 한 수평 이동과 맞는 모양이다. 경로 길이는 점 깊이의 2.5 배로, 여러 번 왕복한 것으로 보인다 (실제 이동 거리는 재지 않음) |
| 미확인 | Relocalization / Loop Closure 는 발생하지 않았다 (Lost 없음). 단위는 임의 스케일이다 (미터 아님) |

### 15.6 결론과 다음 단계

**결론:** MechDog 카메라(320×240, 약 7–9 fps, 실측 보정)로도 stella_vslam 지도 생성이 **가능하다**. 조건은 **카메라에 병진 이동이 있고, 프레임 간 움직임이 작을 것** 이다 (손 이동: 녹화 OK 2/2, LIVE OK).
제자리 회전과 정지로는 지도가 생기지 않는다. 실제 보행은 초기화는 되지만 진동 때문에 곧 리셋된다 (PARTIAL).

| 유형 | 결과 (실측 보정, 실시간) |
|---|---|
| A 정지 | SUSPECT (거짓 Tracking) |
| A 제자리 회전 | FAILED / PARTIAL |
| **B 손 병진** | **OK 2/2 (녹화), OK (LIVE)** |
| C 보행 (앞뒤 직진) | PARTIAL 2/2 (Tracking 16–23 %, 리셋 1–2) |

다음 단계 후보 (모두 미검증):
1. **보행을 더 천천히:** 보폭과 속도를 줄이면 프레임 간 움직임이 줄어든다. 같은 장면에서 C 를 다시 녹화하고, 매칭 p10 과 Tracking 률을 비교한다.
2. **보행 중 FPS 를 높이기:** 카메라 설정(해상도·JPEG 품질) 변경이 필요하므로 **사용자 승인 후에만** 한다.
3. **IMU 결합(VIO):** 보행 진동 구간을 보완하는 방법이다. 엔진 변경 범위라 이번 단계에서는 하지 않는다.
4. **Loop Closure·Relocalization:** MechDog 데이터로는 아직 한 번도 확인하지 못했다. B 동작으로 더 길게 왕복하거나, 렌즈를 잠깐 가렸다가 떼는 방법으로 확인할 수 있다.

## 16. 정확성 분석 · 보행 실패 원인 · 3D + 2D 통합 지도 (2026-11-09/10)

기존 녹화와 실행 결과만 사용했다 (추가 로봇 동작 없음). 기존 결과는 보존했다.

### 16.1 좌표계 (`spatial/frames.py`)

| 기호 | 정의 |
|---|---|
| C | 카메라 (OpenCV: x 오른쪽, y 아래, z 전방). stella_vslam 은 T_WC 를 보고 |
| W | SLAM 세계: 현재 지도 epoch 를 초기화한 Keyframe 의 카메라 좌표. **단위 임의** (실행·epoch 마다 다름) |
| B | MechDog 몸체 (x 전방, y 좌측, z 위). R_BC: x_B = z_C, y_B = −x_C, z_B = −y_C |
| U | 초음파 센서 (빔 방향 +x). 몸체 기준 자세 = 외부 파라미터 |
| M | 2D 지도 (`RobotPose` 의 map 평면): 초기화 시 몸체 좌표, heading 은 +x 기준 반시계 |

가정 (API 응답과 화면에 항상 표시한다):
- IMU 가 없어 중력을 모른다. 바닥면은 초기화 시 몸체 x-y 평면(카메라 pitch 0)으로 둔다.
- 외부 파라미터는 **미보정**이다. 카메라·초음파는 몸체 원점에서 전방을 향한다고 둔다. 기존 range map 과 같은 가정이다.
- M 의 단위는 미터 스케일 출처가 있을 때만 m 이다 (`scale_status`). 없으면 "SLAM 단위 (미터 아님)" 로 표시한다.

### 16.2 Type B 정확성 (시작점 기준 정렬)

API `GET /api/spatial/analysis/<run_id>`, 대시보드 "실행 분석" 패널, `python -m localization.slam.report_bc`.
결과 파일: `data/outputs/slam_experiments/stage3_BC_analysis/bc_analysis.json`.

| | B 녹화 (5 회) | B LIVE (1 회) |
|---|---|---|
| 첫 왕복 구간 최대 거리 도달 | frame 79–82 | frame 94 |
| 출발점 복귀 | frame 151–154 | frame 150 |
| **복귀 시 출발점과의 거리** | **구간 최대 거리의 2.7–4.0 %** | **5.9 %** |
| 복귀 시 방향 차 | −2.0 ~ −5.2° | +1.7° |
| 움직임 주축 비율 / 높이 변화 | 98.2–99.8 % / 최대 이동의 6.7–13.8 % | 99.2 % / — |

- 운영자가 정확히 출발점으로 돌아왔다면, 이 값이 누적 오차의 상한이다. 실제 복귀 위치는 재지 않았다.
- 녹화의 마지막 구간은 출발점의 반대쪽으로 더 이동한다. 그래서 끝점 ↔ 시작점 거리(최대 이동의 51–66 %)는 오차가 아니다.
- **미터 환산은 하지 않았다.** 실제 이동 거리를 재지 않았기 때문이다. 거리를 알면 `known_excursion_m` 로 넣는다 (API 파라미터, `return_analysis`). 그러면 m/단위, 경로 길이[m], 복귀 오차[m] 를 계산한다.

### 16.3 Type B vs Type C (같은 기준)

조건: 완료된 실행, 실측 보정, 기본 엔진 설정, 실시간 재생. 판정 규칙은 같다 (`session._outcome`).

| 항목 | B 손 병진 (5 회) | C 보행 (8 회) |
|---|---|---|
| 초기화 성공 (실행 기준) | 5/5 | 8/8 (단, 최종 지도까지 남은 것은 7/8) |
| 첫 초기화 프레임 (중앙값, 범위) | 6 (4–8) | 85 (4–237) |
| 판정 | **OK 4 · PARTIAL 1** | PARTIAL 7 · FAILED 1 |
| Tracking 비율 (중앙값, 범위) | **97.8 % (97.1–98.9)** | **18.2 % (7.2–33.2)** |
| Lost 이벤트 (합계, 실행당 범위) | 0 (0–0) | 6 (0–5) |
| Map reset (합계, 실행당 범위) | 1 (0–1) | 9 (0–3) |
| Map Points (중앙값, 범위) | 1374 (1257–1427) | 313 (0–388) |
| Keyframes (중앙값) | 44 | 13 |

B 의 PARTIAL 1 회는 frame 5 에서 초기화한 직후 지도가 한 번 리셋된 경우다. 이후 97 % 를 추적했다.

### 16.4 Type C PARTIAL 원인 분석 (프레임별)

프레임별 표 (`<run>/analysis/per_frame.json`) 의 항목:
- 엔진 상태, 엔진 특징점 수, 추적 중 Map Point 수
- 선명도 (Laplacian 분산), 밝기
- 이전 프레임과의 ORB 매칭 수, 특징점 이동 (흐름)
- 프레임 간 회전 (요 / 피치 / 롤, 가정 몸체 축). 화각 32° 라 수평 이동 일부가 요(yaw)로 보인다.

| 녹화 전체 | B | C |
|---|---|---|
| 선명도 중앙값 | 1698 | 681 |
| 이전 프레임 매칭 중앙값 | 545 | 317 |
| 프레임 간 회전 p90 | 1.08° | 3.17° |
| **롤 / 피치 p90** | **0.43° / 0.42°** | **2.71° / 1.49°** (6 배 / 3.5 배) |
| 프레임 간격 중앙값 | 140 ms | 130 ms |

- **Tracking 된 프레임과 안 된 프레임의 이미지 지표는 거의 같다** (C, 초기화 이후). 선명도 532 vs 518, 매칭 218 vs 218.
  즉 실패는 그 프레임의 화질만으로 정해지지 않는다. 직전 지도가 얼마나 튼튼한지가 함께 결정한다.
- 지도 리셋 직전 6 프레임은 두 종류였다:
  - (a) **걷기 시작 구간** (frame 99, 2 회): 선명도 283, 매칭 56, 흐름 17.6 px, 요 p90 2.6°. 큰 움직임과 흐림이 겹친다.
  - (b) **거의 정지한 구간** (frame 82 / 138 / 145): 흐름 0.9–2.1 px, 매칭 366–514 로 화질은 좋다. 그러나 추적 Map Point 가 37–125 개뿐인 약한 지도였다.
    보행 중에 초기화된 지도가 Keyframe 13 개 / Map Point 313 개 수준으로 작아서, 작은 교란에도 리셋된다.

**통제 실험** — B 녹화(성공)에 보행 특징을 하나씩만 넣은 파생 녹화. `slam/perturb.py`, 원본은 그대로다.
조건: 실측 보정, 실시간, 각 3 회. 결과: `slam_experiments/stage3_perturb_control_halffps`, `stage3_perturb_shake_blur`.

| 파생 | 프레임 간 흐름 / 롤 p90 / 피치 p90 / 선명도 | 결과 |
|---|---|---|
| control (재인코딩만) | 5.0 px / 0.43° / 0.43° / 1692 | **OK 3/3** |
| blur (5 px 모션 블러) | 5.0 / 0.42 / 0.42 / **207** (C 보다 흐림) | **OK 3/3** (Map Point 906–1008 로 감소) |
| shake (2 Hz 롤·피치, C 수준) | 10.9 / **2.89** / **1.76** / 799 | OK 2/3, PARTIAL 1 (Tracking 41 %) |
| half_fps (3.5 fps: 프레임 간 움직임 2 배) | **9.7** / 0.73 / 0.67 / 1674 | **OK 1/3**, PARTIAL 1, SUSPECT 1 |

**C 추적 설정 실험** (같은 C 녹화, 실측 보정, 실시간) — `slam_experiments/stage3_C_settings`, `stage3_C_morefeat_*`:

| 설정 | 결과 |
|---|---|
| 기본 (FAST 12/5, min_size 200) — 8 회 | PARTIAL 7 · FAILED 1, Tracking 7–33 % (중앙값 18 %), Map Point 0–388 |
| **특징점 증가 (FAST 7/3, min_size 120) — 5 회** | **OK 1 · PARTIAL 4, Tracking 47–91 % (중앙값 55 %)**, Map Point 617–1106 |
| 초기화 강화 (min_num_triangulated_pts 100, parallax 2°) — 2 회 | FAILED 2/2 (초기화 안 됨) |

한계: 실행 수가 적다 (3–8 회). 파생 교란은 한 번에 한 요인만 넣는다. 실제 보행은 여러 요인이 겹치고, 가까운 물체(< 0.5 m)와 전진에 따른 크기 변화도 더해진다.
shake 파생은 영상 회전 보간 때문에 선명도도 함께 떨어졌다 (1692 → 799).

### 16.5 Type C 안정화 우선순위 (근거 순)

1. **특징점 밀도 / 추적 설정** — 가장 효과가 크고, 소프트웨어만으로 바로 가능하다.
   C 기본 Tracking 중앙값 18 % 가 FAST 7/3 + min_size 120 에서 55 % 가 됐고, Map Point 는 약 3 배가 됐다.
   다만 OK 는 1/5 뿐이다. 이것만으로는 부족하다. 같은 설정을 B 와 공개 데이터에서 회귀 확인한 뒤 MechDog 기본값으로 올릴지 정한다.
2. **프레임 사이 움직임 줄이기 (FPS ↑ 또는 보행 속도 ↓)** — 프레임 간 움직임 2 배만으로 B 가 OK 3/3 에서 1/3 으로 떨어졌다. C 보행 구간 흐름은 B 의 2–3 배다.
   FPS 를 높이려면 카메라 설정(해상도·화질)을 바꿔야 하므로 **사용자 승인 후** 진행한다. 보행 속도는 다음 C 재녹화에서 바로 시험할 수 있다.
3. **회전 진동 (롤·피치)** — C 수준 흔들림만으로 3 회 중 1 회 실패했다. 기구적 완충이나 IMU 결합(VIO)은 엔진 범위 밖의 장기 과제다.
4. **초기화 시점** — 보행 중 초기화된 지도가 작아서 정지 구간에서도 리셋됐다. 정지 상태에서 천천히 출발하면 첫 지도를 튼튼하게 만들 수 있다.
   초기화 조건을 엄격하게 하는 것은 해법이 아니다 (FAILED 2/2).
5. **모션 블러** — 이 수준(선명도 207)에서는 단독으로 실패를 만들지 않았다 (OK 3/3). 우선순위가 낮다.

### 16.6 3D + 2D 통합 대시보드 (`/slam/`)

- **왼쪽 3D:** 기존 기능 그대로다 (Map Points, Keyframes, 궤적, 현재 포즈, Loop edge, Tracking 상태, 회전·확대).
- **오른쪽 2D Spatial Map:** Top (X-Y) / Side (X-Z). 레이어가 둘로 분리된다.
  - **Projected SLAM Points:** 엔진 Map Point·Keyframe·Camera / Robot 궤적·현재 포즈를 M 의 바닥면에 투영한 것. SLAM 단위이고, **Occupancy 가 아니다**.
  - **Occupancy Grid:** 실제 거리 관측이 검증 조건(`spatial/ranges.check_pair`)을 통과할 때만 만든다. 조건은 유효 측정값, 추적 중 자세, `scale_status` metric, 시간 짝짓기 허용오차 이내다.
    - log-odds 격자, 5 cm.
    - 초음파 원뿔 역센서 모델 (빔 반각 12.5°, 거리 σ, 자세 σ 로 원뿔과 거리 대역을 넓힘).
    - 원뿔 안 거리보다 가까운 셀은 Free, 측정 거리 근처의 호는 약한 Occupied (한 번의 반사로는 점유를 확정하지 않음).
    - 재관측하면 누적·갱신된다.
    - 반사 없음·무효 측정값은 Free 를 만들지 않는다.
- **동기화:**
  - 같은 실행을 선택하면 3D 와 2D 가 같은 `map_final.json` / `frames.jsonl` 을 쓴다.
  - **Keyframe 슬라이더로 고른 KF 가 3D(노란 프러스텀)·2D(노란 화살표)·타임라인(노란 선)에 동시에 강조된다.**
  - 레이어별 켜기·끄기, 2D 확대·이동, 비교 실행 겹치기를 지원한다. 같은 녹화면 Sim(3) 정렬, 다른 입력이면 시작점·최대 이동 정규화.
  - LIVE / REPLAY 는 1 초마다 같은 엔진 스냅샷으로 갱신되고, 진행 상황(map version, KF, MP, 프레임 수)을 표시한다.
  - 바로가기: `/slam/?run=<id>&cmp=<id>&kf=<KF id>&view=side`, `/slam/?scan=<scan_id>`.
- **API:** `/api/spatial/sources`, `/api/spatial/slam?run=<id|live>`, `/api/spatial/scan/<id>`, `/api/spatial/analysis/<id>`.
- **로컬 계약:** `contracts/range-observation.v1.schema.json` (공용 `contracts/` 는 변경하지 않음).

| 검증 항목 | 결과 |
|---|---|
| 1 기존 3D 지도 표시 | 확인 (저장 실행, REPLAY 실행 중 화면) |
| 2 3D Map Point 의 2D 투영 | 확인 (B: KF 43, MP 1427) |
| 3 두 지도에서 같은 궤적·Keyframe 참조 | 확인. REPLAY 실행 중 3 회 비교에서 map version 3/7/11, KF id 집합, 궤적 길이(50/104/161)가 API 간에 모두 같았다. 저장 실행은 같은 파일을 쓴다 |
| 4 거리 센서 데이터로 Occupancy Grid 갱신 | **부분 확인.** 실제 초음파가 있는 로봇 스캔 4 개로 생성했다 (074500: 관측 53 개, Free 179 / Occupied 170 셀). 그러나 **자세는 SLAM 이 아니다** (카메라 yaw + 위치 고정 가정). **SLAM 자세 + 초음파 결합은 미검증** (동시 기록 데이터 없음, SLAM 은 스케일 미정) |
| 5 스케일 미정 표시 | 확인 (`unscaled`, "SLAM 단위 (미터 아님)", 축척 막대 단위) |
| 6 LIVE / REPLAY 동기화 | REPLAY 확인. **실제 카메라 LIVE 는 이번에 재확인 못 함** (로봇 전원 꺼짐). 같은 실행 객체 경로다 |
| 7 기존 테스트·Viewer 유지 | 테스트 78 passed (신규 `tests/test_spatial.py` 7 개 포함) |

**추가 센서 정보가 필요한 부분 (실제 SLAM 기반 Occupancy Grid 를 만들려면):**
1. SLAM 실행과 **같은 시계**로 기록된 초음파 거리. 현재 펌웨어는 회전 스캔에서만 USB REPL 로그로 남긴다.
2. **미터 스케일:** 이미 아는 이동 거리, ArUco 마커, 초음파 거리와 Map Point 정합 중 하나.
3. 카메라 ↔ 몸체 ↔ 초음파 **외부 파라미터 측정** (위치·각도).
4. 가능하면 IMU (중력 방향, 보행 진동 보상).

**발견하여 고친 버그:** 병렬 실험에서 두 실행이 같은 결과 폴더에 섞여 기록됐다.
원인은 run id 가 초 단위이고, 입력 이름을 40 자로 자르고, 폴더를 확인 후 생성(check-then-create)한 것이다.
폴더를 원자적으로 생성하도록 고쳤고, 입력 이름은 72 자까지 남긴다. 오염된 11 개 실행은 `data/outputs/slam_quarantine/` 로 격리했고 (README.txt 참고), 해당 비교 묶음은 `*_INVALID_run_dir_collision` 으로 표시했다. 이후 다시 실행한 결과만 사용했다.

## 17. 보행 SLAM 안정화 · 지도 재사용 검증 (2026-11-10)

기존 녹화만 사용했다 (로봇 동작·펌웨어·카메라 설정 변경 없음). 새 결과는 `data/outputs/slam_experiments/stage4_*` 에 모았다. 기존 결과는 그대로 두었다.
엔진 서버(`slam_engine/src/main.cc`)는 지도 저장·로드 옵션 때문에 다시 빌드했다. stella_vslam 은 같은 고정 커밋이다.
재빌드 후 회귀 확인: TUM fr1 OK 3/3, fr3 OK 2/2, B default OK 1 · PARTIAL 1, C default SUSPECT 1 · PARTIAL 1. 이전 결과와 같은 양상이다.

### 17.1 특징점 설정 비교 (같은 데이터, 실시간, MechDog 는 실측 보정)

- **qvga_v1** = 이전 기본 (FAST 12/5, min_size 200)
- **qvga_v2** = 특징점 증가 (FAST 7/3, min_size 120)

명령: `python -m localization.slam.settings_compare` → `stage4_settings_compare/` (실행별 id 포함).

| 데이터 | 설정 | 실행 | 판정 | 초기화 (중앙 프레임) | Tracking 중앙 (최소) | Lost | 리셋 | Reloc | MP 중앙 | 엔진 ms 중앙 / p95 / 최대 | 입력 간격 | 입력보다 느린 프레임 | 엔진 메모리 최대 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| TUM fr1 QVGA | v1 | 5 | OK 5 | 5/5 (2) | 99.5 % (99.5) | 0 | 0 | 0 | 754 | 3.8 / 5.3 / 17.9 | 132 ms | 0 | 78 MiB |
| TUM fr1 QVGA | v2 | 3 | OK 3 | 3/3 (3) | 99.0 % (99.0) | 0 | 0 | 0 | 1236 | 6.1 / 8.5 / 17.7 | 132 ms | 0 | 93 MiB |
| TUM fr3 QVGA | v1 | 4 | OK 4 | 4/4 (7.5) | 99.0 % (98.8) | 0 | 0 | 0 | 4198 | 3.3 / 4.3 / 16.9 | 136 ms | 0 | 130 MiB |
| TUM fr3 QVGA | v2 | 2 | OK 2 | 2/2 (8) | 98.9 % (98.8) | 0 | 0 | 0 | 4974 | 4.5 / 6.6 / 19.3 | 136 ms | 0 | 171 MiB |
| MechDog B | v1 | 7 | OK 5 · PARTIAL 2 | 7/7 (6) | 97.8 % (92.1) | 0 | 2 | 0 | 1389 | 3.4 / 4.4 / 18.4 | 140 ms | 0 | 157 MiB |
| MechDog B | v2 | 5 | **OK 5** | 5/5 (6) | 98.2 % (98.2) | 1 | 0 | 0 | 1980 | 5.3 / 7.8 / 20.6 | 140 ms | 0 | 172 MiB |
| MechDog C | v1 | 10 | PARTIAL 8 · SUSPECT 1 · FAILED 1 | 10/10 (85) | 18.2 % (7.2) | 7 | 9 | 4 | 293 | 2.4 / 4.0 / 18.0 | 130 ms | 0 | 158 MiB |
| MechDog C | v2 | 5 | **OK 1 · PARTIAL 4** | 5/5 (26) | **54.8 %** (46.6) | 5 | 3 | 5 | 909 | 4.0 / 6.1 / 21.3 | 130 ms | 0 | (측정 전 실행) |

- 엔진 ms 는 추적 스레드의 프레임당 시간(`feed_monocular_frame`)이다. Local mapping·loop closing 스레드는 따로 돌아서 포함하지 않는다.
- 메모리는 엔진 컨테이너 `docker stats` 2 초 표본의 최대값이다. 측정 구간 안의 실행만 있다.
- **v2 는 모든 데이터에서 v1 보다 나쁘지 않았다.** 처리 시간은 약 1.6 배지만 입력 간격(130–140 ms)보다 느린 프레임은 0 이다. 메모리는 +15–40 MiB 다.
- **적용:** 320×240 이하 영상의 기본 프로필을 qvga_v2 로 바꿨다 (`slam/configs.py`, `QVGA_V1` / `QVGA_V2`).
  640×480 (TUM 원본) 프로필은 검증하지 않아 그대로다. v1 은 `--set Preprocessing.min_size=200 --set Feature.ini_fast_threshold=12 --set Feature.min_fast_threshold=5` 로 재현한다.
  집계는 덮어쓴 설정 목록이 아니라 실행마다 저장된 실제 설정(`engine_config.yaml`)으로 분류한다.
- 한계: 실행 수가 적고 (2–10 회), 장면이 몇 개뿐이다.

### 17.2 Type C 실패의 단계별 원인

명령: `python -m localization.slam.stages <recording>` → `stage4_failure_stages/stages.json`. 대시보드 "실행 분석 · 비교" 에도 표시된다.

| C (실행 합계) | v1 (10 회) | v2 (5 회) |
|---|---|---|
| A 초기화: 카메라가 움직이는데 Initializing 인 프레임 | 971 | **12** |
| B 초기화 직후 실패 (≤ 15 프레임) | 6 | 2 |
| C 유지 중 실패 (> 15 프레임 후) | 6 | 4 |
| D Lost 후: 재위치 / 리셋 / 계속 Lost | 4 / 0 / 3 | **5 / 0 / 0** |
| 지도 리셋 (Lost 없이 바로) | 9 | 3 |

- **정지 상태에서의 "초기화"는 퇴화다 (새로 확인).** C 녹화의 frame 1–40 은 frame 1 대비 이동 0.0 px, 회전 제거 시차 0.003–0.007° 로 완전히 정지해 있다. 누적 이동 기준 움직임 시작은 frame 62 다.
  그런데 엔진은 이 구간에서 "초기화 성공" 을 보고했다: v1 4/10 (frame 4, 7, 18, 53), v2 5/5 (frame 16–40). 정지만으로는 단안 초기화가 되지 않으며, 엔진 상태만으로 판단하면 안 된다.
- **정지 구간을 빼고 넣으면 (`start=50`, 3 회씩):**
  - v1 은 보행 중에 초기화를 거의 못 했다 (frame 246, 253, 실패). 즉 v1 의 이른 초기화는 대부분 정지 구간의 퇴화 초기화였다.
  - v2 는 움직임 직후 frame 56–76 에 초기화했다.
  - 움직임 구간(frame ≥ 60) Tracking 중앙값: v1 전체 20.6 % → v1 skip 11.6 % / v2 전체 51.9 % → **v2 skip 68.7 %** (범위 50–81 vs 39–100).
  - 표본이 작고 범위가 겹친다. 그래서 입력을 자동으로 거르는 기능은 **적용하지 않았고**, 다음 녹화에서 같은 비교를 자동으로 하도록 준비했다 (§17.4).
- **작은 지도: 원인인가 결과인가.**
  - v1 의 초기화 직후 실패는 작은 지도가 **원인**이다. 실패 구간은 초기 Map Point 79.5 로 시작했고 (생존 구간 122.5), 끝나기 직전 영상은 정상이었다 (흐름 3.7 px, 매칭 441, 회전 p90 1.1°).
  - v2 에서는 결과다. 초기 지도가 216 으로 컸는데도 강한 흔들림 직후 끝났다 (흐름 13 px, 회전 p90 5.1°, 롤 4.4°).
  - 결론: 특징점 증가가 "작은 첫 지도" 문제(A·B 단계)를 거의 없앴다. 남은 실패는 **보행 중 큰 프레임 간 움직임·회전(C 단계)** 이다. Lost 뒤에는 v2 에서 5/5 재위치추정했다 (D 단계는 문제 아님).

### 17.3 지도 저장·로드·재위치추정 (stella_vslam map database)

- **엔진:** hello 의 `map_in` / `map_out` (`/maps/<name>`, 컨테이너 볼륨 `data/slam_maps`), `mapping: false` = 위치 추정만 (`disable_mapping_module`).
  - 로드하면 `startup(false)` 로 재위치 모드에서 시작한다. 로드한 지도의 기존 loop edge 는 새 Loop Closure 로 세지 않는다.
  - CLI: `slam-compare ... --variant "x:calib=<file>;map_in=B_full.msg;mapping=false;start=101"`.
- **같은 장소인지 먼저 확인 (엔진과 무관, `python -m localization.slam.overlap <ref> <others...>`):** ORB 매칭 + 기본행렬 RANSAC, inlier ≥ 40.
  - 양성 통제: B 의 복귀 구간 (frame 140–170) 은 B frame 1–100 과 13/15 일치 (inlier 중앙값 281, 대응 frame 5–19).
  - 음성 통제: 체커보드 녹화·합성 데이터 0 %.
  - **C, 회전 스캔 3 개, 정지 녹화 2 개는 B 장면과 0 % 겹친다.** 그래서 서로 다른 녹화 간 재사용은 지금 데이터로 검증할 수 없다.
- **B 안에서 시간 분리 재사용** (frame 1–100 으로 지도 → frame 101–278 재생, 각 2 회):

| 조건 | 결과 |
|---|---|
| 지도 로드 + 위치 추정만 | **frame 101 (첫 프레임) 에서 즉시 재위치**, frame 182 까지 Tracking. frame 183 에서 지도 밖으로 나가 Lost, 이후 계속 Lost (2/2 동일). 겹침 검사(200 이후 비겹침)와 맞음 |
| 지도 로드 + 위치 추정·지도 확장 | **frame 101 에서 즉시 재위치, 178 프레임 100 % Tracking**, KF 14 → 39 (OK 2/2) |
| 지도 없이 새로 시작 (대조) | frame 105 / 108 에 초기화 (4–7 프레임 필요), Tracking 96–98 % |
| **음성:** C + B 전체 지도, 위치 추정만 | 292 프레임 모두 Lost, **재위치 0 회** (가짜 재위치 없음) |

- 재위치 자세의 일관성: 지도를 만든 실행의 frame 100 → 재사용 실행 frame 101 의 위치 차는 0.0067 단위다. 평소 한 프레임 이동(0.0065)과 같아서 튐이 없다.
  두 실행을 이어 붙인 궤적을 B 전체 실행과 Sim(3) 정렬하면 frame > 100 잔차는 범위의 4.7–4.9 % (중앙값) 다. 위치 추정만 한 모드는 8.4 % 다.
- **보행 중 재사용이 Tracking 을 개선하는지는 미검증이다** (같은 공간의 보행 녹화가 없음). 절차는 §17.4.

### 17.4 다음 실기 실험 (준비 완료, 로봇 자동 이동 없음)

`python -m localization.slam.walk_eval <보행 녹화> [--map-recording <같은 경로를 손으로 든 녹화>] --repeats 3` 가 하는 일:
1. **움직임 시작 판정.** 영상만으로 frame 1 대비 누적 이동 ≥ 3 px 인 첫 프레임을 찾는다. 프레임 간 흐름만으로는 느린 이동을 놓치기 때문이다.
2. **세 조건을 같은 데이터로 비교 (실시간).**
   - qvga_v1
   - qvga_v2
   - qvga_v2 를 움직임 시작 직전부터 재생
3. **지도 재사용 비교 (`--map-recording` 을 준 경우).**
   - 먼저 두 녹화의 겹침을 검사한다.
   - 손으로 든 녹화로 지도를 만들어 저장한다.
   - 보행 녹화에 "위치 추정만" 과 "위치 추정 + 지도 확장" 두 조건으로 재사용한다.
4. **보고.** 실행마다 판정, 움직임 시작 이후 Tracking 비율, 실패 단계(A–D) 를 낸다.
   움직임 전 초기화는 `init_before_motion` (퇴화 의심) 으로 센다. 결과는 `walk_eval_<녹화>/report.json, table.md`.

권장 촬영 순서 (같은 장소, 카메라 1–3 m 앞에 질감 있는 물체):
1. **지도용 (B 방식):** 로봇을 손으로 들고, 보행할 경로를 따라 천천히 전진한 뒤 출발점으로 돌아온다 (30–40 초).
2. **저속 보행 (C):** 같은 출발점에서 2–3 초 정지한 뒤, 리모컨으로 천천히 직선 전진한다 (30–40 초). 회전은 하지 않는다.
3. 분석: `walk_eval <C2> --map-recording <B2>`.

### 17.5 대시보드 추가 (`/slam/`)

"실행 분석 · 비교" 패널: 선택 실행(A) 과 비교 실행(B) 을 같은 프레임 축에 그린다.
- 두 실행의 상태 띠와 이벤트 표시 (초기화 / Lost / 재위치 / 리셋 / Loop)
- Keyframe·Map Point 증가 추이
- 엔진 처리 ms 와 입력 간격 (흰 점선)
- 프레임 간 특징점 이동·|롤|+|피치|
- 실행별 처리 시간 요약과 실패 단계(A–D)

API 는 `GET /api/spatial/timeline/<run_id>` 다. 기존 3D·2D 지도와 Keyframe 동기화는 그대로다.

### 17.6 남은 한계

- C 의 OK 는 v2 에서도 1/5 다. 남은 실패는 보행 중 큰 움직임·회전 구간이다. FPS 를 높이려면 카메라 설정을 바꿔야 하고 (승인 필요), 근본 보완(IMU)은 엔진 범위 밖이다.
- 정지 구간을 거른 입력, 보행 중 지도 재사용 효과는 표본이 작거나 데이터가 없어 미검증이다.
- 모든 결과는 녹화 1 개씩 (B·C 각 1 장면) 에서 나왔다. 다른 장면·조명에서 재현은 확인하지 않았다.
- 단위는 계속 SLAM 임의 단위다 (미터 아님).
- 메모리 표본은 일부 실행만 있다.
- 테스트 통과(81) 는 코드 동작 확인이다. 실기 성능 검증과는 별개다.

## 18. Map Validity 분리 · 사전 지도 기반 보행 Localization 평가 준비 (2026-11-10)

> 종합 보고서: [`docs/reports/member-04/2026-11-10-walking-slam-localization.md`](../../docs/reports/member-04/2026-11-10-walking-slam-localization.md)

### 18.1 엔진 Tracking 과 자체 Map Validity 분리 (`slam/validity.py`)

엔진이 "Tracking" 이라고 해도 **지도에 실제 3D 구조가 있을 때만** 그 프레임을 유효로 센다.

| 판정 | 조건 |
|---|---|
| **유효 (valid)** | 엔진 Tracking 이고, 같은 지도 epoch 의 직전 스냅샷이 Keyframe ≥ 3, Map Point ≥ 50, Keyframe 기선 ≥ 장면 깊이의 5 % 를 만족한다. 또는 불러온 지도가 만들 때 같은 검사를 통과했다 (`<지도>.msg.json`) |
| 미검증 (unvalidated) | 엔진은 Tracking 이지만 지도가 아직 위 구조를 보이지 않았다 (예: 정지 중 초기화) |
| 추적 안 됨 | 엔진 Initializing / Lost |

- 판정은 인과적이다. 그 프레임까지의 스냅샷만 사용하므로 LIVE 에서도 같은 판단을 할 수 있다.
- 실험 실행은 스냅샷을 5 프레임마다 받아 `map_history.jsonl` 에 남긴다. 이전 실행에는 이 기록이 없어 "평가 불가" 로 표시한다.
- 지표를 분리했다.
  - **유효 초기화 성공** (첫 유효 프레임까지의 프레임 수)
  - **유효 초기화 이후 Tracking 유지율** (유효 프레임 / 첫 유효 이후 프레임)
  - 비교용 엔진 Tracking 비율
- 기존 C 녹화 실측 (qvga_v2):
  - 엔진 Tracking 은 frame 2 (정지 중) 부터 보고됐다.
  - **유효는 frame 80** (움직임 시작 62 이후) 부터다.
  - 엔진 기준 56.5 % vs 유효 30.5 %, 미검증 Tracking 76 프레임, 유효 초기화 이후 유지율 41.8 %.
  - B 는 frame 6–19 미검증 → frame 20 부터 유효, 유지율 100 %.
- 상태 API 의 `map_validity`, 대시보드 Tracking State 의 "Map Validity (자체 판정)" 줄, 타임라인의 "유효성" 띠 (유효 초록 · 미검증 보라 · 추적 안 됨 회색) 에 표시한다.

### 18.2 B 지도 → 독립 C 녹화 평가 (`python -m localization.slam.walk_eval <C> --map-recording <B> --repeats 3`)

1. **움직임 시작**: 각 녹화에서 frame 1 대비 누적 이동 ≥ 3 px 인 첫 프레임.
2. **같은 장소인지** (엔진과 무관, ORB + 기본행렬 RANSAC ≥ 40 inlier):
   - **출발점**: C 의 첫 프레임들이 B 의 앞부분과 맞는가.
   - **경로**: C 프레임 중 B 장면을 보는 비율, 대응되는 B 프레임 범위, 진행 순서의 순위 상관.
3. **같은 C 녹화로 5 조건 비교** (실시간, 실측 보정, 각 3 회):
   - `v1_baseline`: 이전 기본
   - `v2_morefeat`: 특징점 증가, 현재 기본
   - `v2_skip_still`: 움직임 시작 3 프레임 전부터 입력
   - `map_loc_only`: B 지도 + 위치 추정만
   - `map_loc_and_map`: B 지도 + 지도 확장
   - B 지도는 qvga_v2 로 만들어 저장하고, 유효성 판정을 sidecar 에 남긴다.
4. **재사용 실패 원인 구분** (C 의 모든 프레임):
   - 같은 장면을 보는데 추적 못 함 = **시각적 추적 실패**
   - B 장면을 보지 않음 = **장면 불일치**
   - 그 외: 겹침 안에서 추적 / 겹침 밖에서 추적
   - 재위치 지연 = 첫 재위치 프레임 − C 가 처음 B 장면을 보는 프레임.
5. **일관성**: 지도 확장 모드 궤적 vs 유효한 v2 새 지도 궤적의 Sim(3) 잔차.

### 18.3 적용 가능성 판정 기준 (데이터를 보기 전에 고정, `walk_eval.CRITERIA`)

| 기준 | 내용 |
|---|---|
| 재위치 성공 | `map_loc_only` 가 실행의 2/3 이상에서 재위치 |
| 재위치 지연 | 중앙값 ≤ 15 프레임 (약 2 초), C 가 처음 B 장면을 본 프레임 기준 |
| 겹침 구간 커버리지 | `map_loc_only` 추적 프레임 / B 장면을 보는 C 프레임 ≥ 0.80 (중앙값) |
| 시각적 추적 실패 | ≤ 0.20 (같은 분모) |
| 새 지도보다 나음 | `map_loc_and_map` 유효 비율 ≥ 가장 좋은 새 지도 조건 |
| 자세 일관성 | `map_loc_and_map` vs 유효 v2 새 지도: Sim(3) 잔차 중앙값 ≤ 범위의 10 % |
| 실시간 | 재사용 실행에서 입력보다 느린 프레임 0 |

판정:
- **적용 가능**: 모두 통과.
- **조건부 적용 가능**: 재위치 성공과 커버리지는 통과.
- **적용 불가**.
- C 프레임의 20 % 미만만 B 장면을 보면 **"평가 불가 (장면 불일치)"** 다. 장소가 다르면 재위치 실패는 보행 Localization 에 대해 아무것도 말해 주지 않기 때문이다.

**파이프라인 시험** (장면이 겹치지 않는 기존 B·C, 결과는 `slam_experiments/PIPELINE_TEST_walk_eval_C_with_nonoverlapping_B`, 실험 결과 아님):
- 출발점 불일치, 겹침 0 % 가 나왔고, 재사용 실행 292 프레임은 모두 "장면 불일치" 로 분류됐다.
- 지도 확장 모드도 Lost 상태에서 새 지도를 만들지 않았다. 지도를 불러오면 재위치 모드로 시작하기 때문이다.

### 18.4 첫 실기 시도: B2 지도 + C2 보행 (2026-11-10) — 판정: 평가 불가 (장면 불일치)

**녹화 도구:**
- `record` / `preview` 는 PC 미리보기 `http://127.0.0.1:8091/` 를 띄운다. 표시 내용은 FAST 특징점, 질감 판정 GOOD / FAIR / POOR, REC 다.
- `--reference <녹화>` 를 주면 지금 화면이 그 녹화의 장소와 맞는지("MAP SCENE MATCH" / "NO MATCH") 를 약 1 초마다 표시한다. `overlap.py` 와 같은 검사다.

| 녹화 | 내용 | 결과 |
|---|---|---|
| `B2_20261110T014829Z` (1 차) | 카메라가 가까운 흰 벽·가구 면을 봄 | SLAM 초기화 0, 움직임 시작 검출 불가 (특징점 없음). **지도 불가** — 기록으로만 보존 |
| `B2_20261110T015632Z` | 책장 → 오른쪽 책상·의자 → 출발점 복귀 (손 이동) | 확인 실행 2 회: OK (유효 frame 45 부터, 유효 85 %, 유지 100 %, MP 1731) / SUSPECT (frame 10 정지성 초기화, Map Validity 끝까지 미검증). 왕복 복귀 오차는 구간 최대의 13.7 %. 평가 때 지도 생성: 1 차 PARTIAL → **2 차 OK·유효 (KF 25, MP 1803) 사용** |
| `C2_20261110T021024Z` | 로봇 보행 (리모컨) | 카메라가 바닥 높이에서 회색 스툴·상자를 봄. frame 30–150 은 스툴 천에 근접 / 접촉. 선명도 중앙값 235, 프레임 간 흐름 11.8 px, 롤 p90 2.9° |

**같은 장소 검사 (엔진과 무관):** C2 의 첫 프레임은 B2 의 첫 프레임과 맞지 않았다 (출발점 불일치). C2 프레임 중 B2 장면을 보는 비율은 **0 %** 다 (inlier 중앙값 0, 최대 36 < 40). B2 는 책장 높이에서 책장을, C2 는 바닥 높이에서 스툴을 봤다.

**같은 C2 로 5 조건 × 3 회** (`slam_experiments/walk_eval_mechdog-01_C2_20261110T021024Z/`, 움직임 시작 frame 15 이후 기준):

| 조건 | 유효 초기화 | 유효까지 프레임 (중앙) | 유효 초기화 이후 유지율 (중앙) | 유효 / 엔진 Tracking 비율 | 움직임 전 초기화 | 리셋 | 재위치 |
|---|---|---|---|---|---|---|---|
| v1_baseline | 3/3 | 260 | 0.31 | 0.05 / 0.15 | 0 | 0 | 0 |
| v2_morefeat | 3/3 | 215 | 0.64 | 0.20 / 0.22 | 2 | 4 | 0 |
| v2_skip_still | 2/3 | 213.5 | 0.62 | 0.16 / 0.19 | 0 | 1 | 0 |
| map_loc_only | 0/3 | — | — | 0 / 0 | 0 | 0 | 0 |
| map_loc_and_map | 0/3 | — | — | 0 / 0 | 0 | 0 | 0 |

- 재사용 6 실행의 329 프레임은 모두 **장면 불일치**로 분류됐다. 시각적 추적 실패는 0 이고, 가짜 재위치도 0 이다.
- 따라서 사전 지도 적용성은 **평가 불가**다. 미리 정한 규칙(C 프레임의 20 % 미만이 지도 장면을 보면 판정하지 않음)을 그대로 적용한 결과다.
- 새로 지도를 만드는 조건도 이 C2 에서는 약했다. 유효 비율은 최대 24 % 이고, 유효 초기화는 대부분 frame 215–275 (스툴에서 떨어진 뒤) 에 일어났다.
  처리 시간은 1.6–3.6 ms/프레임이고, 입력보다 느린 프레임은 0 이다.

**다음 시도에서 바꿀 점:**
1. 지도 녹화를 **보행 때와 같은 카메라 높이·방향**으로 한다. 로봇 발을 바닥에 둔 채 밀거나, 그 높이를 유지해서 든다.
2. 출발점 앞에 1.5 m 이상 빈 공간을 둔다. 30 cm 이내로 물체에 다가가면 특징점이 사라진다.
3. 보행 녹화는 `record --reference <지도 녹화>` 로 한다. 미리보기가 "MAP SCENE MATCH" 를 보이는 위치·방향에서 출발한다.

### 18.5 두 번째 실기 시도: B3 지도 + C3 보행 (2026-11-10) — 판정: 적용 불가 (이 데이터)

**녹화:**
- **B3** (`B3_20261110T023958Z`): 손으로 들고 보행 카메라 높이에 맞춤. 미리보기의 C2 출발 화면 일치를 보면서 녹화했다. 상자 → 스툴 → 의자 → 상자 쪽으로 이동.
  지도 생성 3 회 시도가 모두 PARTIAL·유효였다. 사용한 지도는 마지막 시도 (KF 18, MP 343) 로, B2 (MP 1803) 보다 훨씬 작다. 바닥 높이 장면은 스툴 천·상자 면이 많아 질감이 적다.
- **C3** (`C3_20261110T024406Z`): 같은 출발점에서 직진 1 회 (오른쪽으로 쏠림).
  - 움직임 시작은 frame 14 다. 실제 이동은 frame 14–60 (약 6 초, 스툴 옆을 지나 오른쪽으로 꺾임) 뿐이다.
  - frame 63–344 (약 34 초) 는 책상 다리·의자 받침 앞에서 거의 같은 장면이다 (멈춤 또는 제자리걸음). 움직임 있는 프레임은 94/344, 프레임 간 회전 p90 0.7° 다.

**같은 장소 검사 (엔진과 무관):**
- **출발점 일치**: C3 frame 1–13 이 B3 frame 3–11 과 159–172 inlier 로 맞는다.
- C3 프레임 중 B3 장면을 보는 비율은 22.7 % (39/172 표본) 다. frame 14 이후 일치는 대부분 40–53 inlier 로, 기준(40) 에 겨우 걸치는 약한 일치다 (의자 받침을 다른 거리·각도에서 봄).

**같은 C3 로 5 조건 × 3 회** (`slam_experiments/walk_eval_mechdog-01_C3_20261110T024406Z/`, 움직임 시작 frame 14 이후 기준):

| 조건 | 유효 초기화 | 유효 초기화 이후 유지율 | 유효 / 엔진 Tracking | 이벤트 |
|---|---|---|---|---|
| v1_baseline | 0/3 | — | 0 / 0 | 초기화 없음 |
| v2_morefeat | 0/3 | — | 0 / 0.52 | 엔진은 Tracking 이지만 모두 SUSPECT (시차 없음). 움직임 전 초기화 2 회 |
| v2_skip_still | 0/3 | — | 0 / 0 | 2 회 FAILED, 1 회 SUSPECT |
| map_loc_only | 0/3 | — | 0 / 0 | **3/3 frame 1 에서 재위치 (지연 0)** → **3/3 frame 14 (보행 시작) 에서 Lost**, 이후 재위치 없음 |
| map_loc_and_map | 3/3 (frame 14) | 0.02 (중앙) | 0.02 / 0.28 | frame 1 재위치 → frame 20 지도 리셋 → 이후 정지 구간에서 재초기화 (SUSPECT) |

- 재사용 실패 프레임 구분 (`map_loc_only`, 344 프레임): 겹침 안 추적 13 · **시각적 추적 실패 65** · **장면 불일치 266**. 겹침 구간 커버리지는 0.17 이다.
- 미리 정한 기준 결과:
  - 통과: 재위치 성공 (3/3), 지연 (0 프레임), 새 지도보다 나음 (새 지도 조건 유효 0), 실시간
  - **실패**: 겹침 구간 커버리지 0.17 (< 0.80), 시각적 추적 실패 0.83 (> 0.20)
  - 평가 불가: 자세 일관성 (유효한 새 지도 실행이 없음)
  - → **"적용 불가 (이 데이터)"**.

**해석:**
- **확인된 것:**
  - 같은 높이·방향의 출발 화면이면 사전 지도로 즉시 재위치한다 (6/6, frame 1).
  - 장면이 다를 때 가짜 재위치는 없었다 (C2 0/6).
  - 엔진이 정지 영상에서 낸 Tracking 은 Map Validity 가 모두 걸러냈다.
- **실패 지점:** 보행이 시작되는 순간 (frame 14) 추적을 잃고, 이후 같은 장면을 약하게 다시 봐도 재위치하지 못했다.
  원인은 세 가지다.
  - 지도가 작다 (MP 343).
  - 보행 시 로봇이 오른쪽으로 틀어져 지도에 없는 시점·거리(책상 다리 근접)로 갔다.
  - 보행 구간 자체가 약 6 초로 짧았다.
- **이 데이터로는 판단할 수 없는 것:** 보행 경로 전체를 덮는 튼튼한 지도에서 보행 중 추적이 유지되는지는 확인하지 못했다. 이번 C3 는 실제 보행이 6 초뿐이고, 나머지는 거의 정지 장면이다.

### 18.6 세 번째 실기 시도: C4 걷기·멈추기 + B3 / B4 지도 (2026-11-10) — 판정: 조건부 적용 가능 (이 데이터)

**녹화:**
- **C4** (`C4_20261110T043806Z`, 454 프레임, 60 초): B3·C3 출발점에서 리모컨으로 1–2 초 걷고 약 2 초 멈추기를 반복, 직진 1 회 (오른쪽 쏠림).
  움직임 시작 frame 25, 움직임 있는 프레임 72/454 (16 %). 멈춘 시간이 길어 C3 보다 유리한 조건이다.
- **B4** (`B4_20261110T044045Z`, 441 프레임): C4 직후 손으로 들고 **C4 가 실제로 간 경로** (오른쪽 쏠림 포함) 를 보행 카메라 높이로 천천히 따라감.
  작업자 기록: C4 와 완전히 같지는 않지만 비슷한 위치에서 멈춤. 지도 생성 1 회차 OK·유효 (KF 22, MP 1213).

**같은 장소 검사 (엔진과 무관):**

| 지도 | 출발점 일치 | C4 중 지도 장면 비율 | 순서 상관 (C4 vs 지도) |
|---|---|---|---|
| B3 | 5/5 | 30 % | 0.12 |
| B4 | 5/5 | **96 %** | **0.99** |

C4 마지막 프레임들은 B4 frame 293 근처와 72–91 inlier 로 맞는다. 작업자가 말한 "비슷한 위치에서 멈춤" 과 일치한다.

**같은 C4 로 5 조건 × 3 회** (움직임 시작 frame 25 이후 기준, 값은 중앙값). 결과는 `slam_experiments/walk_eval_mechdog-01_C4_20261110T043806Z__map_B3/` 와 `…__map_B4/` 에 있다. 이번부터 결과 폴더 이름에 지도 이름이 붙어 같은 C 의 결과를 덮어쓰지 않는다.

| 조건 | 유효 / 엔진 Tracking (B3) | 유효 / 엔진 Tracking (B4) | 걷는 순간 / 멈춘 순간 유효 (B4) | 리셋 (B4, 3 회 합) |
|---|---|---|---|---|
| v1_baseline | 0.07 / 0.21 | 0.11 / 0.38 | 0.12 / 0.10 | 7 |
| v2_morefeat | 0.55 / 0.57 | 0.90 / 0.97 | 0.75 / 0.94 | 2 |
| v2_skip_still | 0.45 / 0.47 | 0.89 / 0.96 | 0.71 / 0.94 | 3 |
| map_loc_only | 0.26 / 0.26 | **0.98 / 0.98** | **0.92 / 1.00** | 0 |
| map_loc_and_map | 0.98 / 0.98 | **0.99 / 0.99** | **0.94 / 1.00** | 0 |

- 새 지도 조건 (v1, v2, skip_still) 은 B3·B4 와 무관하다. 두 표의 차이는 엔진의 비결정성에서 온다. 지도 조건만 지도에 따라 달라진다.
- 재사용 프레임 구분 (`map_loc_only`):
  - B3: 겹침 안 추적 131 · 시각적 추적 실패 5 · 장면 불일치 315
  - B4: 겹침 안 추적 434 · **시각적 추적 실패 1** · 장면 불일치 7. 겹침 구간 커버리지 0.998.
- 자세 일관성 (`map_loc_and_map` vs 유효한 v2 새 지도 실행, Sim(3)):
  - B3: 잔차 0.107, 공통 프레임 26 개 (기준 0.10 을 약간 넘음, 근거 약함)
  - B4: 잔차 **0.010**, 공통 프레임 약 423 개
- 미리 정한 기준 결과 (B4): 재위치·지연·커버리지·시각적 실패·새 지도보다 나음·자세 일관성 통과, **실시간 실패** → **"조건부 적용 가능"**. B3 는 자세 일관성과 실시간 실패로 같은 판정이다.
- **실시간 실패의 실제 내용:** 모든 실행에서 frame 4 하나다.
  - 녹화에서 frame 3 과 4 가 3.8 ms 간격으로 붙어 들어왔다 (네트워크 몰림). 엔진 처리 5 ms 가 그보다 길었을 뿐이다.
  - 엔진 처리 시간은 최대 21–24 ms 이고, 입력 간격 중앙값은 128 ms 다.
  - 기준은 데이터를 보기 전에 고정했으므로 판정은 그대로 둔다. (B3 평가 때 "B4 녹화와 동시에 돌린 영향일 수 있다" 고 본 가설은 틀렸다. 같은 frame 4 다.)

**해석:**
- **확인된 것 (이 녹화 1 개, 반복 3 회):**
  - 보행 경로를 실제로 덮는 사전 지도 (B4) 가 있으면, 걷기·멈추기 보행 중 사전 지도 위 위치 추적이 걷는 순간 0.92–0.94, 멈춘 순간 1.00 유지됐다. 리셋은 0 회였다.
  - 같은 C4 에서도 지도가 경로를 덮지 못하면 (B3, 30 %) 위치만 찾는 조건이 0.26 으로 떨어진다. 실패 대부분은 장면 불일치다 (315 대 시각적 실패 5).
  - → C3 의 실패 원인 중 큰 부분은 **지도 범위 부족**이었다. 보행 흔들림만의 문제가 아니었다.
- **한계:**
  - 녹화 1 개다.
  - 걷기·멈추기라 실제 움직임 프레임은 16 % 뿐이다. 연속 보행은 아직 검증하지 않았다.
  - B4 는 C4 직후 같은 경로를 따라 찍은 것이다. 시간이 지나 조명·배치가 바뀐 경우는 검증하지 않았다.
  - 위치는 단안 카메라라 스케일이 정해지지 않았다. 미터 정확도는 평가하지 않았다.
  - 이 결과는 녹화 재생 평가다. 로봇에서 실시간으로 돌린 검증이 아니다.

### 18.7 네 번째 실기 시도: C5 계속 걷기 + B4 지도 (2026-11-10) — 판정: 평가 불가 (장면 불일치)

- **C5** (`C5_20261110T055928Z`, 459 프레임): 같은 출발점에서 멈추지 않고 직진 1 회.
  - 움직임 시작은 frame 14 다. 프레임을 직접 보면, 페트병을 지나 frame 32 무렵부터 **끝까지 (약 57 초) 천 표면만 가까이 보는 장면**이다.
  - 움직임 있는 프레임은 26/459 이다. 천 앞에 온 뒤 화면이 거의 변하지 않았다 (로봇이 멈췄는지, 막혀서 제자리걸음했는지는 영상만으로 구분하지 못했다).
  - C4·B4 는 끝까지 페트병이 화면 왼쪽에 남아 있었다. C5 는 더 멀리 또는 더 오른쪽으로 가서 병이 화면에서 빠졌다.
- **같은 장소 검사:** 출발점 일치 5/5. 그러나 걷는 프레임 중 B4 장면을 보는 비율은 **5 %** (frame 1–17 만) 다. frame 33 이후는 15–25 inlier 로 기준 (40) 미만이다.
  → 미리 정한 규칙대로 **"평가 불가 (장면 불일치)"**.
- **참고 (판정 근거 아님):**
  - 지도 구간 안의 짧은 보행 (frame 14–약 30) 에서 `map_loc_only` 는 겹침 구간 22 프레임을 모두 추적했다. 시각적 추적 실패는 0 이었다.
  - 표본이 약 2 초라 계속 보행의 근거로 쓰지 않는다.
  - 새 지도 조건은 v1 0/3, v2 3/3·skip_still 2/3 이 유효 초기화했지만, 천 장면에서 모두 잃었다 (유효 0.01–0.03).
- **미리보기 질감 표시의 한계:** 천 표면은 FAST 코너가 5,000 개가 넘어 "GOOD texture" 로 표시됐다. 천의 미세한 결과 센서 노이즈가 코너로 잡힌 것이다.
  이 장면에서 SLAM 은 추적을 유지하지 못했으므로, 코너 수만으로 질감을 판정하는 표시는 이런 표면을 걸러내지 못한다. 표시 기준은 아직 바꾸지 않았다.

**C5 를 페트병이 보이는 구간까지 잘라 다시 평가** (작업자 요청)
- 잘라낸 녹화: `C5_20261110T055928Z__upto36` (frame 1–36). 원본은 그대로 둔다.
- 자른 위치는 프레임을 눈으로 보고 정했다 (병이 뚜렷이 보이는 마지막 frame 36, frame 38 부터 거의 사라짐). 결과를 본 뒤 정한 사후 구간이라, 미리 정한 평가와 같은 무게로 보지 않는다.
- 구간 특성:
  - 움직임 시작 frame 14. 보행 구간은 frame 14–36 으로, 23 프레임 (약 3 초) 이 모두 움직임 프레임이다.
  - 계속 걷기라 C4 보다 흔들림과 흐림이 크다. 프레임 간 회전 p90 은 2.9° (C4 1.2°), 선명도 중앙값은 477 (C4 1154) 이다.
  - 같은 장소 검사:
    - frame 1–21 은 B4 frame 13–77 과 40 inlier 이상으로 맞는다.
    - frame 23–29 는 16–36 inlier 로 약하게 맞는다.
    - frame 31 이후는 일치하지 않는다. 병이 화면 왼쪽 끝 가까이 지나간다. B4 는 병을 화면 가운데에 두고 접근했다.
- 결과 (각 3 회, 실행마다 같은 패턴):

  | 조건 | 프레임별 추적 (T = Tracking) | 시각적 추적 실패 / 장면 불일치 |
  |---|---|---|
  | map_loc_only | frame 1–29 추적, 30–36 Lost (3/3 동일) | 0 / 7 |
  | map_loc_and_map | frame 1–23 추적 → 리셋, 2/3 은 frame 26 부터 다시 추적 | 0 / 3–13 |
  | v2_morefeat (새 지도) | 유효 초기화 2/3, 보행 구간 유효 0.57 | — |
  | v1_baseline (새 지도) | 유효 / 엔진 Tracking 0.17 / 0.43 | — |

- 미리 정한 기준 결과: 재위치·지연·커버리지·시각적 실패·새 지도보다 나음 통과, 실시간 실패 (frame 4, 입력 간격 3.3 ms 의 몰림), 자세 일관성 평가 불가 (유효한 새 지도 실행 부족) → **"조건부 적용 가능"**.
- **해석:**
  - 지도와 장면이 겹치는 구간에서는 계속 보행 중에도 사전 지도 위치 추적을 잃지 않았다 (시각적 추적 실패 0). 지도 장면이 약하게만 보이는 frame 23–29 까지도 유지했다.
  - Lost 는 지도에 없는 시점 (병을 왼쪽 끝 근접에서 봄) 으로 들어간 frame 30 에서 시작했다.
  - **근거는 약하다.** 계속 보행 표본이 약 3 초 (23 프레임), 녹화 1 개다. 계속 보행에서 수십 초 동안 유지되는지는 여전히 검증하지 않았다.

## 19. Autonomous Exploration · 2D Occupancy Grid PoC — Phase 1–2 (2026-11-10)

> **모든 결과는 시뮬레이션이다.** 실제 로봇은 한 번도 움직이지 않았다. 실제 로봇 모드는 API 에서 거부된다 (§19.5).

### 19.1 Phase 1 — 현재 Repository · 제어 · 센서 확인 (다른 팀원 브랜치는 읽기만 함)

| 경로 | 이동 명령 | 초음파 | 통신 단절 시 정지 | 비상 정지 | 상태 |
|---|---|---|---|---|---|
| **robot-gateway v0.1** (USB 시리얼, `dogistics-mechdog-delivery/sungmin-lee`) | `move <m>` (개루프, 보정표), `turn <rad>` (자이로 적분, 목표 −2°) | `status` 응답의 `sonar` (요청 시, cm 추정, 무효 −1). 펌웨어가 전진 중 **15 cm 미만이면 정지** | **없음** (이동 시간이 끝나야 정지) | `stop` | 바닥 시험 전 (Step 11) |
| **control-timing MQTT** (`feat/control-timing`) | RobotCommand v1 `move` (≤ 1 m), `turn` (자이로, ±1° 자체 측정) | **없음** | heartbeat 1 s, **2 s 끊기면 로봇이 정지** (실측 약 1978 ms) | `all/emergency-stop` 토픽 | 실험 단계, 팀 합의 전 |

- 두 경로 모두 **이동 + 회전 + 초음파 + 통신 단절 정지**를 한꺼번에 제공하지 않는다. 그래서 실제 로봇 어댑터를 만들지 않고 필요한 계약 (§19.5) 만 정리했다.
- 텔레메트리 (`RobotTelemetry`) 를 발행하는 로봇 코드는 없다. `RobotTelemetry` 스키마에는 거리 필드가 없다. 거리는 이 서비스의 로컬 계약 `range-observation.v1` 을 쓴다.
- **팀 실측값 (설정 근거, `explore/config.py` 에 출처 표기):**
  - 크기: 길이 237 mm (카메라 포함), 폭 126 mm, 제자리 회전 지름 289 mm (계산값)
  - 전진: 9.1 cm/s (step 50), 짧은 전진 +4–9 % 초과
  - 이동 중 쏠림: 전진 시 왼쪽으로 4–7 cm / 4 s. **오른쪽 회전 시 몸체가 35° 마다 13–15 cm 밀림**
  - 회전 속도: 왼쪽 11.0 °/s, 오른쪽 10.1 °/s
  - 정지 후: 미끄러짐 최대 5°, 안정까지 0.36–0.56 s
- **좌표·단위:** 지도 M = RobotPose 평면 (x 앞, y 왼쪽, heading 반시계). **단안 SLAM 은 스케일이 정해지지 않았다.** 미터 단위 자율 이동은 ArUco 또는 실측 거리로 스케일을 보정하기 전까지 허용하지 않는다 (gate 가 `scale_status != metric` 이면 이동 거부).

### 19.2 구현 (`src/localization/explore/`)

| 파일 | 내용 |
|---|---|
| `config.py` | 로봇·센서·안전 파라미터. 각 값에 출처 (measured / derived / assumed) 표기 |
| `map.py` | 탐색 Occupancy Grid. **초음파 관측과 로봇 몸체 자리만** 반영한다 (3D SLAM 점은 넣지 않음). 원시 관측과 타임스탬프를 모두 보존하고, 포즈 보정 (Loop Closure / 재위치) 후 `rebuild()` 로 수정된 포즈로 다시 쌓는다 |
| `frontier.py` | Yamauchi Frontier 검출 (Free 와 Unknown 의 경계, 8-연결 묶음, 0.5 m 타일로 분할), 경로 탐색 (Dijkstra), 목표 점수 = 정보 획득량 − 거리 − 위험 × 위치 신뢰도 |
| `controller.py` | 상태 기계: Observe (회전 스윕) → Select Frontier → Turn → 거리 확인 → Move Short → Stop → Relocalize → Update Map. **한 tick 에 로봇 동작 하나** |
| `robot.py` | 로봇 인터페이스, Mock 어댑터, RobotCommand v1 Dry-run 기록 (아무것도 보내지 않음) |
| `sim.py` | 시뮬레이션: 방·박스, MechDog 실측 오차 (초과 이동, 왼쪽 쏠림, 오른쪽 회전 밀림, 정지 미끄러짐), 초음파 원뿔 (스치는 면은 반사 없음, 드롭아웃, NO_ECHO), SLAM 유사 포즈 (병진 후 초기화, 드리프트, 근접 시 Lost, 재위치·Loop Closure 보정) |
| `evaluate.py` | 시뮬레이션 평가: `python -m localization.explore.evaluate --seeds 5 --out <dir>` |
| `api.py` + `viewer/explore.js` | `/slam/` 대시보드의 "Autonomous Exploration" 영역 (시뮬레이션 전용) |

**지도 규칙:**
- 무효·NO_ECHO 관측은 빈 공간을 만들지 않는다.
- 빈 공간은 원뿔 가운데 ±6.25° 와 센서 0.2 m 이내에서만 표시한다. 스치는 벽은 반사가 없을 수 있기 때문이다.
- 빈 공간 선분은 이미 점유로 판정된 셀에서 끊는다. 점유 증거 (+1.5) 가 빈 공간 한 번 (−0.9) 보다 크다.
- 제자리 360° 회전 뒤에는 몸체가 쓸고 지나간 원 (반지름 0.145 m) 을 빈 공간으로 표시한다.

**이동 규칙:**
- 지나가는 셀: 반지름 0.093 m (폭/2 + 3 cm) 안이 모두 **관측된** 빈 공간이어야 한다. Unknown 은 장애물로 취급한다.
- 멈추고 회전하는 셀 (목표·스텝 끝): 반지름 0.175 m (회전 반지름 + 3 cm) 안이 모두 관측된 빈 공간이어야 한다.
- 오른쪽 회전은 15° 이하만 한다. 그보다 크면 왼쪽으로 돌아간다 (오른쪽 회전 밀림 실측).
- 전진량은 다음 중 작은 값이다:
  - 경로 거리 / 최대 0.10 m
  - (전방 거리 − 2σ − 안전 여유 0.10 m − 1 cm) / 1.09 (실측 초과 9 %)
- 전방 거리가 NO_ECHO 또는 무효이면 전진하지 않는다.

**이동 거부 (gate):**
- ARM / START 없음, 일시정지, E-STOP 래치
- 통신 끊김 또는 오래됨
- 포즈가 tracking 이 아님, Map Validity 아님, 스케일이 metric 이 아님
- 위치·방향 불확실성 초과

불확실성만 넘었으면 이전 스윕 위치로 돌아가는 "re-anchor" 를 한다 (2 배 한도 안에서). Lost 이면 즉시 정지하고 재위치를 기다린다. 제자리 회복 회전은 별도 승인이 필요하며 기본 꺼짐이다.

**종료 판정:**
- `completed`: 관측된 지도에 Frontier 없음
- `completed_candidate`: 남은 Frontier 가 이미 그 자리에서 관측됐거나, 실패 반복, 격자 경계
- `blocked`: 도달 불가 Frontier 가 남음
- `failed`: 재위치 실패, 안전 거부 지속, 충돌 (시뮬레이션) 등

어떤 경우에도 관측하지 못한 공간을 "탐색 완료" 로 칠하지 않는다. `completed` 는 "관측된 지도 안에 Frontier 가 없다" 는 뜻이다.

### 19.3 Phase 2 결과 — 시뮬레이션 8 공간 × seed 5 = 40 회 (`data/outputs/explore_sim/eval_20261110/`)

| 공간 | 종료 상태 | 충돌 | 커버리지 중앙 (최소) | 벽 셀을 Free 로 (최대) | 회전 중심–벽 최소 거리 |
|---|---|---|---|---|---|
| empty_1x2 (P0-2 실험장 1×2 m) | completed_candidate 3, failed 2 | 0 | 0.89 (0.87) | 46 | 0.259 m |
| boxes_2x2 | blocked 2, failed 3 | 0 | 0.81 (0.72) | 32 | 0.158 m |
| l_shape (폭 0.8 m) | completed_candidate 2, failed 3 | 0 | 0.74 (0.59) | 51 | 0.137 m |
| closed_room_inside (닫힌 상자) | completed_candidate 4, failed 1 | 0 | 0.70 (0.62) | 38 | 0.170 m |
| narrow_gap (18 cm 틈) | completed 2, completed_candidate 3 | 0 | 0.42 (0.41) | 0 | 0.324 m |
| random_0–2 (처음 보는 배치) | blocked 9, failed 5, completed_candidate 1 | **1** | 0.62–0.79 | 49 | **0.124 m** |

- **합계:** 40 회 중 completed 2, completed_candidate 13, blocked 11, failed 14, **충돌 1 회**.
- failed 원인: 재위치 실패 6, re-anchor 경로 없음 4, 불확실성 지속 3, 충돌 1.
- **커버리지:** 시작점과 이어진 실제 빈 공간 중 관측한 비율.
- **지도 정확도 (40 회 중앙):** 벽 재현율 0.89, 점유 정밀도 0.88. 벽 셀을 Free 로 표시한 셀은 중앙 15.5 개다.
- **같은 장소를 다시 관측했을 때:** 판정된 셀이 Free ↔ Occupied 로 뒤집힌 수는 중앙 1–38 개다. 포즈 보정 후 지도 재구성은 총 422 회 실행됐다.
- **narrow_gap:** 틈 너머 공간은 진입하지 않았다 (커버리지 0.42 = 앞쪽 절반). 닫힌 상자 내부를 Free 로 표시한 셀은 0 이다.

**개발 중 시뮬레이션이 드러낸 문제와 대응 (모두 결과를 본 뒤의 변경이다):**
1. 원뿔 전체를 빈 공간으로 쓰면 스치는 벽 너머까지 Free 가 됐다 → 가운데 쐐기만 사용, 점유 셀에서 끊기.
2. 30° 스윕은 빈 공간 사이에 틈이 남았다 → 10° 스윕 + 측정 방향 기준 빈틈 채우기 (실측 10° 회전 9.2–9.7°).
3. 몸체 반폭으로 장애물을 부풀리면 제자리 회전 중 코가 벽에 닿았다 → 회전 셀은 회전 반지름 기준으로 바꿈.
4. 오른쪽 88° 회전에서 실측 밀림 (약 35 cm) 이 벽 충돌을 일으켰다 → 오른쪽 회전은 15° 이하로 제한.
5. 원뿔 근거리 전체를 Free 로 한 범위 (0.35 m) 가 평행한 벽을 지웠다 → 0.20 m 로 줄임.

**남은 근본 문제:**
- 단일 전방 초음파는 **빔과 평행한 벽과 박스 모서리를 보지 못한다.**
- 그래서 벽 셀이 Free 로 남는다 (최대 51 셀). 이것이 남은 충돌 1 회 (박스 모서리에서 90° 회전) 와 벽 3–5 cm 앞 Lost 의 원인이다.
- 시뮬레이션에서도 충돌 0 을 보장하지 못했다. 따라서 **실제 자율 이동은 아직 안전하지 않다.**

### 19.4 대시보드 (`/slam/`, "Autonomous Exploration")

- 공간·seed 를 선택한다. 버튼은 새 세션, ARM, START, PAUSE, STOP, EMERGENCY STOP 이다.
- 상태 표: Exploration State, 현재 명령, Mapping Progress, Tracking, Localization Confidence, Sensor Distance, Scale, 이동 보류 사유.
- 지도 레이어:
  - Free / Occupied / Unknown
  - 정지·회전 가능 영역
  - Frontier (후보 / 제외)
  - 선택 목표, Planned Path
  - 추정 궤적과 로봇 외곽
  - 마지막 초음파 원뿔
  - 시뮬레이션 정답 벽·실제 위치
- 실제 로봇 모드 요청은 403 으로 거부한다.
- 시뮬레이션 동안 3D SLAM 지도는 갱신되지 않는다.
- 브라우저 확인: 확장 프로그램 연결이 안 되어 화면을 직접 보지 못했다. API 와 JS 문법만 확인했다.

### 19.5 실제 로봇 어댑터에 필요한 계약 (미구현)

`turn(angle_rad)`, `forward(distance_m)` 는 끝날 때까지 블록하고 최종 상태 (completed / failed:safety_stop / robot_unreachable / emergency_stop) 를 돌려줘야 한다. 그 외 필요한 것:
- `stop()`
- `read_range()`: 정지 상태 중앙값 3 회, 타임스탬프, NO_ECHO 구분
- `health()`: 링크 나이, 로봇 E-STOP, 배터리
- **로봇 쪽 통신 단절 정지** (heartbeat)
- 펌웨어 전방 15 cm 안전 정지
- 명령 TTL 검사

현재 팀 코드에서 결합할 수 있는 조합:
- MQTT 경로 (heartbeat · 비상정지 · 자이로 회전) + 초음파 값 발행 추가
- 또는 gateway (초음파 · 15 cm 정지) + 링크 감시 추가

어느 쪽이든 **다른 팀원 모듈 변경이 필요하므로 팀 합의 사항**이다. 이 서비스는 수정하지 않았다.

### 19.6 실제 자율 이동 전 안전 체크리스트

| # | 항목 | 상태 |
|---|---|---|
| 1 | 로봇 제어 경로 확정 (gateway vs MQTT) + 통신 단절 시 로봇 자체 정지 실측 | MQTT heartbeat 정지 실측 1978 ms. gateway 는 없음. **미확정** |
| 2 | 하드웨어 비상 정지 (전원 스위치 위치·접근성), PC 대시보드 E-STOP → 로봇 정지 시간 실측 | 대시보드 E-STOP 은 시뮬레이션만. **실기 미측정** |
| 3 | 초음파 거리 단위·오차 (자로 측정), 빔 폭, 장착 위치·방향 | **미측정** (빔 폭 25° 는 가정) |
| 4 | 초음파 측정 시각과 SLAM 포즈 시각 동기화 | **미검증** |
| 5 | 카메라·초음파의 몸체 대비 위치 (외부 파라미터) | **가정** (코 0.12 m, 정면) |
| 6 | 미터 스케일: ArUco 또는 실측 거리로 SLAM 스케일 보정, 재현성 | **미구현** — 이 단계 전에는 gate 가 이동을 거부한다 |
| 7 | 단일 전진 (2–10 cm)·정지, 10° / 30° 회전을 바닥에서 사용자 승인 후 측정 (Phase 4) | **미실시** |
| 8 | 평행한 벽·모서리 미검출 대책 (낮은 속도, 범퍼·접촉 감지, 추가 센서, 실험장 벽 재질) | **미해결** — 시뮬레이션 충돌 1 회 |
| 9 | 걷는 중 Tracking Lost → 정지 → 재위치 동작을 실기에서 확인 | **미검증** (녹화 기반 평가만 있음) |
| 10 | 실험 구역: 장애물 없는 제한 구역, 경계 표시, 사람 대기, 배터리 7 V 이상 | 실험 시 확인 |

### 19.7 다음 단계 제안

- **Phase 3:**
  - 정지한 로봇에서 초음파 단위·빔 폭 측정 (자, 박스 위치 변경)
  - 초음파와 카메라 시각 동기화 방법 결정
  - ArUco 기반 스케일 보정 구현
  - 모두 로봇 이동 없이 할 수 있다.
- **Phase 4 (사용자 승인 후):** 단일 2 cm / 5 cm 전진, 10° 회전. 측정값으로 `config.py` 의 가정값을 교체한다.
- 시뮬레이션 개선: 모서리·평행 벽 미검출을 줄이는 관측 전략 (벽을 수직으로 바라보는 추가 관측), 충돌 0 회가 될 때까지 Phase 5 로 넘어가지 않는다.

## 20. Part B 내비게이션 기반 — 도면·지도·Localization 인터페이스 (2026-11-17)

상세: [`docs/reports/member-04/2026-11-17-part-b-map-localization-interface.md`](../../docs/reports/member-04/2026-11-17-part-b-map-localization-interface.md)

| 파일 (`src/localization/nav/`) | 내용 |
|---|---|
| `frames.py` | 좌표계 `map` (도면, 왼쪽 아래 원점, m) / `slam` (= §16.1 "M") / `robot_base` / `camera`, `Sim2` (slam→map, 스케일 없으면 위치 변환 거부), `DrawingFrame` (캔버스 px·cm → map) |
| `blueprint.py` | `site-blueprint.v1` 파싱·검증 (오류 모아서 보고), 좌표계 정규화, 버전·좌표계 해시 |
| `grid.py` | 5 cm Occupancy Grid: 장애물·keep_out·동적 장애물, 로봇 크기 팽창, 저장·불러오기 일관성 검사, PNG, `plan()` (도달 가능 여부) |
| `localization.py` | 로봇별 상태 `unlocalized / assumed_initial / localized / degraded / stale / lost / map_mismatch`. 지어낸 위치 없음 |
| `service.py` | `NavigationFoundation` — `load_blueprint`, `build_occupancy_map`, `get_robot_pose`, `update_robot_pose`, `get_localization_status`, `publish_robot_pose`, `update_obstacles`, `check_navigation` |
| `messages.py`, `mqtt_node.py` | 브리지 형식 토픽 (`dogistics/site/blueprint`, `dogistics/robots/{id}/pose`, `.../nav/request|status`), 루프백 브로커 (테스트 전용), paho 연결 |
| `fleet.py` + `config/fleet/` | 공통 템플릿 / 로봇별 식별·보정 분리, 식별자·비밀번호 복사와 안전 키 덮어쓰기 거부 |
| `mapf.py` | MAPF 데이터 구조 (시간 경로, 충돌, 예약표). 알고리즘 없음 |

```powershell
$env:PYTHONPATH="src"
python -m localization.nav build-map config/blueprints/site-demo.v1.json     # data/outputs/nav/map_site-demo_v1/
python -m localization.nav replay-slam data/outputs/slam/<run> --blueprint config/blueprints/site-demo.v1.json
python -m localization.nav fleet-check
python -m localization.nav demo-loopback
python -m localization.nav serve-mqtt --host <PC LAN IP> --secrets          # 실제 브로커 (미시험)
```

`slam/session.py` 의 `SlamRun.frame_listeners` 에 `lambda rec: nav.feed_slam_frame(robot_id, rec, stamp=rec["pc_receive_wall"])` 를 넣으면 LIVE SLAM 이 Localization 인터페이스로 들어간다.
`config/blueprints/site-demo.v1.json` 은 Part D `process_flow.make_world()` 배치를 옮긴 **시연용** 도면이다 (실측 아님).

## 21. SLAM Tracking Lost 원인 계측 · 안정성 실험 E1–E6 (2026-11-17)

상세: [`docs/reports/member-04/2026-11-17-slam-tracking-lost-analysis.md`](../../docs/reports/member-04/2026-11-17-slam-tracking-lost-analysis.md)

| 파일 | 내용 |
|---|---|
| `slam/lost_study.py` | 저장된 실행 + 로봇 동작 로그(`room_map/*/log.jsonl`) 결합: 프레임별 회전/보행/정지 라벨, Lost·리셋 시점의 동작·추적 점 수·엔진 리셋 규칙(초기화 5 s 이내), 회전 vs 자이로. 녹화 재생이면 영상 선명도·특징점·프레임 간 회전 구간별 추적률 |
| `slam/stability_eval.py` | E1 정지 / E3 제자리 회전 / E4 회전→정지→재위치 (사전 지도) / E6 초기 위치 모름 재위치 (오정합 검사 포함). 판정 기준은 `CRITERIA` 에 실행 전 고정 |
| `nav/localization.py` (보강) | 재위치 후 연속 3 프레임 일치 전까지 `degraded`, 추적 점 < 40 이면 `degraded` (Lost 직전 경고), SLAM Lost 중 자이로 dead reckoning 최대 10 s `degraded` 후 `lost`, SLAM 지도 식별자(`slam_map_id`) + 사전 지도 정렬 저장·복원 |

```powershell
$env:PYTHONPATH="src"
python -m localization.slam.lost_study data/outputs/slam/<run> --motion data/outputs/room_map/<run>/log.jsonl
python -m localization.slam.lost_study data/outputs/slam/<replay run> --recording data/recordings/<name>
python -m localization.slam.stability_eval all --repeats 2     # SLAM 엔진 컨테이너 필요 (127.0.0.1:7100)
```

## 22. A* 경로 계획 · 가상 4대 Shared World Model (2026-11-18, 시뮬레이션)

상세: [`docs/reports/member-04/2026-11-18-part-b-astar-shared-world.md`](../../docs/reports/member-04/2026-11-18-part-b-astar-shared-world.md)

| 파일 (`src/localization/nav/`) | 내용 |
|---|---|
| `astar.py` | 격자 A* (4/8 방향, 모서리 통과 금지, octile 휴리스틱, turn_restricted·unknown 가중치), 경로 → 웨이포인트(m), 회전 지점 표시. `NavGrid.plan()` 이 이것을 쓴다 (Dijkstra 대체) |
| `grid.py` (보강) | `observed` 층 (관측 장애물, 같은 로봇 크기 팽창), `PlanResult` 에 A* 정보 |
| `observation.py` | 시뮬레이션 Ground Truth (로봇은 참조 불가), 레이캐스트 센서 (HFOV 32.4° 실측 / 거리 1.2 m 가정, 가림 처리), 노이즈·허상 주입, 로컬 관측 지도, `local-observation.v1` |
| `world_model.py` | `SharedWorldModel` — 메시지로만 입력, 중복·오래됨·지도/격자/좌표계 불일치 거부, 셀별 출처·시각·신뢰도, 관측 불일치 → `conflict`, 장애물 해제는 재확인 2 회, 만료는 `unknown` 으로. 로봇 상태표, `mapf_snapshot()` |
| `multisim.py` | 가상 MechDog 4대 (`mechdog-01..04` = dog1..dog4), 시드 고정 무작위 배치·검증, 공유 지도 수신 시 경로 차단 확인 → A* 재계획 |
| `scenarios.py`, `sim_viz.py` | 시나리오 A–D, PNG 패널 + 단계별 HTML |

```powershell
$env:PYTHONPATH="src"
python -m localization.nav sim-shared-world --seed 7      # data/outputs/nav/shared_world_<시각>/index.html
python -m pytest tests/test_nav_shared_world.py -q
```

모든 Pose 는 `source: simulated` 이고 로봇은 실제로 움직이지 않는다. 경로는 격자 계획이며 주행 가능성(방향·드리프트·로봇 간 충돌)은 검증하지 않았다.

## 23. A* / MARL(QMIX) 이중 Navigation — 가상 4대 이동 시뮬레이션 (2026-11-18)

상세: [`docs/reports/member-04/2026-11-18-part-b-astar-marl-navigation.md`](../../docs/reports/member-04/2026-11-18-part-b-astar-marl-navigation.md)  
비교 결과 (A* / QMIX / COMA / MAPPO): [`docs/reports/member-04/2026-11-18-part-b-marl-comparison-results.md`](../../docs/reports/member-04/2026-11-18-part-b-marl-comparison-results.md)

| 파일 (`src/localization/nav/`) | 내용 |
|---|---|
| `motion.py` | Macro-Action(STOP·전진 10/20 cm·후진 10 cm·회전 15/30°)을 연속 좌표·yaw 로 실행. 속도·회전·정지 안정 시간 = 측정값, 행동 목록 = 가정값, 오차 모델은 기본 꺼짐 |
| `collision.py` | 몸체 2원 근사 + 이동 궤적 표본. `CollisionValidator` (시뮬레이터 전용, Ground Truth) / `ExecutionSafetyChecker` (지도·공유 지도·동료 공유 Pose·초음파만, 펌웨어 초음파 정지 규칙 반영) |
| `mission.py` | 무작위 미션맵·구역·Goal, 도달 가능성 분류, 학습/평가 Seed 분리 |
| `marl/env.py` | Dec-POMDP (PettingZoo ParallelEnv 형태, 의존성 없음): 공동 시계 0.5 s, `AgentView` (Ground Truth 없음), 관측 537 차원, Global State 442 차원, 보상, 종료 |
| `controllers.py` | `AStarNavigationController` (독립 A* + 규칙), `MARLNavigationController` (Agent Network 만 사용), `make_controller(mode)` |
| `marl/qmix.py`, `marl/train.py` | QMIX (공유 파라미터 Agent Net + Mixer), Semi-MDP Replay, 4단계 Curriculum, Checkpoint·재개 |
| `episode.py`, `evaluate.py`, `episode_viz.py` | 공통 Episode 실행·지표, A*/MARL 동일 조건 평가, 모드 비교 HTML |

```powershell
.venv\Scripts\python.exe -m pip install -r requirements-marl.txt --index-url https://download.pytorch.org/whl/cpu   # MARL 만
$env:PYTHONPATH="src"
python -m localization.nav simulate --navigation-mode astar                                   # 기본 모드는 config/navigation/navigation.v1.json
python -m localization.nav simulate --navigation-mode astar,marl --checkpoint data/outputs/nav/qmix/run_seed0/final.pt
python -m localization.nav train-marl --seed 0                                                # data/outputs/nav/qmix/run_seed0/
python -m localization.nav evaluate-nav --checkpoint <ck0> --checkpoint <ck1> --episodes 30   # data/outputs/nav/evaluation/
```

`marl` 은 Checkpoint 가 없거나 맞지 않으면 오류(exit 2)다. A* 대체는 `--fallback astar` 를 줄 때만 하고 기록한다. 모든 결과는 시뮬레이션이다.

### 23.1 직접 학습하기 (설정 파일)

`config/navigation/qmix-train.v1.json` 이 편집용 학습 설정이다 (`train-marl --write-config <파일>` 로 새로 만들 수 있다). 11-18 실행보다 길게 잡아 두었다:

| 단계 | 에피소드 | 에피소드 최대 길이 | 통과 기준 (검증 성공률) |
|---|---|---|---|
| stage1_single | 2,000 | 400 틱 = 200 s | 0.8 |
| stage2_four_known | 4,000 | 600 틱 = 300 s | 0.6 |
| stage3_partial_shared | 3,000 | 600 틱 | 0.5 |
| stage4_dynamic_noisy | 2,000 | 600 틱 | 0.4 |

- `stages[].max_episodes` 에피소드 수, `stages[].env.max_ticks` 에피소드 길이(1 틱 = 0.5 s), `stages[].pass_success` 통과 기준, `stages[].stop_on_pass` (false 면 기준을 넘어도 예산을 끝까지 씀), `stages[].env` / `stages[].mission` 지도·장애물·노이즈 조건, `qmix` 학습률·탐색(`eps_decay_steps`)·버퍼 등. 모르는 키는 시작 전에 오류로 거부한다.
- `motion` (최상위): 모든 단계에 적용되는 이동 모델. 기본값은 실측 — 전진 9.1 cm/s, **후진 6.8 cm/s**, 좌/우 회전 11.0 / 10.1 °/s (`docs/reports/member-01/2026-11-09-p0-2-speed-and-turn.md`, = `firmware/mechdog/config/calibration.json`), 출처는 `motion._sources` 에 적혀 있다. `noise` 로 옆 밀림·회전 오차를 켤 수 있다. 단계 `env.motion` 을 따로 주면 그 단계만 바뀐다.
- 11-18 에 학습한 Checkpoint 는 후진 9.1 cm/s(가정값) 환경에서 학습했다. 후진 속도를 바꾼 뒤 새로 학습하는 결과와 직접 비교할 때 유의한다.
- 예상 시간 (이 PC, seed 당 1 프로세스, 4 threads, 11-18 실측 속도 기준 추정): 단계 1 약 0.5 시간, 단계 2–4 각 2.5–4 시간, 전체 약 10–12 시간. 여러 seed 는 프로세스를 따로 띄운다.
- 중단 후 재개: `--resume <out>/latest.pt` (검증 때마다 저장). 리플레이 버퍼는 저장하지 않으므로 재개 직후 다시 채운다.

```powershell
$env:PYTHONPATH="src"
python -m localization.nav train-marl --config config/navigation/qmix-train.v1.json --seed 0      # data/outputs/nav/qmix/qmix-train.v1_seed0/
python -m localization.nav train-marl --config config/navigation/qmix-train.v1.json --seed 1      # (다른 창에서) 두 번째 seed
python -m localization.nav train-marl --config config/navigation/qmix-train.v1.json --seed 0 --resume data/outputs/nav/qmix/qmix-train.v1_seed0/latest.pt
python -m localization.nav evaluate-nav --checkpoint data/outputs/nav/qmix/qmix-train.v1_seed0/final.pt --checkpoint data/outputs/nav/qmix/qmix-train.v1_seed1/final.pt
```

출력 폴더: `final.pt` / `<stage>.pt` / `latest.pt` (+ 같은 이름 `.json` 요약), `metrics.json` (에피소드별 보상·성공, 검증 기록), `curriculum.json` (사용한 단계 설정).

로그 (설정 파일 `log` 블록, 없으면 아래 기본값, 이어서 학습하면 같은 파일 뒤에 이어 씀):

| 키 | 기본값 | 내용 | CLI 덮어쓰기 |
|---|---|---|---|
| `file` | `train.log` | 콘솔 출력 전체(시각 포함) + 중단 시 오류·Traceback | `--log-file <이름>` (`""` = 끔) |
| `progress_every` | 20 | N 에피소드마다 최근 N개 학습 요약 한 줄 (보상·성공률·충돌·손실·ep/s) | `--progress-every N` (0 = 끔) |
| `episodes_jsonl` | `episodes.jsonl` | 에피소드·검증·단계 종료마다 JSON 한 줄, 바로 기록 (`metrics.json` 은 Checkpoint 때만 갱신) | `--episodes-jsonl <이름>` (`""` = 끔) |

학습 중 확인: `Get-Content data/outputs/nav/marl/mappo-train.v2_mappo_seed0/train.log -Wait -Tail 20 -Encoding utf8`

## 24. A* Navigation 가상 주행 검증 Dashboard (2026-11-20, 시뮬레이션)

> **SIMULATION 전용.** 가상 MechDog 1–2대만 쓴다. 실제 로봇, MQTT, 팀 대시보드(`services/dashboard`, Part A)와 연결하지 않는다.
> 여기서 `arrived` 는 가상 로봇이 도착했다는 뜻이다. 실제 MechDog 도착 검증이 아니다.

상세: [`docs/reports/member-04/2026-11-20-part-b-astar-dashboard-sim.md`](../../docs/reports/member-04/2026-11-20-part-b-astar-dashboard-sim.md)
11/28 실물 2대 준비 · Part D 연동: [`2026-11-20-part-b-1128-real-test-prep.md`](../../docs/reports/member-04/2026-11-20-part-b-1128-real-test-prep.md)

```powershell
$env:PYTHONPATH="src"
python -m localization.nav sim-astar-dashboard --robots 1      # http://127.0.0.1:8096/ (1대 시나리오로 시작)
python -m localization.nav sim-astar-dashboard --robots 2      # 2대 시나리오로 시작
python -m localization.nav sim-astar-eval --missions 30        # 시나리오 17개 + 무작위 미션 1대·2대 각 30개
python -m pytest tests/test_nav_dashsim.py -q
```

Git Bash 에서는 `export PYTHONPATH=src` 로 설정하고, Python 은 `.venv/Scripts/python.exe` 를 쓴다.

| 파일 (`src/localization/nav/dashsim/`) | 내용 |
|---|---|
| `session.py` | 한 세션을 실행한다. 기존 `MultiRobotNavEnv` 와 `AStarNavigationController` 를 그대로 쓰고, 서브클래스로 기능을 더했다(아래). 로봇별 도착 판정, 종료 조건, 결과 기록을 담당한다 |
| `scenarios.py` | 1대 S1–S7, 2대 A–D 시나리오와 기대 결과(`expect`). 재현 가능한 무작위 미션 |
| `evaluate.py` | 일괄 평가. 결과를 `summary.json`, `robots.csv`, `index.html`, 실행별 `runs/` 로 저장 |
| `server.py`, `static/` | FastAPI 화면. `127.0.0.1:8096` 에서만 열리고 MQTT 는 없다. `static/map-core.js` 는 팀 대시보드 원본의 **읽기 전용 복사본**이다 |
| `adapter.py` | 팀 대시보드 지도 문서를 Part B blueprint 로 바꾼다(읽기 전용). 변환 자체는 §25 `nav/blueprint_compat.py` 를 쓴다. 대시보드가 저장한 지도 `services/dashboard/data/maps` 가 있으면 지도 목록에 나온다 |

서브클래스로 더한 기능:

- `ScriptedNavEnv` (env 서브클래스): 운영자 이벤트를 받는다. 장애물 등장·제거, Localization Lost, 목표 변경, 지도 버전 변경이다. 위치 오차와 Pose 지연을 줄 수 있고, 숨은 장애물을 어느 로봇이 먼저 관측했는지 기록한다.
- `GuardedAStarController` (A* 컨트롤러 서브클래스):
  - Pose 나이가 1 s 를 넘으면 정지한다(POSE_STALE).
  - 모서리 회복 규칙(`corner_recovery`): 장애물 모서리에서 생기는 거부·재계획 무한 루프를 끊는다. 끄면 기존 동작과 같다.

화면 사용법:

- 지도와 로봇 수(1대/2대)를 고른다. 시작·목표 위치는 "지도 클릭 도구"를 누른 뒤 지도를 클릭해 정한다.
- `Generate A* Path` → `Start Simulation` / `Step` / `Pause` / `Stop` / `Reset` 으로 실행한다.
- 실행 중에는 "실행 중 이벤트"로 위치 상실, 동적 장애물, 새 지도 버전을 넣을 수 있다.
- 끝나면 결과가 `data/outputs/nav/astar_dashboard_sim/<시각>_<세션>/` 에 저장된다. 파일은 `result.json`, `events.jsonl`, `trajectories.json` 이다.

## 25. Dashboard Blueprint 호환 — 팀 대시보드 지도를 Navigation 이 그대로 받음 (2026-11-21)

상세: [`docs/reports/member-04/2026-11-21-part-b-dashboard-blueprint-compat.md`](../../docs/reports/member-04/2026-11-21-part-b-dashboard-blueprint-compat.md)

팀 대시보드(`services/dashboard`, Part A)의 "현재 지도 적용"이 `dogistics/site/blueprint` 로 보내는 메시지는 이름만 `site-blueprint.v1` 이고 구조가 다르다(`version`, `work`/`target`, 문자열 `shape` + `polygon`, `walls`·`bucket`·`hoppers`·`storages`). 예전에는 `serve-mqtt` 가 이 메시지를 거부했다. 이제 `NavigationFoundation.load_blueprint` 가 모든 입력을 `nav/blueprint_compat.py` 로 먼저 정규화한다. 대시보드 코드는 바꾸지 않았다.

| 입력 형식 (`input_format`) | 처리 |
|---|---|
| `part_b` (계약 형식) | 그대로 `parse_blueprint` (이전과 같음) |
| `dashboard_message` (`maps.to_message()`) | Part B 형식으로 변환 후 검증 |
| `dashboard_doc` (저장 파일 `data/maps/<id>/vNNN.json`) | 메시지 형식으로 바꾼 뒤 위와 같은 경로. `map_id`·버전은 파일 경로에서 받는다 |

| 대시보드 항목 | Part B 결과 |
|---|---|
| `work` / `target` | zone `work_zone` / `material_target` (바닥 표시, 통행 가능) |
| `obstacle`, `material` | 막힘 (대시보드가 보낸 `polygon` 그대로) |
| `wall` | 실제 벽. 구간마다 길이+두께 사각형. 지도 가장자리에 그린 벽은 바깥으로 나간 두께 절반만 잘라 내고(경고) 안쪽은 막힘으로 남긴다. 끝점이 지도 밖이면 오류 |
| `bucket` (블레이드) | 대시보드 `footprint` (0.06 m × 폭) 그대로 막힘 |
| `hopper` | 양옆 상자 2개(0.2 × 0.1 m)만 막힘. 상자 사이 통로(`width_m`)는 로봇이 지나가는 곳이라 바닥으로 둔다 |
| `storage` (Stockpile Area) | ㄷ 자 벽 3개만 막힘(두께 0.02 m, **가정**). 터진 쪽과 안쪽은 바닥 |
| `robot_start` | `robot_starts` (`robot_id` 필수) |

- 호퍼와 Stockpile 은 `stations` 목록(진입 방향, 통로·입구 폭, footprint)으로도 남는다(`Blueprint.raw["stations"]`).
- 지도 가장자리(벽이 없는 폼보드 끝)는 blueprint 장애물이 아니다. Grid 가 `boundary_is_obstacle` 로 로봇을 떼어 놓는다.
- 형식이 섞였거나, 값이 없거나 숫자가 아니거나, 모르는 kind·frame, `blueprint_id`/`footprint` 불일치는 **추측하지 않고 오류**로 거부한다. 거부해도 현재 지도는 그대로다. `dogistics/site/blueprint/status` 에 `input_format` 과 오류 목록이 실린다.
- 같은 버전을 다시 적용(타임스탬프만 다름)해도 같은 내용으로 본다(`content_hash` 에서 `timestamp` 제외).

```powershell
$env:PYTHONPATH="src"
python -m pytest tests/test_nav_blueprint_compat.py -q   # 1.2 m x 1.8 m 대시보드 지도 (fixtures/dashboard/)
```

## 26. 로봇 몸체 기준 경로 안전성 — footprint 안전 프로필 (2026-11-21, 시뮬레이션)

상세: [`docs/reports/member-04/2026-11-21-part-b-footprint-safety.md`](../../docs/reports/member-04/2026-11-21-part-b-footprint-safety.md)

기존 Planner(중심 원 0.083 m, 5 cm 셀), 안전 검사기·시뮬레이터(원 2개), 실제 로봇(237 × 126 mm 상자)이 서로 다른 몸체 모델을 썼다. 새 `footprint` 프로필은 Planner 셀 분류, 계획 검증, 실행 중 안전 검사기, 시뮬레이터 판정을 **한 모델**로 맞춘다. 공통 모델은 237 × 126 mm 상자, 실제 도형, 같은 초음파 예측, 같은 이동 편향이다. 기본값(`baseline`, `grid`, `Footprint(shape="discs")`)은 바뀌지 않아 기존 A*/MARL 비교는 그대로 재현된다.

| 파일 (`src/localization/nav/`) | 내용 |
|---|---|
| `body_geometry.py` | `BodyModel` (상자), `ExactObstacles` (blueprint 실제 도형), 정확한 거리, 정확한 초음파 광선 |
| `footprint_nav.py` | `FootprintGrid`, `rollout_follow` (실제 A* follower 판단 그대로), `check_rollout` (몸체 궤적 검사), `plan_footprint_safe` (위반 지점 차단 후 재계획, 실패 시 NO_PATH), `ExactCollisionValidator` |
| `footprint_eval.py` | baseline vs footprint 비교 (1.2 × 1.8 m 대시보드 지도 2개, 같은 시작·목표·seed) |
| `dashsim/session.py` | `SessionConfig.safety_profile` (baseline/footprint), `truth_model` (grid/exact), `motion_noise_overrides`, `FootprintAStarController` |

```powershell
$env:PYTHONPATH="src"
python -m localization.nav footprint-eval --seeds 10 --drift    # data/outputs/nav/footprint_eval/<시각>/
python -m localization.nav sim-astar-dashboard --robots 2        # 화면: 안전 프로필 / 충돌 판정 선택
python -m pytest tests/test_nav_footprint_safety.py -q
```

- 결과(143회씩, 판정은 둘 다 정확 기하): 충돌 baseline 22 → footprint 0, 안전 거부 3,152 → 10. 도착은 둘 다 3회다. 측면 드리프트(실측 최악 0.20 m/m)와 2대 교착(MAPF 없음) 때문이다.
- 드리프트 0.05 m/m 이하에서는 footprint 도착률 0.67, 거부 0 이다. 실물 드리프트 측정이 다음 단계다.
- 블레이드 장착 몸체는 치수가 없어 **미검증**이다.

## 27. MechDog Motion Calibration M0–M2 실험 도구 (2026-11-22, 실측 전)

상세 절차: [`docs/reports/member-04/2026-11-22-part-b-motion-calibration-prep.md`](../../docs/reports/member-04/2026-11-22-part-b-motion-calibration-prep.md)

`localization.motioncal`은 다음 세 가지를 한다.
- 실제 MechDog의 전진 10/20 cm를 Part B 동작과 같은 시간(1100/2200 ms, step 50)으로 실행한다. 기존 `MechDogMqttLink.move_forward`를 그대로 쓴다.
- 운영자가 잰 외부 실측값을 CSV에 기록한다.
- 전진 거리, 측면 드리프트, yaw를 분석한다.

안전 규칙:
- 이동 명령은 `run`만 보낸다. `--confirm-motion`이 있어야 하고, 회차마다 사전 점검과 `go` 입력이 필요하다.
- IMU yaw는 `imu_yaw_deg`에만 기록한다. 외부 실측 컬럼은 `measure`로만 채운다.
- SAMPLE 데이터는 `data_kind=SAMPLE`이고, 분석에서 기본으로 제외된다.

```powershell
$env:PYTHONPATH="src"
python -m localization.motioncal plan                                   # 명령·제한 (오프라인)
python -m localization.motioncal init --marker-sep-cm 16.0 --operator 이규혁
python -m localization.motioncal m0 --csv <CSV> --tape-cm 70.0 --check-stop
python -m localization.motioncal run M2 --csv <CSV> --confirm-motion     # 1회, 'go' 입력 후 전송
python -m localization.motioncal measure --csv <CSV> --trial-id M2-01 --front-du-cm .. --front-v-cm .. --rear-du-cm .. --rear-v-cm ..
python -m localization.motioncal analyze --csv <CSV>
python -m pytest tests/test_motioncal.py -q
```

## 28. AprilTag 절대 위치 보정 · SLAM Map Re-estimation (2026-11-26, 모의 시험만)

상세: [`docs/reports/member-04/2026-11-26-part-b-apriltag-map-localization.md`](../../docs/reports/member-04/2026-11-26-part-b-apriltag-map-localization.md) · 출력·부착·측정 가이드: [`markers/README.md`](markers/README.md)

벽에 붙인 tag36h11 마커(ID 0~5)를 로봇의 기존 전방 카메라로 본다. PC가 다음을 한다:
- 마커를 보고 절대 위치 `(x, y, yaw)`를 계산한다.
- SLAM Pose를 미션맵 좌표계에 정합하고 보정한다 (Robot Pose Correction).
- 기록된 Pose와 초음파로 2D 지도를 다시 만든다 (SLAM Map Correction).

펌웨어, MQTT 계약, Part A 대시보드는 바꾸지 않았다. 실물 검증은 아직 하지 않았다.

| 파일 (`src/localization/apriltag/`) | 내용 |
|---|---|
| `tags.py` | 생성: PNG, A4 PDF(벡터, 실제 크기). 생성 결과를 다시 검출해 확인. 크기 = 검은 사각형 바깥 한 변 |
| `layout.py` | `markers/marker_layout.yaml`: 실험장 크기·해상도, 제안/측정 위치 분리, 검증, 편집. 측정된 마커만 사용 |
| `rig.py` | 로봇별 보정 파일 + 카메라 장착값 (`config/apriltag/robots.yaml`). 보정되지 않은 카메라는 거부 |
| `detector.py`, `pose.py` | 검출·품질 평가, 평면 제약 PnP, 실험장 내부 조건, 모호성 처리, 다중 마커 공동 추정, 불일치 거부 |
| `alignment.py`, `fusion.py` | SLAM → map 견고 정합 (Scale은 공간·시간 분포가 충분할 때만), 분산 가중 보정, 점프 확인, 불확실성 → 이동 중단, 로봇별 분리 |
| `reestimate.py` | 2D Pose Graph(마커 절대 제약) → 초음파 재투영 → Occupancy Grid 재생성 (이미지 확대 없음) |
| `live.py`, `nav_bridge.py`, `server.py` | SLAM 입력 프레임 탭(같은 seq로 짝짓기), 세션 로그, `TagPoseSource`(PathFollower), RobotPose 반영, 디버그 화면 |
| `synth.py`, `scenarios.py` | 모의 렌더러, Test A–F |

```powershell
$env:PYTHONPATH="src"
python -m localization.apriltag generate                 # markers/ PNG + PDF (+ 검증)
python -m localization.apriltag layout-serve             # 마커 배치 편집 127.0.0.1:8099
python -m localization.apriltag calib-check
python -m localization.apriltag detect --live --truth 60,40,90     # 카메라만, 로봇 정지 (M1)
python -m localization.apriltag watch --sonar            # SLAM + 마커, 디버그 127.0.0.1:8098 (로봇 명령 없음)
python -m localization.apriltag reestimate <session.jsonl>
python -m localization.apriltag simulate scenarios       # Test A–F (SYNTHETIC)
python -m localization.nav.twin --confirm-motion --apriltag        # 선택 옵션 (사용자 승인 후)
python -m pytest tests/test_apriltag_*.py -q
```

- 모의 결과: Test A–F 모두 Pose 보정과 지도 보정을 각각 통과했다.
- 7 cm 마커 정확도는 중앙 0.85 cm, p95 8.3 cm다 (이상적 렌더링). **10 cm 마커를 권장한다.**
- `marker_layout.yaml`은 제안 배치만 있고 측정값은 없다. 측정 전에는 어떤 마커도 쓰지 않는다.

## 디렉터리

```text
localization/
├── Dockerfile                  base / test / runtime 스테이지
├── compose.localization.yaml   robot-lan + 127.0.0.1:8090 + data 볼륨 (override)
├── requirements.txt, requirements-dev.txt, .env.example
├── src/localization/
│   ├── camera/        LIVE MJPEG, REPLAY, 녹화
│   ├── calibration/   카메라 모델, 체커보드 보정, 라이브 촬영 안내(capture.py)
│   ├── orientation/   ORB 특징점, 회전 추정
│   ├── mapping/       원통 파노라마, coverage
│   ├── ranging/       ArUco 방위/거리, landmark 집계
│   ├── scan/          스캔 상태머신, 회전 제어 인터페이스(비활성)
│   ├── dashboard/     웹 UI (정적 HTML/JS)
│   ├── slam/          Visual SLAM 브리지: 입력·타임스탬프, 엔진 클라이언트, 실행/판정, 평가(ATE), API, adapter, viewer/,
│   │                  diagnostics.py(엔진 무관 시차·품질 진단), experiment.py(A/B/C 라벨, 일괄 비교)
│   │                  analysis.py(궤적·왕복·프레임별 분석), report_bc.py(B/C 비교), perturb.py(통제 실험용 파생 녹화)
│   │                  stages.py(실패 단계 A–D), settings_compare.py(설정 비교), overlap.py(같은 장소 검사), walk_eval.py(보행 녹화 평가), validity.py(자체 Map Validity)
│   │                  lost_study.py(Lost 원인 계측), stability_eval.py(E1–E6 안정성 실험)
│   ├── spatial/       2D 지도: 좌표계(frames.py), Occupancy Grid(occupancy.py), 거리 관측 계약·어댑터(ranges.py),
│   │                  Projected SLAM 레이어(layers.py), API(api.py)
│   ├── apriltag/      벽 마커 절대 위치: 생성·검출·Pose·SLAM 정합/보정·지도 재추정·디버그 화면 (§28)
│   ├── engine.py, server.py, cli.py, messages.py, synthetic.py
├── slam_engine/       stella_vslam 헤드리스 TCP 서버 (C++, Dockerfile)
├── compose.slam.yaml  slam-engine 서비스 override
├── contracts/        localization 로컬 계약 초안 (range-observation.v1)
├── markers/          tag36h11 PNG·A4 PDF·marker_layout.yaml·출력/부착 가이드 (§28)
├── config/apriltag/  로봇별 카메라 보정 파일·장착값 (robots.yaml)
├── tests/
└── data/              (Git 미추적)
```

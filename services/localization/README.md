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
| `RobotPose` 발행 | 미구현 | §10 참고 |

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
│   ├── engine.py, server.py, cli.py, messages.py, synthetic.py
├── slam_engine/       stella_vslam 헤드리스 TCP 서버 (C++, Dockerfile)
├── compose.slam.yaml  slam-engine 서비스 override
├── tests/
└── data/              (Git 미추적)
```

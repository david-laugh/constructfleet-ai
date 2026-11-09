# localization

> **상태: Phase A/B 구현.** 제자리 회전 기반 방향(Yaw) 추정, 360° 파노라마 스캔, ArUco 방위·조건부 거리 추정, 웹 대시보드.
> **이동 기반 Visual Odometry 와 Visual SLAM 은 구현되지 않았다.** `RobotPose` 는 아직 발행하지 않는다.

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
- 향후: 이동 기반 VO / Visual SLAM, 공유 지도 좌표계 정렬, `RobotPose` 발행

## 2. 이번 단계 구현 범위 (정확한 명칭)

| 기능 | 상태 | 설명 |
|---|---|---|
| 카메라 입력 LIVE | 구현 | ESP32-S3 MJPEG(`:81/stream`) 직접 파싱, 타임아웃·재연결, 원본 JPEG 보존. `/control` 은 호출하지 않음 (읽기 전용) |
| 카메라 입력 REPLAY | 구현 | 녹화 디렉터리 또는 영상 파일을 LIVE 와 동일한 파이프라인으로 처리, 속도·반복·일시정지 |
| 녹화 | 구현 | 원본 JPEG + PC 수신 시각(wall/monotonic) + 보드 `X-Timestamp` |
| 특징점 추적 | 구현 | ORB(최대 1000) + ratio test, 키프레임 매칭, 인라이어 비율·잔차 측정 |
| **회전 추정 (Rotation-only orientation estimation)** | 구현 | 시선 벡터 2점 RANSAC + Kabsch(SVD). 누적 Yaw, 키프레임 DB 재위치추정 |
| **방향 기반 360° 파노라마** | 구현 | 추정 Yaw 로 원통 투영 배치. 영상 간 추가 정합(스티칭 최적화)이나 3D 복원은 하지 않음 |
| 루프 폐합 검사 | 구현 | 300° 이상 회전 후 시작 화면 재인식 → 누적 Yaw drift 를 **보고만** 함 (보정은 하지 않음) |
| ArUco 방위 | 구현 | 스캔 좌표계 방위 (CCW +) |
| ArUco 거리 | 조건부 | 체커보드 보정 파일 + 마커 실측 크기가 모두 있을 때만 `aruco_pnp`. 아니면 `distance_m = null`, `bearing_only` |
| 지면 기반 거리 (방법 B) | 미구현 | 카메라 장착 높이·Pitch 실측값 없음 |
| 이동 기반 VO / Visual SLAM | 미구현 | 제자리 회전만으로는 시차가 없어 깊이·스케일 복원 불가 |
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
| Surrounding Map | 로봇 중심 극좌표. 거리 측정된 마커는 점으로, `bearing_only` 는 **방향선만** 표시. 원점은 실험 기준 좌표 |
| Localization Metrics | Yaw, 특징점/매칭/인라이어, 처리시간·지연 그래프와 상태 표. 값이 없으면 `N/A` |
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

1. `python -m localization patterns --out data/patterns` 로 체커보드를 만들어 평평한 판에 인쇄하고, 칸 한 변을 자로 잰다.
2. `python -m localization calibrate --source live --cols 9 --rows 6 --square-m <실측값> --seconds 90`
   보드를 화면 전체 영역·여러 각도·여러 거리로 보여 준다 (최소 12장). 녹화본을 `--source <recording>` 으로 써도 된다.
3. 결과는 `data/calibrations/<robot_id>.json` 에 저장된다 (`camera_matrix`, `distortion_coefficients`, `image_size`, `rms_reprojection_px`). 다음 기동부터 자동으로 사용된다.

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

**아직 검증하지 못한 항목:** 실제 MechDog 회전 각도의 절대 정확도(보정 전이라 화각 가정 오차가 비례로 들어감, 기준 각도 필요), 정지 프레임 추적의 LIVE 360° 완주, 보행 흔들림 영향, 실제 카메라 보정, 실측 마커 거리 정확도, 반복 구조 환경.

## 13. 향후 확장

1. **실기 회전 검증:** 바닥 각도 눈금 위에서 손으로 90°/180°/360° 회전 → 녹화 → `analyze` 로 추정값과 비교.
2. **회전 명령 연동:** robot-gateway 의 `turn` 명령과 `CommandResult` 가 검증되면 `commanded_stepwise` 모드를 활성화한다 (명령 대비 추정 비교 포함).
3. **이동 기반 VO:** Essential matrix + 스케일 (ArUco / 이동 명령 / 지면 평면).
4. **Visual SLAM:** ORB-SLAM3 등 후보 평가 (단안 초기화에는 이동 시차가 필요, GPLv3 라이선스).
5. **위치 오차 개선:** 루프 폐합으로 drift 분배, 번들 조정, IMU 접근 가능 시 융합.
6. **Multi-Robot / Shared World Model:** 공통 ArUco 기준 마커로 `map_id` 정렬 → `RobotPose` 발행 → world-model 연동.

## 디렉터리

```text
localization/
├── Dockerfile                  base / test / runtime 스테이지
├── compose.localization.yaml   robot-lan + 127.0.0.1:8090 + data 볼륨 (override)
├── requirements.txt, requirements-dev.txt, .env.example
├── src/localization/
│   ├── camera/        LIVE MJPEG, REPLAY, 녹화
│   ├── calibration/   카메라 모델, 체커보드 보정
│   ├── orientation/   ORB 특징점, 회전 추정
│   ├── mapping/       원통 파노라마, coverage
│   ├── ranging/       ArUco 방위/거리, landmark 집계
│   ├── scan/          스캔 상태머신, 회전 제어 인터페이스(비활성)
│   ├── dashboard/     웹 UI (정적 HTML/JS)
│   ├── engine.py, server.py, cli.py, messages.py, synthetic.py
├── tests/
└── data/              (Git 미추적)
```

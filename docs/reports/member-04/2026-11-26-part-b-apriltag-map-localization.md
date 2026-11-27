# 2026-11-26 AprilTag 기반 절대 위치 보정 · SLAM Map Re-estimation (Part B)

작성자: 이규혁

> 상태 (11-26):
> - 마커 생성, 검출, 절대 Pose, SLAM 정합·보정, 지도 재추정, Navigation 연동 인터페이스, 디버그 화면까지 **코드와 테스트를 완료**했다.
> - 검증은 **모의 영상(실제 mechdog-01 보정값으로 렌더링)과 가상 이동 경로**로만 했다.
> - **실물 검증은 하지 않았다.** 마커 출력·부착, 위치 측정, 카메라 장착 실측, 로봇 이동은 사용자가 직접 할 차례다(I장).
> - 아래 수치는 모두 `SYNTHETIC`(모의 시험 결과)이다. 실물 정확도는 측정하지 않았다.

## 0. 요약

| 항목 | 결과 | 판정 |
|---|---|---|
| 기존 구조 조사 | stella_vslam 단안 SLAM(엔진 컨테이너) + `nav/frames.Sim2` + `LocalizationManager` + twin 탐색. Pose Graph에 외부 제약을 넣는 API는 없음 | A장 |
| AprilTag 생성 | tag36h11 ID 0~5. PNG 6개 + A4 PDF 2쪽(검은 사각형 70.0 mm). 생성 직후 자동 재검출 통과 | 구현, 테스트 통과 |
| 마커 배치 설정 | `markers/marker_layout.yaml` (120×180, 제안 6개). 측정값은 비워 두었다. 검증, CLI, 브라우저 편집기 | 구현. **측정은 사용자 몫** |
| 검출 | 기존 SLAM 입력 프레임을 그대로 사용(같은 seq). 등록 여부, 품질, 미등록 ID 분리 | 구현, 모의 영상 시험 |
| 절대 Pose | 평면 제약 PnP(x, y, yaw[, z]) + IPPE 초기값 + 실험장 내부 조건 + 다중 마커 공동 추정 + 불일치 거부 | 구현, 모의 정확도 E장 |
| Robot Pose Correction (A) | `TagLocalizer`: 분산 가중 보정, 점프 확인(2개 이상 마커), 이동 중 보정량 제한, 불확실성 증가 → 이동 중단 | **구현, 모의 Test A–F 통과** |
| SLAM Map Correction (B) | `MapReestimator`: 견고한 Sim2 정합 → 2D Pose Graph(마커 절대 제약) → 기록된 초음파 재투영 → Occupancy Grid 재생성 | **구현, 모의 Test A–F 통과**. 실물 기록 없음 |
| Navigation 연동 | `TagPoseSource`(PathFollower), `publish_fused`(RobotPose), `twin --apriltag` / `open_loop` 선택 옵션 | 구현. 실제 PathFollower + 모의 로봇으로 시험 |
| 테스트 | 신규 59개, localization 전체 **494 passed** | G장 |
| 다른 파트 | 펌웨어, MQTT 계약, Part A/C/D 변경 **없음** | H장 |

## A. 현재 SLAM 구조 분석 (Phase 1)

### A-1. 질문별 확인 결과

| # | 질문 | 확인 결과 (근거 파일) |
|---|---|---|
| 1 | SLAM 알고리즘 | **stella_vslam 단안 Visual SLAM** (ORB 계열). 헤드리스 TCP 엔진 컨테이너(`slam_engine/`)에서 돈다. PC 쪽은 `slam/session.SlamRun`. 루프 폐합은 엔진 내부 기능이다 |
| 2 | Pose 좌표계 | `slam` = stella 월드를 2D로 투영한 좌표계 (`nav/frames.py`). 지도가 초기화될 때의 몸체 좌표계다. **단위가 임의**이고, 지도를 리셋할 때마다(epoch) 새 좌표계가 된다 |
| 3 | 지도 해상도 | Navigation Grid **0.05 m/cell** (`nav/grid.GridConfig`). `spatial/occupancy.py`도 0.05 m |
| 4 | 초기 Pose | twin: 시작 방향을 위(+y)로 놓고, 벽 점들을 감싸는 상자로 **twin 자체 좌표계**를 만든다 (미션맵이 아님). `slam_pose align`: 운영자가 바닥 기준점 3곳 이상에 로봇을 두고 `Sim2.fit`. `LocalizationManager.set_initial_pose`는 기본으로 꺼져 있다 |
| 5 | IMU · 초음파 반영 | IMU 자이로 yaw는 펌웨어 회전 정지와 dead reckoning(`open_loop.dead_reckon`)에 쓰인다. SLAM에는 융합하지 않는다. 초음파는 twin의 Scale 추정, open_loop의 벽 보정, 벽 점에 쓰인다 |
| 6 | 이동 거리 Scale | 단안이라 원래 Scale이 없다. twin: 직선 한 걸음 동안 초음파 거리 변화 ÷ SLAM 변위의 중앙값(실패하면 시간×속도 0.085 m/s). `slam_pose`: 기준점 Sim2 fit |
| 7 | Occupancy Grid 갱신 | `NavGrid`: blueprint 정적 장애물 + 동적·관측 층. `spatial/occupancy`: 초음파 log-odds. twin 벽 점은 Planner 장애물이 아니다 |
| 8 | 과거 Pose · 관측 기록 | `SlamRun`이 프레임마다 Pose를 `frames.jsonl`에 저장한다. twin 기록 JSON에는 정지 자세별 SLAM Pose, dead reckoning, 초음파가 있다. **다만 행마다 시각이 없다** |
| 9 | Map Correction · Loop Closure | stella 내부 Pose Graph와 루프 폐합이 있다. **외부(마커) 절대 제약을 넣는 API는 없다.** PC 쪽 지도 보정은 없었다 |
| 10 | A* 지도 = 대시보드 미니맵? | **같은 `map` 좌표계**다 (blueprint 평면, 왼쪽 아래 원점, m, `blueprint_compat`). 단, twin 지도는 자체 좌표계라 대시보드 미니맵과 위치·크기가 다르다 (이번 문제의 원인) |
| 11 | 기존 Pose 공급원 | SLAM(카메라)이 LOCALIZED이면 SLAM + Sim2. 아니면 자이로/시간 dead reckoning(+초음파 벽 보정) |
| 12 | 카메라 → 몸체 변환 | `spatial/frames.Extrinsics`: pitch 0 **가정**, 카메라가 몸체 중심 앞 약 12 cm (11-25 운영자 추정, `--cam-x-m`). 실측·보정은 하지 않았다 |

### A-2. 기능 구분

| 구분 | 기능 |
|---|---|
| 이미 구현 | stella_vslam 실행·저장·재위치, `Sim2`(Umeyama), `LocalizationManager`(상태·정합·사전 지도), A*, `PathFollower`, footprint 안전, twin 탐색, 체커보드 보정(mechdog-01, RMS 0.50 px), ArUco 거리(DICT_4X4_50) |
| 구현됐지만 실물 미검증 | 사전 지도 + Sim2 기준점 정합(E5), twin 클릭 목표 (11-26 결과는 dead reckoning 추정뿐), 카메라 장착값 |
| 이번에 새로 구현 | AprilTag 생성·검출, 평면 제약 마커 Pose, SLAM↔지도 견고 정합(Scale 보류 규칙 포함), Pose Correction, PC 쪽 Pose Graph 지도 재추정, 디버그·배치 화면, Navigation 브리지 |

기존 SLAM 알고리즘은 바꾸지 않았다. 마커는 SLAM **바깥**에서 정합·보정한다.

### A-3. 좌표계와 변환 (구현 기준)

| 좌표계 | 정의 |
|---|---|
| `map` | 미션맵 절대 좌표. 원점 왼쪽 아래, x 오른쪽, y 위쪽(도면), z 바닥 위 높이, m. yaw는 +x에서 반시계 |
| `slam` | stella 월드 2D 투영. 임의 단위, epoch마다 새 좌표계 |
| `odom` | dead reckoning (m, Scale은 공칭값) |
| `base_link` | 몸체: x 앞, y 왼쪽, z 위. 원점은 몸체 중심을 바닥에 내린 점 |
| `camera` | OpenCV: x 오른쪽, y 아래, z 광축 |
| `tag_<id>` | 마커 중심, x는 마커를 보는 사람의 오른쪽, y 위, z는 벽에서 실험장 안쪽 |

`T_a_b` = a 좌표계에서 본 b의 자세 (`p_a = T_a_b · p_b`). 곱하는 순서:

```
T_cam_tag  = solvePnP(모서리, 실측 크기, K, dist)          카메라 ← 마커
T_map_tag  = layout (실측 x, y, z, facing, roll)          지도   ← 마커
T_map_cam  = T_map_tag · T_cam_tag⁻¹                      지도   ← 카메라
T_map_base = T_map_cam · T_base_cam⁻¹   (장착값)           지도   ← 몸체
(x, y, yaw) = T_map_base 평행이동 x, y / atan2(R10, R00)
벽 마커 회전 (roll 0): x_tag = (−sin f, cos f, 0), y_tag = (0, 0, 1), z_tag = (cos f, sin f, 0)  (f = facing)
```

SLAM과 마커는 **카메라 점**(카메라 위치 + 몸체 heading)으로 정합한다. 몸체 Pose는 출력할 때 장착 레버(0.12 m)를 빼서 구한다.
이유: 단안 SLAM은 Scale이 없어서 기존 투영(`camera_to_map`)에서 레버가 빠진다. 레버를 정합 안에 섞으면, 회전할 때마다 12 cm 오차가 Sim2에 섞여 들어간다.

## B. AprilTag 생성

| 항목 | 값 |
|---|---|
| Family | `tag36h11` (OpenCV 5.0 내장 `DICT_APRILTAG_36h11`, **새 라이브러리 없이** 생성·검출) |
| ID | 0, 1, 2, 3, 4, 5 (패턴 6개 모두 다름, 자동 확인) |
| 크기 정의 | **검은 사각형 바깥 한 변** = 8 모듈 (데이터 6 + 검은 테두리 1+1). 흰 여백은 포함하지 않는다. 검출 모서리와 같은 경계다 |
| PNG | `tag36h11_id_0N.png`: 40 px/모듈, 흰 여백 2모듈, 아래쪽 라벨 밴드(패턴 밖). 정사각형 패턴 |
| PDF | `apriltags_print.pdf`: A4 2쪽, 검은 사각형 **70.0 mm**(벡터 모듈이라 확대해도 깨지지 않음), 흰 여백 8.75 mm, 자르는 점선, 100 % 인쇄·자동 배율 끄기·실측 안내, 100 mm 검사 눈금, 마커별 ID·크기·실측 기입란 |
| 자동 검증 | PNG를 다시 읽어 검출 → ID 일치, 1회만 검출, 정사각형(변 비율 < 1.01), 모듈 패턴 = 생성 코드. PDF는 벡터 사각형을 다시 래스터화해 같은 검사를 하고, 크기가 70.000 mm인지 확인 |
| 실측 반영 | `measured_size_m`가 없으면 그 마커는 쓰지 않는다. 공칭값은 `allow_nominal_size`를 켰을 때만 쓰고, 그때는 fix에 `size_source: nominal`이 붙고 오차를 더 크게 잡는다. 실측이 공칭과 3 % 넘게 다르면 경고(프린터 배율 의심) |

출력·부착 방법: `services/localization/markers/README.md` 3~5장.

## C. 마커 위치 설정

- 120×180 cm 제안 배치(ID 0 상단 좌, 1 상단 우, 2 좌측 중앙, 3 우측 중앙, 4 하단 좌, 5 하단 우). 위치는 실험장 비율로 정해 두었다.
  `layout propose --width-m 3.0 --height-m 2.7`로 같은 배치를 만들 수 있다. **300×270은 설정만 가능하고, 배치·시험은 하지 않았다.**
- 마커마다 저장하는 값: ID, Family, 공칭·실측 크기, 제안 위치(`proposed`, 계획용), 측정 위치(`measured` x·y·z), 벽면, facing, roll, status, 검증 메모.
- **측정하지 않은 값을 측정값처럼 쓰지 않았다.** `measured`는 전부 null, status는 전부 `planned`, 사용 가능 마커는 0개다 (테스트 `test_committed_layout_is_a_proposal_only`).
- 사용자가 측정할 것: 마커 중심 x, y, z, 인쇄 크기, (비스듬하면) facing. 로봇 시작 위치. 카메라 장착 x, z, pitch.
- 시각화·편집: `layout-serve` (127.0.0.1:8099). 지도, 벽면, 마커 방향, 시작 위치를 보여 주고, 등록·수정·삭제와 저장 시 검증을 한다. **Part A 대시보드는 손대지 않았다.**

## D. AprilTag Localization

### D-1. 영상 입력

- 별도 스트리밍을 만들지 않았다. `SlamRun.input_listeners`(이번에 추가한 콜백 1개)로 **엔진에 보내기 직전의 JPEG**를 받는다.
  엔진 결과(`frame_listeners`)도 같은 seq로 오므로, **같은 이미지**의 마커 fix와 SLAM Pose를 짝짓는다. 카메라와 SLAM 사이 시간차는 구조상 0이다.
- 시각은 그 프레임의 PC 수신 시각이다. ESP32 카메라는 촬영 시각을 주지 않는다(README §3).
- 카메라만 쓰는 모드: 기존 `slam/frames.LiveFeed` 또는 녹화를 재사용한다 (`detect`).
- 출력 필드: frame_id, seq, timestamp(+ basis), robot_id, 이미지 크기, 마커 ID, 모서리 좌표, 변 길이, 원근 비율, 화면 가장자리 거리, 품질, 플래그(`small` / `near_image_border` / `strong_perspective` / `not_convex`), 거절된 후보 수.

### D-2. 검출

검출기는 OpenCV ArucoDetector(AprilTag 사전, `CORNER_REFINE_APRILTAG`)다. 등록 ID만 위치 계산에 쓰고, 미등록 ID는 `unregistered`로 따로 보고한다. 검출되지 않은 마커를 만들어 내지 않는다.

### D-3. 카메라 캘리브레이션

| 항목 | mechdog-01 | 비고 |
|---|---|---|
| fx, fy | 551.0, 555.2 | 체커보드 161장, RMS 0.50 px (11-09) |
| cx, cy | 160, 120 | **화면 중앙에 고정한 가정값** → `calib-check` 경고 |
| 왜곡 | k1 −0.122, k2 0.588, p1 0.0047, p2 −0.0061 | |
| 해상도 | 320×240 (스트림이 다르면 자동 비례 조정) | |
| 장착 x | 0.12 m **추정** | 실측 필요 |
| 장착 z, pitch | **미측정 / 0 가정** | 실측 필요 |

기존 보정 도구(`calib-capture`, `calibrate`, README §7)를 그대로 쓴다. 보정 파일이 없거나 `assumed`이면 **마커 Pose를 거부한다** (`check_camera`). 초점거리를 지어내지 않는다.
로봇마다 보정 파일과 장착값이 따로 있다 (`config/apriltag/robots.yaml`). mechdog-02~04는 보정 파일이 없어서 거부 상태다.

### D-4. 절대 Pose 계산

1. `solvePnPGeneric(IPPE_SQUARE)` → 6-DoF 해 2개 (초기값·진단용)
2. **평면 제약 LM:** 로봇은 바닥에 서 있다. 그래서 (x, y, yaw)만 추정하고, 카메라 높이·pitch는 장착값을 쓴다. 높이를 모르면 z를 함께 추정한다.
   이유: 모의 시험에서 1.2 m 앞 정면 7 cm 마커의 IPPE 두 해가 **둘 다** ±7° 기울었고, 카메라 높이가 14 cm 틀렸다. 평면 모델로 풀었더니 오차가 0.3 cm로 줄었다.
3. 몸체가 실험장 밖(벽 4 cm 안쪽 기준)에 놓이는 해는 버린다. 거울 해는 보통 벽 속이나 밖에 놓인다.
4. 오차가 비슷한 해가 두 개 남으면 모호하다고 판단하고 거부한다. 사전 Pose가 있으면 그것으로 고른다.
5. 거부 조건: 재투영 > 2 px, 평면 모델 오차가 자유 6-DoF보다 1.5 px 넘게 큼(마커 높이·facing·pitch가 틀렸을 가능성), 마커 < 12 px, 거리 > 3 m, 관측각 > 65°, 위치 표준편차 > 20 cm(약한 기하)
6. 불확실성: LM 공분산 σ²(JᵀJ)⁻¹ (σ = max(RMS, 0.5 px)) + 장착·크기 항. **추정치이고, 검증된 오차 모델은 아니다.**

여러 마커가 보일 때: 마커별 Pose → 서로 맞는 묶음 중 **과반**인 것만 사용 → 그 묶음의 모든 모서리로 공동 평면 추정.
과반이 없으면 사전 Pose와 맞는 쪽을 고르고, 사전 Pose도 없으면 **fix 없음**(`conflict`). 무조건 평균하지 않는다.
마커 하나하나는 모호하지만 둘을 합치면 하나로 정해지는 경우는 공동 추정으로 푼다.

### D-5. 정확도 (모의 시험, `simulate sweep`)

실제 mechdog-01 보정값으로 렌더링했다. 노이즈 1.5 gray level, 모션 블러 없음. 위치 7×11 × 방향 12 = 924 자세. **이상적인 조건이라 실물에서는 이보다 나쁠 것이다.**

| 마커 크기 | 마커가 보인 자세 | fix 비율 (보인 것 중) | 위치 오차 중앙 / p95 / 최대 | yaw 중앙 / p95 | 오차 > 3σ |
|---|---|---|---|---|---|
| 7 cm | 319 / 924 | 58 % | 0.85 / 8.32 / 15.5 cm | 0.59° / 3.38° | 0 % |
| 10 cm | 295 / 924 | 76 % | 0.57 / 4.21 / 6.7 cm | 0.48° / 1.98° | 0 % |

한계:
- 카메라 화각이 32°로 좁아서 무작위 자세의 약 1/3에서만 마커가 보인다.
- 1 m 넘게 떨어진 정면 7 cm 마커 하나로는 heading·좌우 위치가 잘 정해지지 않는다. 이런 관측은 약한 기하로 거부한다 (정직한 결과이고, 오류가 아니다).
- 10 cm 마커를 권장한다.
- 보고된 표준편차는 보수적이었다 (오차/σ의 p95 = 0.84).

## E. SLAM 보정

### E-1. SLAM Pose와 절대 Pose 비교

fix마다 SLAM 예측 Pose(정합 + 국소 보정)와 마커 Pose를 비교한다. 위치 오차, heading 오차, 시각, 마커 ID, 신뢰도를 세션 로그와 이벤트에 남긴다.
마커 Pose도 정답으로 취급하지 않는다. 분산으로 가중해서 합치고, 마커별로 상태를 추적한다.

### E-2. 좌표계 정합 (`alignment.py`)

| 단계 | 조건 | 결과 |
|---|---|---|
| 회전만 | 대응점 1개, Scale 모름 | heading만 사용. 위치는 내지 않는다 |
| Rotation + Translation (SE2) | Scale을 알 때 (twin 초음파 Scale, 이전 추정값, odometry = 1) | 1점 RANSAC(heading 포함) |
| Similarity (+ Scale) | 대응점 ≥ 3, 공간 분포 ≥ 0.30 m, 서로 다른 시각 ≥ 3, leave-one-out Scale 퍼짐 < 5 % | 2점 RANSAC + Umeyama. **하나라도 모자라면 Scale 보정을 보류**하고 기존 값을 유지한다 |

이상치 처리:
- 실시간: 최근 시간 창(25 s, 분포 0.6 m 이상이 될 때까지 뒤로 넓힘)의 합의에서 벗어나는 fix는 적용하지 않는다. 그 fix가 대부분 이상치인 마커는 `suspect`로 표시하고 무시한다.
- 오프라인: 앞뒤 ±20 s 이웃 fix들의 합의에서 벗어나는 fix만 Pose Graph 제약에서 뺀다.
- 전체를 한 번에 맞추는 Sim2로 이상치를 판단하면, 휘어지며 쌓이는 드리프트를 이상치로 잘못 버린다. 처음 구현(전역 합의)에서 Test D·E가 실패한 원인이 이것이었다.

### E-3. Robot Pose Correction (A, `fusion.py`)

`pose_map = local ⊕ align(ref)`

| 정책 | 내용 |
|---|---|
| 보정 | 예측과 fix를 분산으로 가중해 합친다 (위치·heading 각각 스칼라 Kalman gain). 정합은 원래 fix 값으로 맞춘다 |
| 큰 점프 | max(15 cm, 3σ)를 넘으면 바로 적용하지 않고 대기한다. **서로 맞는 fix 3개 + 서로 다른 마커 2개 이상**이면 재위치로 인정한다 (`relocalized`, 재계획 요청). 마커 하나가 잘못 등록돼 있으면 혼자서 Pose를 끌고 갈 수 없다 |
| 이동 중 | 신뢰할 만한 예측이면 **출력 Pose** 변화를 fix당 5 cm·5°로 제한한다 (A*가 흔들리지 않게). 예측이 약하면(σ > 8 cm) 바로 바꾼다 |
| 마커 미검출 | SLAM으로 계속 추정한다. σ = fix σ + 0.10 × 이동거리 + 0.02 × 회전 + 0.002 × 시간. 8 cm 넘으면 `uncertain`, **15 cm 또는 15° 넘으면 `lost`이고 자동 이동을 멈춘다.** 60 s 동안 fix가 없으면 경고 |
| 기타 | SLAM 지도 리셋(epoch 변경)이면 정합을 무효로 하고, 새 fix가 올 때까지 이동을 막는다. SLAM이 2 s 넘게 조용하고 더 새로운 fix도 없으면 `lost` |

### E-4. Scale Drift

- 실시간과 오프라인 모두 위 Sim2 규칙으로 처리한다. Test C(50 cm를 40 cm로 추정)에서 Scale을 1.2516(참값 1.25)으로 추정했다.
- 한 번 본 마커로는 Scale을 정하지 않는다 (테스트 `test_single_correspondence_never_sets_scale`, `test_one_fix_is_not_enough_for_map_correction`).

### E-5. SLAM Map Correction (B, `reestimate.py`)

| 단계 | 내용 |
|---|---|
| 1 | 세션 로그(`apriltag-session.v1`: SLAM 카메라 점, fix, 초음파)를 읽고, 가장 많이 나온 SLAM epoch를 고른다 |
| 2 | 견고한 Sim2 정합으로 전체 오프셋·회전·Scale을 맞춘다 |
| 3 | **2D Pose Graph**(Gauss-Newton). 노드 = SLAM Pose(2 cm·3° 간격) + fix 시각. 간선 = Scale을 곱한 SLAM 증분(σ는 걸음 길이에 비례). 사전 제약 = 마커 fix. χ² 검사로 떨어지는 제약을 빼고 다시 푼다 |
| 4 | 기록된 초음파 측정을 보정 Pose에서 다시 투영해, 실험장 크기의 log-odds 격자(`spatial/occupancy.py` 모델 재사용)를 **다시 만든다** |
| 5 | 전/후 비교: 벽 점의 실험장 경계 거리, 점유 셀 경계 거리, (모의) 궤적 오차, 버린 fix 목록. JSON + PNG |

- **Occupancy Grid를 이미지로 확대·축소하지 않는다.** 전/후 격자의 크기와 해상도가 같다는 것을 테스트로 확인한다.
- stella 엔진 안의 Pose Graph에는 마커 제약을 넣을 수 없다. 그래서 재추정은 PC 쪽 기록으로 한다.
- 엔진의 3D 지도(Map Point)는 고치지 않는다. 고쳐지는 것은 Part B가 쓰는 2D 지도와 궤적이다.
- 실시간 SLAM을 다시 최적화하려면 엔진 API에 절대 제약을 넣는 기능이 필요하다 (`slam_engine/` 수정). 이번 범위에는 넣지 않았다.

### E-6. 모의 시험 결과 (`simulate scenarios`, 판정 기준은 실행 전에 `scenarios.CRITERIA`에 고정)

가상 경로: 120×180 안의 3줄 왕복(약 150 s, 0.085 m/s, 제자리 회전). fix는 가장 가까운 마커에서 1 Hz로 얻는다. fix 노이즈 σ = 0.5 cm + 2 % × 거리. 초음파는 1 Hz.
Pose 오차는 시스템이 이동을 **허용한** Pose 기준이다. `lost`로 선언한 구간은 오차에서 빼고 비율로 따로 보고한다.

| Test | 조건 | Pose Correction: 보정 평균 / 최대, 보정 전 최대 | Map Correction: 벽 정합 오차 전 → 후, 궤적 오차 전 → 후 | 판정 (Pose / Map) |
|---|---|---|---|---|
| A | 지도 전체 10 cm 이동 | 1.40 / 4.71 cm, 10.0 cm | 3.59 → 1.06 cm, 10.0 → 1.07 cm | 통과 / 통과 |
| B | 좌표계 8° 회전 | 1.40 / 4.71 cm, 25.4 cm | 7.57 → 1.06 cm, 17.1 → 1.07 cm | 통과 / 통과 |
| C | Scale 0.8 (50 cm → 40 cm) | 1.46 / 5.19 cm, 38.4 cm. Scale 1.2516 | 18.6 → 1.06 cm, 25.4 → 1.07 cm. Scale 1.2515 | 통과 / 통과 |
| D | 누적 드리프트 (3°/m, Scale 0.9) | 1.64 / 5.28 cm, 23.9 cm | 7.31 → 1.05 cm, 10.5 → 1.06 cm | 통과 / 통과 |
| E | 마커 40 s 가림 + 드리프트 | 1.91 / 5.28 cm. 가림 동안 σ 증가 → 이동 중단, 재인식 10 s 안에 < 5 cm. 이동 허용 68 % | 5.29 → 1.36 cm, 8.9 → 1.3 cm | 통과 / 통과 |
| F | 마커 3을 25 cm 잘못 등록 + 이상치 5 % | 마커 3 fix 2개 거부, 이상치 3개 대기(적용 안 함). 초기 4 s 이후 최대 6.7 cm (초기 부트스트랩 포함 시 11.0 cm) | 3.57 → 0.99 cm. fix 4개를 제약에서 뺌 | 통과 / 통과 |

주의:
- E에서는 실시간 합의 검사가 드리프트 중의 **정상 fix 6개도 거부**했다. 그래도 기준은 통과했다. 하지만 실제 드리프트가 더 크면 보정이 늦어질 수 있다. M4·M5에서 확인이 필요하다.
- F의 기준(< 8 cm)은 "정합 부트스트랩(첫 fix 5개) 이후"로 정의했다. 이 정의는 CRITERIA에 적혀 있다.
- 처음 구현에서는 F의 Pose 판정이 실패했다. 원인을 고친 과정은 G장에 적었다.

### E-7. 구현 완료 / 미완료

| 기능 | 상태 |
|---|---|
| Robot Pose Correction | **완료** (모의). 실물 미검증 |
| SLAM Map Correction: 2D 궤적 + Occupancy Grid 재추정 | **완료** (모의). 실물 세션 로그 없음 |
| stella 엔진 내부 지도(3D)·실시간 Pose Graph에 마커 제약 넣기 | **미완료**. 엔진 TCP API에 절대 제약 입력이 없다. `slam_engine/`에 제약 메시지와 재최적화를 추가해야 한다 |
| twin 기록 JSON → 재추정 | **미지원**. 11-26 twin 기록 행에 시각이 없다. 앞으로 `twin --apriltag`이 시각이 있는 세션 로그를 따로 남긴다 |

## F. Navigation 연동

- A*가 쓰는 좌표계는 `map`(blueprint 평면)이다. 마커 Pose도 같은 좌표계로 낸다. 실험장 크기와 사용자가 지정한 작업 구역은 바꾸지 않는다 (layout은 읽기만 한다).
- **Path Follower:** `TagPoseSource`가 보정 Pose를 준다. 이동이 허용될 때만 `valid`이다. 이동하기 전에 Pose를 무효로 하고, 이동이 끝난 뒤의 Pose만 받는다.
  위치를 모르거나 불안전하면 Pose가 없다 → Follower가 멈춘다. 큰 보정으로 경로에서 벗어나면 Follower에 원래 있던 이탈 검사(10 cm)가 재계획한다. Follower 알고리즘은 바꾸지 않았다.
  - 시험: 실제 `PathFollower` + 모의 로봇, SLAM Scale 0.8 + 오프셋. 마커 보정 Pose로 목표 0.6, 1.2에 도착했다 (실제 위치 기준 15 cm 안).
  - 같은 조건에서 마커를 없애면 σ가 커지고 Pose가 사라져, 로봇이 목표 전에 멈췄다.
- **twin / open_loop:** `--apriltag`는 선택 옵션이다.
  - 이동한 뒤 보정 Pose가 허용 상태이면 그것을 쓴다. 아니면 기존 SLAM / dead reckoning을 쓴다.
  - 탐색이 끝났을 때 마커 정합에 미터 단위 위치가 있으면, twin 상자 대신 **실제 미션맵(120×180)** 위에 벽 점과 로봇을 놓는다.
  - 옵션을 빼면 기존과 같다. 실물 실행은 하지 않았다.
- **Dashboard:**
  - 독립 디버그 화면(`watch`, 127.0.0.1:8098)이 미니맵 위에 SLAM 추정(파랑), 최근 마커 fix(주황), 보정 Pose(초록 + σ 원)를 겹쳐 그린다.
  - 함께 표시하는 것: heading, 최근 마커 ID, 마지막 fix 이후 시간, 보정량, 정합 모드·Scale·잔차, 상태, 경고, 의심 마커, 이벤트.
  - **Part A 대시보드 변경 제안 (구현 안 함):** 기존 `RobotPose`(`dogistics/robots/{id}/pose`) 계약으로 보정 Pose를 그대로 보낼 수 있다. `publish_fused`가 `source: apriltag_fused`, `position_std_m`, `heading_std_rad`를 채운다.
    대시보드에서 `localization_status` / `source`를 표시하는 것은 Part A 담당자와 협의가 필요하다.
    마커 ID·보정량까지 보이려면 새 토픽(예: `dogistics/robots/{id}/localization/apriltag`)을 계약에 추가해야 한다. `contracts/`는 바꾸지 않았다.
- **마커 미검출 시 안전:** E-3 표 참고. 정리하면 `lost` / `unlocalized` / SLAM 리셋 / SLAM 무응답이면 이동 금지다.

## Phase 9. 다중 로봇

- 레이아웃(마커 지도)은 하나를 공유한다. 마커 ID는 미션맵 전체에서 고유하다.
- 보정 파일, 장착값, `TagLocalizer`(정합·보정·마커 상태)는 로봇마다 따로다. `FleetLocalization`은 `robot_id`로만 나눈다.
- 다른 로봇의 fix는 거부한다. 한 로봇에서 생긴 의심 마커 판정도 그 로봇에만 적용된다 (테스트 `test_fleet_isolation`).
- 동시 실물 시험은 하지 않았다 (요구 범위 밖).

## G. 테스트

| 파일 | 개수 | 내용 |
|---|---|---|
| `test_apriltag_markers.py` | 15 | ID 0~5 생성·재검출, 중복 없음, PNG 크기·여백, PDF A4·70 mm·패턴·겹침, 커밋된 파일 검증, 회전 행렬, layout(제안 전용, 검증 규칙, 실측 정책, 저장·불러오기) |
| `test_apriltag_pose.py` | 15 | 정면, 정면 원거리(약한 기하 거부, 가까우면 통과), 비스듬함, 원거리 공동 추정, 다중, 일부 가림(틀린 Pose 없음), 마커 없음, 미등록 ID, yaw 회전, 장착 레버, 잘못된 마커(conflict → prior), 높이 불일치 거부, free6dof, 미보정 카메라 거부, mechdog-01 실제 보정 로드, z-free |
| `test_apriltag_fusion.py` | 17 | Scale 보류 규칙, RANSAC 이상치 마커, 국소 합의, 미위치 상태, 오프셋 보정·전파, σ 증가 → 이동 중단, 점프는 마커 2개 이상, 이동 중 제한, SLAM 리셋, 타임스탬프 불일치, SLAM 무응답, fix만 있는 모드, 로봇 격리, TagPoseSource 계약, **실제 PathFollower 주행 / 마커 없으면 정지**, RobotPose 반영 |
| `test_apriltag_mapping.py` | 12 | Test A–F (Pose / Map 따로 판정, 격자 크기 불변, 과신 < 2 %), Scale 추정, fix 1개로는 지도 보정 안 함, 세션 로그 왕복, Pose Graph, 경계 거리·격자 |

- 신규 **59개 통과**. localization 전체 **494 passed** (서비스 venv, torch 포함). 루트 `.venv`에는 torch가 없어 기존 MARL 테스트 5개가 import에서 실패한다. 이번 변경과 관계없다.
- 개발 중 고친 결함:
  - 정면 원거리에서 생기는 IPPE flip → 평면 제약 모델
  - 전역 합의가 드리프트를 이상치로 봄 → 시간 창·국소 합의
  - 정합을 다시 맞출 때 보정량 제한과 충돌 → 출력 Pose 기준 제한
  - SLAM 리셋 뒤 옛 fix를 "tracking"으로 보고 → 무효화
- 실물 미검증: 실제 검출률·정확도, 조명·모션 블러, 카메라 장착값, 실제 초음파 재투영, twin `--apriltag` 주행, MQTT 발행.
- 성능 비교 방법: I장 M1–M7. 마커 기반 값과 **독립 실측**(줄자, 바닥 격자)을 같은 표에 기록한다.

## H. Git

- 브랜치: `feature/part-b-apriltag-map-localization` (기준 `4ea59f4`, feature/mechdog-twin-explore HEAD)
- 새로 만든 파일:
  - `services/localization/src/localization/apriltag/` (12개 모듈 + `viewer/index.html`)
  - `services/localization/markers/` (PNG 6, PDF, yaml, README, generate_tags.py, generate_report.json)
  - `services/localization/config/apriltag/robots.yaml`
  - 테스트 4개
  - 이 보고서
- 수정한 파일 (모두 Part B):
  - `slam/session.py` (`input_listeners` 콜백 추가, 기존 동작 그대로)
  - `nav/open_loop.py`, `nav/twin.py` (`--apriltag` 선택 옵션)
  - `requirements.txt` (+PyYAML 6.0.2)
  - `README.md` §28
- 다른 파트 변경 없음: Arduino·MicroPython 펌웨어, Part A 대시보드, Part C, Part D, `contracts/`, A*/MARL 핵심.
- `firmware/.../config.h`의 로컬 변경(HIWONDER 빌드 설정)은 커밋하지 않았다.

## I. 실제 실험 가이드

준비: `services/localization`에서 `$env:PYTHONPATH="src"`, `..\..\.venv\Scripts\python -m localization.apriltag ...`.
로봇이 움직이는 단계는 사용자가 승인하고 직접 실행한다.

1. **PDF 출력:** `markers/apriltags_print.pdf`, 100 % 실제 크기, 자동 배율 끄기. 100 mm 눈금 확인 (markers/README §3)
2. **마커 크기 확인:** 검은 사각형 한 변을 자로 잰다 → `layout set --id N --size-mm 70.2`
3. **벽에 부착:** 제안 위치 근처, 안쪽을 향하게, 렌즈 높이 근처에 붙인다. 가림이 없는지 확인한다
4. **좌표 입력:** 줄자로 중심 x, y, z를 잰다 → `layout set ... --status measured` 또는 `layout-serve` → `layout validate`로 오류 0 확인
5. **카메라 캘리브레이션:** `calib-check`. 장착 x·z·pitch를 재서 `config/apriltag/robots.yaml`에 넣고 status를 measured로 바꾼다. 보정을 새로 할 때는 README §7
6. **검출 실행 (M1, 로봇 정지):** 바닥 기준점 3곳 이상(줄자로 잰 x, y, heading)에서 `detect --live --seconds 20 --truth X,Y,YAW`. 기록: 검출률, 평균 위치 오차(cm), heading 오차, 퍼짐, 보고 σ
7. **SLAM과 마커 동시 표시:** `watch --sonar` (사전 지도가 있으면 `--map-in`) → `http://127.0.0.1:8098`
8. **이동 중 오차 (M2–M6):** `watch`를 켠 채(또는 `twin --confirm-motion --apriltag`) 이동한다. 단계마다 정지 후 줄자로 실측한다

   | 단계 | 기록할 값 |
   |---|---|
   | M2 직선 | SLAM 이동량, 마커 이동량, 줄자 이동량 → SLAM 이동 거리 오차율(%) |
   | M3 회전 | SLAM yaw, 마커 yaw, 각도기·바닥선 yaw |
   | M4 여러 위치 | 위치별 평균·최대 위치 오차 (보정 전 / 후) |
   | M5 가림 후 재인식 | 가림 시간, σ 변화, 이동 중단 여부, 재인식 후 오차 |
   | M6 지정 좌표 | 클릭 목표 vs 줄자 최종 위치 → 목표 도달 오차(cm) |

   공통 기록: 마커 검출 성공률(%), 절대 Pose 갱신 주기(fix/s, 디버그 화면 통계)
9. **지도 재추정 저장 (M7):** `reestimate data/outputs/apriltag/<..._watch_mechdog-01>.jsonl` (twin은 `data/outputs/nav_follow/<시각>_apriltag_session.jsonl`) → `reestimate.json`, `map_before_after.png`. 지도 경계 정합 오차를 전/후로 비교한다
10. **기존 시스템으로 복귀:** `--apriltag`를 빼고 실행하면 기존과 같다. 펌웨어·계약·대시보드는 바뀌지 않았다

**측정하지 않은 정확도는 성능 결과에 넣지 않는다.** 실물 결과가 나오면 이 보고서의 표(E-6, D-5)와 별도로 "실측" 표를 만든다.

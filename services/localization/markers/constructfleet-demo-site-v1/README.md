# ConstructFleet AI 시연맵 AprilTag — 출력·설치·측정 가이드

- 사이트 ID: `constructfleet-demo-site-v1`
- 계획 크기: 2440 × 2730 mm. 설치 후 실측값으로 확인해야 합니다.
- 생성 명령: `python -m localization.apriltag.release_markers` (services/localization에서, `PYTHONPATH=src`)
  - 기존 생성기 `apriltag/tags.py`를 그대로 사용합니다.
  - 패턴은 OpenCV `tag36h11` 사전에서 가져옵니다.
  - 생성할 때마다 PNG·SVG·PDF를 다시 읽어 검출로 확인합니다.

## 1. 구성

| 종류 | ID | 크기(검은 정사각형 한 변) | 역할 | 파일 |
|---|---|---|---|---|
| 고정 기준 마커 | 10–21 (12개) | 120 mm | **Static Landmark**: 위치 추정 기준 | `site/site_markers_A4.pdf`, `site/svg`, `site/png`, `site/marker_manifest.json`, `site/placement_plan.pdf/.svg`, `constructfleet-demo-site-v1.layout.yaml` |
| 블레이드 마커 | 30, 31, 32 | 50 mm | **Dynamic Object Marker**: 블레이드와 함께 움직임 | `blade/blade_markers_A4.pdf`, `blade/svg`, `blade/png`, `blade/blade_marker_manifest.json`, `blade/blade_mounting_guide.pdf` |
| 기존 호퍼 마커 (변경 없음) | 0, 6, 7, 8, 9 | 84 / 84 / 40 / 30 / 30 mm | 호퍼 정렬 | `markers/marker_layout.yaml`, `markers/hopper/` |

- Family는 기존과 같은 `tag36h11`입니다. 검출기, 위치 추정기, 호퍼 제어기를 바꾸지 않습니다.
- ID 1–5는 연습맵 벽에서 쓰던 번호라 피했습니다.
- 블레이드 마커는 **월드 기준점이 아닙니다.** 고정 마커 배치 파일에 절대 넣지 마세요.
  - 이 배치 파일에 없는 ID는 위치 추정기가 "등록되지 않은 마커"로만 보고하고, 위치 보정에는 쓰지 않습니다.
  - 블레이드 위치와 방향은 블레이드 객체의 관측으로만 씁니다.
- 고정 마커 12개 안에 호퍼 마커를 넣는 구성도 가능합니다. `release_markers.generate(site_ids=...)`로 ID를 바꾸면 됩니다. 다만 예약 ID와 겹치면 생성 단계에서 거부합니다.

### 크기 선택 근거 (시뮬레이션, 실물 검증 전)

실제 위치 추정기와 1호기 렌즈(320×240) 모델로, 정면에서 마커 하나를 볼 때를 계산했습니다.

| 크기 | 고정점이 통과하는 최대 거리 | 그 거리의 위치 표준편차 | 2.2 m에서 검출 크기 |
|---|---|---|---|
| 84 mm (기존) | 약 0.6 m | 8.7 cm | 21 px |
| 100 mm | 약 0.6 m | 5.9 cm | 25 px |
| **120 mm** | **약 1.0 m** | 11.7 cm | 30 px |

- 1 m보다 멀면 마커 하나만으로는 위치를 확정하지 않습니다(추정기 한계 20 cm, 이동 기준 15 cm).
- 먼 곳에서는 두 마커를 함께 보는 합동 계산과 SLAM 정합을 씁니다.
- 실제 카메라 검출 시험은 인쇄한 뒤에 해야 합니다(아래 5절).

## 2. 인쇄

1. PDF를 **실제 크기(100 %)**로 인쇄합니다. "페이지에 맞춤", "큰 페이지 축소" 같은 자동 배율 기능을 모두 끄세요.
2. 각 페이지 아래의 **100 mm 자 눈금**을 실제 자로 재서 정확히 100 mm인지 확인합니다.
3. 무광 용지나 무광 라미네이트를 쓰세요. 반사가 있으면 검출이 불안정해집니다.
4. 마커마다 **검은 정사각형의 바깥 변**을 자로 재서 기록합니다.
   - 고정 마커: 120 mm 기준, 블레이드 마커: 50 mm 기준
   - 이 값이 위치 추정에 쓰는 `tagsize`입니다. 흰 여백이나 종이 크기가 아닙니다.
5. 점선을 따라 자르되, **흰 여백은 남깁니다.**
   - 고정 마커 여백 30 mm, 블레이드 마커 여백 12.5 mm(2모듈)
   - ID 글자는 패턴 바깥에 있습니다.

## 3. 고정 마커 설치

`site/placement_plan.pdf`를 따릅니다. 네 벽에 3개씩, 각 벽 길이의 1/4, 1/2, 3/4 지점에 붙입니다.

| ID | 벽 | 제안 중심 x, y (m) | 방향 |
|---|---|---|---|
| 10, 11, 12 | 아래 (y=0) | (0.61, 0), (1.22, 0), (1.83, 0) | 위쪽(+y) |
| 13, 14, 15 | 오른쪽 (x=2.44) | (2.44, 0.68), (2.44, 1.37), (2.44, 2.05) | 왼쪽(-x) |
| 16, 17, 18 | 위 (y=2.73) | (1.83, 2.73), (1.22, 2.73), (0.61, 2.73) | 아래(-y) |
| 19, 20, 21 | 왼쪽 (x=0) | (0, 2.05), (0, 1.37), (0, 0.68) | 오른쪽(+x) |

- **좌표계:** 원점은 왼쪽 아래 모서리입니다. x는 오른쪽, y는 위쪽이며, 방향각은 +x축에서 반시계 방향으로 잽니다. 대시보드 도면 좌표계와 같습니다.
- **높이:** 마커 **중심**을 바닥에서 약 130 mm에 둡니다. 일어선 MechDog의 카메라 높이입니다.
  - 카메라 세로 시야가 ±12°로 좁아서, 이 높이에서 많이 벗어나면 가까이 갔을 때 마커가 화면 밖으로 잘립니다.
  - 12-01 시험에서 앉은 자세일 때 이런 일이 실제로 있었습니다.
- **부착:** 벽에 평평하고 수직으로 붙입니다. 휘거나 들뜨지 않게 하세요.
- **가림:** 호퍼나 장비 뒤에 가려지지 않게 합니다. 가려지는 위치라면 같은 벽에서 옆으로 옮기고, 그 실측 좌표를 기록하세요.
- 흰 폼보드 벽은 특징점이 적어서, 벽의 큰 글자나 무늬도 SLAM 추적에 도움이 됩니다. 네 벽 모두에 이런 무늬가 있는지 확인하세요.

## 4. 측정과 등록 (측정 전에는 위치 추정에 쓰지 않음)

`constructfleet-demo-site-v1.layout.yaml`의 모든 마커는 처음에 `status: planned`, `measured: null` 상태입니다. 이 상태에서는 **위치 추정에 전혀 쓰이지 않습니다.**

설치한 뒤 마커마다 다음을 입력합니다.

```bash
PYTHONPATH=src python -m localization.apriltag layout set --layout markers/constructfleet-demo-site-v1/constructfleet-demo-site-v1.layout.yaml \
    --id 10 --x-cm 61.0 --y-cm 0.0 --z-cm 13.0 --size-mm 120.0 --wall bottom --status measured
PYTHONPATH=src python -m localization.apriltag layout validate --layout markers/constructfleet-demo-site-v1/constructfleet-demo-site-v1.layout.yaml
```

- `x`, `y`, `z`: 줄자로 잰 마커 **중심**의 좌표
- `size`: 자로 잰 검은 정사각형 한 변
- 실제 경기장 크기가 2440 × 2730 mm와 다르면 `site.width_m`, `site.height_m`도 실측값으로 고칩니다.

## 5. 검출 시험

- **파일 검사(자동):** `pytest tests/test_release_markers.py`
  - ID와 Family, 중복, PDF 안의 실제 크기, SVG를 다시 읽어 검출, manifest와 파일의 해시 일치, 블레이드 ID가 배치 파일에 없는지를 확인합니다.
- **인쇄물을 실제 카메라로 검출 (측정 전에도 가능, 위치는 계산하지 않음):** 카메라 중계(:8180)가 켜진 상태에서 실행합니다.
  ```bash
  PYTHONPATH=src python -m localization.apriltag.release_markers check-live       --url http://127.0.0.1:8180/mechdog-01/stream --seconds 15 --expect 10,11
  ```
  - 마커 앞 0.6 / 1.0 / 1.5 / 2.0 m에서 검출률(`detect_rate`)과 마커의 픽셀 크기(`side_px_median`)를 기록합니다. 위치 추정에는 약 45 px 이상이 필요합니다.
- **측정을 등록한 뒤, 위치 추정까지 시험:**
  ```bash
  PYTHONPATH=src python -m localization.apriltag detect --live --robot-id mechdog-01       --camera-url http://127.0.0.1:8180/mechdog-01/stream       --layout markers/constructfleet-demo-site-v1/constructfleet-demo-site-v1.layout.yaml --seconds 20
  ```
  - 측정된 마커가 하나도 없으면 이 명령은 실행을 거부합니다(의도된 동작).

## 6. 블레이드 마커

`blade/blade_mounting_guide.pdf`를 참고합니다.

- 블레이드 앞쪽 평평한 한 면에 30, 31, 32를 붙입니다. 접근하는 로봇의 카메라가 보는 면입니다.
- 마커 중심 사이 간격은 75 mm 이상으로 둡니다.
- 면이 곡면이거나 작으면, 평평한 브래킷이나 마커 보드를 블레이드에 고정하고 그 위에 붙입니다.
- **블레이드 좌표계:** 원점은 날 가장자리의 중심입니다. x는 미는 방향, y는 왼쪽, z는 위쪽입니다.
- 각 마커 중심의 위치를 이 좌표계에서 재서 `blade/blade_marker_manifest.json`의 `T_blade_tag`에 넣습니다. 장착점은 `T_blade_attach`에 넣습니다.
  - 측정하기 전에는 `status: to_measure`이고, 정밀 정렬을 하지 않습니다.
- YOLO 모델(`yolo26n_6cls_box.pt`)의 클래스는 ball, doll, robot, material, cone, box입니다. **blade 클래스가 없어서**, 블레이드를 찾고 정렬하는 일은 이 마커가 맡습니다.

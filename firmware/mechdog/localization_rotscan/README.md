# firmware/mechdog/localization_rotscan

Localization(Member 03) 실험용 로봇 스크립트. **제자리 근사 회전 스캔**을 로봇이 스스로 실행한다.
`firmware/mechdog/` 의 공식 펌웨어 작업(Member 01)과 분리된 별도 폴더이며, 출고 `main.py` 는 수정하지 않는다.

## 확인된 로봇 환경 (2026-11-09, mechdog-01)

| 항목 | 값 |
|---|---|
| 연결 | USB `CH340` (Windows `COM8`), 115200 bps, MicroPython REPL |
| 펌웨어 | MicroPython 1.21.0 (`MechDog with ESP32`, Hiwonder 빌드 2024-12-17) |
| 출고 파일 | `boot.py`(139 B), `main.py`(9,996 B, BLE 앱 제어 — 백그라운드 스레드 3개 실행 후 REPL 대기) |
| 이동 API | `HW_MechDog.MechDog.move(step_mm, angle_deg)` — step −100..100 (0 = 정지), angle −30..30 (+ = 좌회전). 제자리 회전 방법은 공식 문서에 없음 |
| 배터리 | 약 7.15 V (`Hiwonder.Battery_power()` = 7152) |

출고 `boot.py` / `main.py` 백업: `services/localization/data/robot_backup/mechdog-01_factory/` (Git 미추적, 벤더 코드 라이선스 미확인).

## 동작

`rotscan.py` 를 로봇 루트(`/rotscan.py`)에 업로드한다. PC 대시보드에서 시작하면 USB REPL 로 다음 명령이 실행된다:

```python
import rotscan
rotscan.start(mechdog, sonar=i2csonar, dist=lambda: _SONER_DISTANCE,
              step_mm=10, angle_deg=25, move_ms=1200, settle_ms=1200, steps=N, countdown_s=15)
```

1. **카운트다운 15 s** (초음파 LED 노랑 깜빡임) — 이 사이 USB 선을 빼고 물러난다.
2. **스텝 회전** (LED 파랑): `move(step_mm, angle_deg)` → `move_ms` 후 `move(0,0)` → `settle_ms` 정지 (PC 카메라가 이 사이 촬영) → 반복.
3. 종료 시 LED 초록(완료) / 빨강(중단·오류). 어떤 경우에도 마지막에 `move(0,0)`.

## 안전장치

| 항목 | 값 |
|---|---|
| 파라미터 범위 | step 1..30 mm, angle −30..30, move 200..3000 ms, steps 1..60, countdown 5..60 s, 총 시간 ≤ 300 s |
| 총 시간 상한 | `max_total_s` (기본 120 s) 초과 시 정지 |
| 장애물 | 초음파 거리 `< min_dist_cm`(기본 8 cm) 이면 정지 |
| 거리 | 매 스텝 정지 구간 중간 초음파 거리 3회 중앙값 → 로그 `("dist_cm", [step, cm])` (0.3.0). `status(True)` 로 전체 로그 |
| 정지 | USB 연결 시 `rotscan.stop()` (대시보드 "로봇 정지"). **USB 분리 후에는 PC 에서 정지 불가 → 로봇 전원 스위치** |

`move(step, angle)` 는 개루프 명령이다. 스텝당 실제 회전량·회전 반경은 **카메라 Yaw 로 측정**한다 (localization 대시보드 "1스텝 시험").
명령 파라미터를 회전 측정값으로 쓰지 않는다.

## 업로드 / 확인 (호스트 PC)

```powershell
cd services/localization; $env:PYTHONPATH="src"
..\..\.venv\Scripts\python -c "from localization.scan.mechdog_serial import MechDogRotationController as C; c=C('mechdog-01','COM8'); print(c.upload())"
```

업로드는 raw REPL 로 파일만 쓴다 (소프트 리셋·Ctrl-C 없음, DTR/RTS low 로 포트를 열어 보드 리셋 방지). 업로드 후 크기를 검증한다.
제거: REPL 에서 `import os; os.remove('rotscan.py')`.

## 테스트

`services/localization/tests/test_robot_scan.py` 가 이 파일을 CPython 에서 가상 시계로 실행해 스텝 순서, 장애물 정지, 범위 검증, 카운트다운 중 정지를 확인한다.

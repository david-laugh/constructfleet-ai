# P0-1 공 검출 모델 → MechDog 적용 프로세스

사전학습 모델을 그대로 가져와 MechDog 카메라 영상에서 공을 검출하고, Edge Impulse 업로드까지 이어지는 절차.
**추가 학습 없이** 시작한다.

```text
[사전학습 모델 YOLO26n (COCO)]
        │  ① PC 에서 동작 확인
        ▼
[MechDog 카메라 ESP32-S3] ──MJPEG http://192.168.5.1:81/stream──▶ [PC: ball_bench.py]
        ②③ 연결·적용                                                 │ 검출 (sports ball)
                                                                     ▼
                                              vision-metrics.v1 / object-detection.v1 기록
        │  ④⑤ 화면 테스트 → 실제 공 측정
        ▼
[ONNX export] ──⑥ BYOM 업로드──▶ [Edge Impulse] ──배포──▶ .eim (PC/Linux) 또는 ESP32 라이브러리
```

## 모델 선정 — YOLO26n, COCO `sports ball` (클래스 32)

| 항목 | 내용 |
|---|---|
| 모델 | Ultralytics YOLO26n (`yolo26n.pt`, COCO 80 클래스 사전학습) |
| 사용 클래스 | 32 `sports ball` |
| 선정 이유 | 이미 학습된 모델이라 바로 쓸 수 있다. 공을 색이 아니라 **모양 특징(둥근 윤곽, 표면 질감, 주변과의 경계)** 으로 구분하도록 학습되어 공 색·크기가 정해지지 않아도 된다 |
| 입력 | 320×320 (카메라 320×240 을 맞춤) |
| PC 처리 시간 | 약 40–80 ms/프레임 (Windows CPU, 합성 이미지 기준) → 카메라 약 10 fps 보다 빠름 |
| 한계 (예상) | 멀리 있는 작은 공(수 픽셀)은 놓칠 수 있다. 결과가 부족하면 MechDog 사진으로 미세조정(fine-tune)한다 |

## ① PC 에서 모델 동작 확인

```bash
pip install -r services/perception/requirements.txt
python -c "from ultralytics import YOLO; print(YOLO('yolo26n.pt').names[32])"
```

`yolo26n.pt` 는 처음 실행할 때 자동으로 내려받는다. `sports ball` 이 출력되면 된다.
웹캠 앞에 공을 들고 `yolo predict model=yolo26n.pt source=0 classes=32 show=True` 로 미리 볼 수도 있다.

## ② MechDog 카메라 연결

1. MechDog 전원 ON → PC Wi-Fi 를 **`HW_ESP32S3CAM`** 에 연결 (연결 중엔 인터넷 끊김)
2. 브라우저에서 `http://192.168.5.1:81/stream` 이 보이는지 확인
3. 브라우저 탭은 닫는다 (카메라는 한 번에 한 곳에만 영상을 보낸다)

**무선랜이 1개뿐인 PC** 는 카메라 AP 에 붙는 동안 인터넷이 끊긴다. `src/cam_session.py` 가 접속 → 측정 → 원래 Wi-Fi 복귀를 자동으로 한다 (`ball_bench.py run` 인자를 그대로 받는다).

```bash
python services/perception/src/cam_session.py --session d100 --distance-m 1.0 --show
```

확인 (2026-11-11, 박여름 PC): 접속 후 IP 192.168.5.2, ping 1–14 ms, 320×240 수신 **9.03 fps**, 천장 원형 조명을 공으로 오검출하지 않음 (0/100).

## ③ MechDog 영상에 모델 적용

```bash
python services/perception/src/ball_bench.py run --session live-check --frames 100 --show
```

창에 초록 박스가 뜨면 검출된 것이다. 결과: `data/vision/live-check/` (JSONL, `samples/*.jpg`, `summary.json`).

## ④ 화면 테스트 (빠른 확인)

로봇 카메라 앞에 모니터/태블릿을 두고 공 사진·영상(축구공, 테니스공, 탁구공 등 여러 색·크기)을 띄운다.

```bash
python services/perception/src/ball_bench.py run --session screen-soccer --obstacle screen --frames 100 --show
```

- 장점: 색·크기·배경을 빠르게 바꿔볼 수 있다
- 주의: 화면 반사·무아레 때문에 실제와 다를 수 있다. **공식 수치는 ⑤ 실제 공으로** 측정한다

## ⑤ 실제 공 측정 (팀 요청 항목)

`src/measure_series.py` 가 카메라 AP 에 **한 번만** 접속해 아래 조건을 차례로 안내한다.
조건마다 공을 옮기고 Enter (s = 건너뛰기, q = 그만). 끝나면 원래 Wi-Fi 로 복귀하고 요약표를 출력한다.
공 3개(파랑·빨강·초록)를 나란히 놓고 측정하며, `공별 검출률` = 프레임마다 찾은 공 수(최대 3) / 3 의 평균이다.

```bash
python services/perception/src/measure_series.py --classes 32,47,49              # 전체
python services/perception/src/measure_series.py --only dist --classes 32,47,49  # 거리만
```

| 그룹 | 세션 | 조건 |
|---|---|---|
| `dist` 검출 가능 거리 | d030 / d060 / d090 / d120 | 줄자로 렌즈에서 30 / 60 / 90 / 120 cm → 공별 검출률 ≥ 80 % 인 최대 거리 |
| `occl` 가림 | o25 / o50 / o75 | 60 cm, 상자로 공 아래쪽 25 / 50 / 75 % 가림 |
| `move` 보행·회전 | walk / turn | 90 cm 앞 공으로 천천히 걷기, 60 cm 앞 공을 두고 제자리 회전 |
| `empty` 오검출 | empty | 공 없는 바닥 |

조건 하나만 따로 측정할 때는 `cam_session.py --session d030 --distance-m 0.3 --balls 3`.
요약표만 다시 보려면 `python services/perception/src/ball_bench.py summary`.

## ⑥ Edge Impulse 업로드 (BYOM) 및 배포

1. ONNX 로 변환 (확인함: 입력 `[1,3,320,320]`, 출력 `[1,84,2100]`, 약 9.8 MB)
   ```bash
   yolo export model=yolo26n.pt format=onnx imgsz=320 opset=13
   ```
2. Edge Impulse Studio → 새 프로젝트 → Dashboard → **Upload your model** → `yolo26n.onnx` 업로드
3. 프로파일링 대상에 ESP32-S3 계열(예: Espressif ESP-EYE)과 Linux(x86) 를 고른다
4. 입력: Image, 320×320, RGB, 픽셀 0–1 스케일 / 출력: **Object detection**
   - 출력 형식 목록에서 YOLOv8·YOLO11(Ultralytics) 계열을 고른다. 목록에 없으면 Freeform 으로 올리고 후처리는 PC 에서 한다
   - 라벨: COCO 80개 이름 (`python -c "from ultralytics import YOLO; print(','.join(YOLO('yolo26n.pt').names.values()))"`)
5. Check model behavior 에 MechDog 샘플 사진(`data/vision/*/samples/`)을 넣어 결과를 확인한다
6. 배포
   - **PC / Linux (권장)**: Deployment → Linux (x86_64) → `.eim` → `ball_bench.py run --detector eim --model model.eim` (Linux/WSL/Docker)
   - **ESP32-S3 온보드**: Deployment → Arduino library / Espressif ESP-IDF. 비전 모듈 펌웨어를 바꿔야 하고 그동안 MJPEG 영상이 끊긴다(P0-4 위치 추정이 사용 중). 모델 크기·속도도 ESP32-S3 에서는 부담이 클 것으로 예상하므로, 프로파일링 결과(RAM·Flash·지연)를 보고 팀과 결정한다

> 3–6 단계의 Studio 메뉴 이름은 Edge Impulse 문서 기준이며 실제 화면에서 다를 수 있다.

## ⑦ 검출 결과 MQTT 전송 (P0-3 E2E 측정용)

`--mqtt-host` 를 주면 `ball_bench.py run`(그리고 `cam_session.py`, `measure_series.py`)이 검출 결과를 보낸다.

| Topic | Message | QoS | 언제 |
|---|---|---|---|
| `dogistics/v1/robots/{robot_id}/detections` | `object-detection.v1` | 1 | 공 1개마다 |
| `dogistics/v1/metrics/pipeline-timing` | `pipeline-timing.v1` (`receive_timestamp`, `perception_completed_timestamp`, `trace_id`) | 0 | 프레임마다 (공이 없어도) |

```bash
# 브로커가 같은 PC 에 있을 때 (coordinator control_timing.py 기본값과 같음). --frames 0 = ESC 까지 계속
python services/perception/src/cam_session.py --session e2e --frames 0 --classes 32,47,49 --mqtt-host 127.0.0.1
# 받는 쪽 확인
mosquitto_sub -h 127.0.0.1 -t 'dogistics/v1/#' -v
```

- `capture_timestamp` 는 null 이다 (카메라가 UTC 촬영 시각을 주지 않음). `timestamp` 는 서버 수신 시각(`timestamp_source: server_receive`).
- 무선랜 1개 PC 는 카메라 AP 에 붙는 동안 다른 네트워크의 브로커에 닿지 않는다 → 브로커를 **같은 PC** 에서 띄운다.
- 확인 (2026-11-11): 로컬 테스트 브로커로 detections 20개·pipeline-timing 20개 수신, 둘 다 `contracts/schemas` 검증 통과.
- 인증 리스너(`infra/mqtt` robot-lan, 1884)는 ACL 에 detections 토픽이 아직 없다. 쓰려면 `--mqtt-user/--mqtt-pass` 와 ACL 추가가 필요하다.

## 결과 기록

- 개인 보고서: `docs/reports/member-02/YYYY-MM-DD-*.md`
- 정식 기록: `docs/benchmarks/vision-performance.md` §8
- `data/` 는 Git 에 올리지 않는다 (샘플 이미지 몇 장만 보고서에 첨부)

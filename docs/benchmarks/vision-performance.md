# P0-1 — MechDog Vision 성능

| 항목 | 내용 |
|---|---|
| 담당 모듈 | `services/perception`, `services/robot-gateway` |
| 주관 | Member 02 |
| 기록 스키마 | [`metrics/vision-metrics.v1`](../../contracts/schemas/metrics/vision-metrics.v1.schema.json), [`object-detection.v1`](../../contracts/schemas/object-detection.v1.schema.json) |
| 상태 | 1차 측정 (2026-11-11) |

## 1. 검증 목적

실제 MechDog 카메라 영상의 품질·수신 성능을 확인하고, 운송물(공) 인식이 가능한지 판단한다.
결과는 P0-3(제어 주기)와 P0-4(위치 추정)의 입력 조건이 된다.

## 2. 검증 대상 및 하드웨어 조건

| 항목 | 값 |
|---|---|
| 카메라 모듈 (모델, 장착 위치, 화각) | Hiwonder ESP32-S3 비전 모듈, 머리 정면, 렌즈 높이 약 130 mm. 화각 미측정 |
| 스트리밍 방식 (MJPEG/HTTP, RTSP, UDP, SDK API 등) | 자체 AP `HW_ESP32S3CAM`, HTTP MJPEG `http://192.168.5.1:81/stream` (확인) |
| 지원 해상도 / FPS | 320×240, 수신 5.8–10.1 fps (기본 설정, 확인) |
| 중앙 PC 사양 (CPU/GPU) | TBD |
| 네트워크 (Wi-Fi 규격, AP 위치) | TBD |

## 3. 검증 환경

- 실내 실험 공간 (조명 조건 기록: 형광등/자연광/저조도)
- 운송물: 공 — 색상·크기 후보 TBD
- 로봇 정지 상태와 보행 상태 모두 측정
- 동시 스트리밍 로봇 수: 1대 → 2대 → 4대 순으로 확대

## 4. 실험 절차

1. **스트리밍 방식 확인**: 카메라 모듈 사양과 SDK/펌웨어 문서에서 영상 획득 방법을 확인하고 중앙 PC 에서 수신 경로를 확보한다.
2. **해상도·수신 FPS**: 설정 가능한 해상도별로 일정 시간 수신하며 프레임 수를 기록한다.
3. **전송 지연·프레임 손실**: 가능하면 화면에 표시한 시계/타이머를 촬영해 촬영 시각과 수신 시각의 차이를 추정한다. 프레임 번호가 있으면 누락 수를 계산한다.
4. **검출 가능성**: 공의 색상·크기·거리(예: 0.3 m 단위)·조명을 바꾸며 검출 여부와 confidence 를 기록한다.
5. **가림(Occlusion)**: 공의 일부(예: 25/50/75%)를 가렸을 때 검출 여부를 기록한다.
6. **출력 형식 확인**: 검출 결과를 `ObjectDetection` 형식(픽셀 bbox, confidence)으로 표현할 수 있는지 확인한다.
7. **다중 로봇**: 동시 스트리밍 시 FPS·지연 변화를 기록한다.

## 5. 측정 데이터

| 측정 항목 | 단위 | 기록 필드 |
|---|---|---|
| 프레임 해상도 | px | `frame_width`, `frame_height` |
| 수신 FPS | frame/s | `receive_timestamp` 간격으로 계산 |
| 전송 지연 | ms | `transport_latency_ms` (`capture_timestamp` 가능 시) |
| 프레임 손실 | count | `dropped_frame_count` |
| 처리 지연 | ms | `processing_latency_ms` |
| 검출 수 / 정확도 | count, % | `detection_count`, 수기 라벨과 비교 |
| 검출 신뢰도 | 0–1 | `ObjectDetection.confidence` |
| 실험 조건 | — | `conditions` (조명, 거리, 색상, 가림 비율) |

## 6. 성공·실패 판단 기준

| 기준 | 합격 값 |
|---|---|
| 최소 수신 FPS | TBD (P0-3 제어 주기 요구와 함께 결정) |
| 최대 전송 지연 | TBD |
| 허용 프레임 손실률 | TBD |
| 검출 가능 최대 거리 | TBD (공간 크기·통로 폭 확인 후) |
| 검출 정확도 (Precision/Recall) | TBD |

수치는 실제 MechDog 성능과 실험 공간 조건 확인 후 확정한다. 임의로 정하지 않는다.

## 7. 기술적 제약 및 리스크

- 카메라 영상을 외부로 스트리밍할 수 없거나 해상도·FPS 가 매우 낮을 수 있다.
- Wi-Fi 대역폭이 4대 동시 스트리밍을 감당하지 못할 수 있다.
- 로봇이 촬영 시각을 제공하지 않으면 전송 지연은 추정값만 얻을 수 있다.
- 4족 보행으로 인한 영상 흔들림(motion blur)이 검출 성능을 떨어뜨릴 수 있다.

## 8. 실험 결과 기록란

| 날짜 | 세션 ID | 로봇 | 조건 | 해상도 | 수신 FPS | 지연 | 손실 | 검출 결과 | 기록자 | 보고서 링크 |
|---|---|---|---|---|---|---|---|---|---|---|
| 2026-11-11 | first-look | mechdog (1대) | 공 없음, 천장 조명, 정지 | 320×240 | 9.03 | 미측정 | 미측정 | 오검출 0/100 (YOLO26n) | 박여름 | [member-02 11/11](../reports/member-02/2026-11-11-p0-1-ball-model-and-bench.md) |
| 2026-11-11 | multi | mechdog (1대) | 테니스공·남색 공 약 50 cm, 형광등, 정지 | 320×240 | 미측정 | 미측정 | 미측정 | 테니스공 `sports ball` 90 %, 둥근 물체 묶음 97 % / 남색 공 0 % | 박여름 | [member-02 11/11](../reports/member-02/2026-11-11-p0-1-ball-model-and-bench.md) |
| 2026-11-11 | dist | mechdog (1대) | 테니스공 약 20 cm, 형광등, 정지 | 320×240 | 미측정 | 미측정 | 미측정 | `sports ball` 0 %, 둥근 물체 묶음 100 % | 박여름 | [member-02 11/11](../reports/member-02/2026-11-11-p0-1-ball-model-and-bench.md) |

## 9. 추후 실제 기능 개발과의 연결성

| 검증 결과 | 연결되는 기능 |
|---|---|
| 영상 수신 경로 | perception·localization 의 영상 입력 모듈, `interfaces.md` 영상 인터페이스 확정 |
| 검출 가능 조건 | Object Detection 모델/기법 선정 |
| FPS·지연 | Object Tracking 설계, P0-3 제어 주기 |
| 다중 로봇 동시 수신 | Multi-Robot Object Observation |
| bbox → 지도 좌표 | Object Localization (`ObjectDetection.map_position`) |

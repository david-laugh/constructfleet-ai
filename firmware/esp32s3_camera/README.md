# MechDog ESP32-S3 카메라 펌웨어: 고정 2 FPS 송출

- 작성자: 이규혁
- 작성일: 2026-11-30
- 대상: MechDog **ESP32-S3 비전 모듈**(카메라). 보행 제어용 메인 ESP32의 Arduino Bridge(`firmware/mechdog/arduino_bridge`)와는 **다른 보드**다.
- 상태: 빌드 완료, **업로드 안 함**(사용자 승인 필요), 실물 검증 안 함

---

## 1. 순정 펌웨어 조사 결과

순정 펌웨어는 소스 없이 바이너리만 있다. Hiwonder 자료 폴더의 `02 ESP32S3 Vision Module Firmware/image_transmit.bin`이고, 0x0에 쓰는 전체 이미지다.

### 바이너리에서 확인한 사실

| 항목 | 값 | 근거 |
|---|---|---|
| 프로젝트 | `image_transmission_web` | 앱 설명 구조체(0x10020) |
| 소스 | Espressif **esp-who** `v0.9.4-191-ge356eee-dirty` | 앱 설명. `-dirty` = 커밋 안 된 로컬 수정 |
| ESP-IDF | v5.0.6-486 | 앱 설명 |
| 예제 경로 | `esp-who/examples/image_transmission/web` | 문자열. **공개 저장소의 e356eee에는 이 예제가 없다** = Hiwonder가 추가 |
| 공용 부품 | `components/modules/camera/who_camera.c`, `components/modules/web/app_wifi.c`, `app_httpd`, `app_mdns` | 문자열 (공개) |
| 플래시 | 4 MB, 헤더 DIO, 80 MHz | 이미지 헤더 `e9 03 02 2f` |
| 파티션 | factory 0x10000 (3840K), nvs 0x3D0000 (16K), fr 0x3E0000 (128K) | 0x8000 표. esp-who `human_face_detection/web`과 **완전히 같음** |
| Wi-Fi | AP `HW_ESP32S3CAM`(개방형), STA `HiwonderESP` / `hiwonder`, AP+STA, `esp_wifi_set_ps(WIFI_PS_NONE)` | 문자열, PC 저장 프로필(인증 Open) |
| 카메라 | 보드 이름 `ESP-S3-EYE`, `/status`의 pixformat 0(RGB565), framesize 5(QVGA), mDNS `ESP-S3-EYE-UNKNOWN-xxxxxx`(OV 계열이 아닌 센서) | 실물 카메라 `/status`·`/mdns` |
| 엔드포인트 | `/stream`(포트 81, 경계 `123456789000000000000987654321`, `X-Timestamp`), `/capture`, `/status`, `/mdns`, `/xclk` | 문자열, 실물 |
| PSRAM | Octal | 문자열 `octal_psram` |
| 굽는 방법 | flash_download_tool 3.9.7, ESP32-S3, 주소 0x0000, 80 MHz, DIO, 460800 bps, CH340 COM 포트 | Hiwonder `readme.pdf` |

### 결론
- Hiwonder 소스 자체는 구할 수 없다.
- 대신 **같은 공개 커밋(e356eee) + 같은 IDF(v5.0.6) + 같은 파티션·Wi-Fi·카메라 설정으로 다시 만들었다.** 구조는 공개 예제 `human_face_detection/web`에서 얼굴 인식만 뺀 것이다(카메라 → 큐 → HTTP).
- 범용 ESP32-CAM 예제로 덮어쓰지 않았다.

### 순정과 다른 점 (위험 요인)

| 차이 | 영향 |
|---|---|
| Hiwonder 로컬 수정(`-dirty`) 내용은 알 수 없다. 순정에만 있는 문자열: `cat_face_event`·`cat_face_process`(고양이 얼굴 코드가 같이 묶인 흔적), C++ locale, 구버전 카메라 드라이버 메시지(`cam_hal: EV-%s-OVF`) | 영상 송출에 쓰이는 코드는 아닌 것으로 본다. **확인 불가** |
| 부품 버전: esp32-camera **2.1.0**, mdns **1.15.1**(지금 레지스트리 버전) | 순정(2024-07 빌드)과 카메라 드라이버 버전이 다를 수 있다. 센서 인식·화질이 같은지 **실물 확인 필요** |
| 앱 크기: 순정 1,220,224바이트, 재현본 990,544바이트 (0xf1d50) | 위의 묶인 코드 차이로 보인다 |
| 앱 버전 문자열 `dogistics-2fps-1` | `/status`에는 안 나온다 |
| 메인보드와 I2C 통신 여부 | `image_transmit` 순정도 카메라 SCCB(I2C) 외의 통신 흔적은 찾지 못했다. 다른 순정 펌웨어(`color_detection` 등)와 혼동하지 말 것 |

---

## 2. 2 FPS 구현 (최소 변경: esp-who 공용 부품 2개 파일)

패치: `patches/esp-who-e356eee-2fps.patch`. 앱 코드(`image_transmission_2fps/main/app_main.cpp`)에는 송출 로직이 없다.

```c
#define WHO_CAMERA_FRAME_INTERVAL_MS 500   // 고정 2 FPS (가변·상태별 변경 없음)
```

### `components/modules/camera/who_camera.c` (캡처 태스크)
- **주기**: 500 ms 칸마다 프레임을 1장만 가져온다(`vTaskDelayUntil`, 바쁜 대기 없음).
- **늦었을 때**: 칸을 놓치면 지금부터 새 칸을 시작한다. 놓친 칸만큼 몰아서 가져오지 않는다.
- **`CAMERA_GRAB_LATEST`**: 드라이버가 버퍼에 계속 받아 두는 것 중 **가장 최근 프레임**을 받는다. 예전 `WHEN_EMPTY`는 500 ms 전에 찍힌 프레임을 줄 수 있었다.
- **넘겨줄 곳이 비어 있지 않으면 건너뛴다**:
  - 큐에 아직 안 보낸 프레임이 있으면(느린 링크, 손님 없음) 그 칸을 건너뛴다. 버퍼 2개가 모두 쓰이는 중에 `esp_camera_fb_get()`이 막히지 않게 하기 위해서다.
  - 큐에 넣지 못하면 즉시 드라이버에 돌려준다(`esp_camera_fb_return`). 오래된 프레임이 쌓이지 않는다.
- **실패**: 가져오기에 실패하면 다음 칸에 다시 시도한다. 10번에 한 번 경고 로그를 남긴다.

### `components/modules/web/app_httpd.cpp` (`stream_handler`, 연결마다)
- **전송 간격**: 바로 전 전송에서 500 ms가 안 지났으면 남은 시간만큼 `vTaskDelay` 후 보낸다. 캡처 쪽이 바뀌어도 **연결당 500 ms에 1장 이하**가 유지된다.
- **오래된 프레임**: 캡처한 지 **1 s 넘은 프레임은 보내지 않고 버린다**(손님이 없는 동안 큐에 남은 것). 버퍼 반환 경로는 원래와 같다.
- **헤더**: `X-Framerate: 2`(원래 60). 응답 형식, 경계, `X-Timestamp`, 포트, URL은 그대로다.

### 캡처 주기와 송출 주기 구분
- 센서와 DMA는 드라이버 안에서 센서 속도로 계속 찍는다(`GRAB_LATEST`, 하드웨어 동작이라 바꾸지 않음).
- 펌웨어가 **가져오고(fb_get), JPEG로 바꾸고(RGB565 → `frame2jpg` 품질 80, 순정과 같음), 보내는 것은 최대 2장/초**다. 소프트웨어 JPEG 인코딩 부하도 2장/초로 줄어든다.
- 해상도 320×240, 품질 설정, Wi-Fi(AP+STA, 같은 SSID), mDNS 이름, MAC 기반 식별, 엔드포인트는 바꾸지 않았다.

### 정적 점검 (하드웨어 없이)
- **빌드**: 경고·오류 없음(패치한 두 파일).
- **버퍼 반환 경로**: 실패 → 반환 없음(받은 것이 없음). 큐가 참 → 즉시 반환. 오래된 프레임 → 원래 반환 경로. 정상 → 원래 경로.
- **시각 기준**: 프레임 시각은 `esp_timer_get_time()`이다(esp32-camera 2.1.0 `cam_hal.c:136`). 그래서 오래된 프레임 판정의 비교 기준이 맞다.
- **미검증**: 장시간 메모리·연결 상태는 실물로만 확인할 수 있다(아래 4).

---

## 3. 빌드

```
# 1회: 공개 소스 받기 (git 제외 폴더)
git clone --filter=blob:none https://github.com/espressif/esp-who vendor_tmp/esp-who
git -C vendor_tmp/esp-who checkout e356eee
git -C vendor_tmp/esp-who submodule update --init --depth 1 components/esp-dl
git -C vendor_tmp/esp-who apply ../../firmware/esp32s3_camera/patches/esp-who-e356eee-2fps.patch
# (Windows: git -c safe.directory=<경로> 를 붙여야 할 수 있음)

# 빌드 (Docker Desktop, espressif/idf:v5.0.6)
bash firmware/esp32s3_camera/build.sh
```

**결과 (2026-11-30)**: `out/`

| 파일 | 내용 |
|---|---|
| `image_transmit_2fps_full.bin` | **0x0에 쓰는 전체 이미지** (0x101d50 바이트). SHA-256 `35e777a2a822b540ff9afeff5321d661f2ec4d9ab22654a1add755ced51b7580` |
| `image_transmission_web.bin` | 앱만 (0x10000). 0xf1d50 바이트, 앱 파티션의 25% |
| `bootloader.bin`, `partition-table.bin`, `flash_args` | 개별 쓰기용 |
| `sdkconfig.used`, `dependencies.lock` | 실제 쓰인 설정과 부품 버전 |

**순정과 비교** (자동 확인)
- **같은 것**: 이미지 헤더 `e903022f`, 앱 헤더, **파티션 표 동일**, 프로젝트 이름, Wi-Fi SSID·비밀번호, 절전 끄기, 스트림 경계와 Content-Type, `"stream_port":"81"`, `/mdns`, `X-Timestamp`
- **바꾼 것**: 콘솔은 순정처럼 UART0(CH340으로 로그 확인 가능)으로 바꿨다. 공용 예제 기본값은 USB-JTAG다.

---

## 4. 업로드·복구 (사용자 승인 후, **mechdog-01 카메라 한 대만** 먼저)

1. **준비**
   - 카메라 모듈을 USB(CH340)로 PC에 연결하고 COM 번호를 확인한다(장치 관리자).
   - 메인보드 COM9와 헷갈리지 말 것. 메인보드에는 절대 쓰지 않는다.
2. **현재 플래시 백업** (권장)
   ```
   python -m esptool --chip esp32s3 -p COMx -b 460800 read_flash 0 0x400000 backup_mechdog-01_cam_<날짜>.bin
   ```
   esptool이 없으면 `pip install esptool`(사용자 PC)을 한다. 순정 이미지 `image_transmit.bin`도 그대로 보관한다.
3. **쓰기** (Hiwonder 안내와 같은 도구·설정)
   - flash_download_tool 3.9.7 → ESP32-S3 / Develop / UART
   - 파일 `out/image_transmit_2fps_full.bin` @ **0x0000**, SPI SPEED 80MHz, SPI MODE **DIO**, BAUD 460800, `DoNotChgBin` 체크 → START
   - 또는 `python -m esptool --chip esp32s3 -p COMx -b 460800 write_flash -fm dio -ff 80m 0x0 out/image_transmit_2fps_full.bin`
   - **"Erase All Flash"는 쓰지 말 것**
4. **로그 확인 (선택)**: 115200 bps로 COMx를 연다. `Detected ... camera`, `wifi_init_sta finished`, `Starting stream server on port: '81'`이 나와야 한다.
5. **복구**: 같은 도구로 순정 `image_transmit.bin` @ 0x0000(DIO, 80MHz)을 쓰거나, 2의 백업을 `write_flash 0x0`로 쓴다.

**보류 조건 (업로드 뒤 바로 순정으로 되돌릴 것)**
- 카메라 미인식(`Detected camera not supported`)
- `/stream`이 열리지 않음
- 핫스팟·공유기에 붙지 않음
- 영상 색·방향이 순정과 다름(드라이버 버전 차이 가능)

---

## 5. 검증 명령 (기존 카메라 점검 재사용, 새 도구 없음)

```
cd services/localization
# 순정 기준값 (업로드 전, 같은 장소·조건)
PYTHONPATH=src python -m localization.camera.relay --robots mechdog-01 --check 60 --consumers 2 \
    --label fw_factory --save data/outputs/camera_bridge/netcheck --mqtt 172.30.1.70:1885
# 2 FPS 펌웨어 (mechdog-01만)
PYTHONPATH=src python -m localization.camera.relay --robots mechdog-01 --check 600 --consumers 2 \
    --label fw_2fps_1cam --save data/outputs/camera_bridge/netcheck --mqtt 172.30.1.70:1885
# 2대 (02 는 순정 그대로 또는 승인 후 2fps)
PYTHONPATH=src python -m localization.camera.relay --robots mechdog-01,mechdog-02 --check 120 --consumers 2 \
    --label fw_2fps_2cam --save data/outputs/camera_bridge/netcheck --mqtt 172.30.1.70:1885
# SLAM 영향 (로봇 정지: 연결·초기화만)
PYTHONPATH=src python -m localization.fleet_up --host 172.30.1.70 --port 1885 --robots mechdog-01 --check 90 --label fw_2fps
```

**판정 기준 (결과 JSON의 `verdict`)**

| 항목 | 기대 |
|---|---|
| `board_interval_p50_s` (카메라 `X-Timestamp` 간격 = **실제 송출 주기**) | 약 0.50 |
| `board_interval_p05_s` | 0.45 이상 (몰아서 보내지 않음) |
| `fps` (PC 수신) | 2.0 이하. 링크가 느리면 더 낮을 수 있음 |
| `interval_p05_s` (PC 도착 간격) | 무선 지연으로 몰려 도착할 수 있어 참고만. 카메라 쪽 판정은 board 값으로 |
| `duplicates`, `reconnects`, `stalls_5s` | 0 |
| `consumer_fps` | 원본과 같음 (중계 서버 동작) |
| `mqtt_telemetry.hz` | 순정 때와 같음 (메인보드 영향 없음) |
| 10분 점검 | 재연결 0, `newest_age_s` < 1 s 유지 |
| CPU·메모리 | 카메라 쪽은 시리얼 로그로만 확인 가능(`/status`에 없음). PC 쪽은 중계 서버 CPU를 작업 관리자로 확인 |

**2026-11-30 현재**: 업로드 전 순정 기준값을 다시 재려 했지만, 두 카메라 모두 네트워크에 없어(로봇 전원 꺼짐으로 추정) **측정하지 못했다.** 송출 FPS와 수신 FPS 비교는 **미실시**다.

---

## 6. 2대 → 4대 적용 순서
1. mechdog-01: 백업 → 쓰기 → 5의 1대 점검(10분) → SLAM 연결 점검 → 하루 사용
2. 이상 없으면 **승인 후** mechdog-02: 같은 순서 → 2대 동시 점검
3. 3·4호기: 같은 이미지. 카메라마다 MAC은 칩 고유값이라 바뀌지 않으므로 `robots.json`의 `camera.sta.mac`만 채우면 된다.
4. 롤백 기준: 어느 단계든 5의 보류 조건이 나오면 순정으로 되돌린다. 일괄 적용 금지.

---

## 7. 2 FPS가 SLAM에 주는 영향 (카메라 통신 성공과 별개로 기록)

실제 엔진에 실제 이동 녹화 영상을 넣어 쟀다. 기록: `services/localization/data/outputs/slam/fps_sweep_20261130/`

| 모드 | 약 8 FPS | 약 2.7 FPS | **약 2 FPS** |
|---|---|---|---|
| 지도 만들기(매핑, 녹화 B, 3회) | 0.99 / 0.97 / 0.85 | 0.94 / 0.97 / 0.95 | **0.30 / 0.97 / 0.44 (불안정)** |
| **사전 지도 위치 추정 전용**: 지도 B4 / 녹화 B4 (지도가 경로를 덮음) | 1.00 (Lost 0) | — | **1.00 (Lost 0)** |
| 사전 지도 위치 추정 전용: 지도 B / 녹화 B2 (같은 길, 일부만 덮음) | 0.71 (2회 같음) | — | 0.68 (2회 같음) |
| 사전 지도 위치 추정 전용: 지도 B4 / 녹화 B2 (다른 길) | 0.00 | — | 0.00 |

> **정정 (2026-11-30)**: 처음 보고한 "위치 추정 전용 2 FPS 0.97"은 **무효**다.
> - 원인: 당시 엔진 컨테이너가 구버전 이미지 `dogistics/slam-engine:dev`(11-10 01:14 빌드, 지도 재사용 기능 이전)였다. 이 이미지는 `map_in`·`mapping=false`를 **조용히 무시하고 새 지도를 만들었다.**
> - 위 표는 `dogistics-slam-engine:dev`로 다시 잰 값이다. 엔진 로그에서 `load the MessagePack file ...`과 `relocalization succeeded`를 확인했다.
> - 무효 기록은 `fps_sweep_20261130/invalid_old_engine/`로 옮겼다. `fleet_up`은 이제 신버전 이미지만 쓴다(`ENGINE_IMAGE`).

- **2 FPS 상한에서는 연속 매핑(새 지도 만들기)이 불안정하다.** 지도는 빠른 영상으로 미리 만든다.
- **사전 지도 위 위치 추정은 2 FPS에서도 8 FPS와 거의 같다.** 결과를 가른 것은 영상 속도가 아니라 **지도가 지금 보이는 장면을 덮는지**였다(1.00 / 0.7 / 0.0). 회전이 많은 경로는 검증하지 않았다.
- **현재 구조에서 필요한 운용**
  1. 지도는 미리 만든다.
  2. 주행은 "짧게 움직이고 멈춘다"(PathFollower의 한 걸음 10~20 cm, 회전 30° 이하는 이미 이 방식이다).
  3. 멈출 때마다 새 프레임으로 위치를 확인한다(`DeadReckoningPose`가 이동 뒤 `slam_wait_s` 동안 이동 끝 이후의 SLAM Pose만 쓴다).
  4. AprilTag 확인과 초음파 벽 보정을 보조로 쓴다.
  5. 2 FPS × 대기 2 s = 멈출 때마다 약 4장이다.
- **호퍼 정밀 작업(관찰자)**: 프레임이 원래 정지 상태 측정 방식이라 2 FPS 영향이 작다. 걸음마다 2~3장 기다리는 시간은 늘어난다.

---

## 8. 시연 운용 결정 (2026-11-30, 사용자)

**시연에서는 미니맵을 미리 인식시켜 두고, 미리 만든 지도에서 위치만 추정한다(localize-only).**

- 주행 노드(`nav/live_fleet.py --slam ROBOT=map,align,...`): 사전 지도를 받으면 매핑을 끈다. 카메라의 새 사진만 SLAM에 넣는다(2 FPS, 같은 사진 재전송 없음).
- 실물 점검: `fleet_up --check 90 --check-map mechdog-01=<지도>.msg --label demo` (로봇 정지: 연결·재위치추정 확인).
- **지도는 시연 전에, 빠른 영상으로 만든다.** 2 FPS에서는 새 지도 만들기가 불안정했다(7번 표). 방법:
  1. 2 FPS 펌웨어를 올리기 전(순정), 가능하면 PC를 카메라 AP에 직접 연결(11-25 기준 9.6 FPS)한 채 한 대가 미니맵을 천천히 걸으며 녹화한다.
  2. 녹화로 지도를 만든다(`slam-run recording:<녹화> --map-out <미니맵>.msg`).
  3. `nav.slam_pose align`으로 지도 좌표(대시보드 지도)에 한 번 정렬한다.
- **한 지도를 두 로봇이 같이 쓸 수 있다.** 엔진은 로봇마다 따로지만 같은 `.msg`를 불러올 수 있다. 같은 Sim2로 같은 지도 좌표가 된다. 단, 2호기 카메라 보정은 1호기 값을 복사한 것이라 렌즈 차이가 있으면 재위치추정이 나빠질 수 있다. 2호기 보정 실측 또는 2호기 카메라로 같은 점검을 권장한다.
- 지금 있는 지도(`data/slam_maps/mechdog-01_B*.msg`)는 11-10 시험장 지도다. **시연 미니맵 지도는 새로 만들어야 한다.**

# camera-bridge

> **상태: v0.1 진단용 (2026-11-30).** 라즈베리파이 카메라 → JPEG 패킷 MQTT → PC 수신 검증까지만 한다.
> 스포터 비전, 호퍼 유도, 로봇 이동은 하지 않는다. `hopper_run.py`, Robot Bridge, 코디네이터 FSM, 안전 로직, 공유 계약은 바꾸지 않았다.

## 구성

| 파일 | 실행 위치 | 역할 |
|---|---|---|
| `dg_camera_bridge/probe.py` | Pi | Phase 0 관문. 카메라 장치를 조사하고 실제 프레임 1장을 저장해 디코드한다 |
| `dg_camera_bridge/sources.py` | Pi | `picamera2`(CSI), `v4l2:/dev/videoN`(UVC), `mjpeg-http:<url>`(ESP32 AP), `synthetic`(시험용, 헤더에 표시) |
| `dg_camera_bridge/publisher.py` | Pi | 최신 프레임 1칸만 유지하고 정해진 fps로 발행한다. 오래된 프레임은 버리고, 대기열과 쌓임이 없으며, 카메라를 잃으면 멈춘다 |
| `dg_camera_bridge/receiver.py` | PC | 수신 → CRC/디코드/크기/seq 검사 → `metrics.json`과 샘플 JPEG 저장 |
| `dg_camera_bridge/packet.py` | 공통 | 패킷 형식 |
| `tools/mosquitto.camera-test.conf` | PC | 카메라 시험 전용 브로커 (포트 1886) |

기존 `services/localization/src/localization/robot/camera_mqtt_bridge.py`는 PC가 ESP32 AP의 MJPEG를 읽어 `dogistics/robots/<id>/vision/frame`으로 보내는 도구다. 그대로 두었다. 이 패키지는 Pi에서 단독으로 돌도록 의존성을 최소화했다 (paho 1.x/2.x, OpenCV/Picamera2는 해당 소스를 쓸 때만 필요).

## 패킷과 토픽

- 프레임 토픽: `dogistics/diag/camera/<robot-id>/frame/jpeg`
- 상태 토픽: `dogistics/diag/camera/<robot-id>/status` (`start`, `camera_lost`, `stop`, LWT `offline`)
- 운영 로봇 명령 토픽과 겹치지 않는다.
- MQTT 설정: QoS 0, retain=false. PUBLISH 1번에 JPEG 1장, Base64 없음.
- 패킷 구조: `b"DGCJ"` + 버전(1바이트) + 헤더 길이(2바이트, big-endian) + JSON 헤더 + JPEG 원본
- 헤더 필드: `robot_id`, `camera_id`, `run_id`(호스트-부트ID-난수), `seq`(발행 순번, 0부터), `capture_ts_ns`, `capture_mono_ns`, `width`, `height`, `encoding`, `source`, `jpeg_len`, `jpeg_crc32`
- 크기 제한: 512 KB를 넘으면 보내지 않고 `drop_oversize`로 센다.
- 지연(latency)은 보고하지 않는다. Pi와 PC의 시계가 맞춰져 있지 않기 때문이다. 수신 간격은 PC 단조 시계로만 잰다.

## 안전장치

- 로봇 명령 브로커 `172.30.1.70:1885`로는 발행을 거부한다 (`--allow-production-broker` 없이는 종료 코드 2).
- 발행 길이와 속도: `--seconds` 최대 600, `--fps` 최대 10.
- 오래된 프레임: `--stale-s`(기본 1초)보다 오래되면 버린다.
- 쌓임 방지: socket에 아직 쓰이지 않은 패킷이 `--max-inflight`(기본 2)를 넘으면 그 프레임을 버린다.
- 카메라 오류이거나 `--camera-timeout-s`(기본 3초) 동안 프레임이 없으면 즉시 멈춘다 (종료 코드 3).
- 펌웨어 갱신이나 로봇 이동 명령은 없다.

## 명령

### PC: 시험 브로커 (한 번)

```powershell
docker run -d --name dg-cam-test-broker -p 172.30.1.70:1886:1886 `
  -v "D:/007__Workspace/025__Dogistics/services/camera-bridge/tools/mosquitto.camera-test.conf:/mosquitto/config/mosquitto.conf:ro" `
  eclipse-mosquitto:2
# 끝나면: docker rm -f dg-cam-test-broker
```

### PC: 단위 테스트, 합성 왕복(P1)

```bash
cd services/camera-bridge
../localization/.venv/Scripts/python.exe -m pytest -q tests
../localization/.venv/Scripts/python.exe -m dg_camera_bridge.receiver --broker 172.30.1.70 --port 1886 --seconds 36 --expect mechdog-02 --sys --label p1 &
../localization/.venv/Scripts/python.exe -m dg_camera_bridge.publisher --robot-id mechdog-02 --source synthetic --broker 172.30.1.70 --port 1886 --fps 1 --seconds 30
```

### Pi: 설치

```bash
# PC에서 복사 (Pi 주소는 실제 값으로)
scp -r services/camera-bridge pi@<PI_IP>:~/camera-bridge
# Pi에서
sudo apt install -y python3-paho-mqtt python3-opencv v4l-utils usbutils   # python3-picamera2는 Pi OS 기본 포함
cd ~/camera-bridge
```

### Pi: Phase 0 (카메라 실물 확인)

```bash
lsusb; v4l2-ctl --list-devices; ls -l /dev/video* /dev/ttyUSB* /dev/ttyACM*; rpicam-hello --list-cameras; ip route
python3 -m dg_camera_bridge.probe --broker 172.30.1.70 --out ~/dg_probe --capture
```

- 결과 `P0: PASS`이고 `P0_source`가 있으면, 그 소스를 아래 `--source`에 쓴다.
- `FAIL`이면 `blocker`에 선택지가 나온다.
- 저장된 `~/dg_probe/probe_*.jpg`는 PC로 가져와 눈으로 확인한다.

### 실물 왕복 (P2) — PC 수신기 먼저, 그다음 Pi 발행 (1 fps → 2 fps → 5 fps, 각 30초)

```bash
# PC
../localization/.venv/Scripts/python.exe -m dg_camera_bridge.receiver --broker 172.30.1.70 --port 1886 --seconds 40 --expect mechdog-02 --sys --label p2_real_1fps
# Pi
python3 -m dg_camera_bridge.publisher --robot-id mechdog-02 --source <P0_source> --broker 172.30.1.70 --port 1886 \
  --fps 1 --seconds 30 --save-sample ~/dg_probe/pub_first.jpg --stats-out ~/dg_probe/pub_1fps.json
```

결과는 PC의 `services/camera-bridge/data/outputs/camera_bridge/<시각>_<label>/metrics.json`에 저장된다. 같은 폴더에 `<robot>_first.jpg`와 `<robot>_last.jpg`도 남는다.

## 검증 기록 (2026-11-30)

**구성 변경**: MechDog 카메라는 Pi가 아니라 메인보드 ESP32에 I2C로 연결돼 있어, Pi 경로는 쓰지 않는다.
- 공장 펌웨어 `image_transmit.bin`(esp-who `image_transmission/web`)에는 AP(`HW_ESP32S3CAM`)와 STA(SSID `HiwonderESP` / `hiwonder`) 설정이 함께 들어 있다.
- 그래서 PC Windows 모바일 핫스팟을 `HiwonderESP` / `hiwonder` / 2.4 GHz / **WPA2**로 켜면 카메라들이 STA로 붙는다. 펌웨어 수정은 필요 없다.
- WPA3 전환 모드에서는 붙지 않았고, WPA2로 바꾼 뒤 로봇을 재부팅하자 붙었다.
- 카메라 IP는 `192.168.137.x`(DHCP)이고, mDNS 이름은 `esp-s3-eye-unknown-<MAC 뒤 6자리>.local`이다.
- 아래 시험에서 발행기는 PC에서 `mjpeg-http` 소스로 돌렸다.

| 관문 | 판정 | 근거 |
|---|---|---|
| P0 카메라 프레임 소스 | PASS | 핫스팟 STA 경로. `.177`(MAC a0:85:e3:f6:05:a8 = mechdog-01 카메라)과 `.211`(MAC 8c:bf:ea:86:0a:1c, 로봇 번호 미확인)에서 실제 320×240 JPEG를 받아 디코드했다 (`data/outputs/camera_bridge/hotspot_check/`) |
| P1 합성 MQTT 왕복 | PASS | `*_p1_synth_{1,2,5}fps/metrics.json`. 누락·중복 0 |
| P2 실제 JPEG MQTT 왕복 | PASS | `*_p2p4_real_two_{1,2,5}fps/metrics.json`. 두 카메라 모두 디코드 실패, 크기 불일치, seq 누락, 중복이 0 |
| P3 네트워크 신뢰성 | FAIL (카메라 → PC Wi-Fi 구간) | MQTT 구간은 손실 0. 카메라 스트림이 최대 3초 멈췄고, 발행기 6회 중 2회가 `camera_lost`로 멈췄다(설계대로 정지). 실제 수신률은 5 fps 요청 시 3.0 / 4.0 Hz, 수신 간격 p95는 0.6~0.8초 |
| P4 실제 카메라 2대 | PASS (동시 수신) | 세 번의 시험 모두 두 카메라가 동시에 도착했다. 다만 P3의 끊김이 남아 있다 |

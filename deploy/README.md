# ConstructFleet AI 배포 가이드 (Bridge / Central AI Server)

시스템은 두 곳에 나뉘어 돌아갑니다.

```
[시연장]  MechDog ×4 ──Wi-Fi/MQTT──  Bridge 노트북 ──WSS(TLS, 443)──▶  [집]  Central AI Server
          (카메라 ×4)                  - MQTT 브로커, 카메라 중계          - 게이트웨이(/bridge), SLAM ×4
                                       - Bridge 업링크(행동 게이트)        - 위치 융합, 공유 지도, MAPPO+A*
                                       - 코디네이터 FSM, STOP/E-STOP       - 대시보드, 실행 기록
```

- **실제 로봇 명령은 Bridge만 보냅니다.**
  - AI 서버는 "행동 제안"만 보냅니다. Bridge의 게이트(`nav/bridge_gate.py`)를 통과한 제안만 로봇 명령이 됩니다.
  - 로봇 명령 토픽으로는 STOP과 EMERGENCY_STOP만 AI에서 Bridge로 전달됩니다. 이동 명령은 거부합니다.
- **안전 장치는 3중입니다.**
  1. 펌웨어: 하트비트가 1.5초 끊기면 정지, 명령 TTL 1초, 초음파 15 cm 정지
  2. Bridge 게이트: 오래된 제안, 중복, 지도·FSM 불일치, 위치 문제 거부
  3. 연결이 끊기면 Bridge가 최근에 움직인 로봇에 STOP

## 1. 포트

| 위치 | 서비스 | 포트 | 바인딩 | 외부 공개 |
|---|---|---|---|---|
| 집 AI 서버 | `ai-tls-proxy` (Caddy) | **TCP 443** | 0.0.0.0 | **예. 유일한 공개 포트** |
| 집 AI 서버 | `ai-gateway` | 8180 | Docker 내부(`edge`, `ai` 네트워크) | 아니오. Caddy가 `/bridge`만 전달 |
| 집 AI 서버 | `slam-mechdog-0N` | 7100 | Docker 내부 | 아니오 |
| 집 AI 서버 | `ai-mqtt` | 1883 | Docker 내부 | 아니오 |
| 집 AI 서버 | `dashboard` | 8095 | 127.0.0.1 | 아니오 (SSH 터널로 접속, 로그인 기능 없음) |
| 시연장 Bridge | `bridge-mqtt` | 1885 (인증), 1883 | 1885: Wi-Fi 내부 IP, 1883: 127.0.0.1 | 아니오 |
| 시연장 Bridge | 카메라 중계 | 8180 | 127.0.0.1 | 아니오 |
| 시연장 Bridge | 업링크 메트릭 | 8190 | 127.0.0.1 | 아니오 |

- UDP는 쓰지 않습니다. WireGuard를 대안으로 쓸 때만 UDP 51820이 필요합니다.
- 로봇 MQTT, SLAM, YOLO, MAPPO 포트는 **절대 인터넷에 공개하지 마세요.**

## 2. 집 AI 서버의 443 설정

1. **내부 IP 확인:** Windows는 `ipconfig`, Linux는 `ip -4 addr`로 유선 랜 주소를 확인합니다(예: 192.168.0.x). 공유기에서 이 PC에 고정 IP(DHCP 예약)를 줍니다.
2. **CGNAT 확인:** 공유기 관리 화면의 WAN IP와 `curl https://ifconfig.me` 결과를 비교합니다.
   - 같으면 포트포워딩이 가능합니다.
   - 다르거나 100.64.0.0/10 대역이면 CGNAT입니다. 포트포워딩이 안 되므로 WireGuard VPN이나 외부 터널을 쓰세요.
3. **DNS:** 공인 IP를 가리키는 도메인(DDNS 가능)을 `CF_PUBLIC_HOST`에 넣습니다. Caddy가 443에서 Let's Encrypt 인증서를 자동으로 받습니다(TLS-ALPN, 80 포트 불필요).
   - 도메인이 없으면 Caddyfile에 `tls internal`을 쓰고, Bridge에 그 CA 인증서를 설치합니다.
4. **포트포워딩:** 공유기에서 외부 TCP 443을 이 PC의 내부 IP 443으로 연결합니다.
5. **방화벽:** Windows Defender 방화벽에서 TCP 443 인바운드를 허용합니다(Docker Desktop은 보통 자동 허용). Linux는 `ufw allow 443/tcp`입니다. 다른 포트는 열지 않습니다.
6. **토큰:** 긴 무작위 값을 만들어 `deploy/ai/.env`와 `deploy/bridge/.env`의 `CF_BRIDGE_TOKEN`에 똑같이 넣습니다.
   - 생성: `python -c "import secrets;print(secrets.token_urlsafe(32))"`
   - `.env`는 Git에서 제외되어 있습니다. 명령줄 인자로 넘기지 않습니다.
7. **실행:**
   ```bash
   docker compose -f deploy/ai/compose.yaml --env-file deploy/ai/.env up -d --build
   ```
8. **외부 접속 확인:** 집 밖 네트워크(휴대폰 핫스팟 등)에서 실행합니다.
   ```bash
   curl -sI https://$CF_PUBLIC_HOST/bridge            # 토큰 없이 접속 → 4xx 응답이면 TLS와 경로가 정상
   python -c "import asyncio,websockets,os;asyncio.run(websockets.connect('wss://'+os.environ['CF_PUBLIC_HOST']+'/bridge', additional_headers={'Authorization':'Bearer '+os.environ['CF_BRIDGE_TOKEN']}))"
   ```

## 3. 시연장 Bridge

- **Linux 노트북:** `docker compose -f deploy/bridge/compose.yaml --env-file deploy/bridge/.env up -d`
  - 카메라 중계는 카메라를 MAC/mDNS로 찾기 때문에 host 네트워크로 실행합니다.
- **Windows 노트북 (Docker 없이):** Docker Desktop의 host 네트워크는 mDNS/ARP가 불안정하므로 직접 실행합니다.
  ```bash
  cd services/localization
  PYTHONPATH=src python -m localization.camera.relay --robots mechdog-01,mechdog-02 --port 8180
  CF_BRIDGE_TOKEN=... PYTHONPATH=src python -m localization.remote.uplink --ai-url wss://<CF_PUBLIC_HOST>/bridge \
      --robots mechdog-01,mechdog-02 --mqtt-host <브로커 IP> --mqtt-port 1885 --map-id constructfleet-demo-site-v1
  ```
- **상태 확인:** `http://127.0.0.1:8190/`에서 연결 여부, 왕복 지연 p50/p95/p99, 전송·누락 프레임, 수락·거부 수와 사유, FSM 상태, 로봇별 위치 나이를 볼 수 있습니다.
- **이벤트 기록:** `data/outputs/bridge/events.jsonl`에 제안 결정, 명령, 연결 끊김/복구가 남습니다.
- **시연장 Wi-Fi IP가 바뀌면:** `.env`의 `MQTT_LAN_BIND`와 펌웨어 `secrets.h`의 브로커 주소만 바꿉니다. 펌웨어 업로드는 승인 후에만 합니다.

## 4. 재시작과 장애 동작

- **컨테이너 재시작:** 이동 명령이 다시 실행되지 않습니다. 제안의 유효 시간은 1초이고, 업링크는 명령 큐를 두지 않습니다.
- **인터넷 단절:** 다음이 함께 일어납니다.
  - Bridge가 최근에 움직인 로봇에 STOP을 보냅니다.
  - 게이트가 "AI link timeout"으로 이후 제안을 거부합니다.
  - 펌웨어는 그와 별개로 계속 Bridge의 하트비트만 받습니다(로봇은 정지 상태로 대기).
- 재연결은 1초부터 최대 10초까지 간격을 늘리며 시도합니다.

## 5. YOLO 워커 배치 결정 (측정)

같은 코드(`services/perception/src/yolo26/worker.py`)를 두 가지 형태로 실행할 수 있습니다.
- `--profile yolo-shared`: 모델 하나로 로봇 전부를 배치 처리
- `--profile yolo-per-robot`: 로봇마다 모델 하나

2026-12-01 측정 조건:
- GPU: RTX 5060 Ti 16 GB
- 소프트웨어: torch 2.7.1+cu128, ultralytics 8.4.223
- 모델: `yolo26n_6cls_box.pt`, imgsz 320, conf 0.40
- 입력: 실제 로봇 녹화 프레임, 4대 × 9 fps, 20초
- 명령: `python -m yolo26.worker --bench <frames>`

| 형태 | GPU 메모리 최대 | 처리 fps (입력 36) | 누락 프레임 | 프레임 나이 p95 | 추론 p50 / p95 |
|---|---|---|---|---|---|
| 공유 1개 (배치 평균 1.3) | 95 MB | 32.4 | 72 | 21 ms | 10.0 / 13.7 ms |
| 로봇별 4개 | 230 MB | **36.0** | **0** | 12 ms | 9.3 / 10.9 ms |

- **이 GPU에서는 로봇별 워커를 기본값으로 정합니다.** 모든 프레임을 처리하고, 메모리 차이(135 MB)는 16 GB에 비해 무시할 수준입니다.
- 위 측정은 한 프로세스 안에서 스레드로 돌린 결과입니다. 실제 컨테이너 4개는 파이썬 GIL을 나눠 쓰지 않으므로 같거나 더 낫다고 예상하지만, **컨테이너로는 측정하지 않았습니다.**
- 다른 GPU에서는 같은 명령으로 다시 측정하고 정하세요.
- YOLO와 MAPPO는 서로 다른 서비스(컨테이너)에서 돌며, 영상 입력도 각자 받습니다. YOLO가 밀려도 SLAM 영상과 로봇 제어 메시지는 막히지 않습니다.
- **SLAM 4개와 YOLO를 동시에 돌리는 자원 경합 측정은 아직 하지 않았습니다.** 카메라 4대가 필요합니다.

## 6. 검증 상태 (2026-12-01)

| 항목 | 상태 |
|---|---|
| Compose 문법 (`docker compose config`) | Bridge·AI 둘 다 통과 |
| AI 이미지 빌드 (`WITH_MARL=1`, CPU torch) | 성공 (1.77 GB), 게이트웨이·주행 모듈 import 확인 |
| 게이트웨이 컨테이너 ↔ 호스트 업링크 | 연결 성공, 잘못된 토큰은 HTTP 403. 로컬 Docker 왕복 지연 p50 1.4 ms / p95 1.7 ms (**인터넷 구간 아님**) |
| 실제 인터넷 왕복 지연, 443 외부 접속, 4대 카메라 동시 업링크 | **미측정**. 시연장에서 측정해야 함 |
| Caddy TLS 인증서 발급 | **미시험**. 도메인과 포트포워딩 필요 |
| YOLO 워커 GPU 벤치마크 (공유 vs 로봇별) | 측정 완료 (위 5절, 녹화 프레임) |
| YOLO 워커 컨테이너 이미지 빌드 (`Dockerfile.worker`) | **미시험** (CUDA 베이스 이미지 수 GB) |

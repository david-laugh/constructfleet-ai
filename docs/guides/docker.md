# Docker 개발 환경 가이드

## 1. 현재 상태

| Service | Image | 실행 내용 | 상태 |
|---|---|---|---|
| `mqtt` | `eclipse-mosquitto:2` | Mosquitto broker | **동작** (내부 네트워크 전용) |
| `robot-gateway` | `dogistics/robot-gateway:dev` | `sleep infinity` | 개발용 빈 컨테이너 |
| `perception` | `dogistics/perception:dev` | `sleep infinity` | 개발용 빈 컨테이너 |
| `localization` | `dogistics/localization:dev` | `sleep infinity` | 개발용 빈 컨테이너 |
| `world-model` | `dogistics/world-model:dev` | `sleep infinity` | 개발용 빈 컨테이너 |
| `coordinator` | `dogistics/coordinator:dev` | `sleep infinity` | 개발용 빈 컨테이너 |

> 애플리케이션 컨테이너가 `Up` 상태인 것은 **개발 환경이 준비되었다는 의미일 뿐**, 기능이 구현되었다는 의미가 아니다.

## 2. 요구 사항

- Docker Engine + Docker Compose v2 (`docker compose` 명령). Windows/macOS 는 Docker Desktop.
- GPU 불필요.
- 인터넷 연결 (최초 Base image pull 시).

## 3. 기본 명령

```bash
# (선택) 로컬 환경변수 파일 생성 — 없어도 기본값으로 동작
cp .env.example .env

docker compose config --quiet        # 설정 검증
docker compose up -d --build         # 빌드 및 기동
docker compose ps                    # 상태 확인
docker compose logs -f mqtt          # 로그 확인
docker compose exec perception bash  # 컨테이너 셸 진입
docker compose stop                  # 정지 (컨테이너 유지)
docker compose down                  # 정지 및 컨테이너·네트워크 삭제
docker compose build perception      # 특정 서비스만 재빌드
```

## 4. 네트워크 구성

| Network | 설정 | 참여 서비스 | 목적 |
|---|---|---|---|
| `backend` | `internal: true` | 전체 | 서비스 간 통신. 외부(인터넷/LAN) 라우팅 차단. 서비스명으로 접근 (`mqtt:1883`) |
| `robot-lan` | bridge | `robot-gateway` | 향후 실제 MechDog 과 통신하기 위한 출구 |

- 호스트에 공개된 포트는 **없다**. MQTT 브로커는 익명 접속을 허용하므로 외부에 공개하지 않는다.
- 디버깅용으로 호스트에서 브로커에 접속해야 하면 `compose.override.yaml` (Git 미추적)에 로컬 바인딩만 추가한다:

```yaml
# compose.override.yaml (local only)
services:
  mqtt:
    ports:
      - "127.0.0.1:1883:1883"
```

## 5. 실제 MechDog 연결 시 필요한 작업

현재 구성으로는 로봇과 통신하지 않는다. 실제 연결을 위해서는 다음이 추가로 필요하다.

1. MechDog 통신 방식(Wi-Fi TCP/UDP, BLE, Serial 등)과 포트 확인 — P0-2
2. 로봇 IP 주소 할당 및 `.env` 의 `MECHDOG_0N_HOST` 설정
3. 중앙 PC 와 로봇이 같은 로컬 네트워크에 있는지 확인. Docker Desktop(Windows/macOS) 환경에서는 컨테이너→LAN 통신이 NAT 를 거치므로,
   로봇이 PC 로 먼저 접속하는 방식(서버 측 listen)이라면 포트 공개 또는 `network_mode: host`(Linux 전용) 검토가 필요하다.
4. 브로커를 외부 장치에 공개해야 하면 인증(password_file / TLS) 설정 후 공개
5. 카메라 스트림을 perception/localization 이 직접 받을 경우 해당 서비스를 `robot-lan` 에 추가
6. USB/Serial 장치를 사용할 경우 `devices:` 매핑 추가 (Windows Docker Desktop 은 USB 직접 전달 제약이 있음)

Wi-Fi 비밀번호 등 인증 정보는 저장소에 커밋하지 않는다.

## 6. GPU 사용 (선택)

GPU 가 필요한 모듈은 `compose.override.yaml` 에서만 추가한다 (기본 구성은 GPU 없이 동작해야 함):

```yaml
services:
  perception:
    deploy:
      resources:
        reservations:
          devices:
            - driver: nvidia
              count: 1
              capabilities: [gpu]
```

## 7. 서비스 구현을 시작할 때

1. `services/<module>/Dockerfile` 의 Base image 와 의존성 설치, `CMD` 를 실제 실행 명령으로 교체한다.
2. 소스는 `services/<module>/src/` 에 둔다. 개발 중에는 bind mount (`./services/<module>/src → /app/src`) 로 컨테이너에 반영된다.
3. 의존성은 모듈 단위로 관리한다 (예: `services/<module>/requirements.txt`). 필요한 패키지만 설치한다.
4. 대용량 모델 가중치·데이터셋은 Git 에 커밋하지 않는다 (`.gitignore` 참고).

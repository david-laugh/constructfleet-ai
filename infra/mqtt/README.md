# infra/mqtt

서비스 간 상태·제어 메시지를 전달하는 **Eclipse Mosquitto** 브로커의 초기 개발용 설정.

| 항목 | 현재 설정 |
|---|---|
| Image | `eclipse-mosquitto:2` |
| Listener | `1883` (컨테이너 내부) |
| 인증 | 익명 허용 — 개발 전용 |
| 호스트 포트 공개 | **없음** |
| 네트워크 | `backend` (`internal: true`, 외부 라우팅 차단) |
| Persistence | 비활성화 |

## 보안 주의

- 익명 접속은 내부 Docker 네트워크에서만 허용된다. `ports:` 를 추가해 외부에 공개하기 전에 반드시 인증을 설정한다.
- MechDog 펌웨어가 MQTT를 직접 지원하는지는 **확인되지 않았다**. 현재 설계에서 로봇은 `robot-gateway` 를 통해서만 시스템과 통신한다.

## 디버깅용 임시 접속

```bash
# 브로커 컨테이너 안에서 구독 확인
docker compose exec mqtt mosquitto_sub -t 'dogistics/#' -v
```

호스트에서 MQTT 클라이언트로 접속해야 하는 경우, `compose.override.yaml` (Git 미추적)에 `127.0.0.1:1883:1883` 바인딩만 로컬로 추가한다.

Topic 네이밍 초안은 [`blueprints/current/interfaces.md`](../../blueprints/current/interfaces.md) 를 참고한다.

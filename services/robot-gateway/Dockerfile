# Dogistics — robot-gateway (개발용 빈 컨테이너)
#
# 현재 이 이미지에는 애플리케이션 코드와 추가 패키지가 없다.
# 컨테이너는 개발 환경 확인을 위해 대기 상태(sleep)로만 실행된다.
# 실제 구현 시 언어/런타임, 의존성 설치, 실행 명령(CMD)을 이 파일에서 교체한다.
# Base image(python:3.12-slim)는 잠정 선택이며 모듈 담당자가 변경할 수 있다.

FROM python:3.12-slim

LABEL org.opencontainers.image.title="dogistics-robot-gateway" \
      org.opencontainers.image.description="Dogistics robot-gateway service (placeholder, no application code yet)"

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1

WORKDIR /app

# 개발 시에는 compose.yaml 의 bind mount(./src -> /app/src)가 이 내용을 덮어쓴다.
COPY src/ ./src/

# Placeholder: 기능 구현 전까지 대기 명령만 수행
CMD ["sleep", "infinity"]

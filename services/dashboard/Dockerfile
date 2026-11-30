# ConstructFleet AI — dashboard (formerly Dogistics dashboard). aiohttp + WebSocket, port 8095 inside the container.
# Runs on the Central AI Server next to the AI-side MQTT broker. LLM features are off unless keys are mounted
# (data/secrets is never baked into the image).
FROM python:3.12-slim

LABEL org.opencontainers.image.title="constructfleet-dashboard"

ENV PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 PIP_DISABLE_PIP_VERSION_CHECK=1
WORKDIR /app
COPY requirements.txt ./
RUN pip install --no-cache-dir -r requirements.txt
COPY dashboard/ ./dashboard/
COPY scenario.json robots.json ./
RUN mkdir -p /app/data
EXPOSE 8095
HEALTHCHECK --interval=15s --timeout=5s --start-period=10s --retries=3 \
  CMD ["python", "-c", "import urllib.request; urllib.request.urlopen('http://127.0.0.1:8095/api/mission', timeout=3)"]
# 0.0.0.0 INSIDE the container only; compose publishes it on the host loopback (no login on the dashboard)
CMD ["python", "-m", "dashboard.server", "--host", "ai-mqtt", "--port", "1883", "--no-llm", "--web-host", "0.0.0.0", "--web-port", "8095"]

# Dogistics — localization
#
# Rotation-only orientation estimation, 360° panoramic scan, ArUco bearing/range and the
# localization dashboard (FastAPI, port 8090 inside the container).
#
# Stages
#   base     dependencies + source
#   test     runs the pytest suite (CI convention: a stage named `test` is executed by CI)
#   runtime  default target (last stage): `python -m localization serve`
#
# In the default compose.yaml the service is only on the internal `backend` network and publishes
# no port, so the camera is NOT reachable there. Use services/localization/compose.localization.yaml
# to add the `robot-lan` network, the dashboard port (127.0.0.1 only) and the data volume.

FROM python:3.12-slim AS base

LABEL org.opencontainers.image.title="dogistics-localization" \
      org.opencontainers.image.description="Dogistics localization: rotation-only orientation, 360 scan, dashboard"

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    PYTHONPATH=/app/src \
    LOC_HOST=0.0.0.0 \
    LOC_PORT=8090 \
    LOC_DATA_DIR=/app/data

WORKDIR /app

COPY requirements.txt requirements-marl.txt ./
RUN pip install --no-cache-dir -r requirements.txt
# MAPPO inference (CPU torch) for the AI server image: docker build --build-arg WITH_MARL=1 ...
ARG WITH_MARL=0
RUN if [ "$WITH_MARL" = "1" ]; then pip install --no-cache-dir -r requirements-marl.txt       --index-url https://download.pytorch.org/whl/cpu; fi

# During development compose.yaml bind-mounts ./src over this copy.
COPY src/ ./src/
# Part B navigation: fleet template (config/fleet) and demo blueprint (config/blueprints). No secrets in here.
COPY config/ ./config/
# AprilTag marker files + marker layout (apriltag/, README section 28). Measured values are entered by the operator.
COPY markers/ ./markers/

# ---------------------------------------------------------------------------
FROM base AS test
COPY requirements-dev.txt ./
RUN pip install --no-cache-dir -r requirements-dev.txt
COPY tests/ ./tests/
RUN python -m pytest -q -p no:cacheprovider tests

# ---------------------------------------------------------------------------
FROM base AS runtime
RUN mkdir -p /app/data
EXPOSE 8090
HEALTHCHECK --interval=15s --timeout=5s --start-period=10s --retries=3 \
  CMD ["python", "-c", "import urllib.request; urllib.request.urlopen('http://127.0.0.1:8090/healthz', timeout=3)"]
CMD ["python", "-m", "localization", "serve"]

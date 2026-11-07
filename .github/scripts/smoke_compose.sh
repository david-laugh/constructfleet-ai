#!/usr/bin/env bash
# Dogistics — Compose smoke test (CI job: smoke)
#
# Starts the full compose stack under an isolated project name, then checks:
#   - every container is created and still running after an observation window
#     (no unexpected exit, no restarts)
#   - the MQTT broker is healthy and a pub/sub round trip works
#   - every service name resolves on the internal `backend` network
#   - `backend` is internal and no container publishes host ports
#
# Services whose command is `sleep infinity` are placeholders without
# application code. For them this is a **Scaffold Smoke Test** only:
# no functional / API / application health check is performed.
#
# Always tears the stack down (containers, networks, anonymous volumes).
# Images are NOT removed, so a local dev stack using the same images is unaffected.
#
# Usage (repository root):  bash .github/scripts/smoke_compose.sh
# Env: SMOKE_PROJECT (default: dogistics-smoke), SMOKE_OBSERVE_SECONDS (default: 15)

set -euo pipefail

PROJECT="${SMOKE_PROJECT:-dogistics-smoke}"
OBSERVE="${SMOKE_OBSERVE_SECONDS:-15}"
BROKER="mqtt"
COMPOSE=(docker compose -p "$PROJECT" --env-file .env.example)

failures=0
report=()

fail() { echo "::error::$1"; report+=("| FAIL | $1 |"); failures=$((failures + 1)); }
pass() { echo "  ok  $1"; report+=("| ok | $1 |"); }

cleanup() {
  echo "== Teardown"
  "${COMPOSE[@]}" down --volumes --remove-orphans --timeout 10 || true
}
trap cleanup EXIT

write_summary() {
  [[ -n "${GITHUB_STEP_SUMMARY:-}" ]] || return 0
  {
    echo "### Compose smoke test"
    echo
    if ((${#scaffold[@]})); then
      echo "> **Scaffold Smoke Test** for: \`${scaffold[*]}\` — placeholder containers (\`sleep infinity\`)."
      echo "> Only container lifecycle and networking were checked. This is **not** an application health check."
      echo
    fi
    echo "| Result | Check |"
    echo "|---|---|"
    printf '%s\n' "${report[@]}"
  } >>"$GITHUB_STEP_SUMMARY"
}

echo "== Start stack (project: $PROJECT)"
"${COMPOSE[@]}" up -d --build --wait --wait-timeout 180

mapfile -t services < <("${COMPOSE[@]}" config --services | sort)
scaffold=()

echo "== Observe for ${OBSERVE}s (detect unexpected exits / restarts)"
sleep "$OBSERVE"

echo "== Container lifecycle"
for svc in "${services[@]}"; do
  cid="$("${COMPOSE[@]}" ps -a -q "$svc")"
  if [[ -z "$cid" ]]; then
    fail "$svc: container was not created"
    continue
  fi
  read -r status restarts exit_code < <(docker inspect -f '{{.State.Status}} {{.RestartCount}} {{.State.ExitCode}}' "$cid")
  if [[ "$status" != "running" ]]; then
    fail "$svc: status=$status exit_code=$exit_code (expected running)"
  elif [[ "$restarts" != "0" ]]; then
    fail "$svc: restarted $restarts time(s)"
  else
    pass "$svc: running, no restarts"
  fi

  cmd="$(docker inspect -f '{{join .Config.Cmd " "}}' "$cid")"
  [[ "$cmd" == "sleep infinity" ]] && scaffold+=("$svc")

  ports="$(docker port "$cid" || true)"
  if [[ -n "$ports" ]]; then
    fail "$svc: publishes host ports ($ports)"
  fi
done

echo "== Broker"
broker_cid="$("${COMPOSE[@]}" ps -q "$BROKER")"
health="$(docker inspect -f '{{if .State.Health}}{{.State.Health.Status}}{{else}}none{{end}}' "$broker_cid")"
if [[ "$health" == "healthy" ]]; then pass "$BROKER: healthcheck healthy"; else fail "$BROKER: health=$health"; fi

topic="dogistics/v1/ci/smoke"
msg="smoke-$RANDOM"
got="$("${COMPOSE[@]}" exec -T "$BROKER" sh -c \
  "mosquitto_sub -t '$topic' -C 1 -W 10 & sleep 1; mosquitto_pub -t '$topic' -m '$msg'; wait" || true)"
if [[ "$got" == "$msg" ]]; then pass "$BROKER: pub/sub round trip"; else fail "$BROKER: pub/sub round trip failed (got '$got')"; fi

echo "== Service name resolution on backend network (from $BROKER container)"
for svc in "${services[@]}"; do
  if "${COMPOSE[@]}" exec -T "$BROKER" nslookup "$svc" >/dev/null 2>&1; then
    pass "DNS: '$svc' resolves on backend"
  else
    fail "DNS: '$svc' does not resolve from $BROKER"
  fi
done

echo "== Network isolation"
internal="$(docker network inspect -f '{{.Internal}}' "${PROJECT}_backend")"
if [[ "$internal" == "true" ]]; then pass "network backend is internal"; else fail "network backend is not internal"; fi

if ((${#scaffold[@]})); then
  echo
  echo "NOTE: Scaffold Smoke Test only for: ${scaffold[*]}"
  echo "      (placeholder containers; no application health check performed)"
fi

write_summary

if ((failures)); then
  echo "FAILED: $failures smoke check(s) failed"
  exit 1
fi
echo "PASSED: compose smoke test"

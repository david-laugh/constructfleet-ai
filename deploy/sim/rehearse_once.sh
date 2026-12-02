#!/usr/bin/env bash
# One automatic rehearsal run on the running sim stack (deploy/sim/run_sim.py started it):
# reset virtual robots -> restart ai-fleet (clean world model, picks up mounted src) -> restart coordinator FSM ->
# apply the sim map -> site/order start -> approve at P1-05b -> wait for the end. Orders are the same messages the
# dashboard buttons send. Usage: bash deploy/sim/rehearse_once.sh [label]
set -u
cd "$(dirname "$0")/../.."
LABEL="${1:-rehearsal}"
OUT=services/localization/data/outputs/sim_day2
L=$OUT/coordinator.log
ROBOTS=mechdog-01,mechdog-02,mechdog-03,mechdog-04
MAP=sim-site-day2-1202061459
PY=services/localization/.venv/Scripts/python
[ -x "$PY" ] || PY=services/localization/.venv/bin/python
pub_ai() { docker exec constructfleet-ai-ai-mqtt-1 mosquitto_pub -t "$1" -q 1 -m "$2"; }

# stop every running coordinator (two FSMs on one broker would both send nav requests)
if command -v powershell >/dev/null 2>&1; then
  powershell -NoProfile -Command "Get-CimInstance Win32_Process -Filter \"Name like 'python%'\" | Where-Object { \$_.CommandLine -match 'process_live\.py' } | ForEach-Object { Stop-Process -Id \$_.ProcessId -Force }" >/dev/null 2>&1
else
  pkill -f "process_live.py" 2>/dev/null || true
fi
sleep 1
docker exec constructfleet-bridge-bridge-mqtt-1 mosquitto_pub -t dogistics/sim/control -m '{"cmd":"reset"}'
CF_ROBOTS=$ROBOTS CF_REMOTE_EXEC=$ROBOTS docker compose -f deploy/ai/compose.yaml -f deploy/ai/compose.sim.yaml \
  --env-file deploy/ai/.env up -d --force-recreate ai-fleet >/dev/null 2>&1
sleep 12
( cd services/coordinator/sim && PYTHONIOENCODING=utf-8 "../../../$PY" -u process_live.py --host 127.0.0.1 --port 1883 \
    --robots $ROBOTS --sim --out data/process_live_sim > "../../../$L" 2>&1 & )
sleep 10
curl -s -X POST -H "Content-Type: application/json" -d '{"v":2}' "http://127.0.0.1:8095/api/maps/$MAP/apply" >/dev/null
sleep 6
pub_ai dogistics/site/order "{\"schema_version\":\"site-order.v1\",\"order\":\"start\",\"source\":\"button\",\"text\":\"$LABEL\",\"blueprint_id\":\"$MAP@v2\"}"
until grep -aq '작업 승인 기다림\|^{"status"\|Traceback' "$L"; do sleep 2; done
pub_ai dogistics/site/order "{\"schema_version\":\"site-order.v1\",\"order\":\"approve\",\"source\":\"button\",\"text\":\"$LABEL approve\"}"
until grep -aq '^{"status"\|Traceback' "$L"; do sleep 5; done
tail -1 "$L"

#!/usr/bin/env bash
# Build the camera firmware in the official ESP-IDF v5.0.6 container (same IDF as the factory image).
#   bash firmware/esp32s3_camera/build.sh                 2 fps, Wi-Fi HiwonderESP / hiwonder (factory values)
#   DG_VARIANT=full bash firmware/esp32s3_camera/build.sh  no frame limit (factory capture loop)
#   DG_VARIANT=5fps ...                                   fixed 5 fps (12-03: unlimited cameras crowded the site Wi-Fi)
#   DG_WIFI_SSID=<name> DG_WIFI_PASS=<pass> ... any STA network (phone hotspot etc.)
#   DG_WIFI=office  ... read STA SSID/password from firmware/mechdog/arduino_bridge/dg_arduino_bridge/secrets.h
#                       (DGA_WIFI_SSID / DGA_WIFI_PASS*) at build time only. The password is never written to the
#                       repo; out/sdkconfig.used is redacted. out/ is git-ignored (images contain the password).
# Needs vendor_tmp/esp-who at e356eee (+ esp-dl) with patches/esp-who-e356eee-2fps.patch applied.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../.." && (pwd -W 2>/dev/null || pwd))
WHO="$ROOT/vendor_tmp/esp-who"
FW="$ROOT/firmware/esp32s3_camera"
VARIANT=${DG_VARIANT:-2fps}
case "$VARIANT" in 2fps) IVL=500 ;; 5fps) IVL=200 ;; full) IVL=0 ;; *) echo "DG_VARIANT must be 2fps, 5fps or full"; exit 2 ;; esac
SSID=""; PASS=""; TAG=hiwonder
if [ "${DG_WIFI:-}" = "office" ]; then
  SEC="$ROOT/firmware/mechdog/arduino_bridge/dg_arduino_bridge/secrets.h"
  SSID=$(sed -n 's/^#define[[:space:]]*DGA_WIFI_SSID[[:space:]]*"\(.*\)".*/\1/p' "$SEC" | head -1)
  PASS=$(sed -n 's/^#define[[:space:]]*DGA_WIFI_PASS[A-Z_]*[[:space:]]*"\(.*\)".*/\1/p' "$SEC" | head -1)
  [ -n "$SSID" ] && [ -n "$PASS" ] || { echo "SSID/password not found in secrets.h"; exit 2; }
  TAG=office
fi
if [ -n "${DG_WIFI_SSID:-}" ]; then        # explicit network (e.g. a phone hotspot next to the map)
  SSID="$DG_WIFI_SSID"; PASS="${DG_WIFI_PASS:-}"
  TAG=$(printf '%s' "$SSID" | tr -c 'A-Za-z0-9' '_' | tr 'A-Z' 'a-z')
fi
NAME="image_transmit_${VARIANT}_${TAG}"
MSYS_NO_PATHCONV=1 docker run --rm -v "$WHO:/esp-who:ro" -v "$FW:/fw" -e ESP_WHO_PATH=/esp-who \
  -e DG_FRAME_INTERVAL_MS="$IVL" -e DG_SSID="$SSID" -e DG_PASS="$PASS" -e DG_NAME="$NAME" \
  espressif/idf:v5.0.6 bash -lc '
    set -e
    git config --global --add safe.directory "*"
    rm -rf /tmp/p && cp -r /fw/image_transmission_2fps /tmp/p && cd /tmp/p
    if [ -n "$DG_SSID" ]; then
      python3 - <<PY
import os
p = "sdkconfig.defaults"
s = open(p).read()
esc = lambda v: v.replace("\\\\", "\\\\\\\\").replace("\"", "\\\\\"")
lines = [l for l in s.splitlines() if not l.startswith(("CONFIG_ESP_WIFI_SSID=", "CONFIG_ESP_WIFI_PASSWORD="))]
lines += ["CONFIG_ESP_WIFI_SSID=\"%s\"" % esc(os.environ["DG_SSID"]), "CONFIG_ESP_WIFI_PASSWORD=\"%s\"" % esc(os.environ["DG_PASS"])]
open(p, "w").write("\n".join(lines) + "\n")
PY
    fi
    idf.py set-target esp32s3 >/dev/null
    idf.py build
    cd build
    esptool.py --chip esp32s3 merge_bin -o "$DG_NAME.bin" @flash_args
    mkdir -p /fw/out
    cp "$DG_NAME.bin" /fw/out/
    sed "s/^CONFIG_ESP_WIFI_PASSWORD=.*/CONFIG_ESP_WIFI_PASSWORD=\"<redacted>\"/" ../sdkconfig > "/fw/out/$DG_NAME.sdkconfig.used"
    cp ../dependencies.lock "/fw/out/$DG_NAME.dependencies.lock" 2>/dev/null || true
    sha256sum "$DG_NAME.bin"'

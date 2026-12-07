#include "dg_battery.h"

#include "config.h"

static int32_t g_mv = -1;          // only the NET task reads / writes (telemetry builder): no locking needed
static uint32_t g_t = 0;
static bool g_init = false;

void battery_init() {
  analogSetPinAttenuation(DGA_BATT_PIN, ADC_11db);   // factory: ADC.ATTN_11DB
  g_init = true;
}

int32_t battery_mv() {
  if (!g_init) return -1;
  uint32_t now = millis();
  if (g_t != 0 && (uint32_t)(now - g_t) < DGA_BATT_PERIOD_MS) return g_mv;
  g_t = now ? now : 1;
  uint32_t sum = 0;
  for (int i = 0; i < DGA_BATT_SAMPLES; i++) sum += analogReadMilliVolts(DGA_BATT_PIN);   // eFuse-calibrated mV
  float pin_mv = (float)sum / DGA_BATT_SAMPLES;
  int32_t mv = (int32_t)(pin_mv * DGA_BATT_DIVIDER + 0.5f);                            // factory: read_uv/1000*4
  if (mv < DGA_BATT_MIN_MV) mv = -1;     // no pack on the pin (USB power): unknown, not 0
  if (mv > 9999) mv = 9999;              // 2S max 8.4 V; keeps the field <= 4 digits (telemetry size check)
  g_mv = mv;
  return g_mv;
}

// BATTERY: pack voltage for telemetry battery_mv (2026-12-02).
//
// Same measurement as the factory MicroPython firmware (MechDog_260306_0x000.bin, decoded from the frozen bytecode):
//   __te = ADC(34); __te.atten(ADC.ATTN_11DB); Battery_power() = int(__te.read_uv() / 1000 * 4)   [mV]
// i.e. GPIO34 (ADC1_CH6, usable while Wi-Fi is on), 11 dB attenuation, a 1/4 divider on the board.
// The SDK reading on 11-07 was 8000..8300 mV (2S pack) -> ~2.0 V at the pin, inside the 11 dB range.
//
// Read by the NET task when it builds a telemetry message (once per DGA_BATT_PERIOD_MS, DGA_BATT_SAMPLES averaged,
// calibrated analogReadMilliVolts). Below DGA_BATT_MIN_MV the pin is not seeing a pack (e.g. USB power only):
// battery_mv() returns -1 and telemetry keeps sending null — never a made-up value.
#pragma once

#include <Arduino.h>

void battery_init();      // pin attenuation; call once in setup()
int32_t battery_mv();     // newest averaged pack voltage [mV] (refreshed at most every DGA_BATT_PERIOD_MS), -1 = none

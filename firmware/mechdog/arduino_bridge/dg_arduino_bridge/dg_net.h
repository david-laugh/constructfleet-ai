// NET task (core 0): Wi-Fi + MQTT management, operational telemetry every DGA_TEL_MS, retained status,
// command_result publishing (from the result queue), the 1 s USB status line and the serial commands.
// Message formats follow dgmqtt 0.2.2 (field names, order, null handling) - see README "A4 MQTT contract".
#pragma once

#include <Arduino.h>

#include "dg_cmd.h"
#include "dg_control.h"

void net_start(const char *boot_id, int reset_reason);

// Pure JSON builders (no I/O), exposed for the selftest. Return the length written (0 = did not fit).
struct NetInfo {
  const char *robot_id, *boot_id, *fw, *gait, *gait_state;
  uint32_t seq, t_ms;
  int rssi;
  uint32_t heap_free, idf_free, idf_largest, idf_min_free, loop_max_ms, wifi_drops, mqtt_drops;
  int32_t battery_mv;        // dg_battery: pack voltage [mV], -1 = not measured (sent as null)
};
int build_telemetry(char *buf, int cap, const NetInfo &n, const CtrlSnap &c);
int build_result(char *buf, int cap, const char *robot_id, const char *boot_id, uint32_t t_ms, const NetResult &r);

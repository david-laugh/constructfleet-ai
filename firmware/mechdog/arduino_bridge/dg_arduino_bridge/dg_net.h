// NET task: Wi-Fi + MQTT management, synthetic telemetry every DGA_TEL_MS, 1 s USB status line, serial commands.
#pragma once

#include <Arduino.h>

void net_start(const char *boot_id);

// Pure helper (no I/O): writes the synthetic telemetry JSON padded to exactly `target` bytes when possible.
// Returns the length written (< cap). Exposed for host-side review / tests.
struct TelFields {
  const char *robot_id;
  const char *boot_id;
  uint32_t seq, t_ms, tick, tick_t_ms;
  float yaw_deg, sonar_cm;
  int rssi;
  uint32_t int_free, int_largest, pub_prev_us;
  // A-2: newest REAL IMU sample (imu_n = 0: no sample yet, values 0)
  int imu_addr;
  uint32_t imu_n, imu_age_ms;
  float ax, ay, az, gx, gy, gz;
  // A-3: sonar_n / sonar_age_ms describe sonar_cm (REAL when sonar_n > 0)
  uint32_t sonar_n, sonar_age_ms;
};
int build_payload(char *buf, int cap, int target, const TelFields &f);

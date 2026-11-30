// Gait backend (A4). The control task never calls the walking library directly: it writes the wanted
// (step, turn) - the dgbridge move(step, turn) arguments - into one atomic word, and the GAIT task applies a change
// within DGA_GAIT_POLL_MS. gait_stop_now() may be called from any task (MQTT STOP / E-STOP path).
//
// Backends (config.h DGA_GAIT):
//   DRY      : no servo signal at all; ready at boot; every applied change is printed "DGA EV gait ..".
//   HIWONDER : Hiwonder MechDog_Arduino library (quad_kinematics gait engine, its own 20 ms esp_timer) + dg_servo
//              (PWM, GPIO 25 26 27 14 16 17 15 2 0 4). NOT started at boot: the legs only move after the operator
//              sends `gait on` over USB serial (robot on its stand / free space) AND the servo offsets exist in NVS
//              (`offsets set ...`). Until then gait_ready() is false and every motion command is rejected
//              "gait_not_ready". Mapping step -> speed_x and turn -> angle_rate: DGA_GAIT_*_SCALE, UNVERIFIED.
#pragma once

#include <Arduino.h>

void gait_start();
bool gait_ready();                    // backend initialised and standing (HIWONDER) / always (DRY)
const char *gait_name();              // "dry" | "hiwonder"
const char *gait_state();             // "dry" | "off" | "starting" | "ready" | "refused_no_offsets"
bool gait_request_start();            // serial `gait on`; false if refused (DRY: no-op true)
void gait_move(int step_mm, int turn_deg);  // control task
void gait_stop_now();                 // any task: move(0, 0) as soon as possible
// SET_POSTURE body height range [mm] = the factory MicroPython set_posture limits (control_timing ct_config).
// Defined here so the build does not depend on the local config.h (which is not committed); config.h may override.
#ifndef DGA_POSTURE_MIN_MM
#define DGA_POSTURE_MIN_MM -25
#endif
#ifndef DGA_POSTURE_MAX_MM
#define DGA_POSTURE_MAX_MM 15
#endif
// 11-29: body height in mm (negative = lower, 0 = default stance), range DGA_POSTURE_MIN/MAX_MM above.
// Any task; the GAIT task applies it (only when ready). Kept while walking. false = out of range.
bool gait_set_posture(int height_mm, int duration_ms);
int gait_posture_mm();                // last applied height (0 after `gait on`)

struct GaitStats {
  uint32_t applied;                   // backend calls
  uint32_t max_call_us, last_call_us; // duration of the backend call (blocking check)
  uint32_t max_lag_us;                // wanted -> applied
  int step, turn;                     // last applied
};
GaitStats gait_stats();

// Gait backend (A4). The control task never calls the walking library directly: it writes the wanted
// (step_mm, turn_deg) - the MechDog.move(step, turn) arguments, as dgbridge - into one atomic word, and the GAIT task
// applies a change within DGA_GAIT_POLL_MS. A library call that blocks therefore delays only the gait task; the
// control tick, the safety checks and the MQTT path keep running. gait_stop_now() may be called from any task
// (MQTT STOP / E-STOP path) and wins over any older value.
//
// Backends (config.h DGA_GAIT):
//   DRY      : no servo signal at all; every applied change is printed "DGA EV gait step=.. turn=..".
//   HIWONDER : MechDog_Arduino library (HW_MechDog.h). UNVERIFIED: pins, protocol, blocking behaviour and the
//              offset store of that library are unknown until its source is read (README "A4 gait").
#pragma once

#include <Arduino.h>

void gait_start();
bool gait_ready();                    // backend initialised
const char *gait_name();              // "dry" | "hiwonder"
void gait_move(int step_mm, int turn_deg);  // control task
void gait_stop_now();                 // any task: move(0, 0) as soon as possible

struct GaitStats {
  uint32_t applied;                   // backend calls
  uint32_t max_call_us, last_call_us; // duration of the backend call (blocking check)
  uint32_t max_lag_us;                // wanted -> applied
  int step, turn;                     // last applied
};
GaitStats gait_stats();

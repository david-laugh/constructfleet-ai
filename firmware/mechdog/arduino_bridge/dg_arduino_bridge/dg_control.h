// CONTROL task (core 1, priority 10, every 20 ms): owns the one real RobotCore (dgbridge state machine).
// Per tick, in this order: e-stop / stop / link-lost flags -> heartbeat -> queued requests -> core.tick() ->
// sensor rate + bias -> snapshot for the NET task. It never prints, never allocates, never waits on a lock;
// the gait library is called by the gait task, results go out through the result queue.
#pragma once

#include <Arduino.h>

#include "dg_core.h"

struct CtrlSnap {  // newest controller state for telemetry / status (seqlock, written by the control task)
  uint32_t t_ms, loops;
  Mode mode;
  Kind kind;
  char action[16];
  bool ready, estop, near_lock, link_ok;
  Estop estop_reason;
  bool sonar_ok, raw_ok;
  float sonar_cm, sonar_raw;
  float yaw_deg, gyro_z_dps, bias;
  bool angle_ok;
  float roll_deg, pitch_deg;
  bool imu_present;
  uint32_t son_err, imu_err;
  int32_t seq;
  int step, turn;
};

void control_start();
bool control_snap(CtrlSnap &out);

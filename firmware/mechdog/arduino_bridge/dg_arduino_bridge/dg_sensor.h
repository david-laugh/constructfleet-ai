// SENSOR task: QMI8658 IMU + I2C ultrasonic (A-2 / A-3 verified bus code) with the dgbridge rates (A4).
//
//   ACTIVE (a command runs or is pending, set by the control task): gyro every 20 ms with yaw integration
//   (yaw += (gz - bias) * dt, only 0 < dt < 0.5 s, + = left), sonar every 100 ms, accel (roll / pitch) every 200 ms.
//   IDLE: gyro + accel and sonar every 200 ms (A-3 verified 5 Hz), NO yaw integration (dgbridge idle1/idle2).
// Every gyro sample is also added to a cumulative sum / count: the control task's gyro bias calibration averages
// the samples of its calibration window from those counters (dgbridge calib: mean gz over the window).
//
// Why a separate task (not inside the control tick): an I2C transaction blocks the caller until the bus finishes
// or times out. The control task (higher priority, same core) preempts this task, so a stuck bus only delays
// samples; the control state machine then sees stale data (sonar_stale_ms) and stops a forward walk.
#pragma once

#include <Arduino.h>

#include "dg_core.h"

void sensor_start();
bool sensor_latest(CoreSensors &out);  // newest values; false until the first good IMU or sonar sample
void sensor_set_active(bool active);   // control task: fast rates + yaw integration
void sensor_set_bias(float dps);       // control task: gyro bias from the calibration
float sensor_bias();
int imu_addr();                        // 0 until the IMU answered WHO_AM_I

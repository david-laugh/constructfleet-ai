// SENSOR task (A-2): reads the on-board IMU (QMI8658) every DGA_IMU_MS over I2C and publishes the newest sample
// through a 1-slot seqlock. No servo, no ultrasonic (A-3), no battery.
//
// Why a separate task (not inside the control tick): an I2C transaction blocks the caller until the bus finishes
// (or times out). The control task must never wait, so I2C lives in its own lower-priority task on the same core:
// the control tick preempts it, and a stuck bus only delays the next IMU sample.
#pragma once

#include <Arduino.h>

struct ImuSample {
  uint32_t n;          // samples read OK since boot (0 = never)
  uint32_t t_ms;       // millis() of the sample
  float ax, ay, az;    // g   (scale assumes CTRL2 aFS = +-2 g, as the factory config)
  float gx, gy, gz;    // dps (scale assumes CTRL3 gFS = +-512 dps, as the factory config)
};

void sensor_start();                  // no-op when DGA_IMU_MS == 0
bool imu_latest(ImuSample &out);      // false until the first good sample
int imu_addr();                       // 0 until the IMU answered WHO_AM_I

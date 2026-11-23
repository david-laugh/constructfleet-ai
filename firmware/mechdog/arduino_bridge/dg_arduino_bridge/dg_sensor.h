// SENSOR task (A-2 / A-3): reads the on-board IMU (QMI8658) and the I2C ultrasonic sensor every DGA_IMU_MS over
// I2C and publishes the newest values through a 1-slot seqlock. No servo, no battery, no write to the sonar.
//
// Why a separate task (not inside the control tick): an I2C transaction blocks the caller until the bus finishes
// (or times out). The control task must never wait, so I2C lives in its own lower-priority task on the same core:
// the control tick preempts it, and a stuck bus only delays the next sample.
#pragma once

#include <Arduino.h>

struct SensorSample {
  // IMU
  uint32_t n;          // IMU samples read OK since boot (0 = never)
  uint32_t t_ms;       // millis() of the IMU sample
  float ax, ay, az;    // g   (scale assumes CTRL2 aFS = +-2 g, as the factory config)
  float gx, gy, gz;    // dps (scale assumes CTRL3 gFS = +-512 dps, as the factory config)
  // ultrasonic (A-3)
  uint32_t son_n;      // sonar samples read OK since boot (0 = never / disabled)
  uint32_t son_t_ms;   // millis() of the sonar sample
  float sonar_cm;      // raw sensor value, factory formula (hi * 256 + lo) / 10; NOT the dgbridge calibration
};

void sensor_start();                    // no-op when DGA_IMU_MS == 0
bool sensor_latest(SensorSample &out);  // false until the first good sample
int imu_addr();                         // 0 until the IMU answered WHO_AM_I

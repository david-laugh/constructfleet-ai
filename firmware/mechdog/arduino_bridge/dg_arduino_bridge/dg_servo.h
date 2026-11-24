// PWM servo driver for the MechDog legs (A4, HIWONDER gait backend only).
//
// Written for this bridge from the facts of the Hiwonder MechDog Arduino example code (Arduino Programming
// Projects.zip, pwm_servo.cpp, read 2026-11-23); the vendor file itself is not copied:
//   * 10 channels on GPIO 25 26 27 14 16 17 15 2 0 4 (index 0..9; 0..7 = the 8 leg servos), LEDC 50 Hz 16 bit,
//     LEDC channels 0..9 (attach order), pulse 500..2500 us
//   * per-leg clamps: index 0/2 500..2300, 1/3 900..1900, 4/6 700..2500, 5/7 1100..2100 (vendor L_/R_ MIN/MAX)
//   * a move = target pulse + duration; a 5 ms esp_timer updates 5 servos per call (each servo every 10 ms) and ramps
//     linearly; written pulse = current + offset
//   * offsets in us, -125..125, NVS namespace "mechdog", keys "offset_s1".."offset_s10" (same store as the vendor
//     offset_setting.ino, so either tool reads the other's values)
// The gait engine (quad_kinematics, MechDog_Arduino library) calls servo_set_position() from its own 20 ms timer.
#pragma once

#include <Arduino.h>

void servo_init();                              // reads offsets from NVS, attaches LEDC, starts the 5 ms ramp timer
bool servo_running();
int servo_set_position(uint32_t index, uint32_t pulse_us, uint32_t duration_ms);  // quad_kinematics callback

// Offsets in the vendor offset_setting.ino order: [0] = steering ("move_angle"/"offset", used by the gait engine),
// [1..8] = leg servos 1..8 (us). servo_offsets_present(): all 9 keys exist in NVS (written at least once).
bool servo_offsets_read(int8_t out[9]);
bool servo_offsets_present();
bool servo_offsets_write(const int8_t in[9]);   // validates -125..125; refused while the servos run

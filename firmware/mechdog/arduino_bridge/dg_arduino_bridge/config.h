// Dogistics Arduino bridge - compile-time settings (NON-secret).
//
// 0.4.0-a4: OPERATIONAL bridge = the MicroPython dgmqtt 0.2.2 + dgbridge 0.4.0 contract on Arduino:
//   MQTT command subscription + validation (dg_cmd), the dgbridge control state machine (dg_core, 20 ms control
//   task), real IMU + ultrasonic (dg_sensor), operational telemetry / status / command_result (dg_net), and a
//   gait backend (dg_gait). The A-1..A-3 communication PoC (synthetic telemetry) is tag arduino-bridge-a3-0.3.0.
// Wi-Fi / broker credentials go in secrets.h (git-ignored, copy secrets.example.h).
#pragma once

#define DGA_VERSION "0.4.4-a4"

// ---------------------------------------------------------------- gait backend (dg_gait)
//   DGA_GAIT_DRY      : NO servo signal. Motion commands run the full state machine; the gait output is only
//                       recorded and printed ("DGA EV gait ..."). For P0-P2 (boot, STOP/E-STOP, command contract).
//                       status / telemetry carry "gait":"dry" so the PC can never mistake it for real motion.
//   DGA_GAIT_HIWONDER : official Hiwonder MechDog Arduino library (MechDog_Arduino.zip: HW_MechDog.h,
//                       mech_base_types.h). NOT in this repository, NOT verified on the robot (README "A4 gait").
//                       Build fails on purpose when the library is missing.
#define DGA_GAIT_DRY 0
#define DGA_GAIT_HIWONDER 1
#define DGA_GAIT DGA_GAIT_HIWONDER
#define DGA_GAIT_CORE 1
#define DGA_GAIT_PRIO 7                 // below control (10), above sensor (5)
#define DGA_GAIT_STACK 4096
#define DGA_GAIT_POLL_MS 5              // the gait task applies a changed (step, turn) within this time
// HIWONDER: dgbridge move(step_mm, turn_deg) -> quad_kinematics move(speed_x = step * S, angle_rate = turn * T deg/s).
// The vendor MechDog::move() takes (speed_x, angle_rate deg/s); whether MicroPython move(step, turn) used the same
// numbers is UNVERIFIED -> 1.0 until P4/P5 measure it (turns stop on the gyro anyway; distance is judged by pose).
// SET_POSTURE body height range [mm] = the factory MicroPython set_posture limits (control_timing ct_config)
#define DGA_POSTURE_MIN_MM -25
#define DGA_POSTURE_MAX_MM 15
#define DGA_GAIT_STEP_SCALE 1.0f
#define DGA_GAIT_TURN_SCALE 1.0f

// ---------------------------------------------------------------- MQTT contract (dgmqtt 0.2.2)
#define DGA_TOPIC_PREFIX "dogistics/robots"  // <prefix>/<robot_id>/{command,telemetry,status,command_result}
#define DGA_TEL_MS 200                  // telemetry period (A-3 verified 5 Hz; dgmqtt default was 400)
#define DGA_TEL_MAX 1024                // telemetry / status JSON buffer
#define DGA_STATUS_REPEAT_MS 10000      // retained status again this long after each connect (old LWT race)
#define DGA_STATUS_PERIOD_MS 30000      // and every this long
#define DGA_SEEN_MAX 8                  // command_id dedup window (dgmqtt SEEN_MAX)
#define DGA_TTL_DEFAULT_MS 1000         // ttl_ms when the command has none
#define DGA_RESULT_QOS 1                // command_result QoS (dgmqtt used 0; 1 = the broker retries, PC dedups by id)
#define DGA_REQ_QUEUE 4                 // esp-mqtt task -> control task requests
#define DGA_RES_QUEUE 16                // control / esp-mqtt task -> net task results

// ---------------------------------------------------------------- MQTT transport (esp-mqtt)
#define DGA_MQTT_KEEPALIVE_S 5          // same as dgmqtt KEEPALIVE_S
#define DGA_MQTT_NET_TIMEOUT_MS 2000
#define DGA_MQTT_RECONNECT_MS 3000
#define DGA_MQTT_BUFFER 1536
#define DGA_OUTBOX_LIMIT_BYTES 8192     // QoS1 results / status wait here while offline; above it they are dropped
#define DGA_PUB_SLOW_MS 100

// ---------------------------------------------------------------- Wi-Fi
#define DGA_WIFI_SLEEP_OFF 1
#define DGA_WIFI_CONNECT_TIMEOUT_MS 15000
#define DGA_WIFI_BACKOFF_MIN_MS 3000
#define DGA_WIFI_BACKOFF_MAX_MS 30000

// ---------------------------------------------------------------- control task (dg_control -> RobotCore)
#define DGA_TICK_MS 20                  // = dgbridge loop_ms
#define DGA_TICK_LATE_US 5000
#define DGA_TICK_BIG_US 40000
#define DGA_CALIB_MS 1500               // startup gyro bias calibration (robot must stand still)

// ---------------------------------------------------------------- tasks
#define DGA_CTRL_CORE 1
#define DGA_CTRL_PRIO 10
#define DGA_CTRL_STACK 4096
#define DGA_NET_CORE 0
#define DGA_NET_PRIO 3
#define DGA_NET_STACK 8192
#define DGA_NET_STEP_MS 10

// ---------------------------------------------------------------- sensors (I2C, from the factory image, A-2/A-3 verified)
//   Hiwonder_IIC.IIC(1) = machine.I2C(0, scl=Pin(23), sda=Pin(22), freq=100000); QMI8658 0x6A (alt 0x6B),
//   WHO_AM_I 0x00 == 0x05, factory config + CTRL1 ADDR_AI; data 0x35: accel(6) gyro(6) LE; sonar 0x77 reg1/reg0.
#define DGA_I2C_PORT 0
#define DGA_I2C_SDA 22
#define DGA_I2C_SCL 23
#define DGA_I2C_HZ 100000
#define DGA_IMU_ADDR 0x6A
#define DGA_IMU_ADDR_ALT 0x6B
#define DGA_SONAR_ADDR 0x77
// Battery (12-02): factory Battery_power() = ADC(34), ATTN_11DB, read_uv / 1000 * 4 [mV] (decoded from the image).
#define DGA_BATT_PIN 34
#define DGA_BATT_DIVIDER 4.0f           // board divider 1/4 (factory formula); recheck against a multimeter
#define DGA_BATT_SAMPLES 16             // averaged per reading (~1 ms)
#define DGA_BATT_PERIOD_MS 1000         // one reading per second (telemetry is 5 Hz: the value is reused)
#define DGA_BATT_MIN_MV 3000            // below this the pin sees no pack (USB power only): send null
#define DGA_IMU_RETRY_MS 5000
// rates: ACTIVE = a command runs or is pending (dgbridge: gyro every 20 ms cycle, sonar every sonar_ms 100,
// roll/pitch every imu_ms 200). IDLE = A-3 verified 5 Hz (dgbridge idle2: 400 / 333 ms).
#define DGA_GYRO_ACTIVE_MS 20
#define DGA_SONAR_ACTIVE_MS 100
#define DGA_ACCEL_MS 200
#define DGA_IMU_IDLE_MS 200
#define DGA_SONAR_IDLE_MS 200
#define DGA_YAW_MAX_DT_MS 500           // dgbridge: integrate only when 0 < dt < 0.5 s
#define DGA_SENSOR_CORE 1
#define DGA_SENSOR_PRIO 5
#define DGA_SENSOR_STACK 3072

#define DGA_REPORT_MS 1000              // one "DGA t=..." status line per second on USB serial
#define DGA_SERIAL_BAUD 115200

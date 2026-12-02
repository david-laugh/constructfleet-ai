// Dogistics MechDog Arduino bridge 0.4.0-a4 - OPERATIONAL bridge (dgmqtt 0.2.2 + dgbridge 0.4.0 contract).
//
// Tasks
//   CONTROL (core 1, prio 10, 20 ms): RobotCore = the dgbridge state machine (forward / turn / backward / calib,
//            heading hold, sonar stop line + distance budget + near lock + jump check, heartbeat timeout,
//            STOP / E-STOP latch). Never blocks.
//   GAIT    (core 1, prio 7): applies the wanted move(step, turn) to the gait backend (config.h DGA_GAIT).
//   SENSOR  (core 1, prio 5): QMI8658 + I2C ultrasonic; fast while a command runs, 5 Hz idle; yaw integration.
//   NET     (core 0, prio 3): Wi-Fi, esp-mqtt, telemetry 5 Hz, retained status, command_result, serial commands.
//   esp-mqtt task: command parsing / validation (dg_cmd), STOP fast path.
//
// SAFETY: the default backend is DGA_GAIT_DRY = NO servo signal. The Hiwonder backend is UNVERIFIED (README "A4").
// Uploading REPLACES the MicroPython firmware and, per the Hiwonder wiki, the stored servo calibration.
// Settings: config.h (non-secret), secrets.h (copy of secrets.example.h, git-ignored).

#include <esp_random.h>
#include <esp_system.h>

#include "config.h"
#include "dg_battery.h"
#include "dg_cmd.h"
#include "dg_control.h"
#include "dg_diag.h"
#include "dg_gait.h"
#include "dg_net.h"
#include "dg_sensor.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "secrets.h missing: copy secrets.example.h to secrets.h and fill it in (it is git-ignored)"
#endif

static char boot_id[8];

void setup() {
  Serial.begin(DGA_SERIAL_BAUD);
  delay(300);
  snprintf(boot_id, sizeof(boot_id), "%06lx", (unsigned long)(esp_random() & 0xFFFFFF));
  Serial.printf("\nDGA BOOT fw=%s boot_id=%s reset_reason=%d cpu_mhz=%lu idf=%s robot_id=%s prefix=%s tel_ms=%d "
                "tick_ms=%d gait=%s calib_ms=%d keepalive_s=%d result_qos=%d i2c=%d/sda%d/scl%d/%lu\n",
                DGA_VERSION, boot_id, (int)esp_reset_reason(), (unsigned long)getCpuFrequencyMhz(),
                esp_get_idf_version(), DGA_ROBOT_ID, DGA_TOPIC_PREFIX, DGA_TEL_MS, DGA_TICK_MS,
                DGA_GAIT == DGA_GAIT_HIWONDER ? "hiwonder" : "dry", DGA_CALIB_MS, DGA_MQTT_KEEPALIVE_S,
                DGA_RESULT_QOS, DGA_I2C_PORT, DGA_I2C_SDA, DGA_I2C_SCL, (unsigned long)DGA_I2C_HZ);
  heap_print("boot");
  cmd_begin(boot_id);  // session from NVS + queues, before anything can deliver a command
  gait_start();
  battery_init();      // GPIO34 11 dB (pack voltage for telemetry battery_mv)
  sensor_start();
  control_start();     // queues the 1.5 s gyro calibration: keep the robot still after power-on
  net_start(boot_id, (int)esp_reset_reason());
}

void loop() {
  vTaskDelay(portMAX_DELAY);  // all work runs in the tasks above
}

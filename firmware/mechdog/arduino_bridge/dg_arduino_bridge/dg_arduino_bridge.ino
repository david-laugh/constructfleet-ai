// Dogistics MechDog Arduino bridge - Phase A1: Wi-Fi + MQTT communication PoC (NO motion).
//
// What this sketch does
//   * NET task (core 0): Wi-Fi manager, MQTT (esp-mqtt), SYNTHETIC diagnostic telemetry every DGA_TEL_MS,
//     one "DGA t=..." line per second on USB serial, serial test commands.
//   * CONTROL task (core 1, highest app priority): a virtual 20 ms tick that only measures its own timing.
// What it does NOT do
//   * SENSOR task (A-2, core 1, below the control task): reads the IMU (QMI8658) every DGA_IMU_MS. IMU values in
//     the telemetry are REAL; A-3 also reads the ultrasonic (sonar_cm REAL when DGA_SONAR_MS > 0). yaw_deg and pad
//     are still synthetic.
//   * No servo, no MechDog library, no ultrasonic / battery access, no command subscription.
//   * Uploading it REPLACES the factory MicroPython firmware (and, per the Hiwonder wiki, the servo calibration).
//     Read README.md "Before uploading" first: full flash backup with esptool, offsets backed up.
//
// Settings: config.h (non-secret), secrets.h (copy of secrets.example.h, git-ignored).

#include <esp_random.h>
#include <esp_system.h>

#include "config.h"
#include "dg_control.h"
#include "dg_diag.h"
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
  Serial.printf("\nDGA BOOT fw=%s boot_id=%s reset_reason=%d cpu_mhz=%lu idf=%s tel_ms=%d payload=%d pub_mode=%s "
                "wifi_sleep_off=%d tick_ms=%d tick_work_us=%d net_timeout_ms=%d keepalive_s=%d topic=%s imu_ms=%d sonar_ms=%d "
                "i2c=%d/sda%d/scl%d/%lu SYNTHETIC\n",
                DGA_VERSION, boot_id, (int)esp_reset_reason(), (unsigned long)getCpuFrequencyMhz(),
                esp_get_idf_version(), DGA_TEL_MS, DGA_PAYLOAD_BYTES,
                DGA_PUB_MODE == DGA_PUB_ENQUEUE ? "enqueue" : "sync", DGA_WIFI_SLEEP_OFF, DGA_TICK_MS,
                DGA_TICK_WORK_US, DGA_MQTT_NET_TIMEOUT_MS, DGA_MQTT_KEEPALIVE_S, DGA_TOPIC, DGA_IMU_MS, DGA_SONAR_MS, DGA_I2C_PORT,
                DGA_I2C_SDA, DGA_I2C_SCL, (unsigned long)DGA_I2C_HZ);
  heap_print("boot");
  control_start();
  sensor_start();
  net_start(boot_id);
}

void loop() {
  vTaskDelay(portMAX_DELAY);  // all work runs in the two tasks above
}

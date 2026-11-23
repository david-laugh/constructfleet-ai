#include "dg_sensor.h"

#include <Wire.h>

#include <atomic>

#include "config.h"
#include "dg_diag.h"

// QMI8658 registers (only those the factory Hiwonder driver touches)
static const uint8_t REG_WHO_AM_I = 0x00, WHO_AM_I_VAL = 0x05;
static const uint8_t REG_DATA = 0x35;  // AX_L .. GZ_H, 12 bytes, little endian
// Factory Config_apply(), same order and values (CTRL2..CTRL7)
static const uint8_t CFG[][2] = {{0x03, 0x03}, {0x04, 0x43}, {0x05, 0x00}, {0x06, 0x11}, {0x07, 0x00}, {0x08, 0x03}};
static const float ACC_LSB_PER_G = 16384.0f;  // +-2 g   (datasheet scale; values are for telemetry only)
static const float GYR_LSB_PER_DPS = 64.0f;   // +-512 dps

static TwoWire g_wire(DGA_I2C_PORT);
static std::atomic<int> g_addr{0};

// 1-slot seqlock, single writer (sensor task), same scheme as SnapshotSlot in dg_diag.cpp
static std::atomic<uint32_t> g_seq{0};
static ImuSample g_s{};

static void slot_write(const ImuSample &s) {
  uint32_t q = g_seq.load(std::memory_order_relaxed);
  g_seq.store(q + 1, std::memory_order_relaxed);
  std::atomic_thread_fence(std::memory_order_release);
  g_s = s;
  std::atomic_thread_fence(std::memory_order_release);
  g_seq.store(q + 2, std::memory_order_release);
}

bool imu_latest(ImuSample &out) {
  for (int i = 0; i < 4; i++) {
    uint32_t a = g_seq.load(std::memory_order_acquire);
    if (a & 1u) continue;
    out = g_s;
    std::atomic_thread_fence(std::memory_order_acquire);
    if (g_seq.load(std::memory_order_relaxed) == a) return a != 0;
  }
  return false;
}

int imu_addr() { return g_addr.load(); }

static bool rd(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n) {
  g_wire.beginTransmission(addr);
  g_wire.write(reg);
  if (g_wire.endTransmission(false) != 0) return false;
  if (g_wire.requestFrom((uint16_t)addr, (uint8_t)n, true) != n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = (uint8_t)g_wire.read();
  return true;
}

static bool wr(uint8_t addr, uint8_t reg, uint8_t val) {
  g_wire.beginTransmission(addr);
  g_wire.write(reg);
  g_wire.write(val);
  return g_wire.endTransmission(true) == 0;
}

static bool imu_init() {
  const uint8_t cand[2] = {DGA_IMU_ADDR, DGA_IMU_ADDR_ALT};
  for (uint8_t a : cand) {
    uint8_t who = 0;
    bool ok = rd(a, REG_WHO_AM_I, &who, 1);
    Serial.printf("DGA EV imu_probe t=%lu addr=0x%02x read=%d who=0x%02x\n", (unsigned long)millis(), a, (int)ok,
                  who);
    if (!ok || who != WHO_AM_I_VAL) continue;
    bool cfg_ok = true;
    for (auto &c : CFG) cfg_ok &= wr(a, c[0], c[1]);
    Serial.printf("DGA EV imu_init t=%lu addr=0x%02x config_ok=%d\n", (unsigned long)millis(), a, (int)cfg_ok);
    if (!cfg_ok) return false;
    g_addr.store(a);
    return true;
  }
  return false;
}

static inline int16_t le16(const uint8_t *p) { return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }

static void sensor_task(void *) {
  g_wire.begin(DGA_I2C_SDA, DGA_I2C_SCL, DGA_I2C_HZ);
  uint32_t t_init = 0;
  ImuSample s = {};
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(DGA_IMU_MS));
    uint32_t now = millis();
    if (!g_addr.load()) {
      if (t_init && now - t_init < DGA_IMU_RETRY_MS) continue;
      t_init = now;
      if (!imu_init()) {
        g_stats.imu_err.fetch_add(1);
        continue;
      }
    }
    uint8_t b[12];
    uint32_t t0 = micros();
    bool ok = rd((uint8_t)g_addr.load(), REG_DATA, b, sizeof(b));
    uint32_t us = micros() - t0;
    g_stats.imu_sum_us.fetch_add(us);
    atomic_max(g_stats.imu_max_us, us);
    atomic_max(g_stats.imu_max_all_us, us);
    if (!ok) {
      g_stats.imu_err.fetch_add(1);
      continue;
    }
    g_stats.imu_n.fetch_add(1);
    s.n++;
    s.t_ms = now;
    s.ax = le16(b + 0) / ACC_LSB_PER_G;
    s.ay = le16(b + 2) / ACC_LSB_PER_G;
    s.az = le16(b + 4) / ACC_LSB_PER_G;
    s.gx = le16(b + 6) / GYR_LSB_PER_DPS;
    s.gy = le16(b + 8) / GYR_LSB_PER_DPS;
    s.gz = le16(b + 10) / GYR_LSB_PER_DPS;
    slot_write(s);
  }
}

void sensor_start() {
#if DGA_IMU_MS > 0
  xTaskCreatePinnedToCore(sensor_task, "dga_sensor", DGA_SENSOR_STACK, nullptr, DGA_SENSOR_PRIO, nullptr,
                          DGA_SENSOR_CORE);
#endif
}

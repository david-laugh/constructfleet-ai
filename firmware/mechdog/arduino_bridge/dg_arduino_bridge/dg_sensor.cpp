#include "dg_sensor.h"

#include <Wire.h>
#include <math.h>

#include <atomic>

#include "config.h"
#include "dg_diag.h"

// QMI8658 registers (only those the factory Hiwonder driver touches, plus CTRL1 ADDR_AI - see A-2 run 1)
static const uint8_t REG_WHO_AM_I = 0x00, WHO_AM_I_VAL = 0x05;
static const uint8_t REG_DATA = 0x35;  // AX_L .. GZ_H, 12 bytes, little endian (A-2 run 2)
static const uint8_t REG_GYRO = 0x3B;  // GX_L .. GZ_H, 6 bytes (factory read_gyro_data reads here)
static const uint8_t REG_CTRL1 = 0x02, CTRL1_ADDR_AI = 0x40;
static const uint8_t CFG[][2] = {{0x03, 0x03}, {0x04, 0x43}, {0x05, 0x00}, {0x06, 0x11}, {0x07, 0x00}, {0x08, 0x03}};
static const float ACC_LSB_PER_G = 16384.0f;  // +-2 g
static const float GYR_LSB_PER_DPS = 128.0f;  // CTRL3 0x43: gFS=100 -> +-256 dps (64 read 2x: P5 11-24)
static const uint8_t SONAR_REG_HI = 0x01, SONAR_REG_LO = 0x00;  // factory getDistance(), read only

static TwoWire g_wire(DGA_I2C_PORT);
static std::atomic<int> g_addr{0};
static std::atomic<bool> g_active{false};
static std::atomic<float> g_bias{0.0f};

// 1-slot seqlock, single writer (sensor task)
static std::atomic<uint32_t> g_seq{0};
static CoreSensors g_s{};

static void slot_write(const CoreSensors &s) {
  uint32_t q = g_seq.load(std::memory_order_relaxed);
  g_seq.store(q + 1, std::memory_order_relaxed);
  std::atomic_thread_fence(std::memory_order_release);
  g_s = s;
  std::atomic_thread_fence(std::memory_order_release);
  g_seq.store(q + 2, std::memory_order_release);
}

bool sensor_latest(CoreSensors &out) {
  for (int i = 0; i < 4; i++) {
    uint32_t a = g_seq.load(std::memory_order_acquire);
    if (a & 1u) continue;
    out = g_s;
    std::atomic_thread_fence(std::memory_order_acquire);
    if (g_seq.load(std::memory_order_relaxed) == a) return a != 0;
  }
  return false;
}

void sensor_set_active(bool a) { g_active.store(a); }
void sensor_set_bias(float b) { g_bias.store(b); }
float sensor_bias() { return g_bias.load(); }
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
    uint8_t c1 = 0, c1b = 0;
    cfg_ok &= rd(a, REG_CTRL1, &c1, 1);
    cfg_ok &= wr(a, REG_CTRL1, (uint8_t)(c1 | CTRL1_ADDR_AI));
    cfg_ok &= rd(a, REG_CTRL1, &c1b, 1);
    Serial.printf("DGA EV imu_init t=%lu addr=0x%02x config_ok=%d ctrl1=0x%02x->0x%02x\n", (unsigned long)millis(), a,
                  (int)cfg_ok, c1, c1b);
    if (!cfg_ok) return false;
    vTaskDelay(pdMS_TO_TICKS(50));
    g_addr.store(a);
    return true;
  }
  return false;
}

static inline int16_t le16(const uint8_t *p) { return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }

static uint32_t timed_read(uint8_t addr, uint8_t reg, uint8_t *b, size_t n, bool &ok) {
  uint32_t t0 = micros();
  ok = rd(addr, reg, b, n);
  uint32_t us = micros() - t0;
  g_stats.imu_sum_us.fetch_add(us);
  atomic_max(g_stats.imu_max_us, us);
  atomic_max(g_stats.imu_max_all_us, us);
  if (ok) g_stats.imu_n.fetch_add(1);
  else g_stats.imu_err.fetch_add(1);
  return us;
}

static bool sonar_read(CoreSensors &s, uint32_t now) {
  uint8_t hi = 0, lo = 0;
  uint32_t t0 = micros();
  bool ok = rd(DGA_SONAR_ADDR, SONAR_REG_HI, &hi, 1) && rd(DGA_SONAR_ADDR, SONAR_REG_LO, &lo, 1);
  uint32_t us = micros() - t0;
  g_stats.son_sum_us.fetch_add(us);
  atomic_max(g_stats.son_max_us, us);
  atomic_max(g_stats.son_max_all_us, us);
  if (!ok) {
    s.son_err++;
    if (g_stats.son_err.fetch_add(1) == 0)
      Serial.printf("DGA EV sonar_first_error t=%lu addr=0x%02x\n", (unsigned long)now, DGA_SONAR_ADDR);
    return false;
  }
  g_stats.son_n.fetch_add(1);
  s.son_n++;
  s.son_t_ms = now;
  s.son_raw = ((uint16_t)hi * 256u + lo) / 10.0f;  // RAW (factory formula); dg_core applies the calibration
  if (s.son_n == 1)
    Serial.printf("DGA EV sonar_first t=%lu addr=0x%02x hi=%u lo=%u raw_cm=%.1f us=%lu\n", (unsigned long)now,
                  DGA_SONAR_ADDR, hi, lo, (double)s.son_raw, (unsigned long)us);
  return true;
}

static void sensor_task(void *) {
  g_wire.begin(DGA_I2C_SDA, DGA_I2C_SCL, DGA_I2C_HZ);
  uint32_t t_init = 0, t_gyro = 0, t_accel = 0, t_sonar = 0;
  uint32_t t_last_us = 0;
  bool have_last = false;
  CoreSensors s = {};
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(DGA_GYRO_ACTIVE_MS));
    uint32_t now = millis();
    bool active = g_active.load();
    bool changed = false;
    if (!g_addr.load() && (!t_init || now - t_init >= DGA_IMU_RETRY_MS)) {
      t_init = now;
      if (!imu_init()) g_stats.imu_err.fetch_add(1);
    }
    int a = g_addr.load();
    s.imu_present = a != 0;
    if (a) {
      bool accel_due = now - t_accel >= (uint32_t)DGA_ACCEL_MS;
      bool gyro_due = active || now - t_gyro >= (uint32_t)DGA_IMU_IDLE_MS;
      if (accel_due || gyro_due) {
        uint8_t b[12];
        bool ok;
        if (accel_due) timed_read((uint8_t)a, REG_DATA, b, 12, ok);
        else timed_read((uint8_t)a, REG_GYRO, b + 6, 6, ok);
        uint32_t t_us = micros();
        if (ok) {
          if (accel_due) {
            t_accel = now;
            float ax = le16(b + 0) / ACC_LSB_PER_G, ay = le16(b + 2) / ACC_LSB_PER_G, az = le16(b + 4) / ACC_LSB_PER_G;
            // roll / pitch from gravity (the factory read_angle() formula is unknown; values for telemetry only)
            s.roll_deg = atan2f(ay, az) * 57.29578f;
            s.pitch_deg = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;
            s.angle_ok = true;
          }
          t_gyro = now;
          float gz = le16(b + 10) / GYR_LSB_PER_DPS;
          s.gz_dps = gz;
          s.gz_sum += gz;
          s.gz_n++;
          if (active && have_last) {
            float dt = (t_us - t_last_us) / 1e6f;
            if (dt > 0 && dt < DGA_YAW_MAX_DT_MS / 1000.0f) s.yaw_deg += (gz - g_bias.load()) * dt;
          }
          t_last_us = t_us;
          have_last = active;  // idle: the next active sample restarts the integration (no stale dt)
          changed = true;
        } else {
          s.imu_err++;
        }
      }
    }
    if (!active) have_last = false;
    if (now - t_sonar >= (uint32_t)(active ? DGA_SONAR_ACTIVE_MS : DGA_SONAR_IDLE_MS)) {
      t_sonar = now;
      sonar_read(s, now);
      changed = true;
    }
    if (changed) slot_write(s);
  }
}

void sensor_start() {
  xTaskCreatePinnedToCore(sensor_task, "dga_sensor", DGA_SENSOR_STACK, nullptr, DGA_SENSOR_PRIO, nullptr,
                          DGA_SENSOR_CORE);
}

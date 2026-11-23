#include "dg_sensor.h"

#include <Wire.h>

#include <atomic>

#include "config.h"
#include "dg_diag.h"

// QMI8658 registers (only those the factory Hiwonder driver touches)
static const uint8_t REG_WHO_AM_I = 0x00, WHO_AM_I_VAL = 0x05;
static const uint8_t REG_DATA = 0x35;  // AX_L .. GZ_H, 12 bytes
// CTRL1 bit6 ADDR_AI = register address auto-increment. The factory driver never writes CTRL1.
// A-2 run 1 (11-23): every byte of a 12-byte block read was the same register (gz = b * 257 / 64, a still robot read
// ~350 dps) -> auto-increment off after power-up. ADDR_AI is set here (CTRL1 |= 0x40, other bits kept).
// Byte order: little endian, as the factory driver ("<h"). A-2 run 2 imu_check: single-register and block reads
// agree, and LE gives az 0.97 g / gyro < 2 dps on a still robot although CTRL1 bit5 reads 1, so bit5 is NOT used
// to pick the byte order (0.2.1 did that and byte-swapped the run 2 telemetry).
static const uint8_t REG_CTRL1 = 0x02, CTRL1_ADDR_AI = 0x40;
// Factory Config_apply(), same order and values (CTRL2..CTRL7)
static const uint8_t CFG[][2] = {{0x03, 0x03}, {0x04, 0x43}, {0x05, 0x00}, {0x06, 0x11}, {0x07, 0x00}, {0x08, 0x03}};
static const float ACC_LSB_PER_G = 16384.0f;  // +-2 g   (datasheet scale; values are for telemetry only)
static const float GYR_LSB_PER_DPS = 64.0f;   // +-512 dps

// I2CSonar (factory Hiwonder_IIC.py): getDistance() = readfrom_mem(0x77, 1, 1) then readfrom_mem(0x77, 0, 1),
// (hi * 256 + lo) / 10 -> cm. Read only, same two single-byte transactions; the RGB LED registers are not written.
static const uint8_t SONAR_REG_HI = 0x01, SONAR_REG_LO = 0x00;

static TwoWire g_wire(DGA_I2C_PORT);
static std::atomic<int> g_addr{0};

// 1-slot seqlock, single writer (sensor task), same scheme as SnapshotSlot in dg_diag.cpp
static std::atomic<uint32_t> g_seq{0};
static SensorSample g_s{};

static void slot_write(const SensorSample &s) {
  uint32_t q = g_seq.load(std::memory_order_relaxed);
  g_seq.store(q + 1, std::memory_order_relaxed);
  std::atomic_thread_fence(std::memory_order_release);
  g_s = s;
  std::atomic_thread_fence(std::memory_order_release);
  g_seq.store(q + 2, std::memory_order_release);
}

bool sensor_latest(SensorSample &out) {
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
    uint8_t c1 = 0, c1b = 0;
    cfg_ok &= rd(a, REG_CTRL1, &c1, 1);
    cfg_ok &= wr(a, REG_CTRL1, (uint8_t)(c1 | CTRL1_ADDR_AI));
    cfg_ok &= rd(a, REG_CTRL1, &c1b, 1);
    Serial.printf("DGA EV imu_init t=%lu addr=0x%02x config_ok=%d ctrl1=0x%02x->0x%02x\n", (unsigned long)millis(), a,
                  (int)cfg_ok, c1, c1b);
    if (!cfg_ok) return false;
    vTaskDelay(pdMS_TO_TICKS(50));  // let the first samples arrive after enabling the sensors
    // One-time check: the same 12 registers read one by one vs as one block (they must agree to ~noise)
    uint8_t one[12] = {0}, blk[12] = {0};
    bool ok1 = true;
    for (int i = 0; i < 12; i++) ok1 &= rd(a, (uint8_t)(REG_DATA + i), &one[i], 1);
    bool ok2 = rd(a, REG_DATA, blk, 12);
    char h1[25], h2[25];
    for (int i = 0; i < 12; i++) {
      snprintf(h1 + 2 * i, 3, "%02x", one[i]);
      snprintf(h2 + 2 * i, 3, "%02x", blk[i]);
    }
    Serial.printf("DGA EV imu_check t=%lu single=%s/%d block=%s/%d\n", (unsigned long)millis(), h1, (int)ok1, h2,
                  (int)ok2);
    g_addr.store(a);
    return true;
  }
  return false;
}

static inline int16_t le16(const uint8_t *p) { return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }

static bool imu_read(SensorSample &s, uint32_t now) {
  uint8_t b[12];
  uint32_t t0 = micros();
  bool ok = rd((uint8_t)g_addr.load(), REG_DATA, b, sizeof(b));
  uint32_t us = micros() - t0;
  g_stats.imu_sum_us.fetch_add(us);
  atomic_max(g_stats.imu_max_us, us);
  atomic_max(g_stats.imu_max_all_us, us);
  if (!ok) {
    g_stats.imu_err.fetch_add(1);
    return false;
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
  return true;
}

#if DGA_SONAR_MS > 0
static bool sonar_read(SensorSample &s, uint32_t now) {
  uint8_t hi = 0, lo = 0;
  uint32_t t0 = micros();
  bool ok = rd(DGA_SONAR_ADDR, SONAR_REG_HI, &hi, 1) && rd(DGA_SONAR_ADDR, SONAR_REG_LO, &lo, 1);
  uint32_t us = micros() - t0;
  g_stats.son_sum_us.fetch_add(us);
  atomic_max(g_stats.son_max_us, us);
  atomic_max(g_stats.son_max_all_us, us);
  if (!ok) {
    if (g_stats.son_err.fetch_add(1) == 0)
      Serial.printf("DGA EV sonar_first_error t=%lu addr=0x%02x\n", (unsigned long)now, DGA_SONAR_ADDR);
    return false;
  }
  g_stats.son_n.fetch_add(1);
  s.son_n++;
  s.son_t_ms = now;
  s.sonar_cm = ((uint16_t)hi * 256u + lo) / 10.0f;
  if (s.son_n == 1)
    Serial.printf("DGA EV sonar_first t=%lu addr=0x%02x hi=%u lo=%u cm=%.1f us=%lu\n", (unsigned long)now,
                  DGA_SONAR_ADDR, hi, lo, (double)s.sonar_cm, (unsigned long)us);
  return true;
}
#endif

static void sensor_task(void *) {
  g_wire.begin(DGA_I2C_SDA, DGA_I2C_SCL, DGA_I2C_HZ);
  uint32_t t_init = 0;
  SensorSample s = {};
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(DGA_IMU_MS));
    uint32_t now = millis();
    bool got = false;
    if (!g_addr.load() && (!t_init || now - t_init >= DGA_IMU_RETRY_MS)) {
      t_init = now;
      if (!imu_init()) g_stats.imu_err.fetch_add(1);
    }
    if (g_addr.load()) got |= imu_read(s, now);
#if DGA_SONAR_MS > 0
    got |= sonar_read(s, now);  // same cycle as the IMU: IMU 5 Hz + sonar 5 Hz on one bus, one task
#endif
    if (got) slot_write(s);
  }
}

void sensor_start() {
#if DGA_IMU_MS > 0
  xTaskCreatePinnedToCore(sensor_task, "dga_sensor", DGA_SENSOR_STACK, nullptr, DGA_SENSOR_PRIO, nullptr,
                          DGA_SENSOR_CORE);
#endif
}

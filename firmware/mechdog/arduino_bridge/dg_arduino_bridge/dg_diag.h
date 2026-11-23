// Shared diagnostics: heap snapshots, counters, and the control -> network snapshot hand-off.
//
// Concurrency rule of this firmware: the CONTROL task never takes a lock, never waits, never prints and never
// allocates. It only writes std::atomic counters and the seqlock snapshot below (single writer). Everything that
// can block (Wi-Fi, MQTT, Serial, flash) lives in the NET task or in the esp-mqtt task.
#pragma once

#include <Arduino.h>
#include <atomic>

// ---------------------------------------------------------------- heap
// Capabilities measured:
//   internal : MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT  (on-chip DRAM; Wi-Fi / lwIP buffers come from here)
//   data8    : MALLOC_CAP_8BIT                        (= MicroPython esp32.idf_heap_info(HEAP_DATA) on a board
//                                                        without PSRAM; dgmqtt "idf_free/idf_largest/idf_min_free")
// NOTE: MicroPython's numbers exclude the MicroPython GC arena (a static block taken at boot), the Arduino numbers
// have no such arena, so absolute "free" values are NOT directly comparable; compare the CHANGE across events.
struct HeapSnap {
  uint32_t int_free, int_largest, int_min;
  uint32_t d8_free, d8_largest, d8_min;
};

HeapSnap heap_snap();
void heap_print(const char *tag);  // "DGA HEAP <tag> int=free/largest/min d8=free/largest/min"

// ---------------------------------------------------------------- counters
struct Stats {
  // control tick (written by the control task only)
  std::atomic<uint32_t> tick_n{0};
  std::atomic<uint32_t> tick_max_int_us{0};   // max interval since the last report (reset by the reporter)
  std::atomic<uint32_t> tick_max_late_us{0};  // max lateness vs the 20 ms slot since the last report
  std::atomic<uint32_t> tick_miss{0};         // total ticks later than DGA_TICK_LATE_US
  std::atomic<uint32_t> tick_big{0};          // total intervals above DGA_TICK_BIG_US
  std::atomic<uint32_t> tick_max_int_all_us{0};
  // network (net task / esp-mqtt task)
  std::atomic<uint32_t> tx{0}, txe{0}, tx_slow{0}, tx_to{0}, tx_skip{0}, ob_full{0}, tel_late{0};
  std::atomic<uint32_t> pub_sum_us{0}, pub_n{0}, pub_max_us{0};  // since the last report
  std::atomic<uint32_t> pub_max_all_us{0};
  std::atomic<uint32_t> wifi_drops{0}, wifi_fail{0}, wifi_up_n{0}, wifi_spurious{0};
  std::atomic<uint32_t> mqtt_drops{0}, mqtt_conn{0}, mqtt_err{0};
  std::atomic<int32_t> wifi_last_reason{0};
  std::atomic<int32_t> mqtt_last_errno{0};
  std::atomic<uint32_t> fail_streak{0}, fail_streak_max{0};
  // sensor task (A-2)
  std::atomic<uint32_t> imu_n{0}, imu_err{0};                        // totals: good reads, failed reads / inits
  std::atomic<uint32_t> imu_sum_us{0}, imu_max_us{0};                // since the last report (reset by the reporter)
  std::atomic<uint32_t> imu_max_all_us{0};
  std::atomic<uint32_t> son_n{0}, son_err{0}, son_sum_us{0}, son_max_us{0}, son_max_all_us{0};  // A-3 sonar
};
extern Stats g_stats;

void atomic_max(std::atomic<uint32_t> &a, uint32_t v);

// ---------------------------------------------------------------- control -> net snapshot (seqlock, 1 slot)
// Only the NEWEST snapshot exists: the writer overwrites, the reader copies whatever is current. Old values are
// never queued, so a stalled network can never make the robot send stale data later or grow memory.
// A2 (Sensor Manager) will put yaw / gyro / sonar / battery here; A1 fills synthetic values only.
struct Snapshot {
  uint32_t tick;       // control tick counter
  uint32_t t_ms;       // millis() at the tick
  float yaw_deg;       // SYNTHETIC in A1
  float sonar_cm;      // SYNTHETIC in A1
};

class SnapshotSlot {
 public:
  void write(const Snapshot &s);     // control task only, wait-free
  bool read(Snapshot &out) const;    // any task; false if it kept colliding with the writer (retry next time)
 private:
  std::atomic<uint32_t> seq_{0};
  Snapshot s_{};
};
extern SnapshotSlot g_snap;

// ---------------------------------------------------------------- phase A2..A4 seams (declared, NOT implemented)
// A2 SensorManager : A-2 (11-23) reads the IMU in its own lower-priority task (dg_sensor.*), not inside the control
//                    task, because an I2C transaction blocks. Ultrasonic (A-3) and battery are not read yet.
// A3 CommandManager: parses <base>/command on the esp-mqtt task, validates session / boot / seq / ttl / id, hands an
//                    accepted command to the control task through a 1-slot mailbox (STOP / E-STOP bypass: an atomic
//                    flag the control task checks every tick), publishes command_result from the net task.
// A4 RobotController: the dgbridge.loop_once() state machine, ported 1:1, run by the control task.

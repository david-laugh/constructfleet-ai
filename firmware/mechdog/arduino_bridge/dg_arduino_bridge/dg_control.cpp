#include "dg_control.h"

#include <esp_timer.h>
#include <string.h>

#include <atomic>

#include "config.h"
#include "dg_cmd.h"
#include "dg_diag.h"
#include "dg_gait.h"
#include "dg_sensor.h"

static std::atomic<uint32_t> g_seq{0};
static CtrlSnap g_cs{};

static void snap_write(const CtrlSnap &s) {
  uint32_t q = g_seq.load(std::memory_order_relaxed);
  g_seq.store(q + 1, std::memory_order_relaxed);
  std::atomic_thread_fence(std::memory_order_release);
  g_cs = s;
  std::atomic_thread_fence(std::memory_order_release);
  g_seq.store(q + 2, std::memory_order_release);
}

bool control_snap(CtrlSnap &out) {
  for (int i = 0; i < 4; i++) {
    uint32_t a = g_seq.load(std::memory_order_acquire);
    if (a & 1u) continue;
    out = g_cs;
    std::atomic_thread_fence(std::memory_order_acquire);
    if (g_seq.load(std::memory_order_relaxed) == a) return a != 0;
  }
  return false;
}

static void on_move(void *, int step, int turn) {
  // A STOP received by the esp-mqtt task in the middle of this tick wins over an older heading-hold value.
  if (g_cmd.stop_inflight.load()) step = turn = 0;
  gait_move(step, turn);
}

static void on_result(void *, const CoreResult &r) {
  if (!r.cid[0]) return;  // internal (startup calibration)
  NetResult o{};
  o.r = r;
  o.with_action = !r.final_ && (r.kind == Kind::FORWARD || r.kind == Kind::TURN || r.kind == Kind::BACKWARD);
  cmd_push_result(o);
}

static CoreCfg g_cfg;
static RobotCore g_core(g_cfg, on_move, on_result, nullptr);

static void control_task(void *) {
  const TickType_t period = pdMS_TO_TICKS(DGA_TICK_MS);
  TickType_t wake = xTaskGetTickCount();
  int64_t slot_us = esp_timer_get_time();
  int64_t prev_us = 0;
  uint32_t n = 0, seen_stop = 0, seen_estop = 0, seen_hb = 0, seen_lost = 0;
  g_core.start(millis(), DGA_CALIB_MS);
  for (;;) {
    vTaskDelayUntil(&wake, period);
    int64_t now_us = esp_timer_get_time();
    slot_us += (int64_t)DGA_TICK_MS * 1000;
    if (prev_us) {
      uint32_t interval = (uint32_t)(now_us - prev_us);
      atomic_max(g_stats.tick_max_int_us, interval);
      atomic_max(g_stats.tick_max_int_all_us, interval);
      if (interval > DGA_TICK_BIG_US) g_stats.tick_big.fetch_add(1, std::memory_order_relaxed);
    }
    int64_t late = now_us - slot_us;
    if (late > 0) {
      atomic_max(g_stats.tick_max_late_us, (uint32_t)late);
      if (late > DGA_TICK_LATE_US) g_stats.tick_miss.fetch_add(1, std::memory_order_relaxed);
    }
    if (late > (int64_t)DGA_TICK_MS * 1000 * 5) {  // resync after a long stall: no burst of catch-up ticks
      slot_us = now_us;
      wake = xTaskGetTickCount();
    }
    prev_us = now_us;
    uint32_t now = millis();

    CoreSensors s;
    sensor_latest(s);
    // 1. safety first: e-stop, link loss, stop (each handled once per change of its counter)
    uint32_t v = g_cmd.estop_req.load();
    if (v != seen_estop) {
      seen_estop = v;
      g_core.estop(now, Estop::OPERATOR);
    }
    v = g_cmd.link_lost.load();
    if (v != seen_lost) {
      seen_lost = v;
      g_core.estop(now, Estop::LINK_LOST);  // dgmqtt._drop: latch unless already latched, stop
    }
    v = g_cmd.stop_req.load();
    if (v != seen_stop) {
      seen_stop = v;
      g_core.stop(now);
    }
    g_cmd.stop_inflight.store(false);
    // a STOP / E-STOP that arrived after the reads above: keep forcing move(0,0) for this tick (handled next tick)
    if (g_cmd.stop_req.load() != seen_stop || g_cmd.estop_req.load() != seen_estop) g_cmd.stop_inflight.store(true);
    // 2. heartbeat
    v = g_cmd.hb_n.load();
    if (v != seen_hb) {
      seen_hb = v;
      g_core.hb(g_cmd.hb_ms.load());
    }
    // 3. requests (fixed-size queue; each answered through the result queue)
    CtrlMsg m;
    while (cmd_pop_request(m)) {
      if (m.type == CtrlType::CLEAR_ESTOP) {
        bool ok = g_core.clear_estop();
        NetResult o{};
        strlcpy(o.r.cid, m.req.cid, sizeof(o.r.cid));
        o.r.seq = m.req.seq;
        o.r.status = ok ? "completed" : "rejected";
        o.r.reason = "CLEAR_ESTOP";
        o.r.budget_ms = -1;
        cmd_push_result(o);
      } else {
        g_core.request(now, m.req, s);
      }
    }
    // 4. one control cycle
    g_core.tick(now, s);
    sensor_set_active(g_core.sensors_active());
    sensor_set_bias(g_core.bias());
    // 5. snapshot
    n++;
    CtrlSnap cs{};
    cs.t_ms = now;
    cs.loops = n;
    cs.mode = g_core.mode();
    cs.kind = g_core.kind();
    strlcpy(cs.action, g_core.action(), sizeof(cs.action));
    cs.ready = g_core.ready();
    cs.estop = g_core.estop_latched();
    cs.estop_reason = g_core.estop_reason();
    cs.near_lock = g_core.near_lock();
    cs.link_ok = g_core.link_ok();
    cs.sonar_ok = g_core.sonar_ok(now);
    cs.sonar_cm = g_core.sonar_cm();
    cs.raw_ok = g_core.sonar_raw_ok();
    cs.sonar_raw = g_core.sonar_raw();
    cs.yaw_deg = g_core.yaw();
    cs.bias = g_core.bias();
    cs.gyro_z_dps = s.gz_dps - g_core.bias();
    cs.angle_ok = s.angle_ok;
    cs.roll_deg = s.roll_deg;
    cs.pitch_deg = s.pitch_deg;
    cs.imu_present = s.imu_present;
    cs.son_err = s.son_err;
    cs.imu_err = s.imu_err;
    cs.seq = g_core.seq();
    cs.step = g_core.cur_step();
    cs.turn = g_core.cur_turn();
    snap_write(cs);
    g_stats.tick_n.store(n, std::memory_order_relaxed);
  }
}

void control_start() {
  xTaskCreatePinnedToCore(control_task, "dga_ctrl", DGA_CTRL_STACK, nullptr, DGA_CTRL_PRIO, nullptr, DGA_CTRL_CORE);
}

#include "dg_control.h"

#include <esp_timer.h>
#include <math.h>

#include "config.h"
#include "dg_diag.h"

static void busy_us(uint32_t us) {
  if (!us) return;
  int64_t t_end = esp_timer_get_time() + us;
  while (esp_timer_get_time() < t_end) {
  }
}

static void control_task(void *) {
  const TickType_t period = pdMS_TO_TICKS(DGA_TICK_MS);
  TickType_t wake = xTaskGetTickCount();
  int64_t slot_us = esp_timer_get_time();  // ideal start of the current tick
  int64_t prev_us = 0;
  uint32_t n = 0;
  for (;;) {
    vTaskDelayUntil(&wake, period);
    int64_t now = esp_timer_get_time();
    slot_us += (int64_t)DGA_TICK_MS * 1000;
    if (prev_us) {
      uint32_t interval = (uint32_t)(now - prev_us);
      atomic_max(g_stats.tick_max_int_us, interval);
      atomic_max(g_stats.tick_max_int_all_us, interval);
      if (interval > DGA_TICK_BIG_US) g_stats.tick_big.fetch_add(1, std::memory_order_relaxed);
    }
    int64_t late = now - slot_us;
    if (late > 0) {
      atomic_max(g_stats.tick_max_late_us, (uint32_t)late);
      if (late > DGA_TICK_LATE_US) g_stats.tick_miss.fetch_add(1, std::memory_order_relaxed);
    }
    if (late > (int64_t)DGA_TICK_MS * 1000 * 5) {  // resync after a long stall: no burst of catch-up ticks
      slot_us = now;
      wake = xTaskGetTickCount();
    }
    prev_us = now;

    busy_us(DGA_TICK_WORK_US);
    n++;
    Snapshot s;
    s.tick = n;
    s.t_ms = (uint32_t)(now / 1000);
    s.yaw_deg = 10.0f * sinf((float)n * 0.01f);  // SYNTHETIC
    s.sonar_cm = 50.0f;                          // SYNTHETIC
    g_snap.write(s);
    g_stats.tick_n.store(n, std::memory_order_relaxed);
  }
}

void control_start() {
  xTaskCreatePinnedToCore(control_task, "dga_ctrl", DGA_CTRL_STACK, nullptr, DGA_CTRL_PRIO, nullptr, DGA_CTRL_CORE);
}

#include "dg_gait.h"

#include <esp_timer.h>

#include <atomic>

#include "config.h"
#include "dg_diag.h"

#if DGA_GAIT == DGA_GAIT_HIWONDER
#if !__has_include("HW_MechDog.h")
#error "DGA_GAIT_HIWONDER needs the Hiwonder MechDog_Arduino library (HW_MechDog.h) - see README 'A4 gait'"
#endif
#include "HW_MechDog.h"
static MechDog mechdog;
static bool backend_begin() {
  mechdog.MechDog_init();  // wiki example API; arguments / side effects (I2C, IMU, pins) UNVERIFIED
  return true;
}
static void backend_move(int step, int turn) { mechdog.move(step, turn); }
static const char *BACKEND = "hiwonder";
#else
static bool backend_begin() { return true; }
static void backend_move(int step, int turn) {
  Serial.printf("DGA EV gait t=%lu dry step=%d turn=%d\n", (unsigned long)millis(), step, turn);
}
static const char *BACKEND = "dry";
#endif

// wanted value: bits 0..15 step (int16), 16..31 turn (int16); a separate version counter marks a change
static std::atomic<uint32_t> g_want{0};
static std::atomic<uint32_t> g_ver{0};
static std::atomic<int64_t> g_t_want{0};
static std::atomic<bool> g_ready{false};
static GaitStats g_gs{};
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

static inline uint32_t pack(int step, int turn) {
  return (uint32_t)(uint16_t)(int16_t)step | ((uint32_t)(uint16_t)(int16_t)turn << 16);
}

void gait_move(int step, int turn) {
  uint32_t v = pack(step, turn);
  if (g_want.exchange(v) != v || g_ver.load() == 0) {
    g_t_want.store(esp_timer_get_time());
    g_ver.fetch_add(1);
  }
}

void gait_stop_now() {
  g_want.store(pack(0, 0));
  g_t_want.store(esp_timer_get_time());
  g_ver.fetch_add(1);
}

bool gait_ready() { return g_ready.load(); }
const char *gait_name() { return BACKEND; }

GaitStats gait_stats() {
  portENTER_CRITICAL(&g_mux);
  GaitStats s = g_gs;
  portEXIT_CRITICAL(&g_mux);
  return s;
}

static void gait_task(void *) {
  g_ready.store(backend_begin());
  uint32_t seen = 0;
  for (;;) {
    uint32_t ver = g_ver.load();
    if (ver != seen) {
      seen = ver;
      uint32_t v = g_want.load();
      int step = (int16_t)(v & 0xFFFF), turn = (int16_t)(v >> 16);
      int64_t t0 = esp_timer_get_time();
      uint32_t lag = (uint32_t)(t0 - g_t_want.load());
      backend_move(step, turn);
      uint32_t us = (uint32_t)(esp_timer_get_time() - t0);
      portENTER_CRITICAL(&g_mux);
      g_gs.applied++;
      g_gs.last_call_us = us;
      if (us > g_gs.max_call_us) g_gs.max_call_us = us;
      if (lag > g_gs.max_lag_us) g_gs.max_lag_us = lag;
      g_gs.step = step;
      g_gs.turn = turn;
      portEXIT_CRITICAL(&g_mux);
    }
    vTaskDelay(pdMS_TO_TICKS(DGA_GAIT_POLL_MS));
  }
}

void gait_start() {
  xTaskCreatePinnedToCore(gait_task, "dga_gait", DGA_GAIT_STACK, nullptr, DGA_GAIT_PRIO, nullptr, DGA_GAIT_CORE);
}

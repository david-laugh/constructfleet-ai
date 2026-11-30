#include "dg_gait.h"

#include <esp_timer.h>

#include <atomic>

#include "config.h"
#include "dg_diag.h"

enum : int { G_DRY, G_OFF, G_STARTING, G_READY, G_NO_OFFSETS };
static std::atomic<int> g_state{G_OFF};
static std::atomic<bool> g_start_req{false};

#if DGA_GAIT == DGA_GAIT_HIWONDER
// Needs the Hiwonder MechDog_Arduino library installed (IDE: Sketch > Include Library > Add .ZIP Library).
// Without it the build stops at this include ("quad_kinematics.h: No such file") - see README 10-3.
#undef PI  // mech_base_types.h defines its own PI (same value) - avoid the redefinition warning
#include <quad_kinematics.h>

#include "dg_servo.h"
static quad_kinematics g_kin;
// Vendor HW_MechDog.cpp MechDog_init(): default foot points (mm) and gait params (swing 150 ms, stand 200 ms, 25 mm)
static mech_point_t DEFAULT_POSE[4] = {{59.25f, 46.0f, -80.0f}, {-71.25f, 46.0f, -80.0f}, {59.25f, -46.0f, -80.0f},
                                       {-71.25f, -46.0f, -80.0f}};
static bool backend_begin() {
  if (!servo_offsets_present()) {
    Serial.printf("DGA EV gait_refused t=%lu why=no_offsets (USB: offsets set <steer>,<s1>..<s8>)\n",
                  (unsigned long)millis());
    return false;
  }
  servo_init();
  g_kin.begin(servo_set_position);  // starts the library's 20 ms pose timer; reads "move_angle"/"offset"
  vTaskDelay(pdMS_TO_TICKS(1000));
  g_kin.set_default_pose(DEFAULT_POSE, 1000);  // LEGS MOVE: stand up in 1 s
  g_kin.set_gait_params(150, 200, 25);
  vTaskDelay(pdMS_TO_TICKS(1000));
  return true;
}
// vendor MechDog::move(speed_x, angle_rate_deg_s) -> quad_kinematics::move(speed_x, rad/s)
static void backend_move(int step, int turn) {
  g_kin.move(step * DGA_GAIT_STEP_SCALE, turn * DGA_GAIT_TURN_SCALE * 3.14159265f / 180.0f);
}
// 11-29: body height (vendor MicroPython set_posture -> quad_kinematics set_pose, position.z in mm, 0 = default
// stance). Member 03 measured on 11-11 (MicroPython) that a lowered body is kept while walking.
static void backend_posture(int height_mm, int ms) {
  mech_pose_t p = {};
  p.position.z = (float)height_mm;
  g_kin.set_pose(p, ms);
}
static const char *BACKEND = "hiwonder";
static const bool AUTO_START = false;
#else
static bool backend_begin() { return true; }
static void backend_move(int step, int turn) {
  Serial.printf("DGA EV gait t=%lu dry step=%d turn=%d\n", (unsigned long)millis(), step, turn);
}
static void backend_posture(int height_mm, int ms) {
  Serial.printf("DGA EV gait t=%lu dry posture=%d ms=%d\n", (unsigned long)millis(), height_mm, ms);
}
static const char *BACKEND = "dry";
static const bool AUTO_START = true;
#endif

// wanted value: bits 0..15 step (int16), 16..31 turn (int16); a version counter marks a change
static std::atomic<uint32_t> g_want{0};
static std::atomic<uint32_t> g_ver{0};
static std::atomic<int64_t> g_t_want{0};
static GaitStats g_gs{};
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
// posture request: bits 0..15 height (int16), 16..31 duration ms; g_pver marks a new request
static std::atomic<uint32_t> g_pwant{0};
static std::atomic<uint32_t> g_pver{0};
static std::atomic<int> g_height{0};

static inline uint32_t pack(int step, int turn) {
  return (uint32_t)(uint16_t)(int16_t)step | ((uint32_t)(uint16_t)(int16_t)turn << 16);
}

void gait_move(int step, int turn) {
  uint32_t v = pack(step, turn);
  if (g_want.exchange(v) != v) {
    g_t_want.store(esp_timer_get_time());
    g_ver.fetch_add(1);
  }
}

void gait_stop_now() {
  g_want.store(pack(0, 0));
  g_t_want.store(esp_timer_get_time());
  g_ver.fetch_add(1);
}

bool gait_ready() { return g_state.load() == G_READY || g_state.load() == G_DRY; }
const char *gait_name() { return BACKEND; }
const char *gait_state() {
  switch (g_state.load()) {
    case G_DRY: return "dry";
    case G_STARTING: return "starting";
    case G_READY: return "ready";
    case G_NO_OFFSETS: return "refused_no_offsets";
    default: return "off";
  }
}

bool gait_request_start() {
  if (AUTO_START) return true;
  int s = g_state.load();
  if (s == G_READY || s == G_STARTING) return true;
  g_start_req.store(true);
  return true;
}

bool gait_set_posture(int height_mm, int duration_ms) {
  if (height_mm < DGA_POSTURE_MIN_MM || height_mm > DGA_POSTURE_MAX_MM) return false;
  if (duration_ms < 100) duration_ms = 100;
  if (duration_ms > 3000) duration_ms = 3000;
  g_pwant.store((uint32_t)(uint16_t)(int16_t)height_mm | ((uint32_t)(uint16_t)duration_ms << 16));
  g_pver.fetch_add(1);
  return true;
}
int gait_posture_mm() { return g_height.load(); }

GaitStats gait_stats() {
  portENTER_CRITICAL(&g_mux);
  GaitStats s = g_gs;
  portEXIT_CRITICAL(&g_mux);
  return s;
}

static void gait_task(void *) {
  if (AUTO_START) g_state.store(backend_begin() ? G_DRY : G_OFF);
  uint32_t seen = g_ver.load();
  uint32_t pseen = g_pver.load();
  for (;;) {
    if (g_start_req.exchange(false) && g_state.load() != G_READY) {
      g_state.store(G_STARTING);
      Serial.printf("DGA EV gait_start t=%lu backend=%s (legs move to the default pose)\n", (unsigned long)millis(),
                    BACKEND);
      bool ok = backend_begin();
      g_state.store(ok ? G_READY : G_NO_OFFSETS);
      seen = g_ver.load();  // anything wanted before the start is discarded: the robot starts standing still
      g_want.store(pack(0, 0));
      g_height.store(0);       // backend_begin() stands in the default pose
      pseen = g_pver.load();   // a posture wanted before the start is discarded too
      Serial.printf("DGA EV gait_state t=%lu state=%s\n", (unsigned long)millis(), gait_state());
    }
    uint32_t ver = g_ver.load();
    if (ver != seen && gait_ready()) {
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
    } else if (ver != seen) {
      seen = ver;  // not ready: nothing is driven; the value is dropped (never replayed after `gait on`)
    }
    uint32_t pv = g_pver.load();
    if (pv != pseen) {
      pseen = pv;
      uint32_t w = g_pwant.load();
      int h = (int16_t)(w & 0xFFFF), ms = (int)(w >> 16);
      if (gait_ready()) {
        backend_posture(h, ms);
        g_height.store(h);
        Serial.printf("DGA EV gait_posture t=%lu height_mm=%d ms=%d\n", (unsigned long)millis(), h, ms);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(DGA_GAIT_POLL_MS));
  }
}

void gait_start() {
  xTaskCreatePinnedToCore(gait_task, "dga_gait", DGA_GAIT_STACK, nullptr, DGA_GAIT_PRIO, nullptr, DGA_GAIT_CORE);
}

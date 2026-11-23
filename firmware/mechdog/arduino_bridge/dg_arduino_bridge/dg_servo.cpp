#include "dg_servo.h"

#include <Preferences.h>
#include <esp_timer.h>

#include <atomic>

static const uint8_t PINS[10] = {25, 26, 27, 14, 16, 17, 15, 2, 0, 4};
static const int START_US[10] = {2000, 2000, 2000, 2000, 1000, 1000, 1000, 1000, 1500, 1500};
static const int LEDC_BITS = 16, LEDC_HZ = 50, PERIOD_US = 20000;

struct Ch {
  int current, target, offset, n;  // n: remaining 10 ms ramp steps
  float inc;
  volatile bool changed;
  bool running;
  uint32_t duration;
};

static Ch g_ch[10];
static esp_timer_handle_t g_timer = nullptr;
static std::atomic<bool> g_running{false};
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

static void write_us(int i, int us) {
  if (us < 500) us = 500;
  if (us > 2500) us = 2500;
  ledcWrite(i, (uint32_t)((uint64_t)us * ((1u << LEDC_BITS) - 1) / PERIOD_US));
}

static void step(int i) {  // one 10 ms ramp step of channel i (vendor pwm_servo_pulsewidth_update semantics)
  Ch &c = g_ch[i];
  portENTER_CRITICAL_ISR(&g_mux);
  if (c.changed) {
    c.changed = false;
    if (c.current == 0) {
      c.inc = (float)c.target;
      c.n = 1;
    } else {
      c.n = (int)(c.duration / 10);
      if (c.n < 1) c.n = 1;
      c.inc = (float)(c.current - c.target) / (float)c.n;
    }
    c.running = true;
  }
  bool write = false;
  int out = 0;
  if (c.running) {
    if (--c.n <= 0) {
      c.current = c.target;
      c.running = false;
    } else {
      c.current = c.target + (int)(c.inc * c.n);
    }
    out = c.current + c.offset;
    write = true;
  }
  portEXIT_CRITICAL_ISR(&g_mux);
  if (write) write_us(i, out);
}

static void on_timer(void *) {  // every 5 ms: 5 channels, alternating halves -> each channel every 10 ms
  static int half = 0;
  for (int k = 0; k < 5; k++) step(half + k);
  half = half ? 0 : 5;
}

static int clamp_leg(uint32_t i, int us) {
  int lo = 500, hi = 2500;
  switch (i) {
    case 0: case 2: lo = 500; hi = 2300; break;    // left thigh
    case 1: case 3: lo = 900; hi = 1900; break;    // left shank
    case 4: case 6: lo = 700; hi = 2500; break;    // right thigh
    case 5: case 7: lo = 1100; hi = 2100; break;   // right shank
    default: break;
  }
  return us < lo ? lo : (us > hi ? hi : us);
}

int servo_set_position(uint32_t i, uint32_t pulse, uint32_t duration) {
  if (i >= 10) return -1;
  if (duration < 20) duration = 20;
  if (duration > 30000) duration = 30000;
  portENTER_CRITICAL(&g_mux);
  g_ch[i].target = clamp_leg(i, (int)pulse);
  g_ch[i].duration = duration;
  g_ch[i].changed = true;
  portEXIT_CRITICAL(&g_mux);
  return 0;
}

bool servo_running() { return g_running.load(); }

static void key(char *k, size_t n, int servo_1based) { snprintf(k, n, "offset_s%d", servo_1based); }

bool servo_offsets_present() {
  Preferences p;
  bool began = p.begin("mechdog", true), ok = began;
  char k[16];
  for (int i = 1; ok && i <= 8; i++) {
    key(k, sizeof k, i);
    ok = p.isKey(k);
  }
  if (began) p.end();
  Preferences a;
  bool ok2 = a.begin("move_angle", true) && a.isKey("offset");
  a.end();
  return ok && ok2;
}

bool servo_offsets_read(int8_t out[9]) {
  Preferences a;
  out[0] = 0;
  if (a.begin("move_angle", true)) {
    out[0] = (int8_t)a.getInt("offset", 0);
    a.end();
  }
  Preferences p;
  if (!p.begin("mechdog", true)) {
    for (int i = 1; i < 9; i++) out[i] = 0;
    return false;
  }
  char k[16];
  for (int i = 1; i < 9; i++) {
    key(k, sizeof k, i);
    out[i] = (int8_t)p.getInt(k, 0);
  }
  p.end();
  return true;
}

bool servo_offsets_write(const int8_t in[9]) {
  if (g_running.load()) return false;  // never change a running servo's neutral (do it before `gait on`)
  for (int i = 0; i < 9; i++)
    if (in[i] < -125 || in[i] > 125) return false;
  Preferences p;  // flash write: operator command only, robot idle (stalls both cores briefly)
  bool ok = p.begin("mechdog", false);
  char k[16];
  for (int i = 1; ok && i < 9; i++) {
    key(k, sizeof k, i);
    ok = p.putInt(k, in[i]) > 0;
  }
  p.end();
  Preferences a;
  ok = ok && a.begin("move_angle", false) && a.putInt("offset", in[0]) > 0;
  a.end();
  return ok;
}

void servo_init() {
  if (g_running.load()) return;
  int8_t off[9];
  servo_offsets_read(off);
  for (int i = 0; i < 10; i++) {
    g_ch[i] = Ch{};
    g_ch[i].current = g_ch[i].target = START_US[i];
    g_ch[i].offset = i < 8 ? off[i + 1] : 0;
    ledcSetup(i, LEDC_HZ, LEDC_BITS);  // LEDC channel i, as the vendor attach order (channels 0..9)
    ledcAttachPin(PINS[i], i);         // no pulse is written until the first position command
  }
  const esp_timer_create_args_t a = {.callback = &on_timer, .arg = nullptr, .dispatch_method = ESP_TIMER_TASK,
                                     .name = "dga_servo", .skip_unhandled_events = true};
  if (esp_timer_create(&a, &g_timer) == ESP_OK && esp_timer_start_periodic(g_timer, 5000) == ESP_OK)
    g_running.store(true);
}

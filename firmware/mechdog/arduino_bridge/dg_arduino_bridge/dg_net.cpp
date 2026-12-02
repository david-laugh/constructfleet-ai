#include "dg_net.h"
#include "dg_battery.h"

#include <stdarg.h>

#include "config.h"
#include "dg_diag.h"
#include "dg_gait.h"
#include "dg_mqtt.h"
#include "dg_selftest.h"
#include "dg_sensor.h"
#include "dg_servo.h"
#include "dg_wifi.h"
#include "secrets.h"

static char g_boot[8];
static int g_reset = 0;
static char g_tel[DGA_TEL_MAX + 1];  // static buffers: no per-message allocation
static char g_res[512];
static char g_line[64];
static uint8_t g_line_n = 0;
static char T_TEL[96], T_STATUS[96], T_RES[96], T_CMD[96];

// ------------------------------------------------------------------ JSON helpers
struct Buf {
  char *p;
  int cap, n;
  bool ok;
  void add(const char *fmt, ...) {
    if (!ok) return;
    va_list a;
    va_start(a, fmt);
    int k = vsnprintf(p + n, cap - n, fmt, a);
    va_end(a);
    if (k < 0 || n + k >= cap) ok = false;
    else n += k;
  }
  void str(const char *s) {  // JSON string or null (inputs are sanitised: no quotes / backslashes)
    if (s && *s) add("\"%s\"", s);
    else add("null");
  }
  void f2(bool has, float v) {
    if (has) add("%.2f", (double)v);
    else add("null");
  }
};

int build_telemetry(char *buf, int cap, const NetInfo &n, const CtrlSnap &c) {  // dgmqtt._telemetry field order
  Buf b{buf, cap, 0, true};
  bool moving = c.mode != Mode::IDLE && c.mode != Mode::CHECK;
  b.add("{\"robot_id\":\"%s\",\"seq\":%lu,\"t_ms\":%lu,\"boot_id\":\"%s\",\"state\":\"%s\",\"action\":", n.robot_id,
        (unsigned long)n.seq, (unsigned long)n.t_ms, n.boot_id, mode_name(c.mode));
  b.str(moving ? c.action : nullptr);
  b.add(",\"ready\":%d,\"estop\":%d,\"estop_reason\":", (int)c.ready, (int)c.estop);
  b.str(estop_name(c.estop_reason));
  b.add(",\"near_lock\":%d,\"link_ok\":%d,\"sonar_cm\":", (int)c.near_lock, (int)c.link_ok);
  b.f2(c.sonar_ok, c.sonar_cm);
  b.add(",\"sonar_raw\":");
  b.f2(c.raw_ok, c.sonar_raw);
  b.add(",\"sonar_valid\":%d,\"yaw_deg\":%.2f,\"gyro_z_dps\":", (int)c.sonar_ok, (double)c.yaw_deg);
  b.f2(c.imu_present, c.gyro_z_dps);
  b.add(",\"roll_deg\":");
  b.f2(c.angle_ok, c.roll_deg);
  b.add(",\"pitch_deg\":");
  b.f2(c.angle_ok, c.pitch_deg);
  // battery_mv: GPIO34 x 4 (dg_battery, factory formula); -1 (no pack seen) -> null, never a made-up value
  b.add(",\"battery_mv\":");
  if (n.battery_mv >= 0) b.add("%ld", (long)n.battery_mv);
  else b.add("null");
  b.add(",\"heap_free\":%lu,\"idf_free\":%lu,\"idf_largest\":%lu,\"idf_min_free\":%lu,"
        "\"loop_max_ms\":%lu,\"loops\":%lu,\"rssi\":%d,\"wifi_drops\":%lu,\"mqtt_drops\":%lu,"
        "\"src\":\"arduino\",\"fw\":\"%s\",\"gait\":\"%s\",\"gait_state\":\"%s\",\"imu\":%d}",
        (unsigned long)n.heap_free, (unsigned long)n.idf_free, (unsigned long)n.idf_largest,
        (unsigned long)n.idf_min_free, (unsigned long)n.loop_max_ms, (unsigned long)c.loops, n.rssi,
        (unsigned long)n.wifi_drops, (unsigned long)n.mqtt_drops, n.fw, n.gait, n.gait_state, (int)c.imu_present);
  return b.ok ? b.n : 0;
}

int build_result(char *buf, int cap, const char *robot_id, const char *boot_id, uint32_t t_ms, const NetResult &o) {
  const CoreResult &r = o.r;  // dgmqtt._result / _final
  Buf b{buf, cap, 0, true};
  b.add("{\"robot_id\":\"%s\",\"command_id\":", robot_id);
  b.str(r.cid);
  b.add(",\"sequence\":");
  if (r.seq >= 0) b.add("%ld", (long)r.seq);
  else b.add("null");
  b.add(",\"status\":");
  b.str(r.status);
  const char *reason = r.reason;
  if (r.kind == Kind::CALIB && !r.final_ && r.status && !strcmp(r.status, "accepted")) reason = "CALIBRATE";
  b.add(",\"reason\":");
  b.str(reason);
  b.add(",\"boot_id\":\"%s\",\"t_ms\":%lu", boot_id, (unsigned long)t_ms);
  if (r.final_ && r.kind == Kind::CALIB) {
    b.add(",\"action\":\"CALIBRATE\",\"bias\":%.4f,\"calib_n\":%lu", (double)r.bias, (unsigned long)r.calib_n);
  } else if (r.final_) {
    b.add(",\"action\":");
    b.str(r.action);
    b.add(",\"run_ms\":%lu,\"plan_ms\":%lu,\"yaw_deg\":%.2f,\"sonar_cm_before\":", (unsigned long)r.run_ms,
          (unsigned long)r.plan_ms, (double)r.yaw_deg);
    b.f2(r.cm0_ok, r.cm0);
    b.add(",\"sonar_cm_after\":");
    b.f2(r.cm1_ok, r.cm1);
    b.add(",\"budget_ms\":");
    if (r.budget_ms >= 0) b.add("%ld", (long)r.budget_ms);
    else b.add("null");
  } else if (o.with_action) {
    b.add(",\"action\":");
    b.str(r.action);
  }
  b.add("}");
  return b.ok ? b.n : 0;
}

static int build_status(char *buf, int cap, const CtrlSnap &c) {  // dgmqtt._status (retained)
  HeapSnap h = heap_snap();
  char sess[24];
  cmd_session(sess, sizeof(sess));
  Buf b{buf, cap, 0, true};
  b.add("{\"robot_id\":\"%s\",\"connection\":\"online\",\"node\":\"%s\",\"bridge\":\"%s\",\"src\":\"arduino\","
        "\"gait\":\"%s\",\"gait_state\":\"%s\",\"posture_mm\":%d,\"boot_id\":\"%s\",\"session_id\":",
        DGA_ROBOT_ID, DGA_VERSION, DGA_VERSION, gait_name(), gait_state(), gait_posture_mm(), g_boot);
  b.str(sess);
  b.add(",\"ip\":");
  b.str(wifi_ip());
  b.add(",\"reset_cause\":%d,\"uptime_ms\":%lu,\"estop\":%d,\"estop_reason\":", g_reset, (unsigned long)millis(),
        (int)c.estop);
  b.str(estop_name(c.estop_reason));
  b.add(",\"near_lock\":%d,\"mode\":\"%s\",\"ready\":%d,\"heap_free\":%lu,\"heap_alloc\":null,\"idf_free\":%lu,"
        "\"idf_largest\":%lu,\"idf_min_free\":%lu,\"wifi_drops\":%lu,\"mqtt_drops\":%lu,\"mqtt_connects\":%lu,"
        "\"bad\":%lu,\"dup\":%lu,\"stale\":%lu,\"errors\":\"%lu/%lu/0\",\"last_error\":null,\"reconnect_fails\":%lu,"
        "\"results_dropped\":%lu}",
        (int)c.near_lock, mode_name(c.mode), (int)c.ready, (unsigned long)h.int_free, (unsigned long)h.d8_free,
        (unsigned long)h.d8_largest, (unsigned long)h.d8_min, (unsigned long)g_stats.wifi_drops.load(),
        (unsigned long)g_stats.mqtt_drops.load(), (unsigned long)g_stats.mqtt_conn.load(),
        (unsigned long)g_cmd.bad.load(), (unsigned long)g_cmd.dup.load(), (unsigned long)g_cmd.stale.load(),
        (unsigned long)c.son_err, (unsigned long)c.imu_err, (unsigned long)g_stats.mqtt_err.load(),
        (unsigned long)cmd_results_dropped());
  return b.ok ? b.n : 0;
}

// ------------------------------------------------------------------ periodic work
static uint32_t g_tel_seq = 0;

static void send_telemetry(uint32_t now, const CtrlSnap &c) {
  HeapSnap h = heap_snap();
  NetInfo ni{DGA_ROBOT_ID, g_boot, DGA_VERSION, gait_name(), gait_state(), ++g_tel_seq, now, wifi_rssi(), h.int_free, h.d8_free,
             h.d8_largest, h.d8_min, g_stats.tick_max_int_us.load() / 1000, g_stats.wifi_drops.load(),
             g_stats.mqtt_drops.load(), battery_mv()};
  int len = build_telemetry(g_tel, sizeof(g_tel), ni, c);
  if (len) mqtt_publish(T_TEL, g_tel, len);
}

static void report(uint32_t now, uint32_t t0, uint32_t &tick_prev, const CtrlSnap &c) {
  HeapSnap h = heap_snap();
  uint32_t tick = g_stats.tick_n.load();
  uint32_t pn = g_stats.pub_n.exchange(0), ps = g_stats.pub_sum_us.exchange(0);
  GaitStats gs = gait_stats();
  Serial.printf(
      "DGA t=%lu up=%lu ws=%d rssi=%d mq=%d tx=%lu txe=%lu pn=%lu pavg=%lu pmax=%lu pmaxall=%lu wd=%lu wf=%lu "
      "md=%lu mc=%lu me=%lu tk=%lu tkmax=%lu tklate=%lu tkmaxall=%lu tkmiss=%lu tkbig=%lu int=%lu/%lu/%lu "
      "imu=%lu/%lu son=%lu/%lu st=%s act=%s rdy=%d es=%d esr=%s nl=%d lk=%d cm=%.1f raw=%.1f yaw=%.2f bias=%.3f "
      "gait=%s/%s/%lu/%lu/%lu/%d/%d rx=%lu bad=%lu dup=%lu stale=%lu rdrop=%lu obf=%lu\n",
      (unsigned long)now, (unsigned long)((now - t0) / 1000), (int)wifi_state(), wifi_rssi(), (int)mqtt_up(),
      (unsigned long)g_stats.tx.load(), (unsigned long)g_stats.txe.load(), (unsigned long)pn,
      (unsigned long)(pn ? ps / pn : 0), (unsigned long)g_stats.pub_max_us.exchange(0),
      (unsigned long)g_stats.pub_max_all_us.load(), (unsigned long)g_stats.wifi_drops.load(),
      (unsigned long)g_stats.wifi_fail.load(), (unsigned long)g_stats.mqtt_drops.load(),
      (unsigned long)g_stats.mqtt_conn.load(), (unsigned long)g_stats.mqtt_err.load(),
      (unsigned long)(tick - tick_prev), (unsigned long)g_stats.tick_max_int_us.exchange(0),
      (unsigned long)g_stats.tick_max_late_us.exchange(0), (unsigned long)g_stats.tick_max_int_all_us.load(),
      (unsigned long)g_stats.tick_miss.load(), (unsigned long)g_stats.tick_big.load(), (unsigned long)h.int_free,
      (unsigned long)h.int_largest, (unsigned long)h.int_min, (unsigned long)g_stats.imu_n.load(),
      (unsigned long)g_stats.imu_err.load(), (unsigned long)g_stats.son_n.load(), (unsigned long)g_stats.son_err.load(),
      mode_name(c.mode), c.action[0] ? c.action : "-", (int)c.ready, (int)c.estop,
      estop_name(c.estop_reason) ? estop_name(c.estop_reason) : "-", (int)c.near_lock, (int)c.link_ok,
      c.sonar_ok ? (double)c.sonar_cm : -1.0, c.raw_ok ? (double)c.sonar_raw : -1.0, (double)c.yaw_deg,
      (double)c.bias, gait_name(), gait_state(), (unsigned long)gs.applied, (unsigned long)gs.max_call_us,
      (unsigned long)gs.max_lag_us, gs.step, gs.turn, (unsigned long)g_cmd.rx.load(), (unsigned long)g_cmd.bad.load(),
      (unsigned long)g_cmd.dup.load(), (unsigned long)g_cmd.stale.load(), (unsigned long)cmd_results_dropped(),
      (unsigned long)g_stats.ob_full.load());
  tick_prev = tick;
}

static void serial_cmd(const char *s) {
  if (!strncmp(s, "session ", 8)) {
    bool ok = cmd_set_session(s + 8);
    char cur[24];
    cmd_session(cur, sizeof(cur));
    Serial.printf("DGA EV session t=%lu set=%d session=%s\n", (unsigned long)millis(), (int)ok, cur[0] ? cur : "-");
    g_cmd.status_req.store(true);
  } else if (!strcmp(s, "session")) {
    char cur[24];
    cmd_session(cur, sizeof(cur));
    Serial.printf("DGA EV session t=%lu session=%s boot_id=%s\n", (unsigned long)millis(), cur[0] ? cur : "-", g_boot);
  } else if (!strcmp(s, "stop") || !strcmp(s, "estop")) {  // local operator stop over USB (same path as MQTT)
    g_cmd.stop_inflight.store(true);
    gait_stop_now();
    (s[0] == 'e' ? g_cmd.estop_req : g_cmd.stop_req).fetch_add(1);
    Serial.printf("DGA EV cmd_%s t=%lu\n", s, (unsigned long)millis());
  } else if (!strcmp(s, "selftest")) {
    selftest_run();
  } else if (!strcmp(s, "gait on")) {  // HIWONDER: legs move to the default pose (robot on its stand / free space)
    gait_request_start();
    Serial.printf("DGA EV cmd_gait_on t=%lu backend=%s state=%s\n", (unsigned long)millis(), gait_name(),
                  gait_state());
  } else if (!strncmp(s, "posture ", 8)) {  // 11-29: body height mm (negative = lower), same as MQTT SET_POSTURE
    int h = atoi(s + 8);
    bool ok = gait_ready() && gait_set_posture(h, 500);
    Serial.printf("DGA EV cmd_posture t=%lu height_mm=%d ok=%d state=%s\n", (unsigned long)millis(), h, (int)ok,
                  gait_state());
  } else if (!strcmp(s, "offsets")) {
    int8_t o[9];
    servo_offsets_read(o);
    Serial.printf("DGA EV offsets t=%lu present=%d steer=%d servos=%d,%d,%d,%d,%d,%d,%d,%d\n",
                  (unsigned long)millis(), (int)servo_offsets_present(), o[0], o[1], o[2], o[3], o[4], o[5], o[6],
                  o[7], o[8]);
  } else if (!strncmp(s, "offsets set ", 12)) {  // 9 ints, vendor order: steer, servo1..servo8 (us, -125..125)
    int v[9], n = sscanf(s + 12, "%d,%d,%d,%d,%d,%d,%d,%d,%d", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7],
                         &v[8]);
    int8_t o[9];
    bool range = n == 9;
    for (int i = 0; range && i < 9; i++) {
      range = v[i] >= -125 && v[i] <= 125;
      o[i] = (int8_t)v[i];
    }
    bool ok = range && servo_offsets_write(o);
    int8_t r[9];
    servo_offsets_read(r);
    Serial.printf("DGA EV offsets_set t=%lu ok=%d parsed=%d running=%d readback steer=%d servos=%d,%d,%d,%d,%d,%d,%d,%d\n",
                  (unsigned long)millis(), (int)ok, n, (int)servo_running(), r[0], r[1], r[2], r[3], r[4], r[5], r[6],
                  r[7], r[8]);
  } else if (!strcmp(s, "wifi drop")) {
    wifi_force_drop();
  } else if (!strcmp(s, "mqtt stop")) {
    mqtt_force_stop();
  } else if (!strcmp(s, "mqtt start")) {
    mqtt_force_start();
  } else if (!strcmp(s, "heap")) {
    heap_print("cmd");
  } else if (!strcmp(s, "reboot")) {
    Serial.println("DGA EV cmd_reboot");
    Serial.flush();
    esp_restart();
  } else if (*s) {
    Serial.printf("DGA EV cmd_unknown '%s' (session [hex] | stop | estop | selftest | gait on | posture <mm> | offsets [set a,..] | wifi drop | mqtt stop | "
                  "mqtt start | heap | reboot)\n", s);
  }
}

static void serial_poll() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      g_line[g_line_n] = 0;
      serial_cmd(g_line);
      g_line_n = 0;
    } else if (g_line_n < sizeof(g_line) - 1) {
      g_line[g_line_n++] = (char)c;
    }
  }
}

static void net_task(void *) {
  uint32_t t0 = millis(), t_rep = t0, tel_due = t0 + DGA_TEL_MS, tick_prev = 0;
  bool wifi_was = false, estop_was = false, mq_was = false, status_again = false;
  uint32_t t_mq_up = 0, t_status = t0;
  Estop esr_was = Estop::NONE;
  wifi_begin();
  char cid[48], lwt[128];
  snprintf(cid, sizeof(cid), "%s-%s", DGA_ROBOT_ID, g_boot);
  snprintf(lwt, sizeof(lwt), "{\"robot_id\":\"%s\",\"connection\":\"offline\",\"boot_id\":\"%s\"}", DGA_ROBOT_ID,
           g_boot);
  mqtt_begin(cid, T_STATUS, lwt, T_CMD);
  for (;;) {
    uint32_t now = millis();
    serial_poll();
    wifi_step(now);
    bool wu = wifi_up();
    if (wifi_was && !wu) g_cmd.link_lost.fetch_add(1);  // dgmqtt: Wi-Fi lost -> _drop (stop + latch)
    wifi_was = wu;
    mqtt_step(now, wu);
    CtrlSnap c{};
    control_snap(c);
    bool up = mqtt_up();
    // results first (they are what the PC is waiting for)
    NetResult r;
    while (cmd_pop_result(r)) {
      int len = build_result(g_res, sizeof(g_res), DGA_ROBOT_ID, g_boot, now, r);
      if (len) mqtt_enqueue(T_RES, g_res, len, DGA_RESULT_QOS, false);
    }
    if (up && (c.estop != estop_was || c.estop_reason != esr_was)) g_cmd.status_req.store(true);
    estop_was = c.estop;
    esr_was = c.estop_reason;
    // Retained status again 10 s after every connect and then every 30 s: after a reset the PREVIOUS boot's Last
    // Will ("offline", retained) is published by the broker only when that dead session's keepalive expires
    // (1.5 x 5 s), i.e. after our "online" (seen on mechdog-01, 11-23) - the late re-publish puts "online" back.
    if (up && !mq_was) {
      t_mq_up = now;
      status_again = true;
    }
    mq_was = up;
    if (up && status_again && now - t_mq_up >= DGA_STATUS_REPEAT_MS) {
      status_again = false;
      g_cmd.status_req.store(true);
    }
    if (up && now - t_status >= DGA_STATUS_PERIOD_MS) g_cmd.status_req.store(true);
    if (up && g_cmd.status_req.exchange(false)) {
      int len = build_status(g_tel, sizeof(g_tel), c);
      if (len) mqtt_enqueue(T_STATUS, g_tel, len, 0, true);
      t_status = now;
    }
    if ((int32_t)(now - tel_due) >= 0 || g_cmd.tel_req.exchange(false)) {
      if ((int32_t)(now - tel_due) >= DGA_TEL_MS) {
        g_stats.tel_late.fetch_add(1);
        tel_due = now + DGA_TEL_MS;
      } else if ((int32_t)(now - tel_due) >= 0) {
        tel_due += DGA_TEL_MS;
      }
      if (up) send_telemetry(now, c);
      else g_stats.tx_skip.fetch_add(1);
    }
    if (now - t_rep >= DGA_REPORT_MS) {
      t_rep = now;
      report(now, t0, tick_prev, c);
    }
    vTaskDelay(pdMS_TO_TICKS(DGA_NET_STEP_MS));
  }
}

void net_start(const char *boot_id, int reset_reason) {
  strlcpy(g_boot, boot_id, sizeof(g_boot));
  g_reset = reset_reason;
  snprintf(T_TEL, sizeof(T_TEL), "%s/%s/telemetry", DGA_TOPIC_PREFIX, DGA_ROBOT_ID);
  snprintf(T_STATUS, sizeof(T_STATUS), "%s/%s/status", DGA_TOPIC_PREFIX, DGA_ROBOT_ID);
  snprintf(T_RES, sizeof(T_RES), "%s/%s/command_result", DGA_TOPIC_PREFIX, DGA_ROBOT_ID);
  snprintf(T_CMD, sizeof(T_CMD), "%s/%s/command", DGA_TOPIC_PREFIX, DGA_ROBOT_ID);
  xTaskCreatePinnedToCore(net_task, "dga_net", DGA_NET_STACK, nullptr, DGA_NET_PRIO, nullptr, DGA_NET_CORE);
}

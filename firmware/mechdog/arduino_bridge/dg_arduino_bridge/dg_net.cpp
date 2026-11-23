#include "dg_net.h"

#include "config.h"
#include "dg_diag.h"
#include "dg_mqtt.h"
#include "dg_sensor.h"
#include "dg_wifi.h"
#include "secrets.h"

static char g_boot[8];
static char g_buf[DGA_PAYLOAD_MAX + 1];  // static: no per-message allocation
static char g_line[64];
static uint8_t g_line_n = 0;

int build_payload(char *buf, int cap, int target, const TelFields &f) {
  int n = snprintf(buf, cap,
                   "{\"robot_id\":\"%s\",\"diag\":1,\"synthetic\":true,\"src\":\"arduino\",\"fw\":\"%s\","
                   "\"boot_id\":\"%s\",\"seq\":%lu,\"t_ms\":%lu,\"tick\":%lu,\"tick_t_ms\":%lu,\"yaw_deg\":%.2f,"
                   "\"sonar_cm\":%.1f,\"rssi\":%d,\"int_free\":%lu,\"int_largest\":%lu,\"pub_prev_us\":%lu,"
                   "\"imu_addr\":%d,\"imu_n\":%lu,\"imu_age_ms\":%lu,\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
                   "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,\"sonar_n\":%lu,\"sonar_age_ms\":%lu,\"pad\":\"",
                   f.robot_id, DGA_VERSION, f.boot_id, (unsigned long)f.seq, (unsigned long)f.t_ms,
                   (unsigned long)f.tick, (unsigned long)f.tick_t_ms, (double)f.yaw_deg, (double)f.sonar_cm, f.rssi,
                   (unsigned long)f.int_free, (unsigned long)f.int_largest, (unsigned long)f.pub_prev_us, f.imu_addr,
                   (unsigned long)f.imu_n, (unsigned long)f.imu_age_ms, (double)f.ax, (double)f.ay, (double)f.az,
                   (double)f.gx, (double)f.gy, (double)f.gz, (unsigned long)f.sonar_n,
                   (unsigned long)f.sonar_age_ms);
  if (n < 0 || n + 2 >= cap) return 0;
  int pad = target - n - 2;
  if (pad < 0) pad = 0;
  if (n + pad + 2 >= cap) pad = cap - n - 3;
  memset(buf + n, 'x', pad);
  n += pad;
  buf[n++] = '"';
  buf[n++] = '}';
  buf[n] = 0;
  return n;
}

static void report(uint32_t now, uint32_t t0, uint32_t &tick_prev) {
  HeapSnap h = heap_snap();
  uint32_t tick = g_stats.tick_n.load();
  uint32_t pn = g_stats.pub_n.exchange(0), ps = g_stats.pub_sum_us.exchange(0);
  // esp_mqtt_client_get_outbox_size() takes the client lock, which the esp-mqtt task holds during a TCP connect
  // attempt (up to network timeout). Seen on hardware 11-23: NET task stalled ~0.5 s at every failed connect.
  // Only query while connected; ob=-1 means "not measured".
  int ob = mqtt_up() ? mqtt_outbox() : -1;
  static uint32_t imu_prev = 0;  // A-2: good IMU reads since the last report
  uint32_t imu_n = g_stats.imu_n.load(), ipn = imu_n - imu_prev, isum = g_stats.imu_sum_us.exchange(0);
  imu_prev = imu_n;
  static uint32_t son_prev = 0;  // A-3: good sonar reads since the last report
  uint32_t son_n = g_stats.son_n.load(), spn = son_n - son_prev, ssum = g_stats.son_sum_us.exchange(0);
  son_prev = son_n;
  Serial.printf(
      "DGA t=%lu up=%lu ws=%d rssi=%d mq=%d tx=%lu txe=%lu skip=%lu late=%lu slow=%lu to=%lu obf=%lu ob=%d "
      "pn=%lu pavg=%lu pmax=%lu pmaxall=%lu fs=%lu/%lu wd=%lu wf=%lu wsp=%lu wr=%ld md=%lu mc=%lu me=%lu errno=%ld "
      "tk=%lu tkmax=%lu tklate=%lu tkmaxall=%lu tkmiss=%lu tkbig=%lu int=%lu/%lu/%lu d8=%lu/%lu/%lu "
      "imu=%lu/%lu ipn=%lu iavg=%lu imax=%lu imaxall=%lu son=%lu/%lu spn=%lu savg=%lu smax=%lu smaxall=%lu\n",
      (unsigned long)now, (unsigned long)((now - t0) / 1000), (int)wifi_state(), wifi_rssi(), (int)mqtt_up(),
      (unsigned long)g_stats.tx.load(), (unsigned long)g_stats.txe.load(), (unsigned long)g_stats.tx_skip.load(),
      (unsigned long)g_stats.tel_late.load(), (unsigned long)g_stats.tx_slow.load(), (unsigned long)g_stats.tx_to.load(),
      (unsigned long)g_stats.ob_full.load(), ob,(unsigned long)pn, (unsigned long)(pn ? ps / pn : 0),
      (unsigned long)g_stats.pub_max_us.exchange(0), (unsigned long)g_stats.pub_max_all_us.load(),
      (unsigned long)g_stats.fail_streak.load(), (unsigned long)g_stats.fail_streak_max.load(),
      (unsigned long)g_stats.wifi_drops.load(), (unsigned long)g_stats.wifi_fail.load(),
      (unsigned long)g_stats.wifi_spurious.load(),
      (long)g_stats.wifi_last_reason.load(), (unsigned long)g_stats.mqtt_drops.load(),
      (unsigned long)g_stats.mqtt_conn.load(), (unsigned long)g_stats.mqtt_err.load(),
      (long)g_stats.mqtt_last_errno.load(), (unsigned long)(tick - tick_prev),
      (unsigned long)g_stats.tick_max_int_us.exchange(0), (unsigned long)g_stats.tick_max_late_us.exchange(0),
      (unsigned long)g_stats.tick_max_int_all_us.load(), (unsigned long)g_stats.tick_miss.load(),
      (unsigned long)g_stats.tick_big.load(), (unsigned long)h.int_free, (unsigned long)h.int_largest,
      (unsigned long)h.int_min, (unsigned long)h.d8_free, (unsigned long)h.d8_largest, (unsigned long)h.d8_min,
      (unsigned long)imu_n, (unsigned long)g_stats.imu_err.load(), (unsigned long)ipn,
      (unsigned long)(ipn ? isum / ipn : 0), (unsigned long)g_stats.imu_max_us.exchange(0),
      (unsigned long)g_stats.imu_max_all_us.load(), (unsigned long)son_n, (unsigned long)g_stats.son_err.load(),
      (unsigned long)spn, (unsigned long)(spn ? ssum / spn : 0), (unsigned long)g_stats.son_max_us.exchange(0),
      (unsigned long)g_stats.son_max_all_us.load());
  tick_prev = tick;
}

static void serial_cmd(const char *s) {
  if (!strcmp(s, "wifi drop")) {
    wifi_force_drop();
  } else if (!strcmp(s, "mqtt stop")) {
    mqtt_force_stop();
  } else if (!strcmp(s, "mqtt start")) {
    mqtt_force_start();
  } else if (!strncmp(s, "block ", 6)) {  // stall the NET task on purpose: the control tick must not notice
    uint32_t ms = (uint32_t)atol(s + 6);
    if (ms > 60000) ms = 60000;
    Serial.printf("DGA EV cmd_block t=%lu ms=%lu\n", (unsigned long)millis(), (unsigned long)ms);
    vTaskDelay(pdMS_TO_TICKS(ms));  // like a publish() waiting on a stalled socket (a wait, not a CPU spin)
    Serial.printf("DGA EV cmd_block_end t=%lu\n", (unsigned long)millis());
  } else if (!strcmp(s, "heap")) {
    heap_print("cmd");
  } else if (!strcmp(s, "reboot")) {
    Serial.println("DGA EV cmd_reboot");
    Serial.flush();
    esp_restart();
  } else if (*s) {
    Serial.printf("DGA EV cmd_unknown '%s' (wifi drop | mqtt stop | mqtt start | block <ms> | heap | reboot)\n", s);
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
  uint32_t t0 = millis(), t_rep = t0, tel_due = t0 + DGA_TEL_MS, seq = 0, tick_prev = 0, pub_prev = 0;
  bool first_pub = true;
  wifi_begin();
  char cid[48];
  snprintf(cid, sizeof(cid), "%s-ard-%s", DGA_ROBOT_ID, g_boot);
  mqtt_begin(cid);
  for (;;) {
    uint32_t now = millis();
    serial_poll();
    wifi_step(now);
    mqtt_step(now, wifi_up());
    if ((int32_t)(now - tel_due) >= 0) {
      // Fixed-rate schedule; when a step was late by a whole period the missed slots are dropped, not replayed.
      if ((int32_t)(now - tel_due) >= DGA_TEL_MS) {
        g_stats.tel_late.fetch_add(1);
        tel_due = now + DGA_TEL_MS;
      } else {
        tel_due += DGA_TEL_MS;
      }
      if (mqtt_up()) {
        Snapshot s = {};
        g_snap.read(s);  // newest control snapshot; on a (rare) collision the previous values are sent
        HeapSnap h = heap_snap();
        SensorSample im = {};
        sensor_latest(im);  // newest sample only; a slow bus never delays the publish
        float sonar = DGA_SONAR_MS > 0 ? im.sonar_cm : s.sonar_cm;  // A-3: real sonar; A1/A-1/A-2: synthetic
        TelFields f = {DGA_ROBOT_ID, g_boot, ++seq, now, s.tick, s.t_ms, s.yaw_deg, sonar, wifi_rssi(),
                       h.int_free, h.int_largest, pub_prev, imu_addr(), im.n, im.n ? now - im.t_ms : 0,
                       im.ax, im.ay, im.az, im.gx, im.gy, im.gz, im.son_n, im.son_n ? now - im.son_t_ms : 0};
        int len = build_payload(g_buf, sizeof(g_buf), DGA_PAYLOAD_BYTES, f);
        if (first_pub) heap_print("first_pub_before");
        pub_prev = mqtt_publish(DGA_TOPIC, g_buf, len);
        if (first_pub) {
          Serial.printf("DGA EV first_pub t=%lu us=%lu len=%d\n", (unsigned long)millis(), (unsigned long)pub_prev,
                        len);
          heap_print("first_pub_after");
          first_pub = false;
        }
      } else {
        g_stats.tx_skip.fetch_add(1);  // not connected: nothing is queued, the next slot sends fresh data
      }
    }
    if (now - t_rep >= DGA_REPORT_MS) {
      t_rep = now;
      report(now, t0, tick_prev);
    }
    vTaskDelay(pdMS_TO_TICKS(DGA_NET_STEP_MS));
  }
}

void net_start(const char *boot_id) {
  strlcpy(g_boot, boot_id, sizeof(g_boot));
  xTaskCreatePinnedToCore(net_task, "dga_net", DGA_NET_STACK, nullptr, DGA_NET_PRIO, nullptr, DGA_NET_CORE);
}

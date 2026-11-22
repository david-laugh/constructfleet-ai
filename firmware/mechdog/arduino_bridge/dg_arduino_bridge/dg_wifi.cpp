#include "dg_wifi.h"

#include <WiFi.h>

#include "config.h"
#include "dg_diag.h"
#include "secrets.h"

static WifiState st = WifiState::Off;
static uint32_t t_attempt = 0, t_down = 0, t_backoff_end = 0, backoff_ms = DGA_WIFI_BACKOFF_MIN_MS;
static volatile bool ev_got_ip = false, ev_lost = false;
static volatile int ev_reason = 0;
static char ip_str[16] = "-";
static bool had_link = false;

static void on_event(arduino_event_id_t id, arduino_event_info_t info) {  // runs in the Arduino event task
  if (id == ARDUINO_EVENT_WIFI_STA_GOT_IP) {
    // A DISCONNECTED event delivered before GOT_IP belongs to the previous link (WiFi.begin() disconnects first and
    // that event can arrive after start_attempt() cleared the flag). Left set, it was read as a drop right after
    // wifi_up and the backoff's WiFi.begin() then tore down the working link: T3 11-23, 198 false drops.
    ev_lost = false;
    ev_got_ip = true;
  } else if (id == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    ev_reason = info.wifi_sta_disconnected.reason;  // 802.11 / esp_wifi reason code (e.g. 200 BEACON_TIMEOUT)
    ev_lost = true;
  }
}

static void start_attempt(uint32_t now) {
  ev_got_ip = false;
  ev_lost = false;
  t_attempt = now;
  st = WifiState::Connecting;
  WiFi.begin(DGA_WIFI_SSID, DGA_WIFI_PASSWORD);
  Serial.printf("DGA EV wifi_try t=%lu backoff=%lu\n", (unsigned long)now, (unsigned long)backoff_ms);
}

static void to_backoff(uint32_t now, const char *why) {
  WiFi.disconnect(false, false);
  st = WifiState::Backoff;
  t_backoff_end = now + backoff_ms;
  Serial.printf("DGA EV wifi_fail t=%lu why=%s reason=%d wait=%lu\n", (unsigned long)now, why, (int)ev_reason,
                (unsigned long)backoff_ms);
  backoff_ms = min<uint32_t>(backoff_ms * 2, DGA_WIFI_BACKOFF_MAX_MS);
  g_stats.wifi_fail.fetch_add(1);
}

void wifi_begin() {
  WiFi.onEvent(on_event);
  // Do not write SSID/password to NVS on every WiFi.begin(): a flash write/erase stalls BOTH cores (cache off) and
  // is the suspected cause of the two 66 ms control-tick gaps in T3 11-23, both during a reconnect.
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
#if DGA_WIFI_SLEEP_OFF
  WiFi.setSleep(WIFI_PS_NONE);
#endif
  heap_print("wifi_before");
  start_attempt(millis());
}

void wifi_step(uint32_t now) {
  switch (st) {
    case WifiState::Connecting:
      if (ev_got_ip) {
        ev_got_ip = false;
        st = WifiState::Up;
        backoff_ms = DGA_WIFI_BACKOFF_MIN_MS;
        g_stats.wifi_up_n.fetch_add(1);
        WiFi.localIP().toString().toCharArray(ip_str, sizeof(ip_str));
        Serial.printf("DGA EV wifi_up t=%lu connect_ms=%lu ip=%s rssi=%d ch=%d%s\n", (unsigned long)now,
                      (unsigned long)(now - t_attempt), ip_str, (int)WiFi.RSSI(), (int)WiFi.channel(),
                      had_link ? " (reconnect)" : "");
        if (had_link) Serial.printf("DGA EV wifi_outage_ms=%lu\n", (unsigned long)(now - t_down));
        had_link = true;
        heap_print("wifi_up");
      } else if (ev_lost && now - t_attempt > 1000) {
        to_backoff(now, "assoc");  // the driver reported a disconnect during the attempt
      } else if (now - t_attempt > DGA_WIFI_CONNECT_TIMEOUT_MS) {
        to_backoff(now, "timeout");
      }
      break;
    case WifiState::Up:
      if (ev_lost && WiFi.isConnected()) {  // event says lost, driver says associated: report, do not act
        ev_lost = false;
        g_stats.wifi_spurious.fetch_add(1);
        Serial.printf("DGA EV wifi_lost_ignored t=%lu reason=%d (still connected)\n", (unsigned long)now,
                      (int)ev_reason);
      } else if (ev_lost || !WiFi.isConnected()) {
        ev_lost = false;
        st = WifiState::Backoff;
        t_down = now;
        t_backoff_end = now + DGA_WIFI_BACKOFF_MIN_MS;
        g_stats.wifi_drops.fetch_add(1);
        g_stats.wifi_last_reason.store(ev_reason);
        strcpy(ip_str, "-");
        Serial.printf("DGA EV wifi_lost t=%lu reason=%d\n", (unsigned long)now, (int)ev_reason);
        heap_print("wifi_lost");
      }
      break;
    case WifiState::Backoff:
      if ((int32_t)(now - t_backoff_end) >= 0) start_attempt(now);
      break;
    case WifiState::Off:
      break;
  }
}

bool wifi_up() { return st == WifiState::Up; }
WifiState wifi_state() { return st; }
int wifi_rssi() { return st == WifiState::Up ? WiFi.RSSI() : 0; }
const char *wifi_ip() { return ip_str; }

void wifi_force_drop() {
  Serial.printf("DGA EV cmd_wifi_drop t=%lu\n", (unsigned long)millis());
  WiFi.disconnect(false, false);
}

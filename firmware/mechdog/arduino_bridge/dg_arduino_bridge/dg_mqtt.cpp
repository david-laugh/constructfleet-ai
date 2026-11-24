#include "dg_mqtt.h"

#include <esp_idf_version.h>
#include <esp_timer.h>
#include <mqtt_client.h>

#include <atomic>

#include "config.h"
#include "dg_cmd.h"
#include "dg_diag.h"
#include "secrets.h"

static esp_mqtt_client_handle_t cli = nullptr;
static std::atomic<bool> connected{false};
static bool started = false, user_stopped = false;
static uint32_t t_try = 0, t_lost = 0;
static bool had_conn = false;
static char g_cmd_topic[96];

static void on_mqtt(void *, esp_event_base_t, int32_t id, void *data) {  // runs in the esp-mqtt task
  auto *e = (esp_mqtt_event_handle_t)data;
  uint32_t now = millis();
  switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_BEFORE_CONNECT:
      t_try = now;
      break;
    case MQTT_EVENT_CONNECTED:
      connected = true;
      g_stats.mqtt_conn.fetch_add(1);
      Serial.printf("DGA EV mqtt_up t=%lu connect_ms=%lu n=%lu%s\n", (unsigned long)now, (unsigned long)(now - t_try),
                    (unsigned long)g_stats.mqtt_conn.load(), had_conn ? " (reconnect)" : "");
      if (had_conn) Serial.printf("DGA EV mqtt_outage_ms=%lu\n", (unsigned long)(now - t_lost));
      had_conn = true;
      heap_print("mqtt_up");
      esp_mqtt_client_subscribe(cli, g_cmd_topic, 1);  // clean session: subscribe on every connect (dgmqtt)
      g_cmd.status_req.store(true);                    // retained "online" status after every connect
      break;
    case MQTT_EVENT_DISCONNECTED:
      if (connected.exchange(false)) {
        t_lost = now;
        g_stats.mqtt_drops.fetch_add(1);
        g_cmd.link_lost.fetch_add(1);  // dgmqtt._drop: link lost -> stop + e-stop latch "link_lost"
        Serial.printf("DGA EV mqtt_down t=%lu\n", (unsigned long)now);
        heap_print("mqtt_down");
      }
      break;
    case MQTT_EVENT_DATA:
      // whole message in one event only (commands are small; DGA_MQTT_BUFFER 1536); fragments are dropped
      if (e && e->current_data_offset == 0 && e->data_len == e->total_data_len)
        cmd_on_message(e->data, e->data_len, e->retain);
      else
        g_cmd.bad.fetch_add(1);
      break;
    case MQTT_EVENT_ERROR:
      g_stats.mqtt_err.fetch_add(1);
      if (e && e->error_handle) {
        g_stats.mqtt_last_errno.store(e->error_handle->esp_transport_sock_errno);
        Serial.printf("DGA EV mqtt_error t=%lu type=%d sock_errno=%d esp_err=0x%x rc=%d\n", (unsigned long)now,
                      (int)e->error_handle->error_type, e->error_handle->esp_transport_sock_errno,
                      (unsigned)e->error_handle->esp_tls_last_esp_err, (int)e->error_handle->connect_return_code);
      }
      break;
    default:
      break;
  }
}

void mqtt_begin(const char *client_id, const char *lwt_topic, const char *lwt_msg, const char *cmd_topic) {
  static char cid[48];
  strlcpy(cid, client_id, sizeof(cid));
  strlcpy(g_cmd_topic, cmd_topic, sizeof(g_cmd_topic));
  esp_mqtt_client_config_t c = {};
#if ESP_IDF_VERSION_MAJOR >= 5  // Arduino-ESP32 core 3.x: nested config
  c.broker.address.uri = DGA_MQTT_URI;
  c.credentials.client_id = cid;
  if (strlen(DGA_MQTT_USER)) {
    c.credentials.username = DGA_MQTT_USER;
    c.credentials.authentication.password = DGA_MQTT_PASSWORD;
  }
  c.session.keepalive = DGA_MQTT_KEEPALIVE_S;
  c.session.disable_clean_session = false;  // clean session, as dgmqtt: nothing queued for us while offline
  c.session.last_will.topic = lwt_topic;
  c.session.last_will.msg = lwt_msg;
  c.session.last_will.qos = 0;
  c.session.last_will.retain = 1;
  c.network.timeout_ms = DGA_MQTT_NET_TIMEOUT_MS;
  c.network.reconnect_timeout_ms = DGA_MQTT_RECONNECT_MS;
  c.buffer.size = DGA_MQTT_BUFFER;
  c.outbox.limit = DGA_OUTBOX_LIMIT_BYTES;
#else  // core 2.x (ESP-IDF 4.4): flat config, no outbox.limit (enforced in mqtt_enqueue instead)
  c.uri = DGA_MQTT_URI;
  c.client_id = cid;
  if (strlen(DGA_MQTT_USER)) {
    c.username = DGA_MQTT_USER;
    c.password = DGA_MQTT_PASSWORD;
  }
  c.keepalive = DGA_MQTT_KEEPALIVE_S;
  c.disable_clean_session = false;
  c.lwt_topic = lwt_topic;
  c.lwt_msg = lwt_msg;
  c.lwt_msg_len = (int)strlen(lwt_msg);
  c.lwt_qos = 0;
  c.lwt_retain = 1;
  c.network_timeout_ms = DGA_MQTT_NET_TIMEOUT_MS;
  c.reconnect_timeout_ms = DGA_MQTT_RECONNECT_MS;
  c.buffer_size = DGA_MQTT_BUFFER;
#endif
  cli = esp_mqtt_client_init(&c);
  if (!cli) {
    Serial.println("DGA EV mqtt_init_failed");
    return;
  }
  esp_mqtt_client_register_event(cli, MQTT_EVENT_ANY, on_mqtt, nullptr);
}

void mqtt_step(uint32_t now, bool wifi_up) {
  (void)now;
  if (!cli || user_stopped) return;
  if (wifi_up && !started) {  // afterwards esp-mqtt reconnects by itself every DGA_MQTT_RECONNECT_MS
    heap_print("mqtt_before");
    if (esp_mqtt_client_start(cli) == ESP_OK) started = true;
  }
}

bool mqtt_up() { return connected.load(); }

int mqtt_outbox() { return cli ? esp_mqtt_client_get_outbox_size(cli) : 0; }

uint32_t mqtt_publish(const char *topic, const char *data, int len) {
  int64_t t0 = esp_timer_get_time();
  int r = esp_mqtt_client_publish(cli, topic, data, len, 0, 0);
  uint32_t us = (uint32_t)(esp_timer_get_time() - t0);
  g_stats.pub_sum_us.fetch_add(us);
  g_stats.pub_n.fetch_add(1);
  atomic_max(g_stats.pub_max_us, us);
  atomic_max(g_stats.pub_max_all_us, us);
  if (us > DGA_PUB_SLOW_MS * 1000u) g_stats.tx_slow.fetch_add(1);
  if (r >= 0) {
    g_stats.tx.fetch_add(1);
    g_stats.fail_streak.store(0);
  } else {
    g_stats.txe.fetch_add(1);
    if (us >= DGA_MQTT_NET_TIMEOUT_MS * 900u) g_stats.tx_to.fetch_add(1);
    uint32_t s = g_stats.fail_streak.fetch_add(1) + 1;
    atomic_max(g_stats.fail_streak_max, s);
  }
  return us;
}

bool mqtt_enqueue(const char *topic, const char *data, int len, int qos, bool retain) {
  if (!cli) return false;
  if (esp_mqtt_client_get_outbox_size(cli) + len > DGA_OUTBOX_LIMIT_BYTES) {  // IDF 4.4 has no outbox.limit
    g_stats.ob_full.fetch_add(1);
    return false;
  }
  return esp_mqtt_client_enqueue(cli, topic, data, len, qos, retain ? 1 : 0, true) >= 0;
}

void mqtt_force_stop() {
  if (!cli) return;
  Serial.printf("DGA EV cmd_mqtt_stop t=%lu\n", (unsigned long)millis());
  user_stopped = true;
  esp_mqtt_client_stop(cli);
  started = false;
  if (connected.exchange(false)) {
    t_lost = millis();
    g_stats.mqtt_drops.fetch_add(1);
    g_cmd.link_lost.fetch_add(1);
  }
  heap_print("mqtt_stopped");
}

void mqtt_force_start() {
  Serial.printf("DGA EV cmd_mqtt_start t=%lu\n", (unsigned long)millis());
  user_stopped = false;
}

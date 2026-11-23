// MQTT manager on esp-mqtt (ESP-IDF component inside arduino-esp32; no extra library).
// esp-mqtt runs its own task for connect / keepalive / receive / auto-reconnect. A4: it also subscribes to the
// command topic (QoS 1) on every connect and hands each command to dg_cmd (in the esp-mqtt task).
#pragma once

#include <Arduino.h>

// client_id = <robot_id>-<boot_id> (dgmqtt). LWT: retained QoS 0 on lwt_topic (dgmqtt "offline" status).
void mqtt_begin(const char *client_id, const char *lwt_topic, const char *lwt_msg, const char *cmd_topic);
void mqtt_step(uint32_t now_ms, bool wifi_up);
bool mqtt_up();
int mqtt_outbox();
// Telemetry: QoS 0 publish from the NET task (blocks only the NET task). Returns the call duration in us.
uint32_t mqtt_publish(const char *topic, const char *data, int len);
// Results / status: put into the esp-mqtt outbox (never blocks); QoS 1 is re-sent after a reconnect.
bool mqtt_enqueue(const char *topic, const char *data, int len, int qos, bool retain);
void mqtt_force_stop();
void mqtt_force_start();

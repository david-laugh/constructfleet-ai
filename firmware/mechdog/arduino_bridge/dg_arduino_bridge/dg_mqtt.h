// MQTT manager on esp-mqtt (ESP-IDF component shipped inside arduino-esp32 3.x; no extra library).
// esp-mqtt runs its own task for connect / keepalive / receive / auto-reconnect; the NET task only publishes.
#pragma once

#include <Arduino.h>

void mqtt_begin(const char *client_id);  // creates the client (not started)
void mqtt_step(uint32_t now_ms, bool wifi_up);
bool mqtt_up();
int mqtt_outbox();                       // bytes in the esp-mqtt outbox
// Publish one QoS0 message from the NET task. Returns the call duration in us (also recorded in g_stats).
uint32_t mqtt_publish(const char *topic, const char *data, int len);
void mqtt_force_stop();                  // serial test command (T5 without touching the broker)
void mqtt_force_start();

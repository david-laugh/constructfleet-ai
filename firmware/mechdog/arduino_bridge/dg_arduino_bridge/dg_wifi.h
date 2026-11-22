// Wi-Fi manager: non-blocking state machine, stepped by the NET task. Auto-reconnect of the driver is OFF so every
// attempt, its duration and its outcome is ours to log; retries back off (3 s .. 30 s) so a dead AP never spins.
#pragma once

#include <Arduino.h>

enum class WifiState : uint8_t { Off, Connecting, Up, Backoff };

void wifi_begin();
void wifi_step(uint32_t now_ms);
bool wifi_up();
WifiState wifi_state();
int wifi_rssi();          // 0 if not connected
const char *wifi_ip();
void wifi_force_drop();   // serial test command: disconnect now (the manager then reconnects by itself)

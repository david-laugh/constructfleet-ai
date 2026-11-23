// Dogistics Arduino bridge - Phase A1 communication PoC: compile-time settings.
//
// Everything here is NON-secret. Wi-Fi / broker credentials and the topic go in secrets.h (git-ignored,
// copy secrets.example.h). Change a value, rebuild, upload: one condition per build keeps runs comparable.
#pragma once

#define DGA_VERSION "0.1.0-a1"

// ---------------------------------------------------------------- telemetry (diagnostic, SYNTHETIC)
// Same rate / size as the production MicroPython bridge (dgmqtt 0.2.2: TEL_MS 400, ~438 B). 200 / 640 reproduces
// the 11-12 C2 / 11-13 E1 dgdiag condition, ~100 is the "small telemetry" candidate of the 11-22 report.
#define DGA_TEL_MS 200           // A-1 (11-23): 200 ms / 640 B. A1 baseline T3-T7 was 400 / 438
#define DGA_PAYLOAD_BYTES 640     // exact JSON length; padded with a "pad" field. 120 .. DGA_PAYLOAD_MAX
#define DGA_PAYLOAD_MAX 1024

// Publish mode
//   DGA_PUB_SYNC    : esp_mqtt_client_publish() called from the NET task (blocks that task, never the control
//                     task); the call time is measured - the closest equivalent of umqtt.simple publish().
//   DGA_PUB_ENQUEUE : esp_mqtt_client_enqueue(store=true); the esp-mqtt task sends it. Outbox capped by
//                     DGA_OUTBOX_LIMIT_BYTES; when full the NEW message is dropped (counted, "obfull").
#define DGA_PUB_SYNC 0
#define DGA_PUB_ENQUEUE 1
#define DGA_PUB_MODE DGA_PUB_SYNC
#define DGA_OUTBOX_LIMIT_BYTES (4 * DGA_PAYLOAD_MAX)

#define DGA_PUB_SLOW_MS 100       // a publish call longer than this is counted as "slow"

// ---------------------------------------------------------------- MQTT (esp-mqtt, built into arduino-esp32 3.x)
#define DGA_MQTT_KEEPALIVE_S 5          // same as dgmqtt KEEPALIVE_S
#define DGA_MQTT_NET_TIMEOUT_MS 2000    // esp-mqtt network.timeout_ms: upper bound of one socket operation
#define DGA_MQTT_RECONNECT_MS 3000      // same as dgmqtt RETRY_MS
#define DGA_MQTT_BUFFER 1536            // esp-mqtt in/out buffer; must hold topic + payload + header

// ---------------------------------------------------------------- Wi-Fi
#define DGA_WIFI_SLEEP_OFF 1            // 1 = WIFI_PS_NONE (as dgmqtt pm_none=True), 0 = driver default
#define DGA_WIFI_CONNECT_TIMEOUT_MS 15000
#define DGA_WIFI_BACKOFF_MIN_MS 3000
#define DGA_WIFI_BACKOFF_MAX_MS 30000

// ---------------------------------------------------------------- virtual control tick (NO servo, NO sensor)
#define DGA_TICK_MS 20
#define DGA_TICK_WORK_US 0              // busy work per tick to emulate sensor reads (MicroPython loop_once ~6 ms)
#define DGA_TICK_LATE_US 5000           // a tick starting more than this after its slot is a deadline miss
#define DGA_TICK_BIG_US 40000           // interval above this is a "big" gap (>= 2 periods)

// ---------------------------------------------------------------- tasks
#define DGA_CTRL_CORE 1
#define DGA_CTRL_PRIO 10                // above Arduino loopTask (1) and the net task
#define DGA_CTRL_STACK 3072
#define DGA_NET_CORE 0                  // same core as the Wi-Fi driver; the control task has core 1 alone
#define DGA_NET_PRIO 3
#define DGA_NET_STACK 6144
#define DGA_NET_STEP_MS 10

#define DGA_REPORT_MS 1000              // one "DGA t=..." status line per second on USB serial
#define DGA_SERIAL_BAUD 115200

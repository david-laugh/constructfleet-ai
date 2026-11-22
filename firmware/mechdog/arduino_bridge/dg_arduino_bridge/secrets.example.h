// Copy this file to secrets.h (same folder) and fill it in. secrets.h is git-ignored: NEVER commit it.
#pragma once

#define DGA_WIFI_SSID "your-ssid"
#define DGA_WIFI_PASSWORD "your-wifi-password"

// Broker. Choose ONE of the two setups and say which one in the test note.
//
// (a) Separate TEST broker (default, recommended): e.g. tools/mosquitto.test.conf on the PC, port 1885,
//     anonymous, never the team broker. Any topic works there.
//
// (b) The team robot-lan broker (infra/mqtt, port 1883 on the PC LAN IP), same as the 11-12 C2 / 11-13 E1 runs.
//     Its ACL lets the robot user (e.g. "mechdog-01") write ONLY dogistics/robots/<user>/telemetry|status|
//     command_result. A topic outside the ACL is silently dropped by mosquitto for QoS 0, i.e. publish() still
//     "succeeds" on the robot while nothing arrives - so with (b) use dogistics/robots/<user>/telemetry exactly as
//     dgdiag did, and stop every PC consumer of that topic (dashboard, localization, coordinator) for the run:
//     the payload is synthetic ("diag":1, "synthetic":true) and has none of the production telemetry fields.
#define DGA_MQTT_URI "mqtt://192.168.0.10:1885"
#define DGA_MQTT_USER ""             // "" = no username (test broker)
#define DGA_MQTT_PASSWORD ""
#define DGA_ROBOT_ID "mechdog-01"
#define DGA_TOPIC "dogistics/diag/arduino/mechdog-01/telemetry"

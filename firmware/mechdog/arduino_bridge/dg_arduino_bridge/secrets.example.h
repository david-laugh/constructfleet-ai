// Copy this file to secrets.h (same folder) and fill it in. secrets.h is git-ignored: NEVER commit it.
#pragma once

#define DGA_WIFI_SSID "your-ssid"
#define DGA_WIFI_PASSWORD "your-wifi-password"

// Broker (0.4.0-a4 = the OPERATIONAL contract: dogistics/robots/<DGA_ROBOT_ID>/{command,telemetry,status,
// command_result}). Two setups:
//
// (a) Separate TEST broker (first P0-P2 runs): tools/mosquitto.test.conf on the PC, port 1885, anonymous.
//     The PC tools then need --host <PC IP> --port 1885 (no ACL; any user / password is accepted).
//
// (b) The team robot-lan broker (infra/mqtt, PC LAN IP port 1883, authenticated). DGA_MQTT_USER must equal
//     DGA_ROBOT_ID (the ACL ties each robot user to its own topics) and the password is the "robot" entry of
//     services/localization/data/secrets/mqtt.json. `python -m localization.robot.arduino_setup secrets-h` writes
//     this file from data/secrets/wifi.json + mqtt.json without printing any secret.
#define DGA_MQTT_URI "mqtt://192.168.0.10:1885"
#define DGA_MQTT_USER ""             // "" = no username (test broker)
#define DGA_MQTT_PASSWORD ""
#define DGA_ROBOT_ID "mechdog-01"

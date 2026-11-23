// Command manager (A3): <prefix>/<robot_id>/command (QoS 1) -> validation (CmdCheck = dgmqtt rules) -> control task.
//
// Runs in the esp-mqtt task (MQTT_EVENT_DATA). It never touches the controller state:
//   * STOP / EMERGENCY_STOP: gait_stop_now() at once (gait task applies move(0,0) within DGA_GAIT_POLL_MS), then an
//     atomic flag the control task handles first thing in its next 20 ms tick; result "completed" right away.
//   * HEARTBEAT: atomic time stamp.  STATUS / TELEMETRY: flags for the NET task.  PING: result "completed"/"pong".
//   * FORWARD / BACKWARD / TURN_* / CALIBRATE / CLEAR_ESTOP: a fixed-size FreeRTOS queue to the control task, which
//     answers (accepted / rejected / completed) through the result queue.
// Results (command_result) are published by the NET task from a fixed-size queue; nothing is allocated per result.
// The session id (dgmqtt: passed by the PC at launch) is set over USB serial ("session <hex>") and kept in NVS.
#pragma once

#include <Arduino.h>

#include <atomic>

#include "dg_core.h"

struct NetResult {
  CoreResult r;
  bool with_action;  // motion ack / bridge reject carries "action" (dgmqtt)
};

enum class CtrlType : uint8_t { REQUEST, CLEAR_ESTOP };
struct CtrlMsg {
  CtrlType type;
  CoreRequest req;  // CLEAR_ESTOP: cid / seq only
};

struct CmdFlags {
  std::atomic<uint32_t> stop_req{0}, estop_req{0};  // counters; the control task handles each change
  std::atomic<bool> stop_inflight{false};           // set before gait_stop_now(); control clears after core.stop()
  std::atomic<uint32_t> hb_ms{0}, hb_n{0};
  std::atomic<bool> status_req{false}, tel_req{false};
  std::atomic<uint32_t> link_lost{0};               // MQTT disconnect events (-> e-stop latch "link_lost")
  std::atomic<uint32_t> rx{0}, bad{0}, dup{0}, stale{0}, retained{0};
};
extern CmdFlags g_cmd;

void cmd_begin(const char *boot_id);                         // loads the session from NVS, creates the queues
void cmd_on_message(const char *data, int len, bool retain); // esp-mqtt task
bool cmd_set_session(const char *s);                         // serial (NET task); validated, persisted
void cmd_session(char *out, size_t n);
bool cmd_pop_request(CtrlMsg &m);                            // control task, never blocks
void cmd_push_result(const NetResult &r);                    // any task, never blocks (full -> counted, dropped)
bool cmd_pop_result(NetResult &r);                           // NET task
uint32_t cmd_results_dropped();

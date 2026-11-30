// CmdCheck: the validation order of dgmqtt 0.2.2 _on_msg(), as PURE logic (no Arduino, no I/O) so the on-board
// selftest can exercise it. dg_cmd.cpp parses the JSON and acts on the verdict.
//
//   1. STOP / EMERGENCY_STOP: always executed, any session, no dedup                      -> STOP_PATH
//   2. session_id != robot session or boot_id != this boot                               -> REJECT_SESSION
//   3. HEARTBEAT (after the session check, never deduplicated)                           -> HEARTBEAT
//   4. command_id among the last DGA_SEEN_MAX ids                                        -> DROP_DUP (no result)
//   5. motion only (FORWARD BACKWARD TURN_LEFT TURN_RIGHT):
//        robot_t_ms missing, age > ttl_ms or age < -100 ms                               -> REJECT_STALE
//        sequence missing or <= the last accepted motion sequence (never reset)          -> REJECT_OLD_SEQ
//   otherwise                                                                            -> PASS
#pragma once

#include <stdint.h>

enum class Act : uint8_t {
  UNKNOWN, STOP, ESTOP, HEARTBEAT, FORWARD, BACKWARD, TURN_LEFT, TURN_RIGHT, CLEAR_ESTOP, CALIBRATE, STATUS,
  TELEMETRY, PING, GAIT_ON, POSTURE
};
Act act_parse(const char *upper);  // exact dgmqtt names; EMERGENCY_STOP -> ESTOP
bool act_is_motion(Act a);

enum class Verdict : uint8_t { STOP_PATH, REJECT_SESSION, HEARTBEAT, DROP_DUP, REJECT_STALE, REJECT_OLD_SEQ, PASS };

struct CmdIn {
  const char *cid;
  Act act;
  const char *session;  // nullptr = missing
  const char *boot;     // nullptr = missing
  bool has_seq;
  int64_t seq;
  bool has_rt;
  int64_t robot_t_ms;
  int64_t ttl_ms;       // DGA_TTL_DEFAULT_MS when missing
};

class CmdCheck {
 public:
  static const int SEEN = 8;
  void set_identity(const char *session, const char *boot);  // session "" = none set: every non-STOP is rejected
  Verdict check(const CmdIn &c, uint32_t now_ms);
  uint32_t bad = 0, dup = 0, stale = 0;
  int64_t last_seq = -1;

 private:
  char session_[24] = {0};
  char boot_[8] = {0};
  char seen_[SEEN][48] = {{0}};
  int seen_n_ = 0, seen_i_ = 0;
};

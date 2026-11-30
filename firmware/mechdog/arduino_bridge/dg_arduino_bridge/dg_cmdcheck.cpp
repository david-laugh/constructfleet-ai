#include "dg_cmdcheck.h"

#include <string.h>

Act act_parse(const char *a) {
  static const struct {
    const char *n;
    Act a;
  } T[] = {{"STOP", Act::STOP},           {"EMERGENCY_STOP", Act::ESTOP}, {"HEARTBEAT", Act::HEARTBEAT},
           {"FORWARD", Act::FORWARD},     {"BACKWARD", Act::BACKWARD},    {"TURN_LEFT", Act::TURN_LEFT},
           {"TURN_RIGHT", Act::TURN_RIGHT}, {"CLEAR_ESTOP", Act::CLEAR_ESTOP}, {"CALIBRATE", Act::CALIBRATE},
           {"STATUS", Act::STATUS},       {"TELEMETRY", Act::TELEMETRY},  {"PING", Act::PING},
           {"GAIT_ON", Act::GAIT_ON},
           {"SET_POSTURE", Act::POSTURE}};
  for (auto &t : T)
    if (!strcmp(a, t.n)) return t.a;
  return Act::UNKNOWN;
}

bool act_is_motion(Act a) {
  return a == Act::FORWARD || a == Act::BACKWARD || a == Act::TURN_LEFT || a == Act::TURN_RIGHT;
}

void CmdCheck::set_identity(const char *session, const char *boot) {
  strncpy(session_, session ? session : "", sizeof(session_) - 1);
  session_[sizeof(session_) - 1] = 0;
  strncpy(boot_, boot ? boot : "", sizeof(boot_) - 1);
  boot_[sizeof(boot_) - 1] = 0;
}

Verdict CmdCheck::check(const CmdIn &c, uint32_t now) {
  if (c.act == Act::STOP || c.act == Act::ESTOP) return Verdict::STOP_PATH;
  if (!session_[0] || !c.session || strcmp(c.session, session_) || !c.boot || strcmp(c.boot, boot_)) {
    bad++;
    return Verdict::REJECT_SESSION;
  }
  if (c.act == Act::HEARTBEAT) return Verdict::HEARTBEAT;
  for (int i = 0; i < seen_n_; i++)
    if (!strcmp(seen_[i], c.cid)) {
      dup++;
      return Verdict::DROP_DUP;
    }
  strncpy(seen_[seen_i_], c.cid, sizeof(seen_[0]) - 1);
  seen_[seen_i_][sizeof(seen_[0]) - 1] = 0;
  seen_i_ = (seen_i_ + 1) % SEEN;
  if (seen_n_ < SEEN) seen_n_++;
  if (act_is_motion(c.act)) {
    if (!c.has_rt) {
      stale++;
      return Verdict::REJECT_STALE;
    }
    int32_t age = (int32_t)(now - (uint32_t)c.robot_t_ms);  // the PC echoes the newest telemetry t_ms
    if (age > c.ttl_ms || age < -100) {
      stale++;
      return Verdict::REJECT_STALE;
    }
    if (!c.has_seq || c.seq <= last_seq) return Verdict::REJECT_OLD_SEQ;
    last_seq = c.seq;
  }
  return Verdict::PASS;
}

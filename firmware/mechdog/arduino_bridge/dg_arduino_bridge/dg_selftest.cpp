#include "dg_selftest.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "cJSON.h"
#include "dg_cmdcheck.h"
#include "dg_core.h"
#include "dg_net.h"

namespace {

struct Rec {
  int moves = 0, step = 0, turn = 0;
  CoreResult res[12];
  int nres = 0;
};

void rmove(void *c, int s, int t) {
  Rec *r = (Rec *)c;
  r->moves++;
  r->step = s;
  r->turn = t;
}

void rres(void *c, const CoreResult &o) {
  Rec *r = (Rec *)c;
  if (r->nres < 12) r->res[r->nres++] = o;
}

float raw_for(float cm) { return 0.9438f * cm + 5.21f; }  // inverse of the dgbridge calibration

struct Sim {
  CoreCfg cfg;
  Rec rec;
  RobotCore core;
  CoreSensors s;
  uint32_t now = 1000;
  bool hb_on = true;
  float yaw_rate = 0.0f;  // deg per tick while moving (simulated turn)
  float cm = -1.0f;       // >= 0: a sonar sample every 100 ms with this calibrated distance
  uint32_t t_son = 0;

  Sim() : core(cfg, rmove, rres, &rec) {}

  void sonar_now(float c) {
    s.son_n++;
    s.son_t_ms = now;
    s.son_raw = c >= 0 ? raw_for(c) : 0.0f;  // raw 0 = no echo (outside 3..400)
    t_son = now;
  }
  void run(uint32_t ms) {
    for (uint32_t k = 0; k < ms; k += 20) {
      now += 20;
      if (core.sensors_active()) {
        s.gz_sum += 0.5;  // constant gyro offset 0.5 dps (the calibration must find it)
        s.gz_n++;
        if (core.mode() == Mode::TURN || core.mode() == Mode::FORWARD) s.yaw_deg += yaw_rate;
      }
      if (cm >= 0 && now - t_son >= 100) sonar_now(cm);
      if (hb_on) core.hb(now);
      core.tick(now, s);
    }
  }
  void calibrate() {
    s.imu_present = true;
    core.start(now, 1500);
    run(1600);
  }
  CoreRequest req(Kind k, int step, int ms, float deg, const char *cid, int32_t seq) {
    CoreRequest r{};
    r.kind = k;
    strncpy(r.cid, cid, sizeof(r.cid) - 1);
    strncpy(r.action, k == Kind::FORWARD ? "FORWARD" : k == Kind::BACKWARD ? "BACKWARD" : "TURN_LEFT",
            sizeof(r.action) - 1);
    r.seq = seq;
    r.step_mm = step;
    r.ms = ms;
    r.deg = deg;
    return r;
  }
  const CoreResult *last() const { return rec.nres ? &rec.res[rec.nres - 1] : nullptr; }
  const CoreResult *find(const char *status) const {
    for (int i = rec.nres - 1; i >= 0; i--)
      if (!strcmp(rec.res[i].status, status)) return &rec.res[i];
    return nullptr;
  }
};

int g_pass = 0, g_fail = 0;

void check(const char *name, bool ok, const char *detail = "") {
  Serial.printf("DGA ST %s %s %s\n", name, ok ? "PASS" : "FAIL", detail);
  (ok ? g_pass : g_fail)++;
}

bool is(const CoreResult *r, const char *status, const char *reason) {
  return r && !strcmp(r->status, status) && ((!reason && !r->reason) || (reason && r->reason && !strcmp(r->reason, reason)));
}

void detail(char *d, size_t n, const CoreResult *r) {
  snprintf(d, n, "status=%s reason=%s run_ms=%lu", r ? r->status : "-", r && r->reason ? r->reason : "-",
           r ? (unsigned long)r->run_ms : 0ul);
}

void core_cases() {
  char d[96];
  {  // 1. no motion before the startup calibration
    Sim m;
    m.s.imu_present = true;
    m.core.request(m.now, m.req(Kind::FORWARD, 50, 1000, 0, "c1", 1), m.s);
    detail(d, sizeof d, m.last());
    check("not_calibrated", is(m.last(), "rejected", "not_calibrated"), d);
  }
  {  // 2. calibration averages the gyro samples of its window
    Sim m;
    m.calibrate();
    snprintf(d, sizeof d, "ready=%d bias=%.3f", (int)m.core.ready(), (double)m.core.bias());
    check("calib_bias", m.core.ready() && fabsf(m.core.bias() - 0.5f) < 0.01f, d);
  }
  {  // 3. forward, free space: accepted after a fresh sonar sample, walks plan_ms, completed "done"
    Sim m;
    m.calibrate();
    m.cm = 60;
    m.run(200);
    int n0 = m.rec.nres;
    m.core.request(m.now, m.req(Kind::FORWARD, 50, 1000, 0, "c3", 3), m.s);
    bool waited = m.rec.nres == n0;  // no answer before a fresh sample
    m.run(2000);
    const CoreResult *f = m.find("completed");
    detail(d, sizeof d, f);
    check("fwd_done", waited && m.find("accepted") && is(f, "completed", "done") && f->run_ms >= 1000 &&
                          f->run_ms <= 1040 && m.rec.step == 0 && m.rec.turn == 0, d);
  }
  {  // 4. forward, obstacle at 25 cm: budget (25-1.5-15)/15 s = 566 ms < plan -> stopped "budget"
    Sim m;
    m.calibrate();
    m.cm = 25;
    m.run(200);
    m.core.request(m.now, m.req(Kind::FORWARD, 50, 1000, 0, "c4", 4), m.s);
    m.run(2000);
    const CoreResult *f = m.find("stopped");
    detail(d, sizeof d, f);
    check("fwd_budget", is(f, "stopped", "budget") && f->run_ms >= 560 && f->run_ms <= 600, d);
  }
  {  // 5. forward refused at the stop line
    Sim m;
    m.calibrate();
    m.cm = 16;
    m.run(200);
    m.core.request(m.now, m.req(Kind::FORWARD, 50, 1000, 0, "c5", 5), m.s);
    m.run(200);
    detail(d, sizeof d, m.last());
    check("fwd_obstacle", is(m.last(), "rejected", "obstacle") && m.rec.step == 0, d);
  }
  {  // 6. no fresh sonar sample -> refused, never treated as free space
    Sim m;
    m.calibrate();
    m.core.request(m.now, m.req(Kind::FORWARD, 50, 1000, 0, "c6", 6), m.s);
    m.run(400);
    detail(d, sizeof d, m.last());
    check("fwd_sonar_invalid", is(m.last(), "rejected", "sonar_invalid"), d);
  }
  {  // 7. heartbeat lost while walking -> stopped "link_timeout" (no latch, as dgbridge)
    Sim m;
    m.calibrate();
    m.cm = 60;
    m.run(200);
    m.core.request(m.now, m.req(Kind::FORWARD, 50, 3000, 0, "c7", 7), m.s);
    m.run(200);
    m.hb_on = false;
    m.run(2600);
    const CoreResult *f = m.find("stopped");
    detail(d, sizeof d, f);
    check("fwd_link_timeout", is(f, "stopped", "link_timeout") && !m.core.estop_latched() && m.rec.step == 0, d);
  }
  {  // 8. STOP while walking
    Sim m;
    m.calibrate();
    m.cm = 60;
    m.run(200);
    m.core.request(m.now, m.req(Kind::FORWARD, 50, 3000, 0, "c8", 8), m.s);
    m.run(400);
    bool walking = m.core.mode() == Mode::FORWARD && m.rec.step == 50;
    m.core.stop(m.now);
    bool zero = m.rec.step == 0 && m.rec.turn == 0;
    m.run(800);
    detail(d, sizeof d, m.find("stopped"));
    check("fwd_stop", walking && zero && is(m.find("stopped"), "stopped", "stop"), d);
  }
  {  // 9. e-stop latch blocks motion until CLEAR_ESTOP
    Sim m;
    m.calibrate();
    m.cm = 60;
    m.run(200);
    m.core.estop(m.now, Estop::OPERATOR);
    m.core.request(m.now, m.req(Kind::FORWARD, 50, 1000, 0, "c9", 9), m.s);
    bool rej = is(m.last(), "rejected", "estop_latched");
    bool cleared = m.core.clear_estop();
    m.core.request(m.now, m.req(Kind::FORWARD, 50, 1000, 0, "c9b", 10), m.s);
    m.run(200);
    snprintf(d, sizeof d, "rej=%d cleared=%d", (int)rej, (int)cleared);
    check("estop_latch", rej && cleared && m.find("accepted"), d);
  }
  {  // 10. link_lost does not replace an operator latch
    Sim m;
    m.calibrate();
    m.core.estop(m.now, Estop::OPERATOR);
    m.core.estop(m.now, Estop::LINK_LOST);
    check("estop_reason_kept", m.core.estop_reason() == Estop::OPERATOR);
  }
  {  // 11. turn ends at target - lead; a close reading never latches (near lock removed 11-24)
    Sim m;
    m.calibrate();
    m.cm = 20;  // close reading: no latch any more
    m.run(200);
    m.cm = -1;
    m.yaw_rate = 1.0f;
    m.core.request(m.now, m.req(Kind::TURN, 0, 0, 90.0f, "c11", 11), m.s);
    m.run(100);
    bool cmd = m.rec.turn == 30;
    m.run(3000);
    const CoreResult *f = m.find("completed");
    snprintf(d, sizeof d, "status=%s reason=%s yaw=%.1f near=%d", f ? f->status : "-", f && f->reason ? f->reason : "-",
             f ? (double)f->yaw_deg : 0.0, (int)m.core.near_lock());
    check("turn_target", cmd && is(f, "completed", "target") && f->yaw_deg >= 88.0f && !m.core.near_lock(), d);
  }
  {  // 12. turn time limit 9 s
    Sim m;
    m.calibrate();
    m.core.request(m.now, m.req(Kind::TURN, 0, 0, -30.0f, "c12", 12), m.s);
    m.run(10000);
    const CoreResult *f = m.find("stopped");
    detail(d, sizeof d, f);
    check("turn_timeout", is(f, "stopped", "timeout") && m.rec.turn == 0, d);
  }
  {  // 13. limits (dgbridge CFG): backward <= 1000 ms, step 10..80, turn 1..90 deg
    Sim m;
    m.calibrate();
    m.core.request(m.now, m.req(Kind::BACKWARD, 50, 1500, 0, "c13", 13), m.s);
    bool a = is(m.last(), "rejected", "ms_out_of_range");
    m.core.request(m.now, m.req(Kind::BACKWARD, 5, 500, 0, "c13b", 14), m.s);
    bool b = is(m.last(), "rejected", "step_out_of_range");
    m.core.request(m.now, m.req(Kind::TURN, 0, 0, 120.0f, "c13c", 15), m.s);
    bool c = is(m.last(), "rejected", "angle_out_of_range");
    m.core.request(m.now, m.req(Kind::FORWARD, 50, 3500, 0, "c13d", 16), m.s);
    bool e = is(m.last(), "rejected", "ms_out_of_range");
    snprintf(d, sizeof d, "back_ms=%d step=%d angle=%d fwd_ms=%d", a, b, c, e);
    check("limits", a && b && c && e, d);
  }
  {  // 14. heading hold: yaw drifts +5 deg -> turn = -2.0 * 5 = -10
    Sim m;
    m.calibrate();
    m.cm = 60;
    m.run(200);
    m.core.request(m.now, m.req(Kind::FORWARD, 50, 3000, 0, "c14", 17), m.s);
    m.run(300);  // fresh sample (<= 100 ms) + start
    m.s.yaw_deg += 5.0f;
    m.run(100);
    snprintf(d, sizeof d, "step=%d turn=%d", m.rec.step, m.rec.turn);
    check("heading_hold", m.rec.step == 50 && m.rec.turn == -10, d);
  }
  {  // 15. distance grows while walking: no "sonar_suspect" any more (check removed 11-24), the walk completes
    Sim m;
    m.calibrate();
    m.cm = 40;
    m.run(200);
    m.core.request(m.now, m.req(Kind::FORWARD, 50, 1000, 0, "c15", 18), m.s);
    m.run(300);
    m.cm = 140;
    m.run(1500);
    const CoreResult *f = m.find("completed");
    detail(d, sizeof d, f);
    check("jump_ignored", is(f, "completed", "done") && !m.find("stopped"), d);
  }
  {  // 16. a second request while one is pending / running -> busy
    Sim m;
    m.calibrate();
    m.cm = 60;
    m.run(200);
    m.core.request(m.now, m.req(Kind::FORWARD, 50, 1000, 0, "c16", 19), m.s);
    m.core.request(m.now, m.req(Kind::TURN, 0, 0, 30.0f, "c16b", 20), m.s);
    detail(d, sizeof d, m.last());
    check("busy", is(m.last(), "rejected", "busy"), d);
  }
}

CmdIn cmd(const char *cid, Act a, const char *sess, const char *boot, bool has_seq, int64_t seq, bool has_rt,
          int64_t rt) {
  CmdIn c{};
  c.cid = cid;
  c.act = a;
  c.session = sess;
  c.boot = boot;
  c.has_seq = has_seq;
  c.seq = seq;
  c.has_rt = has_rt;
  c.robot_t_ms = rt;
  c.ttl_ms = 1000;
  return c;
}

void cmd_cases() {
  const uint32_t now = 50000;
  {
    CmdCheck k;
    k.set_identity("", "b00001");
    check("cmd_no_session", k.check(cmd("x1", Act::PING, "", "b00001", false, 0, false, 0), now) ==
                                Verdict::REJECT_SESSION);
  }
  CmdCheck k;
  k.set_identity("abc123", "b00001");
  check("cmd_wrong_session",
        k.check(cmd("x2", Act::FORWARD, "zzz", "b00001", true, 1, true, now), now) == Verdict::REJECT_SESSION);
  check("cmd_wrong_boot",
        k.check(cmd("x3", Act::FORWARD, "abc123", "b99999", true, 1, true, now), now) == Verdict::REJECT_SESSION);
  check("cmd_stop_any_session",
        k.check(cmd("x4", Act::ESTOP, nullptr, nullptr, false, 0, false, 0), now) == Verdict::STOP_PATH);
  check("cmd_pass", k.check(cmd("x5", Act::FORWARD, "abc123", "b00001", true, 10, true, now - 50), now) ==
                        Verdict::PASS);
  check("cmd_dup", k.check(cmd("x5", Act::FORWARD, "abc123", "b00001", true, 11, true, now - 50), now) ==
                       Verdict::DROP_DUP);
  check("cmd_old_seq", k.check(cmd("x6", Act::FORWARD, "abc123", "b00001", true, 10, true, now - 50), now) ==
                           Verdict::REJECT_OLD_SEQ);
  check("cmd_stale_old", k.check(cmd("x7", Act::TURN_LEFT, "abc123", "b00001", true, 12, true, now - 1500), now) ==
                             Verdict::REJECT_STALE);
  check("cmd_stale_future", k.check(cmd("x8", Act::TURN_LEFT, "abc123", "b00001", true, 12, true, now + 500), now) ==
                                Verdict::REJECT_STALE);
  check("cmd_no_robot_t", k.check(cmd("x9", Act::BACKWARD, "abc123", "b00001", true, 12, false, 0), now) ==
                              Verdict::REJECT_STALE);
  bool hb1 = k.check(cmd("h1", Act::HEARTBEAT, "abc123", "b00001", false, 0, false, 0), now) == Verdict::HEARTBEAT;
  bool hb2 = k.check(cmd("h1", Act::HEARTBEAT, "abc123", "b00001", false, 0, false, 0), now) == Verdict::HEARTBEAT;
  check("cmd_heartbeat_not_dedup", hb1 && hb2);
  check("cmd_status_no_seq", k.check(cmd("x10", Act::STATUS, "abc123", "b00001", false, 0, false, 0), now) ==
                                 Verdict::PASS);
  check("act_names", act_parse("EMERGENCY_STOP") == Act::ESTOP && act_parse("TURN_RIGHT") == Act::TURN_RIGHT &&
                         act_parse("move") == Act::UNKNOWN);
}

bool has_keys(const char *json, const char *const *keys, int n, char *miss, size_t mn) {
  cJSON *o = cJSON_Parse(json);
  if (!o) {
    snprintf(miss, mn, "invalid_json");
    return false;
  }
  bool ok = true;
  miss[0] = 0;
  for (int i = 0; i < n; i++)
    if (!cJSON_HasObjectItem(o, keys[i])) {
      ok = false;
      snprintf(miss, mn, "missing=%s", keys[i]);
      break;
    }
  cJSON_Delete(o);
  return ok;
}

void json_cases() {
  static char buf[1100];
  char miss[48];
  CtrlSnap c{};
  c.mode = Mode::FORWARD;
  strcpy(c.action, "FORWARD");
  c.sonar_ok = c.raw_ok = c.angle_ok = c.imu_present = true;
  c.sonar_cm = 42.0f;
  c.sonar_raw = 44.85f;
  NetInfo ni{"mechdog-01", "abc123", "0.4.0-a4", "dry", "refused_no_offsets", 4294967295u, 4294967295u, -99, 4294967295u, 4294967295u,
             4294967295u, 4294967295u, 4294967295u, 4294967295u, 4294967295u,
             9999};   // battery_mv: widest value the builder can get (dg_battery clamps to 4 digits)
  int n = build_telemetry(buf, sizeof buf, ni, c);
  // the keys MechDogMqttLink.get_status() reads with [] (mqtt_link.py) + boot_id / t_ms echoed in every command
  static const char *const TK[] = {"state", "estop", "near_lock", "link_ok", "yaw_deg", "sonar_raw", "sonar_valid",
                                   "sonar_cm", "battery_mv", "t_ms", "boot_id", "ready", "gyro_z_dps", "gait", "gait_state"};
  bool ok = n > 0 && has_keys(buf, TK, sizeof TK / sizeof TK[0], miss, sizeof miss);
  char d[64];
  snprintf(d, sizeof d, "len=%d %s", n, miss);
  check("json_telemetry", ok, d);
  NetResult r{};
  strcpy(r.r.cid, "c-abc123-1-1");
  strcpy(r.r.action, "TURN_RIGHT");
  r.r.seq = 123456789;
  r.r.kind = Kind::TURN;
  r.r.status = "stopped";
  r.r.reason = "timeout";
  r.r.final_ = true;
  r.r.budget_ms = -1;
  n = build_result(buf, sizeof buf, "mechdog-01", "abc123", 1234, r);
  static const char *const RK[] = {"robot_id", "command_id", "sequence", "status", "reason", "boot_id", "t_ms",
                                   "action", "run_ms", "plan_ms", "yaw_deg", "sonar_cm_before", "sonar_cm_after",
                                   "budget_ms"};
  ok = n > 0 && has_keys(buf, RK, sizeof RK / sizeof RK[0], miss, sizeof miss);
  snprintf(d, sizeof d, "len=%d %s", n, miss);
  check("json_result_final", ok, d);
}

}  // namespace

int selftest_run() {
  g_pass = g_fail = 0;
  uint32_t t0 = millis();
  Serial.printf("DGA ST start t=%lu (logic only: separate RobotCore, simulated sensors, NO servo)\n",
                (unsigned long)t0);
  core_cases();
  cmd_cases();
  json_cases();
  Serial.printf("DGA ST done pass=%d fail=%d ms=%lu\n", g_pass, g_fail, (unsigned long)(millis() - t0));
  return g_fail;
}

// RobotCore: the dgbridge.py 0.4.0 control state machine, ported 1:1 to C++ (A4).
//
// PURE logic: no Arduino, no FreeRTOS, no I/O. Time, sensor values and the gait output are injected, so the same
// class runs (a) in the control task against the real sensors / gait and (b) in the on-board `selftest` with
// scripted inputs and a recording gait (no servo). Only the control task calls the real instance.
//
// Reference: firmware/mechdog/dogistics_bridge/dgbridge.py (VERSION 0.4.0+idle2). Every rule below names the
// dgbridge function it comes from. Differences (all deliberate) are listed in README "A4 differences".
#pragma once

#include <stdint.h>

struct CoreCfg {  // dgbridge.CFG defaults
  uint32_t hb_timeout_ms = 1500;
  uint32_t max_move_ms = 3000;
  uint32_t max_turn_ms = 9000;
  uint32_t max_back_ms = 1000;
  float max_turn_deg = 90.0f;
  int step_min_mm = 10;
  int step_max_mm = 80;
  int turn_cmd = 30;
  float turn_lead_deg = 2.0f;
  uint32_t settle_ms = 600;
  bool hold = true;
  float hold_kp = 2.0f;
  int hold_max = 15;
  uint32_t ctrl_ms = 60;
  uint32_t sonar_stale_ms = 400;
  float sonar_raw_min = 3.0f;
  float sonar_raw_max = 400.0f;
  float sonar_a = 0.9438f;  // sensor = a * true + b (mechdog-01, 2026-11-11)
  float sonar_b = 5.21f;
  float stop_cm = 15.0f;
  float margin_cm = 1.5f;
  float v_max_cm_s = 15.0f;
  // 11-24: dgbridge near lock (near_cm 30 / near_clear_deg 60) and jump check (jump_cm 10, "sonar_suspect" while
  // walking) REMOVED - they stopped / refused forwards on suspicion only; telemetry near_lock stays 0.
  uint32_t fresh_sonar_ms = 300;  // A4: forward is judged on a sonar sample newer than the request (dgbridge read it
                                  // synchronously); no such sample within this time -> rejected "sonar_invalid"
};

enum class Mode : uint8_t { IDLE, CHECK, FORWARD, TURN, BACKWARD, CALIB, SETTLE };
enum class Kind : uint8_t { NONE, FORWARD, TURN, BACKWARD, CALIB };
enum class Estop : uint8_t { NONE, OPERATOR, LINK_LOST, LOOP_ERROR };

const char *mode_name(Mode m);   // dgbridge mode strings: idle forward turn backward calib settle ("check" -> idle)
const char *kind_name(Kind k);   // forward turn backward calib
const char *estop_name(Estop e); // operator link_lost loop_error (NONE -> nullptr)

// Newest sensor values, written by the sensor task (or a test). Counters only grow.
struct CoreSensors {
  bool imu_present = false;
  float yaw_deg = 0.0f;        // integrated (gz - bias) while integration is on, + = left (sensor task)
  float gz_dps = 0.0f;         // raw gyro z of the newest sample
  double gz_sum = 0.0;         // cumulative raw gz over all gyro samples (gyro bias calibration)
  uint32_t gz_n = 0;           // number of gyro samples in gz_sum
  bool angle_ok = false;
  float roll_deg = 0.0f, pitch_deg = 0.0f;
  uint32_t son_n = 0;          // sonar samples (good reads) since boot
  uint32_t son_t_ms = 0;       // time of the newest sonar sample
  float son_raw = 0.0f;        // newest raw sonar value (factory formula, cm)
  uint32_t son_err = 0, imu_err = 0;
};

// What the robot did with a request or a finished motion (-> command_result)
struct CoreResult {
  char cid[48];          // command_id ("" for internal results)
  char action[16];       // wire action (FORWARD, TURN_LEFT, ...) as received
  int32_t seq;           // command sequence (-1 = none)
  Kind kind;
  const char *status;    // accepted rejected completed stopped
  const char *reason;    // static string or nullptr
  bool final_;           // true: final motion result (has the fields below)
  uint32_t run_ms, plan_ms;
  float yaw_deg;
  bool cm0_ok, cm1_ok;
  float cm0, cm1;
  int32_t budget_ms;     // -1 = null
  float bias;            // CALIB only
  uint32_t calib_n;
};

struct CoreRequest {
  Kind kind;
  char cid[48];
  char action[16];
  int32_t seq;
  int step_mm;           // FORWARD / BACKWARD
  int ms;                // FORWARD / BACKWARD / CALIB
  float deg;             // TURN (+ = left)
};

class RobotCore {
 public:
  using MoveFn = void (*)(void *ctx, int step, int turn);
  using ResultFn = void (*)(void *ctx, const CoreResult &r);

  RobotCore(const CoreCfg &cfg, MoveFn move, ResultFn result, void *ctx);

  // dgbridge.start(): queues the startup gyro calibration (robot must stand still). No motion.
  void start(uint32_t now, uint32_t calib_ms = 1500);
  // One 20 ms cycle (dgbridge.loop_once). `s` = newest sensor values.
  void tick(uint32_t now, const CoreSensors &s);
  // Requests (dgbridge.forward / turn / backward / calib / clear_estop). The answer is delivered through ResultFn,
  // immediately or (forward: after a fresh sonar sample) within fresh_sonar_ms.
  void request(uint32_t now, const CoreRequest &r, const CoreSensors &s);
  bool clear_estop();             // only in idle; clears the e-stop latch AND the near lock
  void stop(uint32_t now);        // dgbridge.stop(): pending dropped, move(0,0), running motion -> "stop"
  void estop(uint32_t now, Estop why);  // latch (first reason kept) + stop
  void hb(uint32_t now) { hb_ = now; hb_set_ = true; }

  // state for telemetry / status
  Mode mode() const { return mode_; }
  Kind kind() const { return kind_; }
  bool ready() const { return ready_; }
  bool estop_latched() const { return estop_ != Estop::NONE; }
  Estop estop_reason() const { return estop_; }
  bool near_lock() const { return near_; }
  bool link_ok() const { return link_ok_; }
  bool sonar_ok(uint32_t now) const;
  float sonar_cm() const { return sonar_cm_; }
  bool sonar_raw_ok() const { return raw_seen_; }
  float sonar_raw() const { return sonar_raw_; }
  float yaw() const { return yaw_; }
  float bias() const { return bias_; }
  bool sensors_active() const;    // fast sensor rates + yaw integration wanted (dgbridge "active")
  int32_t seq() const { return seq_; }
  const char *action() const { return action_; }  // wire action of the running command ("" when idle)
  int cur_step() const { return step_; }
  int cur_turn() const { return turn_; }

 private:
  void sonar_sample(uint32_t now, float raw);
  bool sonar_ok_at(uint32_t now) const;
  float sonar_true(float raw) const { return (raw - cfg_.sonar_b) / cfg_.sonar_a; }
  int32_t budget_ms(float cm) const;
  const char *forward_block(uint32_t now) const;
  void start_pending(uint32_t now, const CoreSensors &s);
  void finish(uint32_t now, const char *reason);
  void report(uint32_t now);
  void reply(const CoreRequest &r, const char *status, const char *reason);
  void reject(const CoreRequest &r, const char *reason) { reply(r, "rejected", reason); }
  const char *can_move() const;
  void move(int step, int turn);

  CoreCfg cfg_;
  MoveFn move_fn_;
  ResultFn result_fn_;
  void *ctx_;

  bool ready_ = false;
  Mode mode_ = Mode::IDLE;
  Estop estop_ = Estop::NONE;
  bool has_pending_ = false;
  CoreRequest pending_{};
  CoreRequest check_{};          // forward request waiting for a fresh sonar sample (mode CHECK)
  uint32_t check_t_ = 0;
  // running command
  Kind kind_ = Kind::NONE;
  char cid_[48] = {0};
  char action_[16] = {0};
  int32_t seq_ = -1;
  uint32_t t0_ = 0, t_stop_ = 0, t_end_ = 0, plan_ms_ = 0;
  int step_ = 0, turn_ = 0;
  float target_ = 0.0f, y0_ = 0.0f;
  const char *reason_ = nullptr;
  bool cm0_ok_ = false;
  float cm0_ = 0.0f;
  int32_t budget_ = -1;
  // sensors as seen by the core
  float yaw_ = 0.0f, bias_ = 0.0f, gz_ = 0.0f;
  uint32_t son_seen_ = 0;
  bool raw_seen_ = false;
  float sonar_raw_ = 0.0f, sonar_cm_ = 0.0f;
  bool sonar_valid_ = false;
  uint32_t sonar_t_ = 0;
  bool near_ = false;
  // forward walk
  float wbuf_[3] = {0, 0, 0};
  int wbuf_n_ = 0;
  float wmed_ = 0.0f, wmin_ = 0.0f;
  uint32_t t_wmin_ = 0, t_ctrl_ = 0;
  // calibration
  double calib_sum0_ = 0.0;
  uint32_t calib_n0_ = 0;
  // heartbeat
  uint32_t hb_ = 0;
  bool hb_set_ = false, link_ok_ = false;
  bool imu_present_ = false;
};

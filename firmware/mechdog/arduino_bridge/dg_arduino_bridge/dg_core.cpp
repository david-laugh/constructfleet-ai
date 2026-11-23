#include "dg_core.h"

#include <math.h>
#include <string.h>

static inline bool reached(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }

const char *mode_name(Mode m) {
  switch (m) {
    case Mode::FORWARD: return "forward";
    case Mode::TURN: return "turn";
    case Mode::BACKWARD: return "backward";
    case Mode::CALIB: return "calib";
    case Mode::SETTLE: return "settle";
    default: return "idle";  // IDLE and CHECK (a forward request waiting for a fresh sonar sample)
  }
}

const char *kind_name(Kind k) {
  switch (k) {
    case Kind::FORWARD: return "forward";
    case Kind::TURN: return "turn";
    case Kind::BACKWARD: return "backward";
    case Kind::CALIB: return "calib";
    default: return nullptr;
  }
}

const char *estop_name(Estop e) {
  switch (e) {
    case Estop::OPERATOR: return "operator";
    case Estop::LINK_LOST: return "link_lost";
    case Estop::LOOP_ERROR: return "loop_error";
    default: return nullptr;
  }
}

RobotCore::RobotCore(const CoreCfg &cfg, MoveFn move, ResultFn result, void *ctx)
    : cfg_(cfg), move_fn_(move), result_fn_(result), ctx_(ctx) {}

void RobotCore::move(int step, int turn) { move_fn_(ctx_, step, turn); }

void RobotCore::start(uint32_t now, uint32_t calib_ms) {  // dgbridge.start
  move(0, 0);
  CoreRequest r{};
  r.kind = Kind::CALIB;
  r.seq = -1;
  r.ms = (int)calib_ms;
  pending_ = r;
  has_pending_ = true;
  (void)now;
}

bool RobotCore::sensors_active() const {  // dgbridge loop_once: active = mode != idle or pending
  return mode_ != Mode::IDLE || has_pending_;
}

// ------------------------------------------------------------------ sonar (dgbridge._read_sonar / _sonar_ok)
void RobotCore::sonar_sample(uint32_t t, float raw) {
  raw_seen_ = true;
  sonar_raw_ = raw;
  if (raw >= cfg_.sonar_raw_min && raw <= cfg_.sonar_raw_max) {
    float cm = sonar_true(raw);
    sonar_cm_ = cm;
    sonar_valid_ = true;
    sonar_t_ = t;
    if (cm < cfg_.near_cm) near_ = true;
    if (mode_ == Mode::FORWARD) {
      if (wbuf_n_ == 3) {
        wbuf_[0] = wbuf_[1];
        wbuf_[1] = wbuf_[2];
        wbuf_n_ = 2;
      }
      wbuf_[wbuf_n_++] = cm;
      float s[3] = {wbuf_[0], wbuf_[1], wbuf_[2]};
      for (int i = 0; i < wbuf_n_; i++)  // sort the (<= 3) values; median = sorted[n // 2] as dgbridge
        for (int j = i + 1; j < wbuf_n_; j++)
          if (s[j] < s[i]) {
            float x = s[i];
            s[i] = s[j];
            s[j] = x;
          }
      wmed_ = s[wbuf_n_ / 2];
      if (wmed_ < wmin_) {
        wmin_ = wmed_;
        t_wmin_ = t;
      }
    }
  } else {
    sonar_valid_ = false;  // invalid / no echo: never treated as free space
  }
}

bool RobotCore::sonar_ok_at(uint32_t now) const {
  return sonar_valid_ && (int32_t)(now - sonar_t_) <= (int32_t)cfg_.sonar_stale_ms;
}

bool RobotCore::sonar_ok(uint32_t now) const { return sonar_ok_at(now); }

int32_t RobotCore::budget_ms(float cm) const {  // dgbridge._budget_ms (int() truncates toward zero as Python)
  return (int32_t)((cm - cfg_.margin_cm - cfg_.stop_cm) * 1000.0f / cfg_.v_max_cm_s);
}

const char *RobotCore::forward_block(uint32_t now) const {  // dgbridge._forward_block
  if (!sonar_ok_at(now)) return "sonar_invalid";
  if (sonar_cm_ - cfg_.margin_cm < cfg_.stop_cm) return "obstacle";
  if (near_ && sonar_cm_ >= cfg_.near_cm) return "sonar_suspect";
  return nullptr;
}

// ------------------------------------------------------------------ results
void RobotCore::reply(const CoreRequest &r, const char *status, const char *reason) {
  CoreResult o{};
  strncpy(o.cid, r.cid, sizeof(o.cid) - 1);
  strncpy(o.action, r.action, sizeof(o.action) - 1);
  o.seq = r.seq;
  o.kind = r.kind;
  o.status = status;
  o.reason = reason;
  o.budget_ms = -1;
  result_fn_(ctx_, o);
}

void RobotCore::finish(uint32_t now, const char *reason) {  // dgbridge._finish
  move(0, 0);
  t_stop_ = now;
  reason_ = reason;
  mode_ = Mode::SETTLE;
}

void RobotCore::report(uint32_t now) {  // dgbridge._report
  CoreResult o{};
  strncpy(o.cid, cid_, sizeof(o.cid) - 1);
  strncpy(o.action, action_, sizeof(o.action) - 1);
  o.seq = seq_;
  o.kind = kind_;
  o.final_ = true;
  bool ok = reason_ && (!strcmp(reason_, "done") || !strcmp(reason_, "target"));
  o.status = ok ? "completed" : "stopped";
  o.reason = reason_;
  o.run_ms = t_stop_ - t0_;
  o.plan_ms = plan_ms_;
  o.yaw_deg = yaw_ - y0_;
  o.cm0_ok = cm0_ok_;
  o.cm0 = cm0_;
  o.cm1_ok = sonar_ok_at(now);
  o.cm1 = sonar_cm_;
  o.budget_ms = kind_ == Kind::FORWARD ? budget_ : -1;
  mode_ = Mode::IDLE;
  seq_ = -1;
  kind_ = Kind::NONE;
  cid_[0] = action_[0] = 0;
  result_fn_(ctx_, o);
}

// ------------------------------------------------------------------ requests (dgbridge.forward/turn/backward/calib)
const char *RobotCore::can_move() const {  // dgbridge._can_move
  if (estop_ != Estop::NONE) return "estop_latched";
  if (!ready_) return "not_calibrated";
  if (mode_ != Mode::IDLE || has_pending_) return "busy";
  return nullptr;
}

void RobotCore::request(uint32_t now, const CoreRequest &r, const CoreSensors &s) {
  imu_present_ = s.imu_present;
  if (r.kind == Kind::CALIB) {
    if (mode_ != Mode::IDLE || has_pending_) return reject(r, "busy");
    pending_ = r;
    has_pending_ = true;
    return reply(r, "accepted", nullptr);
  }
  const char *why = can_move();
  if (why) return reject(r, why);
  hb(now);
  if (r.kind == Kind::FORWARD) {
    if (r.step_mm < cfg_.step_min_mm || r.step_mm > cfg_.step_max_mm) return reject(r, "step_out_of_range");
    if (r.ms < 100 || r.ms > (int)cfg_.max_move_ms) return reject(r, "ms_out_of_range");
    check_ = r;  // dgbridge reads the sonar NOW; here: wait for the next sample (sensor task, fast rate)
    check_t_ = now;
    mode_ = Mode::CHECK;
    return;
  }
  if (r.kind == Kind::TURN) {
    float a = fabsf(r.deg);
    if (a < 1.0f || a > cfg_.max_turn_deg) return reject(r, "angle_out_of_range");
    if (!imu_present_) return reject(r, "no_imu");
    pending_ = r;
    has_pending_ = true;
    return reply(r, "accepted", nullptr);
  }
  if (r.kind == Kind::BACKWARD) {
    if (r.step_mm < cfg_.step_min_mm || r.step_mm > cfg_.step_max_mm) return reject(r, "step_out_of_range");
    if (r.ms < 100 || r.ms > (int)cfg_.max_back_ms) return reject(r, "ms_out_of_range");
    pending_ = r;
    has_pending_ = true;
    return reply(r, "accepted", nullptr);
  }
  reject(r, "unknown_action");
}

bool RobotCore::clear_estop() {  // dgbridge.clear_estop
  if (mode_ != Mode::IDLE || has_pending_) return false;
  estop_ = Estop::NONE;
  near_ = false;
  return true;
}

void RobotCore::stop(uint32_t now) {  // dgbridge.stop
  has_pending_ = false;
  move(0, 0);
  if (mode_ == Mode::CHECK) {  // forward request not answered yet
    mode_ = Mode::IDLE;
    reject(check_, "stop");
  } else if (mode_ == Mode::FORWARD || mode_ == Mode::TURN || mode_ == Mode::BACKWARD) {
    finish(now, "stop");
  }
}

void RobotCore::estop(uint32_t now, Estop why) {  // dgbridge.estop (operator) / dgmqtt._drop (link_lost)
  if (why == Estop::OPERATOR || estop_ == Estop::NONE) estop_ = why;
  stop(now);
}

void RobotCore::start_pending(uint32_t now, const CoreSensors &s) {  // dgbridge._start_pending
  CoreRequest p = pending_;
  has_pending_ = false;
  kind_ = p.kind;
  strncpy(cid_, p.cid, sizeof(cid_) - 1);
  cid_[sizeof(cid_) - 1] = 0;
  strncpy(action_, p.action, sizeof(action_) - 1);
  action_[sizeof(action_) - 1] = 0;
  seq_ = p.seq;
  t0_ = now;
  y0_ = yaw_;
  reason_ = nullptr;
  cm0_ok_ = sonar_ok_at(now);
  cm0_ = sonar_cm_;
  budget_ = -1;
  if (p.kind == Kind::FORWARD) {
    step_ = p.step_mm;
    turn_ = 0;
    plan_ms_ = (uint32_t)p.ms;
    target_ = 0.0f;
    const char *why = forward_block(now);  // re-checked at start: the request may have waited a cycle
    if (!why) {
      budget_ = budget_ms(sonar_cm_);
      if (budget_ < 100) why = "obstacle";
    }
    if (why) {
      t_stop_ = now;
      reason_ = why;
      mode_ = Mode::SETTLE;
      return;
    }
    wmin_ = sonar_cm_;
    t_wmin_ = now;
    wbuf_[0] = sonar_cm_;
    wbuf_n_ = 1;
    wmed_ = sonar_cm_;
    t_end_ = now + ((uint32_t)p.ms < (uint32_t)budget_ ? (uint32_t)p.ms : (uint32_t)budget_);
    t_ctrl_ = now;
    mode_ = Mode::FORWARD;
    move(step_, 0);
  } else if (p.kind == Kind::TURN) {
    target_ = p.deg;
    turn_ = p.deg > 0 ? cfg_.turn_cmd : -cfg_.turn_cmd;
    step_ = 0;
    plan_ms_ = cfg_.max_turn_ms;
    t_end_ = now + cfg_.max_turn_ms;
    mode_ = Mode::TURN;
    move(0, turn_);
  } else if (p.kind == Kind::BACKWARD) {
    step_ = -p.step_mm;
    turn_ = 0;
    plan_ms_ = (uint32_t)p.ms;
    target_ = 0.0f;
    t_end_ = now + (uint32_t)p.ms;
    mode_ = Mode::BACKWARD;
    move(step_, 0);
  } else if (p.kind == Kind::CALIB) {
    mode_ = Mode::CALIB;
    plan_ms_ = (uint32_t)p.ms;
    t_end_ = now + (uint32_t)p.ms;
    calib_sum0_ = s.gz_sum;
    calib_n0_ = s.gz_n;
  }
}

// ------------------------------------------------------------------ one cycle (dgbridge.loop_once)
void RobotCore::tick(uint32_t now, const CoreSensors &s) {
  imu_present_ = s.imu_present;
  yaw_ = s.yaw_deg;
  gz_ = s.gz_dps;
  if (s.son_n != son_seen_) {  // a new good sonar read since the last cycle
    son_seen_ = s.son_n;
    sonar_sample(s.son_t_ms, s.son_raw);
  }
  link_ok_ = hb_set_ && (int32_t)(now - hb_) <= (int32_t)cfg_.hb_timeout_ms;

  if (mode_ == Mode::CHECK) {  // forward request: judged on a sample taken after the request
    bool fresh = raw_seen_ && son_seen_ && (int32_t)(s.son_t_ms - check_t_) >= 0;
    if (fresh) {
      const char *why = forward_block(now);
      if (!why && budget_ms(sonar_cm_) < 100) why = "obstacle";
      mode_ = Mode::IDLE;
      if (why) {
        reject(check_, why);
      } else {
        pending_ = check_;
        has_pending_ = true;
        reply(check_, "accepted", nullptr);
      }
    } else if ((int32_t)(now - check_t_) > (int32_t)cfg_.fresh_sonar_ms) {
      mode_ = Mode::IDLE;
      reject(check_, "sonar_invalid");
    }
    return;
  }
  if (mode_ == Mode::IDLE) {
    if (has_pending_ && estop_ == Estop::NONE) start_pending(now, s);
    return;
  }
  if ((mode_ == Mode::FORWARD || mode_ == Mode::TURN || mode_ == Mode::BACKWARD) && !link_ok_) {
    finish(now, "link_timeout");
    return;
  }
  if (mode_ == Mode::FORWARD) {
    const char *why = forward_block(now);
    if (!why && wmed_ > wmin_ + cfg_.jump_cm) why = "sonar_suspect";  // distance grew while walking: false echo
    if (why) {
      finish(now, why);
      return;
    }
    uint32_t t_lim = t_wmin_ + (uint32_t)budget_ms(wmin_);  // re-budget from the smallest reading (only shortens)
    if ((int32_t)(t_lim - t_end_) < 0) {
      t_end_ = t_lim;
      budget_ = (int32_t)(t_lim - t0_);
    }
    if (reached(now, t_end_)) {
      finish(now, (int32_t)plan_ms_ <= budget_ ? "done" : "budget");
    } else if (cfg_.hold && imu_present_ && (int32_t)(now - t_ctrl_) >= (int32_t)cfg_.ctrl_ms) {
      t_ctrl_ = now;
      float err = yaw_ - y0_;
      float c = -cfg_.hold_kp * err;
      if (c > cfg_.hold_max) c = (float)cfg_.hold_max;
      if (c < -cfg_.hold_max) c = (float)-cfg_.hold_max;
      int t = (int)c;
      if (t != turn_) {
        turn_ = t;
        move(step_, t);
      }
    }
  } else if (mode_ == Mode::TURN) {
    float done = (yaw_ - y0_) * (target_ > 0 ? 1.0f : -1.0f);
    if (done >= fabsf(target_) - cfg_.turn_lead_deg) {
      if (fabsf(target_) >= cfg_.near_clear_deg) near_ = false;  // facing elsewhere; next readings set it again
      finish(now, "target");
    } else if (reached(now, t_end_)) {
      finish(now, "timeout");
    }
  } else if (mode_ == Mode::BACKWARD) {
    if (reached(now, t_end_)) finish(now, "done");
  } else if (mode_ == Mode::CALIB) {
    if (reached(now, t_end_)) {
      uint32_t n = s.gz_n - calib_n0_;
      if (n) bias_ = (float)((s.gz_sum - calib_sum0_) / (double)n);
      ready_ = true;
      CoreResult o{};
      strncpy(o.cid, cid_, sizeof(o.cid) - 1);
      o.seq = seq_;
      o.kind = Kind::CALIB;
      o.final_ = true;
      o.status = "completed";
      o.reason = "done";
      o.budget_ms = -1;
      o.bias = bias_;
      o.calib_n = n;
      mode_ = Mode::IDLE;
      seq_ = -1;
      kind_ = Kind::NONE;
      cid_[0] = action_[0] = 0;
      result_fn_(ctx_, o);
    }
  } else if (mode_ == Mode::SETTLE) {
    if ((int32_t)(now - t_stop_) >= (int32_t)cfg_.settle_ms) report(now);
  }
}

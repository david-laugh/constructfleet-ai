#include "dg_cmd.h"

#include <Preferences.h>
#include <ctype.h>
#include <math.h>

#include "cJSON.h"
#include "config.h"
#include "dg_cmdcheck.h"
#include "dg_control.h"
#include "dg_gait.h"

CmdFlags g_cmd;

static QueueHandle_t q_req = nullptr, q_res = nullptr;
static std::atomic<uint32_t> g_res_drop{0};
static CmdCheck g_check;
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;  // guards g_check + g_session
static char g_session[24] = {0};
static char g_boot[8] = {0};

void cmd_begin(const char *boot_id) {
  strlcpy(g_boot, boot_id, sizeof(g_boot));
  q_req = xQueueCreate(DGA_REQ_QUEUE, sizeof(CtrlMsg));
  q_res = xQueueCreate(DGA_RES_QUEUE, sizeof(NetResult));
  Preferences p;
  if (p.begin("dga", true)) {
    p.getString("session", g_session, sizeof(g_session));
    p.end();
  }
  g_check.set_identity(g_session, g_boot);
  Serial.printf("DGA EV session t=%lu loaded=%s\n", (unsigned long)millis(), g_session[0] ? g_session : "-");
}

static bool session_ok(const char *s) {
  size_t n = strlen(s);
  if (n < 4 || n > 22) return false;
  for (size_t i = 0; i < n; i++)
    if (!isxdigit((unsigned char)s[i])) return false;
  return true;
}

bool cmd_set_session(const char *s) {
  if (!session_ok(s)) return false;
  Preferences p;  // NVS write: done only on this operator command (a flash write stalls both cores briefly)
  bool ok = p.begin("dga", false) && p.putString("session", s) > 0;
  p.end();
  portENTER_CRITICAL(&g_mux);
  strlcpy(g_session, s, sizeof(g_session));
  g_check.set_identity(g_session, g_boot);
  portEXIT_CRITICAL(&g_mux);
  return ok;
}

void cmd_session(char *out, size_t n) {
  portENTER_CRITICAL(&g_mux);
  strlcpy(out, g_session, n);
  portEXIT_CRITICAL(&g_mux);
}

bool cmd_pop_request(CtrlMsg &m) { return q_req && xQueueReceive(q_req, &m, 0) == pdTRUE; }

void cmd_push_result(const NetResult &r) {
  if (!q_res || xQueueSend(q_res, &r, 0) != pdTRUE) g_res_drop.fetch_add(1);
}

bool cmd_pop_result(NetResult &r) { return q_res && xQueueReceive(q_res, &r, 0) == pdTRUE; }
uint32_t cmd_results_dropped() { return g_res_drop.load(); }

// copy without quotes / backslashes / control chars (dgmqtt _s(): sanitised, cut to 48)
static void clean(char *dst, size_t n, const char *src) {
  size_t j = 0;
  for (size_t i = 0; src && src[i] && j + 1 < n; i++) {
    char c = src[i];
    if (c == '"' || c == '\\' || (unsigned char)c < 0x20) continue;
    dst[j++] = c;
  }
  dst[j] = 0;
}

static void result(const char *cid, bool has_seq, int64_t seq, const char *status, const char *reason) {
  NetResult o{};
  clean(o.r.cid, sizeof(o.r.cid), cid);
  o.r.seq = has_seq ? (int32_t)seq : -1;
  o.r.status = status;
  o.r.reason = reason;
  o.r.budget_ms = -1;
  cmd_push_result(o);
}

static const cJSON *item(const cJSON *o, const char *k) { return o ? cJSON_GetObjectItemCaseSensitive(o, k) : nullptr; }
static bool num(const cJSON *o, const char *k, double &v) {
  const cJSON *i = item(o, k);
  if (!cJSON_IsNumber(i)) return false;
  v = i->valuedouble;
  return true;
}
static const char *str(const cJSON *o, const char *k) {
  const cJSON *i = item(o, k);
  return cJSON_IsString(i) ? i->valuestring : nullptr;
}

void cmd_on_message(const char *data, int len, bool retain) {
  g_cmd.rx.fetch_add(1);
  if (retain) {  // a retained command is never executed (dgmqtt)
    g_cmd.retained.fetch_add(1);
    g_cmd.bad.fetch_add(1);
    return;
  }
  cJSON *m = cJSON_ParseWithLength(data, len);
  const char *cid = str(m, "command_id");
  const char *a_raw = str(m, "action");
  if (!m || !cid || !a_raw) {
    g_cmd.bad.fetch_add(1);
    cJSON_Delete(m);
    return;
  }
  char act_s[20];
  size_t k = 0;
  for (; a_raw[k] && k + 1 < sizeof(act_s); k++) act_s[k] = (char)toupper((unsigned char)a_raw[k]);
  act_s[k] = 0;
  CmdIn c{};
  c.cid = cid;
  c.act = act_parse(act_s);
  c.session = str(m, "session_id");
  c.boot = str(m, "boot_id");
  double v;
  c.has_seq = num(m, "sequence", v) && v == floor(v);
  c.seq = c.has_seq ? (int64_t)v : 0;
  c.has_rt = num(m, "robot_t_ms", v);
  c.robot_t_ms = c.has_rt ? (int64_t)v : 0;
  c.ttl_ms = num(m, "ttl_ms", v) ? (int64_t)v : DGA_TTL_DEFAULT_MS;

  if (c.act == Act::STOP || c.act == Act::ESTOP) {  // highest priority, any session (before the session check)
    g_cmd.stop_inflight.store(true);
    gait_stop_now();
    (c.act == Act::ESTOP ? g_cmd.estop_req : g_cmd.stop_req).fetch_add(1);
    result(cid, c.has_seq, c.seq, "completed", c.act == Act::ESTOP ? "EMERGENCY_STOP" : "STOP");
    cJSON_Delete(m);
    return;
  }
  portENTER_CRITICAL(&g_mux);
  Verdict vd = g_check.check(c, millis());
  g_cmd.bad.store(g_check.bad);
  g_cmd.dup.store(g_check.dup);
  g_cmd.stale.store(g_check.stale);
  portEXIT_CRITICAL(&g_mux);

  switch (vd) {
    case Verdict::REJECT_SESSION:
      result(cid, c.has_seq, c.seq, "rejected", "session");
      break;
    case Verdict::HEARTBEAT:
      g_cmd.hb_ms.store(millis());
      g_cmd.hb_n.fetch_add(1);
      break;
    case Verdict::DROP_DUP:
      break;  // silently ignored (QoS 1 redelivery)
    case Verdict::REJECT_STALE:
      result(cid, c.has_seq, c.seq, "rejected", "stale");
      break;
    case Verdict::REJECT_OLD_SEQ:
      result(cid, c.has_seq, c.seq, "rejected", "old_sequence");
      break;
    case Verdict::STOP_PATH:
      break;
    case Verdict::PASS: {
      g_cmd.hb_ms.store(millis());  // every accepted non-HB command refreshes the heartbeat (dgmqtt)
      g_cmd.hb_n.fetch_add(1);
      const cJSON *p = item(m, "parameters");
      CtrlMsg q{};
      q.type = CtrlType::REQUEST;
      clean(q.req.cid, sizeof(q.req.cid), cid);
      strlcpy(q.req.action, act_s, sizeof(q.req.action));
      q.req.seq = c.has_seq ? (int32_t)c.seq : -1;
      bool send = true;
      if (c.act == Act::FORWARD || c.act == Act::BACKWARD) {
        q.req.kind = c.act == Act::FORWARD ? Kind::FORWARD : Kind::BACKWARD;
        int ms = num(p, "duration_ms", v) ? (int)v : 0;
        if (num(m, "max_duration_ms", v) && (int)v < ms) ms = (int)v;
        q.req.ms = ms;
        q.req.step_mm = num(p, "step_mm", v) ? (int)v : 0;
      } else if (c.act == Act::TURN_LEFT || c.act == Act::TURN_RIGHT) {
        q.req.kind = Kind::TURN;
        float d = num(p, "angle_deg", v) ? fabsf((float)v) : 0.0f;
        q.req.deg = c.act == Act::TURN_LEFT ? d : -d;
      } else if (c.act == Act::CALIBRATE) {
        q.req.kind = Kind::CALIB;
        q.req.seq = c.has_seq ? (int32_t)c.seq : 0;
        q.req.ms = num(p, "duration_ms", v) ? (int)v : 1500;
      } else if (c.act == Act::CLEAR_ESTOP) {
        q.type = CtrlType::CLEAR_ESTOP;
      } else if (c.act == Act::STATUS) {
        g_cmd.status_req.store(true);
        send = false;
      } else if (c.act == Act::TELEMETRY) {
        g_cmd.tel_req.store(true);
        send = false;
      } else if (c.act == Act::GAIT_ON) {  // 11-25: stand up without USB (same as serial `gait on`). LEGS MOVE
        CtrlSnap sn;
        if (control_snap(sn) && sn.estop) {
          result(cid, c.has_seq, c.seq, "rejected", "estop");
        } else {
          gait_request_start();  // asynchronous: telemetry gait_state goes starting -> ready (or no_offsets)
          result(cid, c.has_seq, c.seq, "completed", "gait_start_requested");
          Serial.printf("DGA EV mqtt_gait_on t=%lu backend=%s state=%s\n", (unsigned long)millis(), gait_name(),
                        gait_state());
        }
        send = false;
      } else if (c.act == Act::POSTURE) {  // 11-29: body height, parameters height_mm, duration_ms. LEGS MOVE
        CtrlSnap sn;
        int h = num(p, "height_mm", v) ? (int)lround(v) : 0;
        int ms = num(p, "duration_ms", v) ? (int)v : 500;
        if (control_snap(sn) && sn.estop) {
          result(cid, c.has_seq, c.seq, "rejected", "estop");
        } else if (!gait_ready()) {
          result(cid, c.has_seq, c.seq, "rejected", "gait_not_ready");
        } else if (!gait_set_posture(h, ms)) {
          result(cid, c.has_seq, c.seq, "rejected", "height_range");
        } else {
          result(cid, c.has_seq, c.seq, "completed", "posture_set");
        }
        send = false;
      } else if (c.act == Act::PING) {
        result(cid, c.has_seq, c.seq, "completed", "pong");
        send = false;
      } else {
        result(cid, c.has_seq, c.seq, "rejected", "unknown_action");
        send = false;
      }
      if (send && act_is_motion(c.act) && !gait_ready()) {  // HIWONDER before `gait on` / without offsets
        result(cid, c.has_seq, c.seq, "rejected", "gait_not_ready");
        send = false;
      }
      if (send && xQueueSend(q_req, &q, 0) != pdTRUE) result(cid, c.has_seq, c.seq, "rejected", "busy");
      break;
    }
  }
  cJSON_Delete(m);
}

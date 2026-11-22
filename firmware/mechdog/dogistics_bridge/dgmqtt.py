# Dogistics MQTT node for Hiwonder MechDog (MicroPython 1.21, ESP32) - replaces the UDP transport dgnet.py
#
# The robot is a thin sensor / actuator node. ALL mapping, SLAM, exploration and planning run on the PC.
# Walking uses the official MechDog API through dgbridge.py, which also keeps every local safety function:
# heartbeat timeout, per-command time limit, distance budget, near lock, walk jump check, obstacle / invalid-sonar
# refusal, e-stop latch. The local checks run every control cycle (20 ms), independent of the 200 ms telemetry.
#
# Started once over the USB raw REPL (credentials passed in the call, never stored on the robot):
#   import dgmqtt; dgmqtt.run(ssid, wifi_pw, host, port, user, mqtt_pw, robot_id, session, dog=..., sonar=..., ...)
# run() joins Wi-Fi, connects to the broker, prints "DGMQTT READY <ip> <boot_id>" and runs the dgbridge control loop
# in THIS thread (dgbridge.serve) with poll() as its per-cycle network step. USB Ctrl-C ends it with move(0,0).
#
# Topics (<base> = dogistics/robots/<robot_id>):
#   <base>/telemetry       robot -> PC  QoS0 every TEL_MS (200 ms), fixed compact JSON (% formatting, no dicts)
#   <base>/status          robot -> PC  QoS0 retained: connection, versions, boot id, heap, safety state, errors.
#                          Last Will (retained) = {"connection":"offline"}: display only, the robot's own heartbeat
#                          timeout and link-loss latch are what stop it.
#   <base>/command         PC -> robot  QoS1, never retained (the robot ignores retained commands)
#   <base>/command_result  robot -> PC  QoS0
#
# Command: {"command_id":"c-12","session_id":"<setup>","boot_id":"<telemetry>","sequence":12,"action":"FORWARD",
#           "parameters":{"step_mm":50,"duration_ms":1000},"max_duration_ms":1500,
#           "robot_t_ms":<t_ms of the newest telemetry the PC saw>,"ttl_ms":1000,"timestamp":"<PC ISO time>"}
#   motion: FORWARD | BACKWARD (step_mm, duration_ms) | TURN_LEFT | TURN_RIGHT (angle_deg)
#   always executed first, any session: STOP | EMERGENCY_STOP
#   other:  HEARTBEAT | CLEAR_ESTOP | CALIBRATE | STATUS | PING | TELEMETRY (one telemetry message on request)
#   * everything except STOP / EMERGENCY_STOP needs the current session_id AND boot_id
#   * motion needs robot_t_ms within ttl_ms of the robot clock (the PC echoes the robot's own telemetry time, no
#     clock sync) -> a command delayed by a Wi-Fi gap is refused; duplicate command_id is ignored; sequence must grow
#   * every accepted command is a heartbeat; the PC sends HEARTBEAT at 5 Hz
# Link loss (MQTT error or Wi-Fi association lost): motion is stopped at once and the e-stop is latched with
# reason "link_lost"; after the reconnect the PC must send CLEAR_ESTOP explicitly. clean_session=True: the broker
# queues nothing for the robot while it is offline. (Re)connecting can block for seconds and is therefore only
# attempted while the robot is idle; socket reads / writes otherwise use a short timeout.
# 0.2.1 (2026-11-11 D7 log: ETIMEDOUT 3.6 s after a reconnect, then the loop blocked in a reconnect for minutes and
# the board stopped answering USB): TCP connect has a timeout (CONNECT_TIMEOUT_S), the read/write timeout is
# 0.4 s instead of 0.15 s (idle round trip p95 was 140 ms), and failed reconnects are logged with the Wi-Fi status.
# 0.2.2 (D8 log + USB check in the radio-deaf state: GC heap 55 KB free but ESP-IDF heap 5.0 KB free, largest block
# 1.6 KB, Wi-Fi scan saw 0 networks): a failed connect leaked its socket (lwIP PCB/buffers in the IDF heap) - now
# closed. Memory is tracked: telemetry carries the IDF heap (free / largest / lowest ever, 1 Hz) and the last
# MEM_RING samples are written to the flash log when the link drops.

import gc
import json
import time

import dgbridge
from umqtt.simple import MQTTClient

VERSION = "0.2.2"
TEL_MS = 400  # 0.4.0+idle2 experiment (Member 03, 2026-11-22): 5 Hz -> 2.5 Hz, team lead: 2-3 per second is enough
WIFI_CHECK_MS = 500
RETRY_MS = 3000
SOCK_TIMEOUT_S = 0.4      # longest a stalled socket can hold the control loop (~4 cm at 10 cm/s)
CONNECT_TIMEOUT_S = 3.0
FAIL_LOG_MS = 30000
MEM_RING = 20             # 1 Hz memory samples kept for the drop log (fixed list, overwritten in place)
KEEPALIVE_S = 5
SEEN_MAX = 8
MOTION = ("FORWARD", "BACKWARD", "TURN_LEFT", "TURN_RIGHT")

_T = {}
_st = {"rid": None, "ip": None, "boot": None, "sess": None, "up": False, "t_try": -RETRY_MS, "t_tel": 0, "t_wifi": 0,
       "tseq": 0, "txskip": 0, "txpause": False, "t_poll": None, "lmax": 0, "rx": 0, "bad": 0, "dup": 0, "stale": 0, "wdrop": 0, "mdrop": 0,
       "mconn": 0, "err": None, "bat": None, "act": None, "last_seq": -1, "cause": None, "estop_pub": None,
       "fails": 0, "t_flog": -FAIL_LOG_MS, "idf": (None, None, None), "mi": 0}
_mem = [None] * MEM_RING  # (t_ms, gc_free, idf_free, idf_largest) ring
_seen = []
_plog = []  # network events, written to the flash log only while idle (a flash write must not stall a walk)
_c = None
_w = None
_auth = None


def _open(host, port):
    """TCP socket to the broker with a connect timeout (umqtt.simple.connect() has none)."""
    import socket
    s = socket.socket()
    try:
        s.settimeout(CONNECT_TIMEOUT_S)
        s.connect(socket.getaddrinfo(host, port)[0][-1])
    except Exception:
        s.close()  # 0.2.1 leaked this socket on every failed reconnect
        raise
    return s


class _Client(MQTTClient):
    """umqtt.simple with timeouts: connect (CONNECT_TIMEOUT_S) and read/write (SOCK_TIMEOUT_S) never block forever."""

    def connect(self, clean_session=True):  # same packet as umqtt.simple.connect(), socket from _open()
        self.sock = _open(self.server, self.port)
        premsg = bytearray(b"\x10\0\0\0\0\0")
        msg = bytearray(b"\x04MQTT\x04\x02\0\0")
        sz = 10 + 2 + len(self.client_id)
        msg[6] = clean_session << 1
        if self.user is not None:
            sz += 2 + len(self.user) + 2 + len(self.pswd)
            msg[6] |= 0xC0
        if self.keepalive:
            msg[7] |= self.keepalive >> 8
            msg[8] |= self.keepalive & 0x00FF
        if self.lw_topic:
            sz += 2 + len(self.lw_topic) + 2 + len(self.lw_msg)
            msg[6] |= 0x4 | (self.lw_qos & 0x1) << 3 | (self.lw_qos & 0x2) << 3
            msg[6] |= self.lw_retain << 5
        i = 1
        while sz > 0x7F:
            premsg[i] = (sz & 0x7F) | 0x80
            sz >>= 7
            i += 1
        premsg[i] = sz
        self.sock.write(premsg, i + 2)
        self.sock.write(msg)
        self._send_str(self.client_id)
        if self.lw_topic:
            self._send_str(self.lw_topic)
            self._send_str(self.lw_msg)
        if self.user is not None:
            self._send_str(self.user)
            self._send_str(self.pswd)
        resp = self.sock.read(4)
        if not resp or resp[0] != 0x20 or resp[1] != 0x02:
            raise OSError("bad connack")
        if resp[3] != 0:
            raise OSError("connack rc %d" % resp[3])
        return resp[2] & 1

    def wait_msg(self):
        res = self.sock.read(1)
        self.sock.settimeout(SOCK_TIMEOUT_S)
        if res is None:
            return None
        if res == b"":
            raise OSError(-1)
        if res == b"\xd0":  # PINGRESP
            self.sock.read(1)
            return None
        op = res[0]
        if op & 0xF0 != 0x30:
            return op
        sz = self._recv_len()
        tl = self.sock.read(2)
        tl = (tl[0] << 8) | tl[1]
        topic = self.sock.read(tl)
        sz -= tl + 2
        pid = 0
        if op & 6:
            p = self.sock.read(2)
            pid = p[0] << 8 | p[1]
            sz -= 2
        msg = self.sock.read(sz)
        if op & 6 == 2:  # QoS1 -> PUBACK
            self.sock.write(bytes((0x40, 2, pid >> 8, pid & 0xFF)))
        if op & 1:  # retained command: never executed
            _st["bad"] += 1
            return op
        self.cb(topic, msg)
        return op


def _log(*a):
    if len(_plog) < 6:
        _plog.append(a)


def _boot_id():
    try:
        import os
        return "".join("%02x" % b for b in os.urandom(3))
    except Exception:
        return "%06x" % (time.ticks_us() & 0xFFFFFF)


def _kb(v):
    return "-" if v is None else str(v // 1024)


def _j(v):
    if v is None:
        return "null"
    if isinstance(v, float):
        return "%.2f" % v
    return str(v)


def _s(v):
    """JSON string (or null) for short identifiers; quotes and backslashes are dropped, never echoed raw."""
    if v is None:
        return "null"
    return '"%s"' % str(v).replace('"', "").replace("\\", "")[:48]


def _wifi(ssid, password, timeout_s, pm_none=True):
    global _w
    import network
    w = _w = network.WLAN(network.STA_IF)
    w.active(True)
    if pm_none:  # experiment (Member 03, 2026-11-22): pm_none=False keeps the driver default, as mqtt_robot does
        try:
            w.config(pm=w.PM_NONE)  # power save off
        except Exception:
            pass
    if not w.isconnected():
        try:
            w.disconnect()  # a driver left mid-(re)connect raises "Wifi Internal Error" on connect()
        except Exception:
            pass
        try:
            w.connect(ssid, password)
        except OSError:
            w.active(False)
            time.sleep_ms(300)
            w.active(True)
            w.connect(ssid, password)
        t0 = time.ticks_ms()
        while not w.isconnected():
            if time.ticks_diff(time.ticks_ms(), t0) > timeout_s * 1000:
                raise OSError("wifi connect timeout (status %s)" % w.status())
            time.sleep_ms(200)
    return w.ifconfig()[0]


def _pub(topic, msg, retain=False):
    _c.publish(_T[topic], msg, retain, 0)


def _result(cid, seq, status, reason, extra=""):
    _pub("res", '{"robot_id":"%s","command_id":%s,"sequence":%s,"status":%s,"reason":%s,"boot_id":"%s","t_ms":%d%s}' % (
        _st["rid"], _s(cid), _j(seq if isinstance(seq, int) else None), _s(status), _s(reason), _st["boot"],
        time.ticks_ms(), extra))


def _final(r):
    _result(_st["act"][0], r["seq"], r["status"], r["reason"],
            ',"action":%s,"run_ms":%s,"plan_ms":%s,"yaw_deg":%s,"sonar_cm_before":%s,"sonar_cm_after":%s,'
            '"budget_ms":%s' % (_s(_st["act"][2]), _j(r.get("run_ms")), _j(r.get("plan_ms")), _j(r.get("yaw_deg")),
                                _j(r.get("sonar_cm_before")), _j(r.get("sonar_cm_after")), _j(r.get("budget_ms"))))


def _on_msg(topic, msg):
    _st["rx"] += 1
    try:
        m = json.loads(msg)
        cid = m["command_id"]
        a = str(m["action"]).upper()
    except Exception:
        _st["bad"] += 1
        return
    seq = m.get("sequence")
    if a == "EMERGENCY_STOP" or a == "STOP":  # highest priority, any session
        if a == "EMERGENCY_STOP":
            dgbridge.estop()
        else:
            dgbridge.stop()
        _result(cid, seq, "completed", a)
        return
    if m.get("session_id") != _st["sess"] or m.get("boot_id") != _st["boot"]:
        _st["bad"] += 1
        _result(cid, seq, "rejected", "session")
        return
    if a == "HEARTBEAT":
        dgbridge.hb()
        return
    if cid in _seen:
        _st["dup"] += 1
        return
    _seen.append(cid)
    if len(_seen) > SEEN_MAX:
        del _seen[0]
    dgbridge.hb()
    p = m.get("parameters") or {}
    if a in MOTION:
        rt = m.get("robot_t_ms")
        age = None if rt is None else time.ticks_diff(time.ticks_ms(), rt)
        if age is None or age > m.get("ttl_ms", 1000) or age < -100:
            _st["stale"] += 1
            _result(cid, seq, "rejected", "stale")
            return
        if not isinstance(seq, int) or seq <= _st["last_seq"]:
            _result(cid, seq, "rejected", "old_sequence")
            return
        _st["last_seq"] = seq
        if a == "FORWARD" or a == "BACKWARD":
            ms = int(p.get("duration_ms", 0))
            mx = m.get("max_duration_ms")
            if mx is not None:
                ms = min(ms, int(mx))
            fn = dgbridge.forward if a == "FORWARD" else dgbridge.backward
            r = fn(seq, p.get("step_mm", 0), ms)
        else:
            d = abs(float(p.get("angle_deg", 0)))
            r = dgbridge.turn(seq, d if a == "TURN_LEFT" else -d)
        if r.get("status") == "accepted":
            _st["act"] = (cid, seq, a)
            _result(cid, seq, "accepted", None, ',"action":"%s"' % a)
        else:
            _result(cid, seq, "rejected", r.get("reason"), ',"action":"%s"' % a)
    elif a == "CLEAR_ESTOP":
        _result(cid, seq, "completed" if dgbridge.clear_estop() else "rejected", a)
    elif a == "CALIBRATE":
        r = dgbridge.calib(seq if isinstance(seq, int) else 0, int(p.get("duration_ms", 1500)))
        _result(cid, seq, r.get("status"), r.get("reason") or a)
    elif a == "STATUS":
        _status()
    elif a == "TELEMETRY":  # request-response telemetry (Member 03 experiment, 2026-11-22): use with tel_ms=0
        _telemetry(time.ticks_ms())
    elif a == "PING":
        _result(cid, seq, "completed", "pong")
    else:
        _result(cid, seq, "rejected", "unknown_action")


def _idf():
    """(free, largest block, min ever free) of the ESP-IDF data heap - what Wi-Fi allocates from."""
    try:
        import esp32
        h = esp32.idf_heap_info(esp32.HEAP_DATA)
        return sum(x[1] for x in h), max(x[2] for x in h), sum(x[3] for x in h)
    except Exception:
        return None, None, None


def _status():
    gc.collect()
    f, lb, mn = _idf()
    S = dgbridge._S
    _st["estop_pub"] = (S["estop"], S["estop_reason"])
    _pub("status", '{"robot_id":"%s","connection":"online","node":"%s","bridge":"%s","boot_id":"%s",'
                   '"session_id":"%s","ip":"%s","reset_cause":%s,"uptime_ms":%d,"estop":%d,"estop_reason":%s,'
                   '"near_lock":%d,"mode":"%s","heap_free":%d,"heap_alloc":%d,"idf_free":%s,"idf_largest":%s,'
                   '"idf_min_free":%s,"wifi_drops":%d,"mqtt_drops":%d,"mqtt_connects":%d,"bad":%d,"dup":%d,'
                   '"stale":%d,"errors":"%d/%d/%d","last_error":%s,"reconnect_fails":%d}' % (
                       _st["rid"], VERSION, dgbridge.VERSION, _st["boot"], _st["sess"], _st["ip"], _j(_st["cause"]),
                       time.ticks_ms(), S["estop"], _s(S["estop_reason"]), S["near"], S["mode"], gc.mem_free(),
                       gc.mem_alloc(), _j(f), _j(lb), _j(mn), _st["wdrop"], _st["mdrop"], _st["mconn"], _st["bad"],
                       _st["dup"], _st["stale"], S["sonar_err"], S["imu_err"], S["loop_err"], _s(S["last_error"]),
                       _st["fails"]),
         True)


_TOPT = {"bat": True, "idf": True, "rssi": True}  # experiment (Member 03, 2026-11-22): driver calls per telemetry


TX_GUARD = 0  # experiment (Member 03, 2026-11-22): ESP-IDF free bytes below which telemetry pauses (0 = off)


def _tx_ok(now):
    """Back-pressure: a stalled radio link fills the Wi-Fi TX queue from the ESP-IDF heap (46 KB -> 4 KB in < 2 s
    measured). Below TX_GUARD bytes free, skip this telemetry so the queue can drain; log pause / resume once."""
    if not TX_GUARD:
        return True
    f = _idf()[0]
    if f is not None and f < TX_GUARD:
        _st["txskip"] += 1
        if not _st["txpause"]:
            _st["txpause"] = True
            _log("tx pause", "idf=%s" % _kb(f))
        return False
    if _st["txpause"]:
        _st["txpause"] = False
        _log("tx resume", "idf=%s" % _kb(f), "skipped=%d" % _st["txskip"])
    return True


def _telemetry(now):
    S = dgbridge._S
    _st["tseq"] += 1
    if _st["tseq"] % 5 == 1:
        if _TOPT["bat"]:
            _st["bat"] = dgbridge.battery_mv()  # 1 Hz is enough for the battery
        idf = _st["idf"] = _idf() if _TOPT["idf"] else (None, None, None)
        _mem[_st["mi"] % MEM_RING] = (now, gc.mem_free(), idf[0], idf[1])
        _st["mi"] += 1
    ok = dgbridge._sonar_ok(now)
    ang = S["angle"] or (None, None)
    rssi = None
    if _TOPT["rssi"]:
        try:
            rssi = _w.status("rssi")
        except Exception:
            pass
    act = _st["act"][2] if _st["act"] is not None else None
    _pub("tel", '{"robot_id":"%s","seq":%d,"t_ms":%d,"boot_id":"%s","state":"%s","action":%s,"ready":%d,'
                '"estop":%d,"estop_reason":%s,"near_lock":%d,"link_ok":%d,"sonar_cm":%s,"sonar_raw":%s,'
                '"sonar_valid":%d,"yaw_deg":%.2f,"gyro_z_dps":%.2f,"roll_deg":%s,"pitch_deg":%s,"battery_mv":%s,'
                '"heap_free":%d,"idf_free":%s,"idf_largest":%s,"idf_min_free":%s,"loop_max_ms":%d,"loops":%d,'
                '"rssi":%s,"wifi_drops":%d,"mqtt_drops":%d}' % (
                    _st["rid"], _st["tseq"], now, _st["boot"], S["mode"], _s(act), S["ready"], S["estop"],
                    _s(S["estop_reason"]), S["near"], S["link_ok"], _j(S["sonar_cm"]) if ok else "null",
                    _j(S["sonar_raw"]), ok, S["yaw"], S["gz"] - S["bias"], _j(ang[0]), _j(ang[1]), _j(_st["bat"]),
                    gc.mem_free(), _j(_st["idf"][0]), _j(_st["idf"][1]), _j(_st["idf"][2]), _st["lmax"], S["loops"],
                    _j(rssi), _st["wdrop"], _st["mdrop"]))
    _st["lmax"] = 0
    if _st["estop_pub"] != (S["estop"], S["estop_reason"]):
        _status()  # safety state changed -> retained status follows


def _connect():
    """Blocking (up to seconds): only called while the robot is idle."""
    global _c
    if _w is not None and not _w.isconnected():
        try:
            _w.disconnect()
        except Exception:
            pass
        _w.connect()  # driver keeps the config: no credentials in Python
        t0 = time.ticks_ms()
        while not _w.isconnected():
            if time.ticks_diff(time.ticks_ms(), t0) > 8000:
                raise OSError("wifi rejoin timeout (status %s)" % _w.status())
            time.sleep_ms(200)
        _log("wifi up", _w.ifconfig()[0])
    if _w is not None:
        _st["ip"] = _w.ifconfig()[0]
    host, port, user, pw = _auth
    gc.collect()
    _c = _Client(_st["rid"] + "-" + _st["boot"], host, port=port, user=user, password=pw, keepalive=KEEPALIVE_S)
    _c.set_callback(_on_msg)
    _c.set_last_will(_T["status"], '{"robot_id":"%s","connection":"offline","boot_id":"%s"}' % (
        _st["rid"], _st["boot"]), retain=True, qos=0)
    _c.connect(clean_session=True)
    _c.sock.settimeout(2.0)  # SUBACK may take a few hundred ms on a busy Wi-Fi
    _c.subscribe(_T["cmd"], qos=1)
    _c.sock.settimeout(SOCK_TIMEOUT_S)
    _st["up"] = True
    _st["mconn"] += 1
    _status()
    _log("mqtt up", _st["ip"], "n=%d" % _st["mconn"])


def _drop(why):
    """Link lost: stop now and latch the e-stop (new motion needs an explicit CLEAR_ESTOP after the reconnect)."""
    global _c
    if _st["up"]:
        _st["mdrop"] += 1
        if _w is not None and not _w.isconnected():
            _st["wdrop"] += 1
        S = dgbridge._S
        if not S["estop"]:
            S["estop"], S["estop_reason"] = True, "link_lost"
        dgbridge.stop()
        _log("mqtt down", why, "wifi=%s" % (None if _w is None else _w.status()))
        n = _st["mi"]  # memory just before the drop: oldest .. newest, "t:gc/idf/largest" (KB)
        _log("mem before drop", " ".join("%d:%d/%s/%s" % (m[0] // 1000, m[1] // 1024, _kb(m[2]), _kb(m[3]))
                                         for m in (_mem[(n + k) % MEM_RING] for k in range(MEM_RING)) if m))
    _st["up"] = False
    _st["err"] = why
    try:
        _c.sock.close()
    except Exception:
        pass
    _c = None


def poll():
    """One network step per control cycle (called by dgbridge.serve)."""
    now = time.ticks_ms()
    if _st["t_poll"] is not None:
        d = time.ticks_diff(now, _st["t_poll"])
        if d > _st["lmax"]:
            _st["lmax"] = d
    _st["t_poll"] = now
    if _plog and dgbridge._S["mode"] == "idle":
        dgbridge._log(*_plog.pop(0))
    if not _st["up"]:
        if dgbridge._S["mode"] == "idle" and time.ticks_diff(now, _st["t_try"]) >= RETRY_MS:
            _st["t_try"] = now
            try:
                _connect()
                _st["fails"] = 0
            except Exception as e:  # noqa
                _drop("connect:%s" % e)
                _st["fails"] += 1
                if time.ticks_diff(now, _st["t_flog"]) >= FAIL_LOG_MS:
                    _st["t_flog"] = now
                    f = _idf()
                    _log("reconnect fail", _st["fails"], str(e)[:40], "wifi=%s" % (None if _w is None else _w.status()),
                         "gc=%d idf=%s/%s/%s" % (gc.mem_free(), _j(f[0]), _j(f[1]), _j(f[2])))
        return
    if _w is not None and time.ticks_diff(now, _st["t_wifi"]) >= WIFI_CHECK_MS:
        _st["t_wifi"] = now
        if not _w.isconnected():
            _drop("wifi_lost")
            return
    try:
        for _ in range(3):
            if _c.check_msg() is None:
                break
        a = _st["act"]
        if a is not None:
            r = dgbridge.result(a[1])
            if r is not None and r.get("status") in ("completed", "stopped", "rejected"):
                _final(r)
                _st["act"] = None
        if TEL_MS > 0 and time.ticks_diff(now, _st["t_tel"]) >= TEL_MS:  # tel_ms=0: no periodic telemetry
            _st["t_tel"] = now
            if _tx_ok(now):
                _telemetry(now)
    except Exception as e:  # noqa  (OSError: timeout / reset)
        _drop("io:%s" % e)


def run(ssid, wifi_pw, host, port, user, mqtt_pw, robot_id, session, dog=None, sonar=None, imu=None, battery=None,
        timeout_s=25, prefix="dogistics/robots", **cfg):
    global _auth, TEL_MS, SOCK_TIMEOUT_S, TX_GUARD
    TEL_MS = int(cfg.pop("tel_ms", TEL_MS))  # idle2 experiment: telemetry period chosen at setup (default 400 ms)
    # idle2 experiment only (robot standing still): a longer socket timeout tests whether short Wi-Fi stalls are what
    # turn into ETIMEDOUT drops. NOT for walking: a stalled socket holds the control loop for up to this long.
    SOCK_TIMEOUT_S = float(cfg.pop("sock_timeout_s", SOCK_TIMEOUT_S))
    for k in _TOPT:  # tel_bat / tel_idf / tel_rssi = False: that driver call is skipped in telemetry (field null)
        _TOPT[k] = bool(cfg.pop("tel_" + k, True))
    TX_GUARD = int(cfg.pop("tx_guard_kb", 0)) * 1024
    pm_none = bool(cfg.pop("pm_none", True))  # experiment: False = Wi-Fi power save left at the driver default
    base = prefix + "/" + robot_id
    for k, s in (("tel", "telemetry"), ("status", "status"), ("cmd", "command"), ("res", "command_result")):
        _T[k] = base + "/" + s
    _auth = (host, int(port), user, mqtt_pw)
    _st["rid"] = robot_id
    _st["boot"] = _boot_id()
    _st["sess"] = session
    try:
        import machine
        _st["cause"] = machine.reset_cause()
    except Exception:
        pass
    if ssid is not None:
        _st["ip"] = _wifi(ssid, wifi_pw, timeout_s, pm_none)
    cfg.setdefault("trace_max", 0)  # no per-walk sonar trace in RAM: telemetry carries the distance at 5 Hz
    dgbridge.start(dog, sonar=sonar, imu=imu, battery=battery, spawn=False, **cfg)
    _connect()
    print("DGMQTT READY", _st["ip"], _st["boot"])
    try:
        dgbridge.serve(poll)
    finally:
        try:
            _pub("status", '{"robot_id":"%s","connection":"offline","boot_id":"%s"}' % (_st["rid"], _st["boot"]),
                 True)
            _c.disconnect()
        except Exception:
            pass


def status():
    return dict(_st, version=VERSION)

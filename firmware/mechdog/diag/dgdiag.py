# dgdiag - Wi-Fi fault isolation for Hiwonder MechDog (MicroPython 1.21, ESP32). DIAGNOSTIC ONLY.
#
# NEVER moves the robot: it does not import HW_MechDog and never touches the `mechdog` object. Whether the servos
# were initialised at boot is decided by dg_main.py (flag file /dg_noservo).
#
# E1 (bridge=...): the PRODUCTION dgbridge.loop_once() (unchanged module) runs every cycle in this thread, exactly
# like dgbridge.serve(poll) under dgmqtt (loop_once -> network step -> sleep 20 ms), with the real ultrasonic and
# IMU objects. dgbridge gets a _NoDog instead of `mechdog`: its move() only counts calls, so no code path can reach
# the servos. No command source exists (no MQTT subscription, no dgnet), dgbridge.log_file=None (no flash writes),
# trace_max=0 (as dgmqtt). The sensor objects are wrapped to time every call (I2C) and count exceptions.
#
# Everything is printed to the USB serial port (1 line per second + one line per event); the PC records it to a
# file in real time, so the record survives a Wi-Fi loss. Nothing is written to the robot flash while it runs.
#
# Started over the USB raw REPL by `python -m localization.robot.wifi_diag` (credentials passed in the call only):
#   import dgdiag; dgdiag.run(ssid, pw, secs=600, mqtt=None | (host, port, user, pw), tel_ms=0 | 200, ...)
# USB Ctrl-C ends it (MQTT socket closed, Wi-Fi left as it is).
#
# M3 (0.3.0, 2026-11-23): the MicroPython run of the Arduino A-3 conditions. Same E1 path, plus
#   bridge_cfg = {"idle_imu_ms": 200, "idle_sonar_ms": 200} -> passed to dgbridge.start(**cfg) (CFG of this run
#                only; dgbridge.py is unchanged). NOTE: the factory QMI8658 object runs its OWN reader thread at its
#                own rate; read_gyro_data() / read_angle() return its values, so the IMU bus rate is not set here.
#   drops = (120, 300) -> at these seconds since start w.disconnect() is called once each (as the Arduino
#                `wifi drop` command); the normal rejoin logic below brings Wi-Fi back.
#   topic = a diag topic on the separate test broker (anonymous); tel_exact = True -> every payload is exactly
#                tel_bytes long and carries the current gz / roll-pitch / sonar values (as the A-3 640 B payload).
#
# Lines (t = robot ticks_ms):
#   DG t= up=<s since start> st=<wlan.status()> conn=<0/1> rssi=<dBm|-> idf=<free>/<largest>/<low-water> (bytes,
#      ESP-IDF data heap = what Wi-Fi/lwIP allocate from) gc=<MicroPython GC heap free> bat=<mV> mq=<-|0|1>
#      lmax=<longest loop iteration in the last second, ms> lavg=<mean, ms> n=<iterations> rc=<rejoin attempts>
#      wd=<Wi-Fi drops> md=<MQTT drops> mc=<MQTT connects> tx=<publishes> txe=<publish errors> rx=<packets read>
#      pq=<PINGREQs sent> pr=<PINGRESPs read> lra=<ms since last PINGRESP (or since connect), - if no session>
#      (with telemetry) ptu=<duration of each publish() call in this second, us, comma list; failed ones too>
#      pim=<longest interval between publish starts in this second, ms>
#      (with bridge) bl=<longest loop_once() this second, us> bla=<mean, us> bp=<longest>/<shortest period between
#      loop_once() starts, ms> so|gy|an=<calls>/<exceptions>/<longest call us>/<calls over SLOW_US>/<mean call us>/
#      <returned values outside the valid range: getDistance raw outside sonar_raw_min..max, 0 for the IMU> for
#      getDistance / read_gyro_data / read_angle (0.2.1 added the last two fields), be=<dgbridge sonar_err>/<imu_err>/<loop_err> (cumulative)
#      cm=<calibrated sonar cm or -> bm=<dgbridge mode> mv=<_NoDog.move calls>/<non-zero calls> (cumulative)
#      (0.3.0) gz=<dgbridge gyro z, dps or -> ang=<read_angle() values, comma list or -> (IMU value check)
#   EV cmd_wifi_drop n=<k> at=<s>: scheduled drop (M3)
#   EV mqtt resp_stale / resp_ok: no PINGRESP for > RESP_STALE_MS while the session is up (logged only, no drop)
#   EV t= <event ...>           Wi-Fi status change (polled every 100 ms), rejoin, MQTT up/down, errors
# wlan.status() codes (MicroPython esp32): 1000 IDLE, 1001 CONNECTING, 1010 GOT_IP, 200 BEACON_TIMEOUT,
#   201 NO_AP_FOUND, 202 WRONG_PASSWORD, 203 ASSOC_FAIL, 204 HANDSHAKE_TIMEOUT, other = ESP-IDF disconnect reason.

import gc
import time

VERSION = "0.3.0"
LOOP_MS = 20               # same cycle as the dgbridge control loop
WIFI_POLL_MS = 100
PRINT_MS = 1000
REJOIN_GRACE_MS = 3000     # let the driver's own reconnect try first
REJOIN_TIMEOUT_MS = 10000
REJOIN_GAP_MS = 5000
MQTT_RETRY_MS = 3000
PING_MS = 2000             # MQTT PINGREQ period (same in C1 and C2, so telemetry is the only difference)
KEEPALIVE_S = 5            # same as dgmqtt
SLOW_US = 10000            # a sensor call longer than this is counted as slow (E1)
RESP_STALE_MS = 3 * PING_MS  # 3 missed PINGRESPs -> log resp_stale (diagnostic only)
SOCK_TIMEOUT_S = 0.4       # same as dgmqtt
CONNECT_TIMEOUT_S = 3.0    # same as dgmqtt

_running = False


def _idf():
    try:
        import esp32
        h = esp32.idf_heap_info(esp32.HEAP_DATA)
        return sum(x[1] for x in h), max(x[2] for x in h), sum(x[3] for x in h)
    except Exception:
        return -1, -1, -1


def _bat():
    try:
        import Hiwonder
        return int(Hiwonder.Battery_power())
    except Exception:
        return -1


def _ev(*a):
    print("EV t=%d" % time.ticks_ms(), *a)


class _NoDog:
    """Stand-in for the MechDog object given to dgbridge in E1: never touches the servos."""

    def __init__(self):
        self.n = 0
        self.nz = 0

    def move(self, step, turn):
        self.n += 1
        if step or turn:
            self.nz += 1
            _ev("BUG nodog move", step, turn)  # should never happen: no command source exists


class _Probe:
    """Wraps a sensor object; times the named methods. Per second: calls, exceptions, longest us, calls over SLOW_US,
    total us (-> mean), returned values outside `valid` (lo, hi) (only for methods given a range)."""

    def __init__(self, obj, names, valid=None):
        self._o = obj
        self.st = {}
        valid = valid or {}
        for nm in names:
            self.st[nm] = [0, 0, 0, 0, 0, 0]
            setattr(self, nm, self._wrap(nm, valid.get(nm)))

    def _wrap(self, nm, rng):
        f = getattr(self._o, nm)
        s = self.st[nm]

        def w(*a):
            tu = time.ticks_us()
            try:
                v = f(*a)
            except Exception:
                s[1] += 1
                raise
            finally:
                d = time.ticks_diff(time.ticks_us(), tu)
                s[0] += 1
                s[4] += d
                if d > s[2]:
                    s[2] = d
                if d > SLOW_US:
                    s[3] += 1
            if rng is not None:
                try:
                    if not (rng[0] <= float(v) <= rng[1]):
                        s[5] += 1
                except Exception:
                    s[5] += 1
            return v
        return w

    def take(self, nm):
        """calls/exceptions/longest us/slow/mean us/invalid (then reset)."""
        s = self.st[nm]
        r = "%d/%d/%d/%d/%d/%d" % (s[0], s[1], s[2], s[3], s[4] // s[0] if s[0] else 0, s[5])
        for i in range(6):
            s[i] = 0
        return r


def _client_cls():
    from umqtt.simple import MQTTClient

    class _C(MQTTClient):
        """umqtt.simple with a TCP connect timeout and a read/write timeout (as dgmqtt._Client)."""

        def connect(self, clean_session=True):
            import socket
            s = socket.socket()
            try:
                s.settimeout(CONNECT_TIMEOUT_S)
                s.connect(socket.getaddrinfo(self.server, self.port)[0][-1])
            except Exception:
                s.close()
                raise
            self.sock = s
            premsg = bytearray(b"\x10\0\0\0\0\0")
            msg = bytearray(b"\x04MQTT\x04\x02\0\0")
            sz = 10 + 2 + len(self.client_id)
            msg[6] = clean_session << 1
            if self.user is not None:
                sz += 2 + len(self.user) + 2 + len(self.pswd)
                msg[6] |= 0xC0
            msg[7] |= self.keepalive >> 8
            msg[8] |= self.keepalive & 0x00FF
            i = 1
            while sz > 0x7F:
                premsg[i] = (sz & 0x7F) | 0x80
                sz >>= 7
                i += 1
            premsg[i] = sz
            self.sock.write(premsg, i + 2)
            self.sock.write(msg)
            self._send_str(self.client_id)
            if self.user is not None:
                self._send_str(self.user)
                self._send_str(self.pswd)
            resp = self.sock.read(4)
            if not resp or resp[0] != 0x20 or resp[1] != 0x02:
                raise OSError("bad connack")
            if resp[3] != 0:
                raise OSError("connack rc %d" % resp[3])
            self.sock.settimeout(SOCK_TIMEOUT_S)
            return resp[2] & 1

        def wait_msg(self):
            res = self.sock.read(1)
            self.sock.settimeout(SOCK_TIMEOUT_S)  # check_msg() set non-blocking: restore the timeout
            if res is None:
                return None
            if res == b"":
                raise OSError(-1)
            if res == b"\xd0":  # PINGRESP
                self.sock.read(1)
                return 0xD0
            op = res[0]
            sz = self._recv_len()
            if sz:
                self.sock.read(sz)  # nothing is subscribed: drop anything else
            return op

    return _C


def _fnum(v, fmt="%.2f"):
    try:
        return fmt % float(v)
    except Exception:
        return None


def _angle(v):
    try:
        return ",".join("%.2f" % float(x) for x in v)
    except Exception:
        return None


def run(ssid, pw, secs=600, mqtt=None, tel_ms=0, tel_bytes=640, rejoin=True, idf_log=None, robot_id="mechdog-01",
        bridge=None, bridge_cfg=None, drops=(), topic=None, tel_exact=False):
    """mqtt: None (Wi-Fi only) or (host, port, user, password). tel_ms: 0 = no telemetry, 200 = 5 Hz.
    bridge: None, or {"sonar": I2CSonar, "imu": QMI8658, "battery": callable} -> E1 (see the header).
    idf_log: None or 'error' / 'warning' / 'info' -> ESP-IDF driver log on the USB UART (disconnect reasons).
    bridge_cfg: dgbridge CFG overrides for this run (dgbridge.start(**cfg)). drops: seconds since start at which Wi-Fi
    is dropped once (w.disconnect()). topic: publish topic (default dogistics/robots/<id>/telemetry).
    tel_exact: payload exactly tel_bytes long, with the current sensor values (M3)."""
    global _running
    import network
    _running = True
    esp = None
    if idf_log:
        try:
            import esp
            esp.osdebug(0, {"error": esp.LOG_ERROR, "warning": esp.LOG_WARNING, "info": esp.LOG_INFO}[idf_log])
        except Exception as e:  # noqa
            print("EV t=%d idf_log_err %r" % (time.ticks_ms(), e))
            esp = None
    gc.collect()
    f = _idf()
    bd = sp = ip = nd = None
    if bridge is not None:
        import dgbridge as bd
        nd = _NoDog()
        sp = _Probe(bridge["sonar"], ("getDistance",), valid={"getDistance": (
            bd.CFG["sonar_raw_min"], bd.CFG["sonar_raw_max"])}) if bridge.get("sonar") is not None else None
        ip = _Probe(bridge["imu"], ("read_gyro_data", "read_angle")) if bridge.get("imu") is not None else None
        bd.start(nd, sonar=sp, imu=ip, battery=bridge.get("battery"), spawn=False, log_file=None, trace_max=0,
                 **(bridge_cfg or {}))
        print("EV t=%d bridge start v=%s loop_ms=%d sonar_ms=%d imu_ms=%d idle_slow=%s idle_sonar_ms=%d "
              "idle_imu_ms=%d sonar=%d imu=%d mode=%s" % (
                  time.ticks_ms(), bd.VERSION, bd.CFG["loop_ms"], bd.CFG["sonar_ms"], bd.CFG["imu_ms"],
                  bd.CFG.get("idle_slow"), bd.CFG.get("idle_sonar_ms", -1), bd.CFG.get("idle_imu_ms", -1),
                  sp is not None, ip is not None, bd._S["mode"] if bd._S["pending"] is None else bd._S["pending"][0]))
    bl_max = bl_sum = bl_n = 0
    bp_max = 0
    bp_min = 1 << 30
    t_lb = None
    drops = sorted(int(x) for x in drops)
    di = 0  # next scheduled drop
    print("DGDIAG START v=%s mode=%s tel_ms=%d tel_bytes=%d exact=%d rejoin=%d idf_log=%s secs=%d drops=%s bat=%d gc=%d "
          "idf=%d/%d/%d" % (
              VERSION, ("wifi+mqtt" if mqtt else "wifi") + ("+bridge" if bd else ""), tel_ms, tel_bytes, tel_exact,
              rejoin, idf_log, secs, ",".join(str(x) for x in drops) or "-", _bat(), gc.mem_free(), f[0], f[1], f[2]))
    w = network.WLAN(network.STA_IF)
    w.active(True)
    try:
        w.config(pm=w.PM_NONE)  # power save off, as dgmqtt
    except Exception:
        pass
    C = _client_cls() if mqtt else None
    topic = (topic or ("dogistics/robots/%s/telemetry" % robot_id)).encode()
    pad = "x" * max(0, tel_bytes - 90)
    c = None
    st = {"rc": 0, "wd": 0, "md": 0, "mc": 0, "tx": 0, "txe": 0, "rx": 0, "pq": 0, "pr": 0}
    t_lrx = None  # tick of the last PINGRESP (or of the connect)
    stale = False
    t0 = time.ticks_ms()
    t_wpoll = t_print = t_tel = t_ping = t0
    t_mretry = t0
    t_lost = None
    rj_t0 = None
    t_next_rj = t0
    lmax = lsum = n = 0
    seq = 0
    ptu = []       # publish() durations this second (us)
    t_pub = None   # tick of the last publish start
    pim = 0
    prev = None
    conn = False

    def _join():
        try:
            w.disconnect()  # a driver left mid-(re)connect raises "Wifi Internal Error" on connect()
        except Exception:
            pass
        try:
            w.connect(ssid, pw)
        except OSError as e:
            _ev("join_err", repr(e), "-> active toggle")
            w.active(False)
            time.sleep_ms(300)
            w.active(True)
            w.connect(ssid, pw)

    def _drop(why):
        nonlocal c, t_lrx, stale, t_pub
        t_pub = None
        t_lrx = None
        stale = False
        st["md"] += 1
        f = _idf()
        _ev("mqtt down", why, "st=%d idf=%d/%d/%d gc=%d" % (w.status(), f[0], f[1], f[2], gc.mem_free()))
        try:
            c.sock.close()
        except Exception:
            pass
        c = None

    _join()
    rj_t0 = t0  # the first join is timed like a rejoin
    try:
        while _running and time.ticks_diff(time.ticks_ms(), t0) < secs * 1000:
            now = it0 = time.ticks_ms()
            # --- production control cycle (E1): dgbridge.loop_once(), error handling as dgbridge.serve()
            if bd is not None:
                if t_lb is not None:
                    p = time.ticks_diff(now, t_lb)
                    if p > bp_max:
                        bp_max = p
                    if p < bp_min:
                        bp_min = p
                t_lb = now
                tu = time.ticks_us()
                try:
                    bd.loop_once()
                except Exception as e:  # noqa
                    bd._S["loop_err"] += 1
                    bd._S["last_error"] = "loop:%s" % e
                    bd._move(0, 0)
                    bd._S["estop"], bd._S["estop_reason"] = True, "loop_error"
                    bd._S["mode"] = "idle"
                    _ev("bridge loop_err %r" % e)
                d = time.ticks_diff(time.ticks_us(), tu)
                bl_sum += d
                bl_n += 1
                if d > bl_max:
                    bl_max = d
            # --- scheduled Wi-Fi drop (M3, as the Arduino `wifi drop` command)
            if di < len(drops) and time.ticks_diff(now, t0) >= drops[di] * 1000:
                di += 1
                _ev("cmd_wifi_drop n=%d at=%d st=%d" % (di, drops[di - 1], w.status()))
                try:
                    w.disconnect()
                except Exception as e:  # noqa
                    _ev("cmd_wifi_drop err %r" % e)
            # --- Wi-Fi state (100 ms)
            if time.ticks_diff(now, t_wpoll) >= WIFI_POLL_MS:
                t_wpoll = now
                s = w.status()
                if s != prev:
                    f = _idf()
                    _ev("wifi", prev, "->", s, "idf=%d/%d/%d" % f)
                    prev = s
                was, conn = conn, w.isconnected()
                if was and not conn:
                    st["wd"] += 1
                    t_lost = now
                    t_next_rj = time.ticks_add(now, REJOIN_GRACE_MS)
                    if c is not None:
                        _drop("wifi_lost")
                if conn and not was:
                    rssi = ch = None
                    try:
                        rssi = w.status("rssi")
                        ch = w.config("channel")
                    except Exception:
                        pass
                    _ev("wifi up ip=%s ch=%s rssi=%s join_ms=%s down_ms=%s" % (
                        w.ifconfig()[0], ch, rssi, None if rj_t0 is None else time.ticks_diff(now, rj_t0),
                        None if t_lost is None else time.ticks_diff(now, t_lost)))
                    rj_t0 = None
            # --- rejoin (non-blocking: the 1 s record continues while the driver works)
            if not conn and rejoin:
                if rj_t0 is not None:
                    if time.ticks_diff(now, rj_t0) > REJOIN_TIMEOUT_MS:
                        f = _idf()
                        _ev("rejoin timeout st=%d idf=%d/%d/%d gc=%d" % (w.status(), f[0], f[1], f[2], gc.mem_free()))
                        rj_t0 = None
                        t_next_rj = time.ticks_add(now, REJOIN_GAP_MS)
                elif time.ticks_diff(now, t_next_rj) >= 0:
                    st["rc"] += 1
                    f = _idf()
                    _ev("rejoin start n=%d st=%d idf=%d/%d/%d gc=%d" % (st["rc"], w.status(), f[0], f[1], f[2],
                                                                       gc.mem_free()))
                    rj_t0 = now
                    try:
                        _join()
                    except Exception as e:  # noqa
                        _ev("rejoin err", repr(e))
            # --- MQTT
            if C is not None and conn:
                if c is None and time.ticks_diff(now, t_mretry) >= 0:
                    t_mretry = time.ticks_add(now, MQTT_RETRY_MS)
                    gc.collect()
                    ta = time.ticks_ms()
                    try:
                        host, port, user, mpw = mqtt
                        c = C("%s-diag-%d" % (robot_id, time.ticks_ms() & 0xFFFF), host, port=port, user=user,
                              password=mpw, keepalive=KEEPALIVE_S)
                        c.connect(clean_session=True)
                        st["mc"] += 1
                        f = _idf()
                        _ev("mqtt up ms=%d n=%d idf=%d/%d/%d" % (time.ticks_diff(time.ticks_ms(), ta), st["mc"],
                                                                 f[0], f[1], f[2]))
                        t_ping = t_tel = t_lrx = time.ticks_ms()
                        stale = False
                    except Exception as e:  # noqa
                        _ev("mqtt connect_fail ms=%d %r st=%d" % (time.ticks_diff(time.ticks_ms(), ta), e, w.status()))
                        try:
                            c.sock.close()
                        except Exception:
                            pass
                        c = None
                if c is not None:
                    try:
                        for _ in range(3):
                            op = c.check_msg()
                            if op is None:
                                break
                            st["rx"] += 1
                            if op == 0xD0:
                                st["pr"] += 1
                                t_lrx = time.ticks_ms()
                                if stale:
                                    stale = False
                                    _ev("mqtt resp_ok pq=%d pr=%d" % (st["pq"], st["pr"]))
                        if tel_ms and time.ticks_diff(now, t_tel) >= tel_ms:
                            t_tel = now
                            seq += 1
                            if tel_exact:
                                gz = cm = ang = None
                                if bd is not None:
                                    gz = _fnum(bd._S.get("gz"))
                                    ang = _angle(bd._S.get("angle"))
                                    cm = _fnum(bd._S["sonar_cm"], "%.1f") if bd._sonar_ok(now) else None
                                head = ('{"robot_id":"%s","diag":1,"seq":%d,"t_ms":%d,"gz":%s,"angle":[%s],'
                                        '"sonar_cm":%s,"pad":"' % (robot_id, seq, now, gz or "null", ang or "",
                                                                   cm or "null"))
                                msg = head + "x" * max(0, tel_bytes - len(head) - 2) + '"}'
                            else:
                                msg = '{"robot_id":"%s","diag":1,"seq":%d,"t_ms":%d,"pad":"%s"}' % (robot_id, seq, now, pad)
                            if t_pub is not None and time.ticks_diff(now, t_pub) > pim:
                                pim = time.ticks_diff(now, t_pub)
                            t_pub = now
                            tu = time.ticks_us()
                            try:
                                c.publish(topic, msg)
                                st["tx"] += 1
                            except Exception:
                                st["txe"] += 1
                                raise
                            finally:
                                ptu.append(time.ticks_diff(time.ticks_us(), tu))
                        if time.ticks_diff(now, t_ping) >= PING_MS:
                            t_ping = now
                            c.ping()
                            st["pq"] += 1
                        if not stale and t_lrx is not None and time.ticks_diff(now, t_lrx) > RESP_STALE_MS:
                            stale = True
                            f = _idf()
                            _ev("mqtt resp_stale age=%d pq=%d pr=%d st=%d idf=%d/%d/%d" % (
                                time.ticks_diff(now, t_lrx), st["pq"], st["pr"], w.status(), f[0], f[1], f[2]))
                    except Exception as e:  # noqa
                        _drop("io:%r" % e)
            # --- 1 s record
            d = time.ticks_diff(time.ticks_ms(), it0)
            lsum += d
            n += 1
            if d > lmax:
                lmax = d
            if time.ticks_diff(now, t_print) >= PRINT_MS:
                t_print = now
                rssi = "-"
                if conn:
                    try:
                        rssi = w.status("rssi")
                    except Exception:
                        pass
                f = _idf()
                tel = (" ptu=%s pim=%d" % (",".join(str(x) for x in ptu) or "-", pim)) if tel_ms else ""
                if bd is not None:
                    S = bd._S
                    cm = S["sonar_cm"] if bd._sonar_ok(now) else None
                    tel += " bl=%d bla=%d bp=%d/%d so=%s gy=%s an=%s be=%d/%d/%d cm=%s bm=%s mv=%d/%d gz=%s ang=%s" % (
                        bl_max, bl_sum // max(1, bl_n), bp_max, bp_min if bl_n > 1 else 0,
                        sp.take("getDistance") if sp else "-", ip.take("read_gyro_data") if ip else "-",
                        ip.take("read_angle") if ip else "-", S["sonar_err"], S["imu_err"], S["loop_err"],
                        "-" if cm is None else "%.1f" % cm, S["mode"], nd.n, nd.nz,
                        _fnum(S.get("gz")) or "-", _angle(S.get("angle")) or "-")
                    bl_max = bl_sum = bl_n = bp_max = 0
                    bp_min = 1 << 30
                print("DG t=%d up=%d st=%d conn=%d rssi=%s idf=%d/%d/%d gc=%d bat=%d mq=%s lmax=%d lavg=%d n=%d "
                      "rc=%d wd=%d md=%d mc=%d tx=%d txe=%d rx=%d pq=%d pr=%d lra=%s" % (
                          now, time.ticks_diff(now, t0) // 1000, w.status(), conn, rssi, f[0], f[1], f[2],
                          gc.mem_free(), _bat(), "-" if C is None else (1 if c is not None else 0), lmax,
                          lsum // max(1, n), n, st["rc"], st["wd"], st["md"], st["mc"], st["tx"], st["txe"], st["rx"],
                          st["pq"], st["pr"], "-" if t_lrx is None else time.ticks_diff(now, t_lrx)) + tel)
                lmax = lsum = n = 0
                ptu = []
                pim = 0
            time.sleep_ms(LOOP_MS)
    finally:
        _running = False
        if bd is not None:
            try:
                bd.shutdown()  # _running False + move(0, 0) on the _NoDog
            except Exception:
                pass
            print("EV t=%d bridge end loops=%d err=%d/%d/%d estop=%s last_error=%s mv=%d/%d" % (
                time.ticks_ms(), bd._S["loops"], bd._S["sonar_err"], bd._S["imu_err"], bd._S["loop_err"],
                bd._S["estop_reason"], bd._S["last_error"], nd.n, nd.nz))
        if c is not None:
            try:
                c.disconnect()
            except Exception:
                pass
            try:
                c.sock.close()
            except Exception:
                pass
        if esp is not None:
            try:
                esp.osdebug(None)
            except Exception:
                pass
        f = _idf()
        print("DGDIAG END t=%d st=%d rc=%d wd=%d md=%d mc=%d tx=%d txe=%d idf=%d/%d/%d gc=%d" % (
            time.ticks_ms(), w.status(), st["rc"], st["wd"], st["md"], st["mc"], st["tx"], st["txe"], f[0], f[1],
            f[2], gc.mem_free()))

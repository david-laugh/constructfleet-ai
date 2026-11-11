# Dogistics bridge - Wi-Fi UDP transport for dgbridge.py (MicroPython, ESP32)
#
# Started once over the USB raw REPL (credentials are passed in the call, never stored on the robot):
#     import dgnet; dgnet.run(ssid, password, token, port=9750, imu=..., sonar=..., dog=..., battery=...)
# run() joins Wi-Fi, opens a non-blocking UDP socket, prints "DGNET READY <ip>" and then runs the dgbridge
# control loop IN THE CALLING THREAD (dgbridge.serve) with the datagram handler as its per-cycle poll.
# One thread only: with Wi-Fi active the ESP-IDF heap has no room for another thread stack (measured 2026-11-11).
# After READY the USB cable can be removed. USB Ctrl-C (KeyboardInterrupt) ends the loop with move(0,0).
#
# PC datagrams: {"id": 12, "tok": "<session token>", "op": "forward", "a": [seq, step_mm, ms]}
# Replies:      {"id": 12, "ok": true, "r": <return value>}
# Only whitelisted dgbridge functions can be called. Every authenticated datagram counts as a heartbeat
# (dgbridge.hb()); when the PC goes silent the dgbridge heartbeat timeout stops any motion. Replies are cached by
# id, so a retried request is not executed twice.
#
# 0.3.0 Wi-Fi watch (2026-11-11 field run: the robot dropped off the router after a walk while the control loop kept
# running, and never came back): power save off (PM_NONE), link checked every WATCH_MS; when down, the driver is asked
# to reconnect with its current config (w.connect() without arguments: no credentials are kept in Python) every
# RECONNECT_MS. Transitions go to the dgbridge event log ("wifi down <status>", "wifi up <ip>").

import json
import socket
import time

import dgbridge

VERSION = "0.3.1"  # 0.3.1: heap in status() for the UDP vs MQTT comparison
OPS = ("hb", "status", "forward", "turn", "calib", "stop", "estop", "clear_estop", "result", "poll", "ping")

_st = {"running": False, "ip": None, "port": None, "rx": 0, "bad": 0, "err": None, "peer": None, "drops": 0,
       "reconnects": 0}
WATCH_MS = 1000
RECONNECT_MS = 4000
_w = None
_wt = {"check": 0, "down": None, "retry": 0}
_tok = None
_sock = None
_cache = []


def _wifi(ssid, password, timeout_s):
    global _w
    import network
    w = _w = network.WLAN(network.STA_IF)
    w.active(True)
    try:
        w.config(pm=w.PM_NONE)  # power save off: fewer missed datagrams while walking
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


def _handle(data, addr):
    try:
        m = json.loads(data)
    except Exception:
        _st["bad"] += 1
        return None
    if m.get("tok") != _tok:
        _st["bad"] += 1
        return None
    mid = m.get("id")
    for k, v in _cache:
        if k == mid:
            return v
    _st["rx"] += 1
    _st["peer"] = addr[0]
    dgbridge.hb()
    op = m.get("op")
    a = m.get("a") or []
    if op not in OPS:
        out = {"id": mid, "ok": False, "err": "unknown_op"}
    else:
        try:
            if op == "ping":
                r = {"t_ms": time.ticks_ms(), "net": status()}
            else:
                r = getattr(dgbridge, op)(*a)
            out = {"id": mid, "ok": True, "r": r}
        except Exception as e:  # noqa
            out = {"id": mid, "ok": False, "err": str(e)}
    b = json.dumps(out).encode()
    _cache.append((mid, b))
    if len(_cache) > 8:
        del _cache[0]
    return b


def _watch():
    """Detect a lost association and ask the driver to rejoin (never blocks)."""
    now = time.ticks_ms()
    if _w is None or time.ticks_diff(now, _wt["check"]) < WATCH_MS:
        return
    _wt["check"] = now
    try:
        up = _w.isconnected()
        if up:
            if _wt["down"] is not None:
                ip = _w.ifconfig()[0]
                _st["ip"] = ip
                dgbridge._log("wifi up", ip, "after_ms=%d" % time.ticks_diff(now, _wt["down"]))
                _wt["down"] = None
            return
        if _wt["down"] is None:
            _wt["down"] = now
            _wt["retry"] = now
            _st["drops"] += 1
            dgbridge._log("wifi down", "status=%s" % _w.status())
        elif time.ticks_diff(now, _wt["retry"]) >= RECONNECT_MS:
            _wt["retry"] = now
            _st["reconnects"] += 1
            try:
                _w.disconnect()
            except Exception:
                pass
            _w.connect()
    except Exception as e:  # noqa
        _st["err"] = str(e)


def poll_once(max_packets=4):
    """Handle the datagrams waiting on the socket (non-blocking)."""
    _watch()
    for _ in range(max_packets):
        try:
            data, addr = _sock.recvfrom(512)
        except OSError:
            return  # EAGAIN: nothing waiting
        try:
            b = _handle(data, addr)
            if b is not None:
                _sock.sendto(b, addr)
        except Exception as e:  # noqa
            _st["err"] = str(e)


def open_socket(token, port):
    global _tok, _sock
    _tok = token
    _sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    _sock.bind(("0.0.0.0", port))
    _sock.setblocking(False)


def run(ssid, password, token, port=9750, dog=None, sonar=None, imu=None, battery=None, timeout_s=25, **cfg):
    """Join Wi-Fi, start the bridge (gyro calibration, robot must stand still) and serve until interrupted."""
    ip = _wifi(ssid, password, timeout_s)
    open_socket(token, port)
    _st.update(running=True, ip=ip, port=port)
    dgbridge.start(dog, sonar=sonar, imu=imu, battery=battery, spawn=False, **cfg)
    print("DGNET READY", ip, port)
    try:
        dgbridge.serve(poll_once)
    finally:
        _st["running"] = False
        try:
            _sock.close()
        except Exception:
            pass


def status():
    import gc
    d = dict(_st, version=VERSION, heap_free=gc.mem_free())
    try:
        import esp32
        h = esp32.idf_heap_info(esp32.HEAP_DATA)
        d["idf_free"], d["idf_largest"], d["idf_min_free"] = sum(x[1] for x in h), max(x[2] for x in h), sum(x[3] for x in h)
    except Exception:
        pass
    return d

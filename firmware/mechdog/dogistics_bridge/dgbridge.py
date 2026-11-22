# Dogistics bridge for Hiwonder MechDog (MicroPython 1.21, "MechDog with ESP32")
#
# Uploaded as a SEPARATE file (/dgbridge.py). The factory main.py / boot.py are NOT modified:
# power-cycling the robot without starting the bridge restores the factory behaviour.
#
# Started from the PC over the USB raw REPL (the factory main.py leaves the REPL idle):
#     import dgbridge; dgbridge.start(mechdog, sonar=i2csonar, imu=..., battery=Hiwonder.Battery_power)
# A control thread then owns every mechdog.move() call. The PC only REQUESTS actions:
#     dgbridge.hb()                       heartbeat (PC must call it while a motion runs)
#     dgbridge.forward(seq, step_mm, ms)  walk forward with move(step_mm, turn) for at most ms
#     dgbridge.turn(seq, deg)             in-place turn with move(0, +-turn_cmd), stopped by gyro yaw
#     dgbridge.backward(seq, step_mm, ms) walk backward with move(-step_mm, 0); NO rear sensor -> short time limit
#     dgbridge.stop() / dgbridge.estop() / dgbridge.clear_estop() / dgbridge.calib(seq)
#     dgbridge.status() / dgbridge.result(seq)
#
# Official API used only: MechDog.move(step_mm, turn_deg) (open loop, parameters are NOT distance/angle),
# I2CSonar.getDistance() (cm, calibrated 2026-11-11 on mechdog-01: sensor = 0.9438*true + 5.21, 10-76 cm),
# QMI8658.read_gyro_data() (deg/s, z = yaw, + = left), read_angle() ([roll, pitch]), Hiwonder.Battery_power() (mV).
#
# Safety on the ROBOT (independent of the PC):
#   * heartbeat timeout  -> stop while moving (link lost, PC crash, cable pulled)
#   * per-command time limit (move <= max_move_ms, turn <= max_turn_ms)
#   * forward refused / stopped when the ultrasonic reading is invalid or older than sonar_stale_ms
#   * forward refused / stopped when the CALIBRATED distance minus margin < stop_cm
#   * distance budget: a forward walk lasts at most (start distance - margin - stop_cm) / v_max_cm_s, so even a
#     sensor that loses the obstacle cannot carry the robot past the stop line (v_max is a conservative bound)
#   * near lock: once a reading < near_cm was seen, a later reading >= near_cm is treated as SUSPECT (the sensor
#     reports false far values, 50-73 cm, inside its near-field blind zone; measured 5.5 cm on 2026-11-11):
#     forward is stopped / refused until a turn of >= near_clear_deg or an operator clear_estop()
#   * walk jump check: while walking forward the distance cannot grow, so a reading more than jump_cm above the
#     smallest 3-sample MEDIAN of this walk is a false echo (single false near readings, e.g. 50 cm in a 74 cm
#     walk, no longer stop the walk; the obstacle line itself still uses every raw reading) (measured while walking at 30-35 cm, 2026-11-11) -> stop;
#     the remaining walk time is also re-budgeted from that smallest reading
#   * stop() / estop(); while e-stop is latched every motion request is rejected
#   * any exception in the control loop -> move(0,0) and e-stop latch
# NOT covered: obstacles beside / behind the robot, drops (stairs, table edges), thin or soft objects, and a robot
# STARTED (or carried) into the blind zone (< ~10 cm) without a close reading first: the operator must check that
# the front is clear (>= near_cm) before the first forward.
#
# Event log (survives a reboot): one short line per start / command result / e-stop / idle heartbeat (every
# log_alive_ms) appended to /dglog.txt (rotated to /dglog.1 at log_max_bytes). Never written while walking.

import _thread
import time

VERSION = "0.4.0+idle2"

CFG = {
    "loop_ms": 20,
    "hb_timeout_ms": 1500,  # 0.3.2: 800 ms tripped on real Wi-Fi gaps (2026-11-11 turn); forward stays budget-capped
    "max_move_ms": 3000,
    "max_turn_ms": 9000,
    "max_back_ms": 1000,     # backward: no sensor looks behind the robot -> time-limited only (<= ~9 cm)
    "max_turn_deg": 90,
    "step_min_mm": 10,
    "step_max_mm": 80,
    "turn_cmd": 30,          # move(0, +-turn_cmd) for in-place turns (team measurement: ~10-11 deg/s)
    "turn_lead_deg": 2.0,    # request stop this much before the target (stop latency)
    "settle_ms": 600,        # wait after move(0,0) before reporting (measured settle 0.36-0.56 s)
    "hold": True,            # heading hold during forward walk (gyro)
    "hold_kp": 2.0,
    "hold_max": 15,
    "ctrl_ms": 60,
    "sonar_ms": 100,
    "sonar_stale_ms": 400,
    "sonar_raw_min": 3.0,
    "sonar_raw_max": 400.0,
    "sonar_a": 0.9438,
    "sonar_b": 5.21,
    "stop_cm": 15.0,         # calibrated distance at which forward motion stops
    "margin_cm": 1.5,        # calibration residual (max 1.1 cm) + reserve
    "imu_ms": 200,
    # 0.4.0+idle1/idle2 (Member 03 experiment, 2026-11-22): while idle (no command running or pending) the sensors
    # are read slowly: gyro z + roll/pitch every idle_imu_ms (values for telemetry, no yaw integration), sonar every
    # idle_sonar_ms. idle2 = team lead's rule "IMU, sonar, battery values are needed, 2-3 per second is enough".
    # forward() always takes a fresh sonar reading before judging the command.
    # Moving modes (forward/turn/backward/calib/settle) read the sensors exactly as before. Hypothesis under test:
    # the 50 Hz idle I2C reads + Wi-Fi traffic trigger the ETIMEDOUT -> ESP-IDF heap exhaustion fault (11-12 report).
    "idle_slow": True,       # False = 0.4.0 behaviour (full-rate sensors while idle): control runs on the same code
    "idle_imu_ms": 400,      # 2.5 Hz
    "idle_sonar_ms": 333,    # 3 Hz
    "v_max_cm_s": 15.0,      # upper bound of forward speed for the distance budget (measured 9.8-12.5 cm/s)
    "near_cm": 30.0,         # near lock threshold (calibrated cm)
    "near_clear_deg": 60.0,  # a completed turn of at least this much releases the near lock
    "trace_max": 40,         # sonar samples kept per forward walk (result "sonar_trace")
    "jump_cm": 10.0,         # walk jump check (see header)
    "log_file": "dglog.txt", # None = no event log
    "log_max_bytes": 8192,
    "log_alive_ms": 30000,
}

_S = {}
_res = []          # finished command results (last 12)
_lock = _thread.allocate_lock()
_dog = None
_sonar = None
_imu = None
_battery = None
_running = False


def _reset_state():
    _S.clear()
    _S.update({
        "ready": False, "mode": "idle", "estop": False, "estop_reason": None,
        "pending": None, "seq": None, "kind": None, "t0": 0, "t_stop": 0, "t_end": 0,
        "step": 0, "turn": 0, "target": 0.0, "y0": 0.0, "reason": None, "plan_ms": 0,
        "yaw": 0.0, "bias": 0.0, "gz": 0.0, "angle": None, "t_last": None,
        "hb": None, "link_ok": False,
        "sonar_raw": None, "sonar_cm": None, "sonar_t": None, "sonar_err": 0, "sonar0": None,
        "near": False, "budget_ms": None, "trace": None, "wmin": None, "t_wmin": 0, "wbuf": None, "wmed": None, "t_log": 0,
        "imu_err": 0, "loop_err": 0, "loops": 0, "t_ctrl": 0, "t_sonar": 0, "t_imu": 0,
        "last_error": None,
    })


_reset_state()


def _now():
    return time.ticks_ms()


def _log(*parts):
    """Append one line to the event log; never raises (flash errors must not affect control)."""
    f = CFG["log_file"]
    if not f:
        return
    try:
        import os
        try:
            if os.stat(f)[6] > CFG["log_max_bytes"]:
                try:
                    os.remove("dglog.1")
                except OSError:
                    pass
                os.rename(f, "dglog.1")
        except OSError:
            pass
        with open(f, "a") as fh:
            fh.write(" ".join(str(x) for x in (_now(),) + parts) + "\n")
    except Exception:
        pass


def _fmt(v):
    return "-" if v is None else "%.1f" % v


def _move(step, turn):
    try:
        _dog.move(step, turn)
    except Exception as e:  # noqa
        _S["last_error"] = "move:%s" % e


def _sonar_true(raw):
    return (raw - CFG["sonar_b"]) / CFG["sonar_a"]


def _sonar_ok(now):
    t = _S["sonar_t"]
    return t is not None and _S["sonar_cm"] is not None and time.ticks_diff(now, t) <= CFG["sonar_stale_ms"]


def _read_sonar(now):
    if _sonar is None:
        return
    try:
        raw = float(_sonar.getDistance())
    except Exception as e:  # noqa
        _S["sonar_err"] += 1
        _S["last_error"] = "sonar:%s" % e
        return
    _S["sonar_raw"] = raw
    if CFG["sonar_raw_min"] <= raw <= CFG["sonar_raw_max"]:
        cm = _sonar_true(raw)
        _S["sonar_cm"] = cm
        _S["sonar_t"] = now
        if cm < CFG["near_cm"]:
            _S["near"] = True
        if _S["mode"] == "forward":
            wb = _S["wbuf"]
            wb.append(cm)
            if len(wb) > 3:
                del wb[0]
            m = sorted(wb)[len(wb) // 2]
            _S["wmed"] = m
            if _S["wmin"] is None or m < _S["wmin"]:
                _S["wmin"], _S["t_wmin"] = m, now
    else:
        cm = None
        _S["sonar_cm"] = None  # invalid / no echo: never treated as free space
    tr = _S["trace"]
    if tr is not None and len(tr) < CFG["trace_max"]:
        tr.append([time.ticks_diff(now, _S["t0"]), raw, None if cm is None else round(cm, 1)])


def _read_imu(now):
    if _imu is None:
        return
    try:
        gz = float(_imu.read_gyro_data()[2])
    except Exception as e:  # noqa
        _S["imu_err"] += 1
        _S["last_error"] = "imu:%s" % e
        return
    t_last = _S["t_last"]
    _S["t_last"] = now
    _S["gz"] = gz
    if t_last is not None:
        dt = time.ticks_diff(now, t_last) / 1000.0
        if 0 < dt < 0.5:
            _S["yaw"] += (gz - _S["bias"]) * dt
    if time.ticks_diff(now, _S["t_imu"]) >= CFG["imu_ms"]:
        _S["t_imu"] = now
        try:
            _S["angle"] = list(_imu.read_angle())
        except Exception:
            _S["imu_err"] += 1


def _finish(reason):
    """Command the stop and enter the settle phase."""
    _move(0, 0)
    _S["t_stop"] = _now()
    _S["reason"] = reason
    _S["mode"] = "settle"


def _report():
    now = _now()
    r = {"seq": _S["seq"], "kind": _S["kind"],
         "status": "completed" if _S["reason"] in ("done", "target") else "stopped",
         "reason": _S["reason"], "run_ms": time.ticks_diff(_S["t_stop"], _S["t0"]),
         "plan_ms": _S["plan_ms"], "step": _S["step"], "turn": _S["turn"],
         "yaw_deg": _S["yaw"] - _S["y0"], "target_deg": _S["target"] if _S["kind"] == "turn" else None,
         "sonar_cm_before": _S["sonar0"], "sonar_cm_after": _S["sonar_cm"] if _sonar_ok(now) else None,
         "budget_ms": _S["budget_ms"] if _S["kind"] == "forward" else None, "near_lock": _S["near"],
         "sonar_trace": _S["trace"], "t_ms": now}
    _res.append(r)
    if len(_res) > 12:
        del _res[0]
    _S["mode"] = "idle"
    _S["seq"] = None
    _S["trace"] = None
    _log("res", r["kind"], r["seq"], r["status"], r["reason"], r["run_ms"], "yaw=%.1f" % r["yaw_deg"],
         "cm0=%s" % _fmt(r["sonar_cm_before"]), "cm1=%s" % _fmt(r["sonar_cm_after"]), "bat=%s" % battery_mv())


def _budget_ms(cm):
    """Longest walk that cannot cross the stop line even at v_max (cm = calibrated distance now)."""
    return int((cm - CFG["margin_cm"] - CFG["stop_cm"]) * 1000.0 / CFG["v_max_cm_s"])


def _forward_block(now):
    """Reason why forward motion is not allowed right now, or None."""
    if not _sonar_ok(now):
        return "sonar_invalid"
    cm = _S["sonar_cm"]
    if cm - CFG["margin_cm"] < CFG["stop_cm"]:
        return "obstacle"
    if _S["near"] and cm >= CFG["near_cm"]:
        return "sonar_suspect"
    return None


def _start_pending(now):
    p = _S["pending"]
    _S["pending"] = None
    kind = p[0]
    _S["kind"], _S["seq"], _S["t0"], _S["y0"], _S["reason"] = kind, p[1], now, _S["yaw"], None
    _S["sonar0"] = _S["sonar_cm"] if _sonar_ok(now) else None
    _S["budget_ms"], _S["trace"] = None, None
    if kind == "forward":
        _S["step"], _S["turn"], _S["plan_ms"], _S["target"] = p[2], 0, p[3], 0.0
        why = _forward_block(now)  # re-checked at start: the request may have waited a cycle
        if why is None:
            _S["budget_ms"] = _budget_ms(_S["sonar_cm"])
            if _S["budget_ms"] < 100:
                why = "obstacle"
        if why is not None:
            _S["t_stop"], _S["reason"], _S["mode"] = now, why, "settle"
            return
        _S["trace"] = []
        _S["wmin"], _S["t_wmin"] = _S["sonar_cm"], now
        _S["wbuf"], _S["wmed"] = [_S["sonar_cm"]], _S["sonar_cm"]
        _S["t_end"] = time.ticks_add(now, min(p[3], _S["budget_ms"]))
        _S["mode"] = "forward"
        _move(p[2], 0)
    elif kind == "turn":
        _S["target"] = p[2]
        _S["turn"] = CFG["turn_cmd"] if p[2] > 0 else -CFG["turn_cmd"]
        _S["step"], _S["plan_ms"] = 0, CFG["max_turn_ms"]
        _S["t_end"] = time.ticks_add(now, CFG["max_turn_ms"])
        _S["mode"] = "turn"
        _move(0, _S["turn"])
    elif kind == "backward":
        _S["step"], _S["turn"], _S["plan_ms"], _S["target"] = -p[2], 0, p[3], 0.0
        _S["t_end"] = time.ticks_add(now, p[3])
        _S["mode"] = "backward"
        _move(-p[2], 0)
    elif kind == "calib":
        _S["mode"] = "calib"
        _S["plan_ms"] = p[2]
        _S["t_end"] = time.ticks_add(now, p[2])
        _S["calib_sum"], _S["calib_n"] = 0.0, 0


def loop_once():
    """One control cycle. Called by the thread every loop_ms (tests call it directly)."""
    now = _now()
    _S["loops"] += 1
    # idle1: full-rate sensors only while a command runs or is about to start (pending -> fresh sonar before start)
    active = not CFG["idle_slow"] or _S["mode"] != "idle" or _S["pending"] is not None
    if active:
        _read_imu(now)
    else:
        _S["t_last"] = None  # yaw integration restarts with the next command (no stale dt)
        if _imu is not None and time.ticks_diff(now, _S["t_imu"]) >= CFG["idle_imu_ms"]:
            _S["t_imu"] = now
            try:
                _S["gz"] = float(_imu.read_gyro_data()[2])  # value only (telemetry); yaw is integrated while moving
                _S["angle"] = list(_imu.read_angle())
            except Exception:
                _S["imu_err"] += 1
    if time.ticks_diff(now, _S["t_sonar"]) >= (CFG["sonar_ms"] if active else CFG["idle_sonar_ms"]):
        _S["t_sonar"] = now
        _read_sonar(now)
    hb = _S["hb"]
    _S["link_ok"] = hb is not None and time.ticks_diff(now, hb) <= CFG["hb_timeout_ms"]
    mode = _S["mode"]
    if mode == "idle":
        if _S["pending"] is not None and not _S["estop"]:
            _start_pending(now)
        elif CFG["log_alive_ms"] and time.ticks_diff(now, _S["t_log"]) >= CFG["log_alive_ms"]:
            _S["t_log"] = now
            _log("alive", "link=%d" % _S["link_ok"], "estop=%d" % _S["estop"], "near=%d" % _S["near"],
                 "cm=%s" % _fmt(_S["sonar_cm"]), "bat=%s" % battery_mv(), "err=%d/%d/%d" % (
                     _S["sonar_err"], _S["imu_err"], _S["loop_err"]), _S["last_error"])
        return
    if mode in ("forward", "turn", "backward") and not _S["link_ok"]:
        _finish("link_timeout")
        return
    if mode == "forward":
        why = _forward_block(now)
        if why is None and _S["wmed"] > _S["wmin"] + CFG["jump_cm"]:
            why = "sonar_suspect"  # distance grew while walking forward: false echo
        if why is not None:
            _finish(why)
            return
        # re-budget from the smallest reading of this walk (only ever shortens the walk)
        t_lim = time.ticks_add(_S["t_wmin"], _budget_ms(_S["wmin"]))
        if time.ticks_diff(t_lim, _S["t_end"]) < 0:
            _S["t_end"] = t_lim
            _S["budget_ms"] = time.ticks_diff(t_lim, _S["t0"])
        if time.ticks_diff(now, _S["t_end"]) >= 0:
            _finish("done" if _S["plan_ms"] <= _S["budget_ms"] else "budget")
            return
        elif CFG["hold"] and _imu is not None and time.ticks_diff(now, _S["t_ctrl"]) >= CFG["ctrl_ms"]:
            _S["t_ctrl"] = now
            err = _S["yaw"] - _S["y0"]
            t = int(max(-CFG["hold_max"], min(CFG["hold_max"], -CFG["hold_kp"] * err)))
            if t != _S["turn"]:
                _S["turn"] = t
                _move(_S["step"], t)
    elif mode == "turn":
        done = (_S["yaw"] - _S["y0"]) * (1 if _S["target"] > 0 else -1)
        if done >= abs(_S["target"]) - CFG["turn_lead_deg"]:
            if abs(_S["target"]) >= CFG["near_clear_deg"]:
                _S["near"] = False  # facing a different direction; the next readings set it again if close
            _finish("target")
        elif time.ticks_diff(now, _S["t_end"]) >= 0:
            _finish("timeout")
    elif mode == "backward":
        if time.ticks_diff(now, _S["t_end"]) >= 0:
            _finish("done")
    elif mode == "calib":
        _S["calib_sum"] += _S["gz"]
        _S["calib_n"] += 1
        if time.ticks_diff(now, _S["t_end"]) >= 0:
            if _S["calib_n"]:
                _S["bias"] = _S["calib_sum"] / _S["calib_n"]
            _S["ready"] = True
            _res.append({"seq": _S["seq"], "kind": "calib", "status": "completed", "reason": "done",
                         "bias": _S["bias"], "n": _S["calib_n"], "t_ms": now})
            _S["mode"], _S["seq"] = "idle", None
    elif mode == "settle":
        if time.ticks_diff(now, _S["t_stop"]) >= CFG["settle_ms"]:
            _report()


def _run():
    global _running
    try:
        while _running:
            try:
                loop_once()
            except Exception as e:  # noqa
                _S["loop_err"] += 1
                _S["last_error"] = "loop:%s" % e
                _move(0, 0)
                _S["estop"], _S["estop_reason"] = True, "loop_error"
                _S["mode"] = "idle"
            time.sleep_ms(CFG["loop_ms"])
    finally:
        _move(0, 0)
        _running = False


# ------------------------------------------------------------------ PC API (called over the raw REPL)
def start(dog, sonar=None, imu=None, battery=None, spawn=True, calib_ms=1500, **cfg):
    """Start the control thread. The robot must stand still (gyro bias calibration). No motion."""
    global _dog, _sonar, _imu, _battery, _running
    if _running:
        return status()
    for k in cfg:
        if k not in CFG:
            raise ValueError("unknown cfg %s" % k)
        CFG[k] = cfg[k]
    _dog, _sonar, _imu, _battery = dog, sonar, imu, battery
    _reset_state()
    del _res[:]
    _move(0, 0)
    _S["pending"] = ("calib", 0, int(calib_ms))
    _S["t_log"] = _now()
    try:
        import machine
        cause = machine.reset_cause()
    except Exception:
        cause = None
    _log("start", VERSION, "reset_cause=%s" % cause, "bat=%s" % battery_mv())
    _running = True
    if spawn:
        try:
            _thread.start_new_thread(_run, ())
        except Exception:
            _running = False  # no control thread -> never report "running" (requests are rejected)
            _S["pending"] = None
            raise
    return status()


def serve(poll=None):
    """Run the control loop in the CALLER's thread (no extra thread: with Wi-Fi active the ESP-IDF heap has
    no room for another thread stack). `poll()` is called every cycle (dgnet datagram handling).
    Call start(..., spawn=False) first. Blocks until shutdown() or KeyboardInterrupt (USB Ctrl-C)."""
    global _running
    try:
        while _running:
            try:
                loop_once()
            except Exception as e:  # noqa
                _S["loop_err"] += 1
                _S["last_error"] = "loop:%s" % e
                _move(0, 0)
                _S["estop"], _S["estop_reason"] = True, "loop_error"
                _S["mode"] = "idle"
            if poll is not None:
                try:
                    poll()
                except Exception as e:  # noqa
                    _S["last_error"] = "poll:%s" % e
            time.sleep_ms(CFG["loop_ms"])
    finally:
        _move(0, 0)
        _running = False


def shutdown():
    global _running
    _move(0, 0)
    _running = False
    return True


def hb():
    _S["hb"] = _now()
    return (_S["mode"], _S["estop"], _S["seq"])


def _reject(seq, reason):
    r = {"seq": seq, "kind": "request", "status": "rejected", "reason": reason, "t_ms": _now()}
    _res.append(r)
    if len(_res) > 12:
        del _res[0]
    return r


def _can_move(seq):
    if not _running:
        return _reject(seq, "bridge_not_running")
    if _S["estop"]:
        return _reject(seq, "estop_latched")
    if not _S["ready"]:
        return _reject(seq, "not_calibrated")
    if _S["mode"] != "idle" or _S["pending"] is not None:
        return _reject(seq, "busy")
    hb()
    return None


def forward(seq, step_mm, ms):
    r = _can_move(seq)
    if r:
        return r
    step_mm, ms = int(step_mm), int(ms)
    if not (CFG["step_min_mm"] <= step_mm <= CFG["step_max_mm"]):
        return _reject(seq, "step_out_of_range")
    if not (100 <= ms <= CFG["max_move_ms"]):
        return _reject(seq, "ms_out_of_range")
    now = _now()
    _S["t_sonar"] = now  # idle1: idle sonar is slower -> always judge the command on a fresh reading
    _read_sonar(now)
    why = _forward_block(now)
    if why is None and _budget_ms(_S["sonar_cm"]) < 100:
        why = "obstacle"
    if why is not None:
        return _reject(seq, why)
    _S["pending"] = ("forward", seq, step_mm, ms)
    return {"seq": seq, "status": "accepted"}


def turn(seq, deg):
    r = _can_move(seq)
    if r:
        return r
    deg = float(deg)
    if not (1.0 <= abs(deg) <= CFG["max_turn_deg"]):
        return _reject(seq, "angle_out_of_range")
    if _imu is None:
        return _reject(seq, "no_imu")
    _S["pending"] = ("turn", seq, deg)
    return {"seq": seq, "status": "accepted"}


def backward(seq, step_mm, ms):
    """Short backward walk. The ultrasonic looks forward only: nothing behind the robot is sensed, so the walk is
    limited by time (max_back_ms) and by the heartbeat timeout only. The operator must keep the rear clear."""
    r = _can_move(seq)
    if r:
        return r
    step_mm, ms = int(step_mm), int(ms)
    if not (CFG["step_min_mm"] <= step_mm <= CFG["step_max_mm"]):
        return _reject(seq, "step_out_of_range")
    if not (100 <= ms <= CFG["max_back_ms"]):
        return _reject(seq, "ms_out_of_range")
    _S["pending"] = ("backward", seq, step_mm, ms)
    return {"seq": seq, "status": "accepted"}


def calib(seq, ms=1500):
    if _S["mode"] != "idle" or _S["pending"] is not None:
        return _reject(seq, "busy")
    _S["pending"] = ("calib", seq, int(ms))
    return {"seq": seq, "status": "accepted"}


def stop():
    _S["pending"] = None
    _move(0, 0)  # immediate, from the caller's thread as well
    if _S["mode"] in ("forward", "turn", "backward"):
        _finish("stop")
    return True


def estop():
    _S["estop"], _S["estop_reason"] = True, "operator"
    r = stop()
    _log("estop")
    return r


def clear_estop():
    """Operator confirmation (after looking at the robot): clears the e-stop latch AND the near lock."""
    if _S["mode"] != "idle":
        return False
    _S["estop"], _S["estop_reason"], _S["near"] = False, None, False
    return True


def battery_mv():
    if _battery is None:
        return None
    try:
        return int(_battery())
    except Exception:
        return None


def status():
    now = _now()
    return {"version": VERSION, "running": _running, "ready": _S["ready"], "mode": _S["mode"],
            "seq": _S["seq"], "estop": _S["estop"], "estop_reason": _S["estop_reason"],
            "link_ok": _S["link_ok"], "near_lock": _S["near"], "yaw_deg": _S["yaw"], "gyro_bias": _S["bias"], "angle": _S["angle"],
            "sonar_raw": _S["sonar_raw"], "sonar_cm": _S["sonar_cm"] if _sonar_ok(now) else None,
            "sonar_age_ms": time.ticks_diff(now, _S["sonar_t"]) if _S["sonar_t"] is not None else None,
            "errors": {"sonar": _S["sonar_err"], "imu": _S["imu_err"], "loop": _S["loop_err"]},
            "last_error": _S["last_error"], "loops": _S["loops"], "battery_mv": battery_mv(), "t_ms": now}


def result(seq):
    for r in reversed(_res):
        if r["seq"] == seq:
            return r
    return None


def poll(seq):
    """Heartbeat + result in one call (used while waiting for a motion to finish)."""
    hb()
    return result(seq)

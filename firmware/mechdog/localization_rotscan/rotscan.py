# Dogistics localization - in-place rotation scan for Hiwonder MechDog (MicroPython, ESP32)
#
# Uploaded as a SEPARATE file (/rotscan.py). The factory main.py (BLE app control) is not modified.
# Started from the PC over the USB REPL:
#     import rotscan; rotscan.start(mechdog, sonar=i2csonar, dist=lambda: _SONER_DISTANCE, ...)
# After start() returns, the scan runs in its own thread, so the USB cable can be unplugged during
# the countdown. The robot then works autonomously; the PC only observes through the Wi-Fi camera.
#
# Motion API (Hiwonder docs): mechdog.move(step_mm, angle_deg); step -100..100 (0 = stop),
# angle -30..30 (+ = left / CCW). In-place rotation is not documented, so a small step with a turn
# angle is used ("small-radius turn"). The real yaw per step is MEASURED by the PC camera; the
# commanded values below are not measurements.
#
# Ranging: in the middle of every settle (robot standing still) the ultrasonic distance is sampled
# (median of 3, `dist()` in cm) and logged as ("dist_cm", [step, cm]). The PC pairs it with the camera
# yaw of that standstill to draw a range map. The sonar faces forward like the camera (not calibrated).
#
# Safety: parameter bounds, max steps and max total time, sonar obstacle stop, battery check
# (before start and after every step, at rest), move(0,0) in finally.
# Emergency: rotscan.stop() over USB, or switch the robot power off.

import _thread
import time

VERSION = "0.3.0"

_state = {
    "phase": "idle",       # idle | countdown | rotating | done | aborted | error
    "reason": None,
    "step": 0,
    "steps": 0,
    "params": None,
    "t_start_ms": None,
    "tag": None,           # PC command id (pairs this run's log with the PC scan)
    "log": [],             # (ticks_ms, event, value)
}
_abort = False

LIMITS = {"step_mm": (1, 30), "angle_deg": (-30, 30), "move_ms": (200, 3000), "settle_ms": (0, 5000),
          "steps": (1, 60), "countdown_s": (5, 60), "max_total_s": (5, 300),
          "min_battery_mv": (0, 8400)}


def _log(event, value=None):
    lg = _state["log"]
    lg.append((time.ticks_ms(), event, value))
    if len(lg) > 400:
        del lg[0]


def _led(sonar, r, g, b):
    if sonar is not None:
        try:
            sonar.setRGB(0, r, g, b)
            sonar.setRGB(1, r, g, b)
        except Exception:
            pass


def _battery_mv(battery):
    """Median of 3 readings in mV (single readings jitter by ~300 mV). None if unavailable."""
    if battery is None:
        return None
    try:
        v = sorted(int(battery()) for _ in range(3))
        return v[1]
    except Exception:
        return None


def _dist_cm(dist):
    if dist is None:
        return None
    v = []
    for _ in range(3):
        try:
            d = dist()
            if d is not None:
                v.append(float(d))
        except Exception:
            pass
        time.sleep_ms(40)
    if not v:
        return None
    v.sort()
    return v[len(v) // 2]


def _sleep_checked(ms, t_end, dist, min_dist_cm):
    """Sleep in 50 ms slices. Returns a stop reason or None."""
    end = time.ticks_add(time.ticks_ms(), ms)
    while time.ticks_diff(end, time.ticks_ms()) > 0:
        if _abort:
            return "operator_stop"
        if time.ticks_diff(t_end, time.ticks_ms()) <= 0:
            return "max_total_time"
        if dist is not None and min_dist_cm > 0:
            try:
                d = dist()
                if d is not None and 0 < d < min_dist_cm:
                    return "obstacle_%dcm" % d
            except Exception:
                pass
        time.sleep_ms(50)
    return None


def _run(dog, sonar, dist, p, battery=None):
    global _abort
    reason = None
    t_end = time.ticks_add(time.ticks_ms(), p["max_total_s"] * 1000)
    try:
        _state["phase"] = "countdown"
        _log("countdown", p["countdown_s"])
        for i in range(p["countdown_s"]):
            _led(sonar, 0xff, 0xcc, 0x00) if i % 2 == 0 else _led(sonar, 0, 0, 0)
            reason = _sleep_checked(1000, time.ticks_add(time.ticks_ms(), 10000000), None, 0)
            if reason:
                break
        if not reason:
            t_end = time.ticks_add(time.ticks_ms(), p["max_total_s"] * 1000)
            _state["phase"] = "rotating"
            _state["t_start_ms"] = time.ticks_ms()
            _led(sonar, 0x00, 0x66, 0xff)
            for s in range(p["steps"]):
                _state["step"] = s + 1
                _log("step_start", s + 1)
                dog.move(p["step_mm"], p["angle_deg"])
                reason = _sleep_checked(p["move_ms"], t_end, dist, p["min_dist_cm"])
                dog.move(0, 0)
                _log("step_end", s + 1)
                if reason:
                    break
                half = p["settle_ms"] // 2
                reason = _sleep_checked(half, t_end, dist, p["min_dist_cm"])
                if reason:
                    break
                d = _dist_cm(dist)  # standing still, mid-settle
                if d is not None:
                    _log("dist_cm", [s + 1, d])
                reason = _sleep_checked(p["settle_ms"] - half, t_end, dist, p["min_dist_cm"])
                if reason:
                    break
                mv = _battery_mv(battery)  # measured at rest (after settle), not under walking load
                if mv is not None:
                    _log("battery_mv", mv)
                    if p["min_battery_mv"] > 0 and mv < p["min_battery_mv"]:
                        reason = "battery_low_%dmV" % mv
                        break
    except Exception as e:  # noqa
        reason = "error:%s" % e
    finally:
        try:
            dog.move(0, 0)
        except Exception:
            pass
        _log("stop", reason)
        if reason is None:
            _state["phase"], _state["reason"] = "done", "completed_steps"
            _led(sonar, 0x00, 0xff, 0x00)
        else:
            _state["phase"] = "error" if reason.startswith("error") else "aborted"
            _state["reason"] = reason
            _led(sonar, 0xff, 0x00, 0x00)
        _abort = False


def start(dog, sonar=None, dist=None, step_mm=10, angle_deg=25, move_ms=1200, settle_ms=1200, steps=1,
          countdown_s=15, max_total_s=120, min_dist_cm=8, battery=None, min_battery_mv=7000, tag=None):
    """Validate parameters and start the scan thread. Returns the accepted parameters."""
    global _abort
    if _state["phase"] in ("countdown", "rotating"):
        raise RuntimeError("scan already running")
    p = {"step_mm": step_mm, "angle_deg": angle_deg, "move_ms": move_ms, "settle_ms": settle_ms,
         "steps": steps, "countdown_s": countdown_s, "max_total_s": max_total_s, "min_dist_cm": min_dist_cm,
         "min_battery_mv": min_battery_mv}
    for k, (lo, hi) in LIMITS.items():
        if not (lo <= p[k] <= hi):
            raise ValueError("%s=%s out of range [%s, %s]" % (k, p[k], lo, hi))
    mv = _battery_mv(battery)
    if mv is not None and min_battery_mv > 0 and mv < min_battery_mv:
        raise RuntimeError("battery low: %d mV < %d mV (charge first)" % (mv, min_battery_mv))
    _abort = False
    _state.update(phase="countdown", reason=None, step=0, steps=steps, params=p, t_start_ms=None, log=[], tag=tag)
    _log("battery_mv", mv)
    _thread.start_new_thread(_run, (dog, sonar, dist, p, battery))
    return p


def stop():
    """Request stop (works while the USB cable is connected)."""
    global _abort
    _abort = True


def status(full=False):
    return {"version": VERSION, "phase": _state["phase"], "reason": _state["reason"], "step": _state["step"],
            "steps": _state["steps"], "params": _state["params"], "now_ms": time.ticks_ms(),
            "t_start_ms": _state["t_start_ms"], "tag": _state["tag"],
            "log": _state["log"] if full else _state["log"][-40:]}

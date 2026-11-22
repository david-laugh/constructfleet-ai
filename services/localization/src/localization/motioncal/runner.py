"""M0 check and M1 / M2 trial execution on top of localization.robot.mqtt_link.MechDogMqttLink (no new command
format: the trial calls MechDogMqttLink.move_forward, the same call as `python -m localization.robot --mqtt forward`).

Every function takes the link object as an argument; tests pass a fake. Only the CLI builds a real link, and only
after the operator gave --confirm-motion (run) or asked for the read-only M0 check."""

from __future__ import annotations

import json
import time
from pathlib import Path

from localization.motioncal.schema import (EXPERIMENTS, FW_EXPECTED, FW_NEAR_CM, MIN_BATTERY_MV,
                                           PRE_TRIAL_SONAR_EXTRA_CM, SCHEMA_VERSION, SONAR_VERIFIED_CM, append_row,
                                           fw_budget_need_cm, read_rows, session_path)

HOLD_SOURCE = ("firmware default (dgbridge CFG hold=True, dgbridge.py:60); mqtt-setup passes no cfg "
               "(bridge.py:444-447); the robot does not report it")


def load_session(csv_path: Path) -> dict:
    p = session_path(csv_path)
    if not p.is_file():
        raise FileNotFoundError(f"{p} missing: create the session with `python -m localization.motioncal init`")
    return json.loads(p.read_text(encoding="utf-8"))


def _fw(st: dict) -> str:
    return f"dgbridge {st.get('version')}/dgmqtt {st.get('node_version')}"


def _base_row(sess: dict, exp: str, trial_id: str, st: dict) -> dict:
    return {"data_kind": "REAL", "schema": SCHEMA_VERSION, "session_id": sess["session_id"],
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "robot_id": sess["robot_id"],
            "firmware_version": _fw(st), "battery_voltage": (st["battery_mv"] / 1000.0) if st.get("battery_mv") else None,
            "surface_type": sess["surface_type"], "heading_hold": "on", "heading_hold_source": HOLD_SOURCE,
            "experiment": exp, "trial_id": trial_id, "operator": sess.get("operator"), "usb_cable": sess.get("usb_cable"),
            "marker_sep_m": sess["marker_sep_m"]}


def next_trial_id(csv_path: Path, exp: str) -> str:
    n = sum(1 for r in read_rows(csv_path) if r.get("experiment") == exp)
    return f"{exp}-{n + 1:02d}"


def preflight(link, exp_key: str) -> dict:
    """Read-only checks before a forward trial. ok=False -> the trial must not be sent."""
    e = EXPERIMENTS[exp_key]
    link.request_status()  # STATUS (no motion) refreshes the retained firmware versions
    st = link.get_status()  # raises when telemetry is stale
    son = link.get_ultrasonic_distance(n=5)
    need = fw_budget_need_cm(e.duration_ms) + PRE_TRIAL_SONAR_EXTRA_CM
    cm = son.get("cm")
    checks = [
        ("robot idle", st.get("mode") == "idle", f"mode={st.get('mode')}"),
        ("gyro calibrated / ready", bool(st.get("ready")), f"ready={st.get('ready')}"),
        ("no E-STOP latch", not st.get("estop"), f"estop={st.get('estop')} reason={st.get('estop_reason')}"),
        ("no near lock", not st.get("near_lock"), f"near_lock={st.get('near_lock')} (CLEAR_ESTOP releases it)"),
        ("battery >= %.1f V" % (MIN_BATTERY_MV / 1000), (st.get("battery_mv") or 0) >= MIN_BATTERY_MV,
         f"battery_mv={st.get('battery_mv')}"),
        ("sonar valid, single echo", bool(son.get("valid")) and not son.get("multi_echo"),
         f"valid={son.get('valid')} multi_echo={son.get('multi_echo')} samples={son.get('samples_cm')}"),
        (f"sonar in verified range {SONAR_VERIFIED_CM[0]}-{SONAR_VERIFIED_CM[1]} cm",
         bool(son.get("in_verified_range")), f"cm={cm}"),
        (f"reflector far enough: >= {need:.1f} cm (firmware budget for {e.duration_ms} ms + "
         f"{PRE_TRIAL_SONAR_EXTRA_CM} cm)", cm is not None and cm >= need, f"cm={cm}"),
        (f"no near-lock after the move: sonar - {e.target_distance_m * 100:.0f} cm - 5 cm > {FW_NEAR_CM:.0f} cm",
         cm is not None and cm - e.target_distance_m * 100 - 5.0 > FW_NEAR_CM, f"cm={cm}"),
    ]
    warnings = []
    if (st.get("version"), st.get("node_version")) != (FW_EXPECTED["bridge"], FW_EXPECTED["node"]):
        warnings.append(f"firmware {_fw(st)} differs from the audited dgbridge {FW_EXPECTED['bridge']}/dgmqtt "
                        f"{FW_EXPECTED['node']}: limits and heading hold may differ")
    return {"ok": all(c[1] for c in checks), "checks": checks, "warnings": warnings, "status": st, "sonar": son,
            "need_cm": need}


def run_trial(csv_path: Path, exp_key: str, link, ask=input, say=print) -> dict | None:
    """One M1 / M2 trial. Returns the CSV row written (measurement PENDING) or None when nothing was sent."""
    e = EXPERIMENTS[exp_key]
    sess = load_session(csv_path)
    if getattr(link, "robot_id", sess["robot_id"]) != sess["robot_id"]:
        raise ValueError(f"link robot {link.robot_id} != session robot {sess['robot_id']}")
    trial_id = next_trial_id(csv_path, exp_key)
    pf = preflight(link, exp_key)
    say(f"\n[{trial_id}] {e.purpose}: FORWARD step_mm={e.step_mm} duration_ms={e.duration_ms}")
    for name, ok, detail in pf["checks"]:
        say(f"  {'OK  ' if ok else 'FAIL'} {name}  ({detail})")
    for w in pf["warnings"]:
        say(f"  WARN {w}")
    if not pf["ok"]:
        say("  -> trial NOT sent (fix the failed checks; nothing was recorded)")
        return None
    ans = ask(f"  Robot on the start marks, area clear, E-STOP ready? type 'go' to send {trial_id}: ").strip().lower()
    if ans != "go":
        say("  -> not confirmed: nothing sent")
        return None
    st = pf["status"]
    row = _base_row(sess, exp_key, trial_id, st)
    payload = {"action": e.command_type, "parameters": {"step_mm": e.step_mm, "duration_ms": e.duration_ms},
               "max_duration_ms": e.duration_ms}
    row.update({"command_type": e.command_type, "step_mm": e.step_mm, "duration_ms": e.duration_ms,
                "target_distance_m": e.target_distance_m, "target_angle_deg": 0.0,
                "sonar_cm_pre": pf["sonar"].get("cm"), "measurement_status": "PENDING"})
    t0 = time.monotonic()
    try:
        res = link.move_forward(e.step_mm, e.duration_ms)
    except KeyboardInterrupt:
        link.stop()
        row.update({"command_payload": payload, "command_result": "interrupted", "result_reason": "operator_ctrl_c",
                    "pc_wall_s": time.monotonic() - t0, "notes": "Ctrl-C: STOP sent by the tool"})
        append_row(csv_path, row)
        say("  interrupted -> STOP sent, row recorded")
        return row
    raw = res.raw or {}
    payload["command_id"] = raw.get("command_id")
    row.update({"command_payload": payload, "command_result": res.status, "result_reason": res.reason,
                "run_ms": res.run_ms, "plan_ms": raw.get("plan_ms"), "budget_ms": raw.get("budget_ms"),
                "execution_time_s": res.run_ms / 1000.0 if res.run_ms is not None else None,
                "pc_wall_s": time.monotonic() - t0, "sonar_cm_before": res.sonar_cm_before,
                "sonar_cm_after": res.sonar_cm_after, "imu_yaw_deg": res.yaw_deg})
    notes = []
    try:
        after = link.get_status()
        if after.get("near_lock"):
            notes.append("near_lock set after the trial")
        if after.get("estop"):
            notes.append(f"estop latched after the trial ({after.get('estop_reason')})")
    except Exception as ex:  # telemetry gap after the move: record it, the measurement is still valid
        notes.append(f"status after trial unavailable: {ex}")
    row["notes"] = "; ".join(notes)
    append_row(csv_path, row)
    say(f"  result: {res.status}/{res.reason} run_ms={res.run_ms} imu_yaw={res.yaw_deg} "
        f"sonar {res.sonar_cm_before} -> {res.sonar_cm_after} cm")
    if res.status != "completed":
        say("  NOTE: abnormal end - still measure where the robot stopped (it counts in the analysis)")
    say(f"  now measure the markers and record them:\n    python -m localization.motioncal measure --csv \"{csv_path}\" "
        f"--trial-id {trial_id} --front-du-cm <..> --front-v-cm <..> --rear-du-cm <..> --rear-v-cm <..>")
    return row


def _wait_flag(link, key: str, want: bool, timeout_s: float = 3.0) -> bool:
    t_end = time.monotonic() + timeout_s
    while time.monotonic() < t_end:
        try:
            if bool(link.get_status().get(key)) == want:
                return True
        except Exception:
            pass
        time.sleep(0.1)
    return False


def m0_check(csv_path: Path, link, tape_cm: float | None, check_stop: bool, say=print) -> dict:
    """M0: link, firmware, battery, sonar vs tape and (optional) STOP / E-STOP / CLEAR round trip. No motion command
    is sent; STOP and EMERGENCY_STOP on a standing robot only re-send move(0, 0)."""
    sess = load_session(csv_path)
    status_msg = link.request_status()
    st = link.get_status()
    son = link.get_ultrasonic_distance(n=10)
    notes, checks = [], []
    checks.append(("telemetry fresh", True, f"age {st.get('age_s', 0):.2f} s"))
    checks.append(("status message received", status_msg is not None, f"fw {_fw(st)}"))
    checks.append(("firmware = audited version", (st.get("version"), st.get("node_version")) ==
                   (FW_EXPECTED["bridge"], FW_EXPECTED["node"]), _fw(st)))
    checks.append(("battery >= %.1f V" % (MIN_BATTERY_MV / 1000), (st.get("battery_mv") or 0) >= MIN_BATTERY_MV,
                   f"{st.get('battery_mv')} mV"))
    checks.append(("gyro ready", bool(st.get("ready")), f"ready={st.get('ready')}"))
    checks.append(("no E-STOP latch", not st.get("estop"), f"{st.get('estop')} {st.get('estop_reason')}"))
    checks.append(("no near lock", not st.get("near_lock"), f"{st.get('near_lock')}"))
    checks.append(("sonar valid single echo in verified range", bool(son.get("valid")) and not son.get("multi_echo")
                   and bool(son.get("in_verified_range")), f"cm={son.get('cm')} samples={son.get('samples_cm')}"))
    if tape_cm is not None and son.get("cm") is not None:
        diff = son["cm"] - tape_cm
        checks.append(("sonar vs tape within 2 cm", abs(diff) <= 2.0, f"sonar {son['cm']} - tape {tape_cm} = {diff:+.1f} cm"))
    if check_stop:
        if st.get("mode") != "idle":
            checks.append(("STOP / E-STOP check", False, f"skipped: robot not idle (mode={st.get('mode')})"))
        else:
            ok_stop = link.stop()
            ok_e = link.emergency_stop()
            latched = _wait_flag(link, "estop", True)
            ok_c = link.clear_estop()
            cleared = _wait_flag(link, "estop", False)
            checks.append(("STOP answered completed", bool(ok_stop), str(ok_stop)))
            checks.append(("EMERGENCY_STOP latches (telemetry estop=1)", bool(ok_e) and latched, f"{ok_e}/{latched}"))
            checks.append(("CLEAR_ESTOP releases (telemetry estop=0)", bool(ok_c) and cleared, f"{ok_c}/{cleared}"))
    for name, ok, detail in checks:
        say(f"  {'OK  ' if ok else 'FAIL'} {name}  ({detail})")
        if not ok:
            notes.append(f"FAIL {name}: {detail}")
    row = _base_row(sess, "M0", next_trial_id(csv_path, "M0"), st)
    row.update({"command_type": "M0_CHECK", "command_payload": {"stop_check": bool(check_stop)},
                "sonar_cm_pre": son.get("cm"), "sonar_tape_cm": tape_cm, "measurement_status": "INFO",
                "notes": "; ".join(notes) or "all M0 checks passed"})
    append_row(csv_path, row)
    ok = all(c[1] for c in checks)
    say(f"  M0 {'PASSED' if ok else 'FAILED'} -> recorded as {row['trial_id']}")
    return {"ok": ok, "checks": checks, "row": row}

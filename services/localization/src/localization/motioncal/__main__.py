"""MechDog motion calibration M0-M2 (Part B).

    python -m localization.motioncal plan                                   experiments, commands, limits (offline)
    python -m localization.motioncal init --marker-sep-cm 16.0 [--surface foamboard] [--operator NAME]
    python -m localization.motioncal sample --out data/outputs/motion_calibration/SAMPLE_demo.csv   (invented rows)
    python -m localization.motioncal m0 --csv FILE [--tape-cm 70.0] [--check-stop]   robot link, no motion
    python -m localization.motioncal run M2 --csv FILE --confirm-motion             ONE trial, asks 'go' first
    python -m localization.motioncal measure --csv FILE --trial-id M2-01 --front-du-cm .. --front-v-cm ..
                                             --rear-du-cm .. --rear-v-cm .. [--stop-cm ..] [--note ..]
    python -m localization.motioncal measure --csv FILE --trial-id M2-03 --invalid "robot bumped by hand"
    python -m localization.motioncal show --csv FILE
    python -m localization.motioncal analyze --csv FILE [--include-sample] [--json OUT]

Only `run` sends a motion command (MechDogMqttLink.move_forward, same as `python -m localization.robot --mqtt
forward`); it refuses without --confirm-motion and asks for 'go' before each trial. `m0` sends STATUS and, with
--check-stop, STOP / EMERGENCY_STOP / CLEAR_ESTOP to a standing robot.
"""

from __future__ import annotations

import argparse
import json
import secrets
import sys
import time
from pathlib import Path

from localization.motioncal import schema as S
from localization.motioncal.analyze import analyze, format_report, missing_fields
from localization.motioncal.runner import m0_check, run_trial

OUT_DIR = Path(__file__).resolve().parents[3] / "data" / "outputs" / "motion_calibration"


def _make_link(host: str | None, robot_id: str):  # pragma: no cover - real robot only
    from localization.robot.mqtt_link import MechDogMqttLink

    link = MechDogMqttLink(host=host, robot_id=robot_id)
    link.wait_telemetry(5.0)
    return link


def _robot_log(rec: dict) -> None:  # pragma: no cover - same jsonl trail as `python -m localization.robot`
    from localization.robot.__main__ import _log

    _log({"tool": "motioncal", **rec})


def cmd_plan(_a) -> int:
    print(f"schema {S.SCHEMA_VERSION}; firmware audited: dgbridge {S.FW_EXPECTED['bridge']} / dgmqtt "
          f"{S.FW_EXPECTED['node']}")
    print(f"firmware FORWARD limits: step_mm {S.FW_STEP_MM}, duration_ms {S.FW_FORWARD_MS}; refused when sonar "
          f"is invalid / suspect or < {S.FW_STOP_CM + S.FW_MARGIN_CM} cm; near lock below {S.FW_NEAR_CM} cm")
    for e in S.EXPERIMENTS.values():
        need = S.fw_budget_need_cm(e.duration_ms)
        print(f"{e.key}: {e.purpose}\n    FORWARD step_mm={e.step_mm} duration_ms={e.duration_ms}  x{e.trials}\n"
              f"    firmware walks the full time only if sonar >= {need:.1f} cm; this tool asks for "
              f">= {need + S.PRE_TRIAL_SONAR_EXTRA_CM:.1f} cm\n"
              f"    python -m localization.motioncal run {e.key} --csv FILE --confirm-motion")
    return 0


def cmd_init(a) -> int:
    out = Path(a.out) if a.out else OUT_DIR / f"{time.strftime('%Y%m%d-%H%M')}-{a.robot_id}-{a.surface}.csv"
    if "SAMPLE" in out.name.upper():
        print("refused: SAMPLE in the name is reserved for invented example files")
        return 2
    if out.exists() or S.session_path(out).exists():
        print(f"refused: {out} exists (never overwrite measurements)")
        return 2
    if a.marker_sep_cm <= 0:
        print("refused: --marker-sep-cm must be the measured F-R marker distance (> 0)")
        return 2
    S.write_header(out)
    sess = {"schema": S.SCHEMA_VERSION, "session_id": f"mc-{time.strftime('%Y%m%d')}-{secrets.token_hex(3)}",
            "robot_id": a.robot_id, "surface_type": a.surface, "marker_sep_m": a.marker_sep_cm / 100.0,
            "operator": a.operator, "usb_cable": a.usb_cable, "created": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "field": "foam board 4 x (60 x 90 cm) = 120 x 180 cm"}
    S.session_path(out).write_text(json.dumps(sess, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"created {out}\n        {S.session_path(out)}")
    return 0


def cmd_sample(a) -> int:
    out = Path(a.out)
    if not out.name.upper().startswith("SAMPLE"):
        print("refused: sample files must be named SAMPLE_*.csv")
        return 2
    S.write_header(out)
    rows = []
    for i, (fdu, fv, rdu, rv) in enumerate([(20.6, -1.0, 20.4, -0.2), (20.1, -1.4, 20.3, -0.6),
                                            (21.0, -0.8, 20.8, -0.4)], 1):
        fwd, lat, yaw = S.start_frame_motion(0.16, fdu / 100, fv / 100, rdu / 100, rv / 100)
        rows.append({"data_kind": "SAMPLE", "schema": S.SCHEMA_VERSION, "session_id": "SAMPLE",
                     "timestamp": "SAMPLE", "robot_id": "SAMPLE-robot", "firmware_version": "SAMPLE",
                     "battery_voltage": 7.3, "surface_type": "SAMPLE", "heading_hold": "on",
                     "heading_hold_source": "SAMPLE", "experiment": "M2", "trial_id": f"M2-{i:02d}",
                     "command_type": "FORWARD", "command_payload": {"SAMPLE": True}, "step_mm": 50,
                     "duration_ms": 2200, "target_distance_m": 0.2, "target_angle_deg": 0.0,
                     "command_result": "completed", "result_reason": "done", "run_ms": 2200,
                     "execution_time_s": 2.2, "sonar_cm_pre": 70.0, "sonar_cm_before": 70.0, "sonar_cm_after": 50.0,
                     "imu_yaw_deg": 1.0, "marker_sep_m": 0.16, "front_du_m": fdu / 100, "front_v_m": fv / 100,
                     "rear_du_m": rdu / 100, "rear_v_m": rv / 100, "actual_forward_m": fwd, "actual_lateral_m": lat,
                     "actual_yaw_deg": yaw, "measurement_status": "MEASURED",
                     "notes": "SAMPLE - invented example, NOT a measurement"})
    S.write_rows(out, rows)
    print(f"wrote {len(rows)} SAMPLE rows to {out} (data_kind=SAMPLE; analyze ignores them unless --include-sample)")
    return 0


def cmd_m0(a) -> int:  # pragma: no cover - real robot only
    sess = json.loads(S.session_path(Path(a.csv)).read_text(encoding="utf-8"))
    link = _make_link(a.host, sess["robot_id"])
    try:
        r = m0_check(Path(a.csv), link, a.tape_cm, a.check_stop)
        _robot_log({"cmd": "m0", "csv": a.csv, "ok": r["ok"], "checks": r["checks"]})
        return 0 if r["ok"] else 1
    finally:
        link.close()


def cmd_run(a) -> int:
    if not a.confirm_motion:
        print("refused: a trial moves the robot; add --confirm-motion (operator approval)")
        return 2
    csv_path = Path(a.csv)
    sess = json.loads(S.session_path(csv_path).read_text(encoding="utf-8"))
    link = _make_link(a.host, sess["robot_id"])  # pragma: no cover - below needs the real robot
    try:  # pragma: no cover
        row = run_trial(csv_path, a.experiment, link)
        if row is not None:
            _robot_log({"cmd": "motioncal-run", "csv": a.csv, "row": row})
        return 0 if row is not None else 1
    except KeyboardInterrupt:  # pragma: no cover
        link.stop()
        print("interrupted -> stop sent")
        return 130
    finally:  # pragma: no cover
        link.close()


def cmd_measure(a) -> int:
    csv_path = Path(a.csv)
    rows = S.read_rows(csv_path)
    hit = [r for r in rows if r["trial_id"] == a.trial_id]
    if len(hit) != 1:
        print(f"refused: trial {a.trial_id} not found once in {csv_path}")
        return 2
    r = hit[0]
    if r["experiment"] not in S.EXPERIMENTS:
        print(f"refused: {a.trial_id} is not an M1 / M2 motion trial")
        return 2
    if a.invalid:
        r["measurement_status"] = "INVALID"
        r["notes"] = "; ".join(x for x in (r["notes"], f"INVALID: {a.invalid}") if x)
    else:
        vals = (a.front_du_cm, a.front_v_cm, a.rear_du_cm, a.rear_v_cm)
        if any(v is None for v in vals):
            print("refused: give all four marker readings (--front-du-cm --front-v-cm --rear-du-cm --rear-v-cm)")
            return 2
        if r["measurement_status"] == "MEASURED" and not a.overwrite:
            print(f"refused: {a.trial_id} already measured (add --overwrite to correct it)")
            return 2
        sep = S.fnum(r["marker_sep_m"])
        fdu, fv, rdu, rv = (v / 100.0 for v in vals)
        fwd, lat, yaw = S.start_frame_motion(sep, fdu, fv, rdu, rv)
        r.update({"front_du_m": fdu, "front_v_m": fv, "rear_du_m": rdu, "rear_v_m": rv, "actual_forward_m": fwd,
                  "actual_lateral_m": lat, "actual_yaw_deg": yaw, "measurement_status": "MEASURED"})
        if a.stop_cm is not None:
            r["stopping_distance_m"] = a.stop_cm / 100.0
        if a.note:
            r["notes"] = "; ".join(x for x in (r["notes"], a.note) if x)
        print(f"{a.trial_id}: forward {fwd * 100:.2f} cm, lateral {lat * 100:+.2f} cm (+left), "
              f"yaw {yaw:+.2f} deg (+left; IMU said {r['imu_yaw_deg'] or '-'})")
    S.write_rows(csv_path, rows)
    return 0


def cmd_show(a) -> int:
    for r in S.read_rows(Path(a.csv)):
        miss = missing_fields(r) if r["experiment"] in S.EXPERIMENTS else []
        print(f"{r['data_kind']:6} {r['trial_id']:7} {r['command_result'] or '-':10} {r['result_reason'] or '-':8} "
              f"{r['measurement_status']:8} fwd={r['actual_forward_m'] or '-'} lat={r['actual_lateral_m'] or '-'} "
              f"yaw={r['actual_yaw_deg'] or '-'} imu={r['imu_yaw_deg'] or '-'}"
              + (f"  missing: {','.join(miss)}" if miss and r["measurement_status"] != "INVALID" else ""))
    return 0


def cmd_analyze(a) -> int:
    res = analyze(S.read_rows(Path(a.csv)), include_sample=a.include_sample)
    print(format_report(res))
    if a.json:
        Path(a.json).write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"\nwrote {a.json}")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m localization.motioncal")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("plan")
    p = sub.add_parser("init")
    p.add_argument("--robot-id", default="mechdog-01")
    p.add_argument("--surface", default="foamboard")
    p.add_argument("--marker-sep-cm", type=float, required=True, help="measured distance F-R markers [cm]")
    p.add_argument("--operator", default="")
    p.add_argument("--usb-cable", choices=["no", "yes"], default="no")
    p.add_argument("--out", default=None)
    p = sub.add_parser("sample")
    p.add_argument("--out", required=True)
    p = sub.add_parser("m0")
    p.add_argument("--csv", required=True)
    p.add_argument("--host", default=None)
    p.add_argument("--tape-cm", type=float, default=None, help="tape distance sonar face -> reflector [cm]")
    p.add_argument("--check-stop", action="store_true")
    p = sub.add_parser("run")
    p.add_argument("experiment", choices=sorted(S.EXPERIMENTS))
    p.add_argument("--csv", required=True)
    p.add_argument("--host", default=None)
    p.add_argument("--confirm-motion", action="store_true")
    p = sub.add_parser("measure")
    p.add_argument("--csv", required=True)
    p.add_argument("--trial-id", required=True)
    for k in ("front-du", "front-v", "rear-du", "rear-v", "stop"):
        p.add_argument(f"--{k}-cm", type=float, default=None)
    p.add_argument("--note", default="")
    p.add_argument("--invalid", default=None, metavar="REASON")
    p.add_argument("--overwrite", action="store_true")
    p = sub.add_parser("show")
    p.add_argument("--csv", required=True)
    p = sub.add_parser("analyze")
    p.add_argument("--csv", required=True)
    p.add_argument("--include-sample", action="store_true")
    p.add_argument("--json", default=None)
    a = ap.parse_args(argv)
    return {"plan": cmd_plan, "init": cmd_init, "sample": cmd_sample, "m0": cmd_m0, "run": cmd_run,
            "measure": cmd_measure, "show": cmd_show, "analyze": cmd_analyze}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())

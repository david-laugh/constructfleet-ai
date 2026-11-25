"""Command line entry point: `python -m localization <command>`.

Commands
  serve      run the dashboard / API server
  probe      read-only stream check: resolution + receive FPS (no camera settings are changed)
  record     record the LIVE stream to data/recordings/<name>/ (original JPEG + timestamps)
  analyze    run a recording through the pipeline as one scan, save the scan result
  calibrate  chessboard intrinsic calibration from LIVE or a recording
  patterns   write printable ArUco markers and a chessboard
  synth      generate a SYNTHETIC (simulation) 360-degree recording with ground-truth yaw
  evaluate   before/after comparison (legacy vs improved estimator) on the same recording
  slam-run   run stella_vslam (SLAM engine container) on a dataset / recording / LIVE, save the run
  slam-sources  list inputs usable by slam-run
"""

from __future__ import annotations

import argparse
import json
import logging
import sys
import time
from pathlib import Path

from localization.config import Settings


def _settings(args) -> Settings:
    s = Settings.from_env()
    if getattr(args, "url", None):
        s.camera_url = args.url
    return s


def cmd_serve(args) -> int:
    import uvicorn

    from localization.server import create_app

    s = _settings(args)
    if args.host:
        s.host = args.host
    if args.port:
        s.port = args.port
    if args.autostart:
        s.autostart = args.autostart
    app = create_app(s)
    print(f"dashboard: http://{'localhost' if s.host in ('0.0.0.0', '127.0.0.1') else s.host}:{s.port}/")
    uvicorn.run(app, host=s.host, port=s.port, log_level="warning")
    return 0


def _collect_live(s: Settings, seconds: float, on_frame=None):
    from localization.camera.mjpeg import make_live_source

    frames = []

    def sink(f):
        frames.append((f.recv_mono_ns, f.width, f.height, f.board_timestamp_s))
        if on_frame:
            on_frame(f)

    src = make_live_source(s.camera_backend, s.robot_id, sink, s.camera_url)
    src.start()
    t_end = time.time() + seconds
    try:
        while time.time() < t_end:
            time.sleep(0.1)
    finally:
        src.stop()
    return frames, src.status()


def cmd_probe(args) -> int:
    from localization.camera.mjpeg import fetch_camera_status

    s = _settings(args)
    if args.backend:
        s.camera_backend = args.backend
    status = fetch_camera_status(s.camera_status_url)
    frames, st = _collect_live(s, args.seconds)
    out = {"url": s.camera_url, "backend": s.camera_backend, "camera_status_readonly": status, "source": st}
    if len(frames) >= 2:
        import numpy as np

        t = np.array([f[0] for f in frames]) / 1e9
        dt = np.diff(t) * 1000
        out.update(frames=len(frames), resolution=sorted({(f[1], f[2]) for f in frames}),
                   fps=(len(t) - 1) / (t[-1] - t[0]), interval_ms_median=float(np.median(dt)),
                   interval_ms_p95=float(np.percentile(dt, 95)), interval_ms_max=float(dt.max()))
    else:
        out.update(frames=len(frames), error=st.get("last_error"))
    print(json.dumps(out, indent=2, default=str))
    return 0 if len(frames) >= 2 else 1


def _beep(kind: str, enabled: bool = True) -> None:
    """Audible operator cues (Windows speaker via winsound; silent elsewhere). The operator holding the board or the
    robot cannot watch the terminal.
      count : short low beep (countdown)      start : long high beep
      tick  : very short click (progress)     view  : short high beep (new calibration view accepted)
      done  : three rising beeps (finished)"""
    if not enabled:
        return
    try:
        import winsound
    except ImportError:
        print("", end="", flush=True)
        return
    seq = {"count": [(660, 150)], "start": [(1320, 700)], "tick": [(990, 60)], "view": [(1760, 90)],
           "done": [(880, 200), (1175, 200), (1568, 450)]}[kind]
    for f, d in seq:
        winsound.Beep(f, d)


def _countdown(seconds: int, beep: bool) -> None:
    for i in range(seconds, 0, -1):
        print(f"  starting in {i} ...", flush=True)
        _beep("count", beep)
        time.sleep(0.85)
    _beep("start", beep)


def cmd_record(args) -> int:
    from localization.engine import Engine

    s = _settings(args)
    if args.preview_port:
        # direct stream + local preview page (the camera serves only one client, README §18.4)
        from localization.camera.preview import run_live

        res = run_live(s, preview_port=args.preview_port, preview_s=args.preview_s, record_s=args.seconds,
                       prefix=args.prefix, before_start=lambda: _countdown(args.countdown, args.beep),
                       tick=lambda: _beep("tick", args.beep), reference=args.reference, reference_until=args.reference_until)
        _beep("done", args.beep)
        summary = res["recording"]
        if not summary or not summary.get("frames"):
            print("camera delivered no frames", file=sys.stderr)
            return 1
        if args.type:
            from localization.slam.experiment import write_label

            summary["experiment"] = write_label(s.recordings_dir / summary["name"], args.type, args.note or "", args.motion or "")
        summary["preview_last"] = res["last_preview"]
        print(json.dumps(summary, indent=2, default=str))
        return 0
    eng = Engine(s)
    eng.start_live()
    t_wait = time.time() + 10
    while time.time() < t_wait and (eng.source.frames_received == 0):
        time.sleep(0.1)
    if eng.source.frames_received == 0:
        print(f"camera not delivering frames: {eng.source.status()}", file=sys.stderr)
        eng.shutdown()
        return 1
    _countdown(args.countdown, args.beep)
    rec = eng.start_recording(args.prefix)
    print(f"recording {rec['name']} for {args.seconds:.0f}s ...", flush=True)
    t_end = time.time() + args.seconds
    next_tick = time.time() + 5
    while time.time() < t_end:
        time.sleep(0.1)
        if time.time() >= next_tick:  # a click every 5 s so the operator knows it is still recording
            next_tick += 5
            _beep("tick", args.beep)
    summary = eng.stop_recording()
    _beep("done", args.beep)
    if args.type:
        from localization.slam.experiment import write_label

        summary["experiment"] = write_label(s.recordings_dir / summary["name"], args.type, args.note or "",
                                            args.motion or "")
    eng.shutdown()
    print(json.dumps(summary, indent=2))
    return 0


def cmd_preview(args) -> int:
    from localization.camera.preview import run_live

    s = _settings(args)
    res = run_live(s, preview_port=args.port, preview_s=args.seconds, reference=args.reference, reference_until=args.reference_until)
    print(json.dumps(res, indent=2, default=str))
    return 0


def cmd_analyze(args) -> int:
    from localization.engine import Engine

    s = _settings(args)
    if args.marker_size_m:
        s.aruco_marker_size_m = args.marker_size_m
    eng = Engine(s)
    t0 = time.time()
    eng.start_replay(args.recording, speed=args.speed, loop=False, auto_scan=True)
    eng.wait_replay_done()
    wall = time.time() - t0
    with eng.lock:
        if eng.sm.scanning:
            eng.sm.safe_stop("replay_ended_before_360")
        snap = eng.snapshot()
        saved = None
        if snap["scan"]["scan_id"]:
            saved = eng.save_scan() if eng.last_saved_scan != snap["scan"]["scan_id"] else {
                "scan_id": eng.last_saved_scan}
        frames = snap["source"].get("frames_received") or 0
    eng.shutdown()
    hist = list(eng.history)
    import numpy as np

    proc = [h["proc_ms"] for h in hist]
    summary = {
        "recording": args.recording,
        "source_kind": snap["source"].get("source_kind"),
        "frames": frames,
        "wall_time_s": wall,
        "pipeline_fps_offline": frames / wall if wall > 0 else None,
        "proc_ms_median": float(np.median(proc)) if proc else None,
        "proc_ms_p95": float(np.percentile(proc, 95)) if proc else None,
        "scan_state": snap["scan"]["state"],
        "stop_reason": snap["scan"]["stop_reason"],
        "swept_deg": snap["scan"]["swept_deg"],
        "coverage_percent": snap["scan"]["coverage_percent"],
        "loop_closure": snap["scan"]["loop_closure"],
        "landmarks": snap["landmarks"],
        "intrinsics": snap["intrinsics"],
        "saved": saved,
    }
    if saved:
        from localization.common import read_json

        r = read_json(s.scans_dir / saved["scan_id"] / "scan_result.json")
        summary["tracking_quality"] = r["tracking_quality"]
    print(json.dumps(summary, indent=2, default=str))
    return 0


def cmd_calibrate(args) -> int:
    import cv2
    import numpy as np

    from localization.calibration.chessboard import ChessboardCalibrator

    s = _settings(args)
    cal = ChessboardCalibrator(args.cols, args.rows, args.square_m, min_views=args.min_views,
                               min_motion_px=args.min_motion_px)
    last_img = None
    seen = 0
    if args.source == "live":
        print("show the chessboard to the camera from different angles / distances ...")

        def on_frame(f):
            if cal.views < args.max_views and cal.add(f.image):
                print(f"  view {cal.views}")

        _collect_live(s, args.seconds, on_frame)
    else:
        from localization.camera.replay import ReplaySource

        path = s.recordings_dir / args.source
        src = ReplaySource(s.robot_id, lambda f: None, path, speed=0)
        for img, _, _ in src._iter_frames():
            if img is None:
                continue
            seen += 1
            last_img = img
            if cal.views < args.max_views and cal.add(img):
                print(f"  view {cal.views}")
    print(f"frames read {seen}, accepted views {cal.views} (board {args.cols}x{args.rows} inner corners)")
    validation = []
    for vname in args.validate or []:
        from localization.camera.replay import ReplaySource

        vc = ChessboardCalibrator(args.cols, args.rows, args.square_m, min_views=1, min_motion_px=args.min_motion_px)
        for vimg, _, _ in ReplaySource(s.robot_id, lambda f: None, s.recordings_dir / vname, speed=0)._iter_frames():
            if vimg is not None and vc.views < args.max_views:
                vc.add(vimg)
        print(f"validation session {vname}: {vc.views} views")
        validation.append((vname, vc.obj_points, vc.img_points))
    model = cal.calibrate(fix_k3=not args.k3, fix_principal_point=args.fix_principal_point, validation=validation)
    out = Path(args.out) if args.out else s.calibrations_dir / f"{s.robot_id}.json"
    accepted = cal.report["quality"]["accepted"]
    if not accepted and not args.force:
        out = out.with_name(out.stem + "_REJECTED.json")
        print("calibration did NOT pass the acceptance checks -> not installed as the active calibration", file=sys.stderr)
    model.save(out, extra={"robot_id": s.robot_id, "source_input": args.source, "report": cal.report})
    if last_img is not None:
        h, w = last_img.shape[:2]
        und = cv2.undistort(last_img, model.K, model.dist)
        prev = np.hstack([last_img, und])
        cv2.putText(prev, "original", (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
        cv2.putText(prev, "undistorted", (w + 5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
        (out.parent / (out.stem + "_undistort_preview.jpg")).write_bytes(cv2.imencode(".jpg", prev)[1].tobytes())
    print(json.dumps({"saved": str(out), **model.summary(), "report": cal.report}, indent=2))
    return 0 if accepted else 3


def cmd_calib_capture(args) -> int:
    from localization.calibration.capture import run_live_capture

    s = _settings(args)
    print(f"recording {args.seconds:.0f}s from {s.camera_url}; board {args.cols}x{args.rows} inner corners. "
          "Move the BOARD (not the robot): all 4 image corners, near/far, tilted left/right/up/down.", flush=True)
    res = run_live_capture(s, args.seconds, (args.cols, args.rows), on_view=lambda: _beep("view", args.beep),
                           preview_port=args.preview_port, preview_s=args.preview_s,
                           before_start=lambda: _countdown(args.countdown, args.beep), auto_stop=args.auto_stop)
    _beep("done", args.beep)
    print(json.dumps(res, indent=2, default=str))
    print(f"next: python -m localization calibrate --source {res['recording']['name']} --cols {args.cols} "
          f"--rows {args.rows} --square-m <measured>")
    return 0


def cmd_patterns(args) -> int:
    import cv2
    import numpy as np

    from localization.common import write_bytes

    out = Path(args.out)
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, args.dict))
    for mid in range(args.count):
        m = cv2.aruco.generateImageMarker(d, mid, 600)
        m = cv2.copyMakeBorder(m, 100, 160, 100, 100, cv2.BORDER_CONSTANT, value=255)
        cv2.putText(m, f"{args.dict} id={mid}  (measure black square side after printing)", (100, m.shape[0] - 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, 0, 2)
        write_bytes(out / f"aruco_{args.dict}_{mid:02d}.png", cv2.imencode(".png", m)[1].tobytes())
    sq = 100
    cols, rows = args.cols + 1, args.rows + 1  # squares = inner corners + 1
    board = np.full((rows * sq + 2 * sq, cols * sq + 2 * sq), 255, np.uint8)
    for r in range(rows):
        for c in range(cols):
            if (r + c) % 2 == 0:
                board[sq + r * sq:sq + (r + 1) * sq, sq + c * sq:sq + (c + 1) * sq] = 0
    write_bytes(out / f"chessboard_{args.cols}x{args.rows}_inner.png", cv2.imencode(".png", board)[1].tobytes())
    print(f"written to {out}")
    return 0


def cmd_synth(args) -> int:
    from localization.synthetic import generate

    s = _settings(args)
    out = s.recordings_dir / args.name
    meta = generate(out, n_frames=args.frames, total_deg=args.total_deg, seed=args.seed)
    print(json.dumps({"written": str(out), "source_kind": meta["source_kind"], "frames": meta["frame_count"],
                      "WARNING": meta["WARNING"]}, indent=2))
    return 0


def cmd_evaluate(args) -> int:
    from localization.calibration.model import CameraModel
    from localization.evaluation import PROFILES, evaluate_recording, format_table

    s = _settings(args)
    rec = s.recordings_dir / args.recording
    calib = s.resolved_calibration_file()
    cam = CameraModel.load(calib) if calib else None  # None -> synthetic meta camera or assumed HFOV
    if cam is None and args.hfov_deg:
        cam = CameraModel.assumed(320, 240, args.hfov_deg)
    profiles = args.profiles.split(",") if args.profiles else list(PROFILES)
    res = {p: evaluate_recording(rec, profile=p, estimator=args.estimator, camera=cam, scans_dir=s.scans_dir,
                                 reference_total_deg=args.reference_total_deg,
                                 reference_source=args.reference_source, nfeatures=args.nfeatures,
                                 panorama_out=(Path(args.panorama_dir) / f"{args.recording}_{p}.jpg")
                                 if args.panorama_dir else None)
           for p in profiles}
    print(f"recording: {args.recording}  ({next(iter(res.values()))['estimator']}, "
          f"intrinsics {next(iter(res.values()))['intrinsics']})")
    print(format_table(res))
    if args.out:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps(res, indent=2, default=str), encoding="utf-8")
        print(f"written: {args.out}")
    return 0


def cmd_evaluate_range(args) -> int:
    from localization.common import read_json
    from localization.evaluation import evaluate_range_map

    s = _settings(args)
    r = read_json(s.scans_dir / args.scan_id / "scan_result.json")
    print(json.dumps(evaluate_range_map(r), indent=2))
    return 0


def _parse_sets(items) -> dict | None:
    out = {}
    for it in items or []:
        k, _, v = it.partition("=")
        try:
            out[k] = json.loads(v)
        except ValueError:
            out[k] = v
    return out or None


def cmd_slam_run(args) -> int:
    from localization.slam.api import engine_address, probe_engine
    from localization.slam.session import RunOptions, SlamRun

    s = _settings(args)
    if args.engine:
        import os

        os.environ["LOC_SLAM_ENGINE"] = args.engine
    eng = probe_engine(engine_address())
    if not eng["reachable"]:
        print(f"SLAM engine not reachable at {eng['address']}: {eng.get('error')}", file=sys.stderr)
        print("start it: docker run -d --name dogistics-slam-engine -p 127.0.0.1:7100:7100 dogistics-slam-engine",
              file=sys.stderr)
        return 2
    run = SlamRun(s, engine_address(), RunOptions(source=args.source, speed=args.speed, max_frames=args.max_frames,
                                                  hfov_deg=args.hfov_deg, loop_detector=not args.no_loop_detector,
                                                  annotated_every=0, config_overrides=_parse_sets(args.set),
                                                  map_in=args.map_in, map_out=args.map_out,
                                                  mapping=not args.localize_only, max_fps=args.max_fps))
    run.start()
    last = 0.0
    try:
        while run.active:
            time.sleep(0.2)
            if time.monotonic() - last > 2.0:
                last = time.monotonic()
                st = run.status_dict()
                print(f"[{st['status']}] seq={st['last_seq']} state={st['tracking_state']} kf={st['num_keyframes']} "
                      f"lm={st['num_landmarks']} proc_fps={st['processing_fps'] or 0:.1f}", flush=True)
    except KeyboardInterrupt:
        run.stop()
    run.join()
    summary = run.summary or run.status_dict()
    keys = ["run_id", "status", "error", "outcome", "frames_sent", "state_counts", "first_init_seq", "final_map",
            "map_resets", "relocalizations", "loop_closures", "engine_ms_median", "events", "evaluation", "out_dir"]
    print(json.dumps({k: summary.get(k) for k in keys}, indent=2, default=str))
    return 0 if summary.get("status") == "finished" else 1


def _slam_source_camera(s, spec, hfov_deg=None, calibration=None):
    """(frame iterator factory, K, dist, camera source) exactly as a SLAM run would configure the engine."""
    import numpy as np

    from localization.slam.session import RunOptions, SlamRun

    if spec == "live":
        raise ValueError("diagnostics need a replayable source (tum:... or recording:...)")
    probe = SlamRun(s, "-", RunOptions(source=spec, hfov_deg=hfov_deg, calibration_file=calibration))
    _, intr, _ = probe._prepare_source()
    K = np.array([[intr.fx, 0, intr.cx], [0, intr.fy, intr.cy], [0, 0, 1.0]])
    dist = np.array([intr.k1, intr.k2, intr.p1, intr.p2, intr.k3])
    return (lambda: probe._prepare_source()[2]), K, dist, intr


def cmd_slam_diagnose(args) -> int:
    from localization.common import write_json
    from localization.slam import diagnostics as dg

    s = _settings(args)
    it, K, dist, intr = _slam_source_camera(s, args.source, args.hfov_deg, args.calibration)
    q = dg.image_quality(it(), max_frames=args.max_frames)
    gaps = tuple(int(g) for g in args.gaps.split(","))
    par = dg.parallax(it(), K, dist, gaps=gaps, stride=args.stride, max_frames=args.max_frames)
    cam_src = "tum_published" if intr.source.startswith("tum") else intr.source
    res = {"source": args.source, "camera": intr.to_dict(), "image_quality": q, "parallax": par,
           "causes": dg.classify(q, par, cam_src)}
    name = args.source.replace(":", "_").replace("/", "_") + f"__{cam_src}" + (f"{args.hfov_deg:g}" if args.hfov_deg else "")
    out = Path(args.out) if args.out else s.outputs_dir / "slam_diagnostics" / f"{name}.json"
    write_json(out, res)
    brief = {"source": args.source, "camera": f"{intr.source} fx={intr.fx:.1f}", "saved": str(out),
             "image_quality": {k: q[k] for k in ("frames", "input_fps", "sharpness_laplacian_var", "fast_keypoints",
                                                 "gaps_over_300ms", "near_identical_frames")},
             "parallax": {g: {k: v[k] for k in ("init_feasible_fraction", "first_feasible_frame", "median_parallax_deg",
                                                "median_rotation_deg", "median_matches", "median_flow_px")}
                          for g, v in par["gaps"].items()},
             "causes": {k: v["status"] for k, v in res["causes"].items()}}
    print(json.dumps(brief, indent=2, default=str))
    return 0


def _parse_variant(spec: str):
    """name:key=val;key=val   keys: hfov, calib, or any stella Section.key"""
    from localization.slam.experiment import Variant

    name, _, rest = spec.partition(":")
    v = Variant(name=name)
    for part in filter(None, rest.split(";")):
        k, _, val = part.partition("=")
        if k == "hfov":
            v.hfov_deg = float(val)
        elif k == "calib":
            v.calibration_file = val
        elif k in ("map_in", "map_out"):
            v.map_opts[k] = val
        elif k == "start":
            v.map_opts["start_frame"] = int(val)
        elif k == "mapping":
            v.map_opts["mapping"] = val.lower() not in ("0", "false", "no")
        else:
            v.overrides.update(_parse_sets([part]) or {})
    return v


def cmd_slam_compare(args) -> int:
    from localization.slam import experiment as ex
    from localization.slam.api import engine_address, probe_engine

    s = _settings(args)
    if args.engine:
        import os

        os.environ["LOC_SLAM_ENGINE"] = args.engine
    if not probe_engine(engine_address())["reachable"]:
        print(f"SLAM engine not reachable at {engine_address()}", file=sys.stderr)
        return 2
    variants = [_parse_variant(v) for v in args.variant] or [ex.Variant("default")]
    rows = []
    for src in args.sources:
        lab = None
        if src.startswith("recording:"):
            lab = ex.read_label(s.recordings_dir / src.split(":", 1)[1])
        for v in variants:
            for r in range(args.repeats):
                m = ex.run_one(s, engine_address(), src, v, speed=args.speed, max_frames=args.max_frames)
                m["experiment_type"] = (lab or {}).get("type")
                m["repeat"] = r + 1
                rows.append(m)
                print(f"{src} [{v.name} #{r + 1}] {m['verdict']} init@{m['init_frame']} "
                      f"tracked={ex.fmt(m['tracked_fraction'])} resets={m['map_resets']} KF={m['keyframes']} "
                      f"MP={m['map_points']} baseline={ex.fmt(m['baseline_ratio'], 3)} ({m['run_id']})", flush=True)
    name = args.name or time.strftime("compare_%Y%m%dT%H%M%SZ", time.gmtime())
    out = ex.save_batch(s.outputs_dir / "slam_experiments" / name, rows, {},
                        {"sources": args.sources, "variants": [v.__dict__ for v in variants], "repeats": args.repeats,
                         "speed": args.speed})
    print(ex.table(rows))
    print(f"saved: {out}")
    return 0


def cmd_slam_label(args) -> int:
    from localization.slam.experiment import write_label

    s = _settings(args)
    d = s.recordings_dir / args.recording
    if not (d / "meta.json").is_file():
        print(f"not a recording: {d}", file=sys.stderr)
        return 2
    print(json.dumps(write_label(d, args.type, args.note or "", args.motion or ""), indent=2))
    return 0


def cmd_slam_derive_tum(args) -> int:
    from localization.slam.frames import derive_tum

    d = _settings(args).data_dir / "datasets"
    dst = d / (args.name or f"{args.dataset}_derived_s{args.scale:g}_e{args.every}")
    print(json.dumps(derive_tum(d / args.dataset, dst, args.scale, args.every), indent=2))
    print(f"source spec: tum:{dst.name}")
    return 0


def cmd_slam_sources(args) -> int:
    from localization.slam.frames import list_sources

    for src in list_sources(_settings(args).data_dir):
        print(f"{src['spec']:60s} {src['kind']:18s} {src['label']}")
    return 0


def main(argv=None) -> int:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    p = argparse.ArgumentParser(prog="python -m localization")
    sub = p.add_subparsers(dest="cmd", required=True)

    sp = sub.add_parser("serve")
    sp.add_argument("--host")
    sp.add_argument("--port", type=int)
    sp.add_argument("--autostart", help="none | live | replay:<recording>")
    sp.add_argument("--url")
    sp.set_defaults(fn=cmd_serve)

    sp = sub.add_parser("probe")
    sp.add_argument("--url")
    sp.add_argument("--backend", choices=["mjpeg", "opencv"])
    sp.add_argument("--seconds", type=float, default=10.0)
    sp.set_defaults(fn=cmd_probe)

    sp = sub.add_parser("record")
    sp.add_argument("--url")
    sp.add_argument("--seconds", type=float, default=30.0)
    sp.add_argument("--prefix")
    sp.add_argument("--countdown", type=int, default=5, help="beeped countdown before recording starts")
    sp.add_argument("--no-beep", dest="beep", action="store_false")
    sp.add_argument("--type", choices=["A", "B", "C"], help="experiment type label written into the recording")
    sp.add_argument("--note")
    sp.add_argument("--motion")
    sp.add_argument("--preview-port", type=int, default=8091, help="local preview page while recording (0 = old path, no preview)")
    sp.add_argument("--preview-s", type=float, default=0.0, help="preview-only time before the countdown")
    sp.add_argument("--reference", help="recording whose place the live view should match (shown in the preview)")
    sp.add_argument("--reference-until", type=int, help="use only the reference frames up to this seq (e.g. its start view)")
    sp.set_defaults(fn=cmd_record)

    sp = sub.add_parser("preview", help="LIVE camera preview page for the operator (no recording, read-only)")
    sp.add_argument("--url")
    sp.add_argument("--port", type=int, default=8091)
    sp.add_argument("--seconds", type=float, default=600.0)
    sp.add_argument("--reference", help="recording whose place the live view should match (e.g. the map pass)")
    sp.add_argument("--reference-until", type=int, help="use only the reference frames up to this seq (e.g. its start view)")
    sp.set_defaults(fn=cmd_preview)

    sp = sub.add_parser("analyze")
    sp.add_argument("recording")
    sp.add_argument("--speed", type=float, default=0.0, help="0 = as fast as possible")
    sp.add_argument("--marker-size-m", type=float)
    sp.set_defaults(fn=cmd_analyze)

    sp = sub.add_parser("calibrate")
    sp.add_argument("--source", default="live", help="live | <recording name>")
    sp.add_argument("--url")
    sp.add_argument("--cols", type=int, default=9, help="inner corners per row")
    sp.add_argument("--rows", type=int, default=6, help="inner corners per column")
    sp.add_argument("--square-m", type=float, required=True, help="measured square size [m]")
    sp.add_argument("--seconds", type=float, default=60.0)
    sp.add_argument("--min-views", type=int, default=12)
    sp.add_argument("--max-views", type=int, default=60)
    sp.add_argument("--min-motion-px", type=float, default=15.0, help="min mean corner motion between accepted views")
    sp.add_argument("--k3", action="store_true", help="also estimate k3 (default: fixed to 0 for this narrow lens)")
    sp.add_argument("--force", action="store_true", help="install even if the acceptance checks fail")
    sp.add_argument("--fix-principal-point", action="store_true",
                    help="fix cx, cy at the image centre (assumption); requires --validate hold-out sessions to pass")
    sp.add_argument("--validate", action="append", metavar="RECORDING",
                    help="other calibration recording(s) used only for hold-out reprojection error (repeatable)")
    sp.add_argument("--out")
    sp.set_defaults(fn=cmd_calibrate)

    sp = sub.add_parser("calib-capture", help="record a chessboard calibration sequence from LIVE with coverage feedback")
    sp.add_argument("--url")
    sp.add_argument("--cols", type=int, default=9, help="inner corners per row")
    sp.add_argument("--rows", type=int, default=6, help="inner corners per column")
    sp.add_argument("--seconds", type=float, default=120.0)
    sp.add_argument("--countdown", type=int, default=5)
    sp.add_argument("--no-beep", dest="beep", action="store_false")
    sp.add_argument("--preview-port", type=int, default=8091, help="local preview page on 127.0.0.1 (0 = off)")
    sp.add_argument("--preview-s", type=float, default=0.0, help="preview-only time before the countdown")
    sp.add_argument("--auto-stop", action="store_true",
                    help="stop as soon as the minimum coverage is reached (default: record the full duration; "
                         "the minimum was reached after 15 s with too few near/tilted views, README §15.1)")
    sp.set_defaults(fn=cmd_calib_capture)

    sp = sub.add_parser("patterns")
    sp.add_argument("--out", default="data/patterns")
    sp.add_argument("--dict", default="DICT_4X4_50")
    sp.add_argument("--count", type=int, default=8)
    sp.add_argument("--cols", type=int, default=9)
    sp.add_argument("--rows", type=int, default=6)
    sp.set_defaults(fn=cmd_patterns)

    sp = sub.add_parser("synth")
    sp.add_argument("--name", default="synthetic_rot360")
    sp.add_argument("--frames", type=int, default=260)
    sp.add_argument("--total-deg", type=float, default=380.0)
    sp.add_argument("--seed", type=int, default=7)
    sp.set_defaults(fn=cmd_synth)

    sp = sub.add_parser("evaluate")
    sp.add_argument("recording")
    sp.add_argument("--profiles", help="comma list of legacy,improved (default both)")
    sp.add_argument("--estimator", default="auto", choices=["auto", "generic", "stepwise"])
    sp.add_argument("--reference-total-deg", type=float, help="external reference of the true total rotation")
    sp.add_argument("--reference-source", help="where the reference comes from (operator / sonar / revisit)")
    sp.add_argument("--hfov-deg", type=float, help="assumed HFOV override (still an ASSUMPTION, not calibration)")
    sp.add_argument("--nfeatures", type=int, default=1000)
    sp.add_argument("--panorama-dir", help="write the final panorama of each profile here")
    sp.add_argument("--out")
    sp.set_defaults(fn=cmd_evaluate)

    sp = sub.add_parser("evaluate-range", help="ultrasonic map before/after on a saved robot scan")
    sp.add_argument("scan_id")
    sp.set_defaults(fn=cmd_evaluate_range)

    sp = sub.add_parser("slam-run", help="run stella_vslam on tum:<dir> | recording:<name> | live")
    sp.add_argument("source")
    sp.add_argument("--speed", type=float, default=1.0,
                    help="replay speed (default 1 = real time). 0 = as fast as the engine accepts: NOT comparable, "
                         "the mapping thread falls behind and tracking is lost (README §15.2)")
    sp.add_argument("--max-frames", type=int)
    sp.add_argument("--hfov-deg", type=float, help="assumed HFOV override for an uncalibrated MechDog camera")
    sp.add_argument("--no-loop-detector", action="store_true")
    sp.add_argument("--set", action="append", metavar="Section.key=value", help="stella_vslam config override (repeatable)")
    sp.add_argument("--engine", help="host:port of dogistics_slam_server (default LOC_SLAM_ENGINE or 127.0.0.1:7100)")
    sp.add_argument("--url")
    sp.add_argument("--map-in", help="prior map file in data/slam_maps to load (relocalisation)")
    sp.add_argument("--map-out", help="save the final map to data/slam_maps/<name> (live: Ctrl+C ends and saves)")
    sp.add_argument("--localize-only", action="store_true", help="with --map-in: do not extend the loaded map")
    sp.add_argument("--max-fps", type=float, help="live: send at most this many frames/s to the engine")
    sp.set_defaults(fn=cmd_slam_run)

    sp = sub.add_parser("slam-derive-tum", help="MechDog-like (downscaled, subsampled, JPEG) copy of a TUM sequence")
    sp.add_argument("dataset")
    sp.add_argument("--scale", type=float, default=0.5)
    sp.add_argument("--every", type=int, default=4)
    sp.add_argument("--name")
    sp.set_defaults(fn=cmd_slam_derive_tum)

    sp = sub.add_parser("slam-diagnose", help="engine-independent image-quality + two-view parallax analysis")
    sp.add_argument("source", help="tum:<dir> | recording:<name>")
    sp.add_argument("--hfov-deg", type=float)
    sp.add_argument("--calibration")
    sp.add_argument("--gaps", default="4,8,16", help="frame gaps of the analysed pairs")
    sp.add_argument("--stride", type=int, default=4)
    sp.add_argument("--max-frames", type=int)
    sp.add_argument("--out")
    sp.set_defaults(fn=cmd_slam_diagnose)

    sp = sub.add_parser("slam-compare", help="batch SLAM runs over sources x variants x repeats")
    sp.add_argument("sources", nargs="+")
    sp.add_argument("--variant", action="append", default=[],
                    help="name:hfov=60 | name:calib=<file> [;Section.key=value ...] (repeatable)")
    sp.add_argument("--repeats", type=int, default=1)
    sp.add_argument("--speed", type=float, default=1.0, help="1 = real time (default); see README §15.2")
    sp.add_argument("--max-frames", type=int)
    sp.add_argument("--engine")
    sp.add_argument("--name")
    sp.set_defaults(fn=cmd_slam_compare)

    sp = sub.add_parser("slam-label", help="mark a recording as experiment type A / B / C")
    sp.add_argument("recording")
    sp.add_argument("--type", required=True, choices=["A", "B", "C", "a", "b", "c"])
    sp.add_argument("--note")
    sp.add_argument("--motion", help="what the camera actually did, e.g. 'slid 40 cm left, no turn'")
    sp.set_defaults(fn=cmd_slam_label)

    sp = sub.add_parser("slam-sources")
    sp.set_defaults(fn=cmd_slam_sources)

    args = p.parse_args(argv)
    return int(args.fn(args) or 0)

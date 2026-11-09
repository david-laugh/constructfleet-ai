"""Command line entry point: `python -m localization <command>`.

Commands
  serve      run the dashboard / API server
  probe      read-only stream check: resolution + receive FPS (no camera settings are changed)
  record     record the LIVE stream to data/recordings/<name>/ (original JPEG + timestamps)
  analyze    run a recording through the pipeline as one scan, save the scan result
  calibrate  chessboard intrinsic calibration from LIVE or a recording
  patterns   write printable ArUco markers and a chessboard
  synth      generate a SYNTHETIC (simulation) 360-degree recording with ground-truth yaw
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


def cmd_record(args) -> int:
    from localization.engine import Engine

    s = _settings(args)
    eng = Engine(s)
    eng.start_live()
    t_wait = time.time() + 10
    while time.time() < t_wait and (eng.source.frames_received == 0):
        time.sleep(0.1)
    if eng.source.frames_received == 0:
        print(f"camera not delivering frames: {eng.source.status()}", file=sys.stderr)
        eng.shutdown()
        return 1
    rec = eng.start_recording(args.prefix)
    print(f"recording {rec['name']} for {args.seconds:.0f}s ...")
    time.sleep(args.seconds)
    summary = eng.stop_recording()
    eng.shutdown()
    print(json.dumps(summary, indent=2))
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
    from localization.calibration.chessboard import ChessboardCalibrator

    s = _settings(args)
    cal = ChessboardCalibrator(args.cols, args.rows, args.square_m, min_views=args.min_views)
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
            if img is not None and cal.views < args.max_views and cal.add(img):
                print(f"  view {cal.views}")
    model = cal.calibrate()
    out = Path(args.out) if args.out else s.calibrations_dir / f"{s.robot_id}.json"
    model.save(out, extra={"robot_id": s.robot_id, "source_input": args.source})
    print(json.dumps({"saved": str(out), **model.summary()}, indent=2))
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
    sp.set_defaults(fn=cmd_record)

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
    sp.add_argument("--max-views", type=int, default=40)
    sp.add_argument("--out")
    sp.set_defaults(fn=cmd_calibrate)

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

    args = p.parse_args(argv)
    return int(args.fn(args) or 0)

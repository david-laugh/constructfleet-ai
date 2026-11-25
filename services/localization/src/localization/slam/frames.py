"""SLAM input: frame reception, preprocessing and timestamps, independent of the SLAM engine.

Every source yields `SlamFrame`s with an encoded image (JPEG/PNG bytes, sent to the engine as-is, no
re-encoding) and a strictly increasing timestamp in seconds.

Timestamp policy (written into every run so it can be audited):
- TUM RGB-D          : dataset timestamps from rgb.txt (camera capture time).
- MechDog recording  : PC receive time `recv_mono_ns` of the recording. The ESP32 camera provides no capture
                       timestamp (X-Timestamp is board uptime with 1 s resolution), so capture time is unavailable.
- MechDog LIVE       : PC receive time (monotonic clock) of this process.
Non-increasing timestamps are bumped by 1 µs and counted (`timestamp_fixups`), never silently reordered.
"""

from __future__ import annotations

import json
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterator

from localization.common import mono_ns, read_json

TUM_PREFIX = "tum:"
RECORDING_PREFIX = "recording:"
LIVE = "live"


@dataclass
class SlamFrame:
    seq: int  # 1-based, per run
    timestamp_s: float  # strictly increasing within a run
    image_bytes: bytes  # JPEG (MechDog) or PNG (TUM); decoded by the engine
    source_ref: str  # file name / frame id for traceability
    recv_mono_ns: int | None = None  # PC receive time (MechDog) or None (dataset)


@dataclass
class SourceInfo:
    spec: str  # tum:<dir> | recording:<name> | live
    kind: str  # public_dataset | mechdog_recording | mechdog_live
    path: str | None
    timestamp_source: str
    nominal_fps: float | None
    total_frames: int | None
    image_size: tuple[int, int] | None
    synthetic: bool = False
    ground_truth: str | None = None  # path of a ground-truth trajectory (TUM format), if the dataset has one
    notes: list[str] = field(default_factory=list)

    def to_dict(self) -> dict:
        return {
            "spec": self.spec, "kind": self.kind, "path": self.path, "timestamp_source": self.timestamp_source,
            "nominal_fps": self.nominal_fps, "total_frames": self.total_frames,
            "image_size": list(self.image_size) if self.image_size else None,
            "synthetic": self.synthetic, "ground_truth": self.ground_truth, "notes": self.notes,
        }


class MonotonicTimestamps:
    """Enforces strictly increasing timestamps; counts every correction."""

    def __init__(self):
        self.last: float | None = None
        self.fixups = 0

    def __call__(self, t: float) -> float:
        if self.last is not None and t <= self.last:
            t = self.last + 1e-6
            self.fixups += 1
        self.last = t
        return t


# --------------------------------------------------------------------------------------------- discovery
def list_sources(data_dir: Path) -> list[dict]:
    out = []
    ds_root = data_dir / "datasets"
    if ds_root.is_dir():
        for d in sorted(ds_root.iterdir()):
            if (d / "rgb.txt").is_file():
                derived = (d / "derived.json").is_file()
                out.append({"spec": TUM_PREFIX + d.name, "kind": "public_dataset_derived" if derived else "public_dataset",
                            "label": f"TUM RGB-D {d.name}" + (" (DERIVED)" if derived else "")})
    rec_root = data_dir / "recordings"
    if rec_root.is_dir():
        for d in sorted(rec_root.iterdir()):
            meta = d / "meta.json"
            if meta.is_file():
                try:
                    m = read_json(meta)
                except Exception:
                    continue
                n = sum(1 for _ in (d / "frames.jsonl").open(encoding="utf-8")) if (d / "frames.jsonl").is_file() else None
                out.append({"spec": RECORDING_PREFIX + d.name, "kind": "mechdog_recording",
                            "label": f"{d.name} ({n} frames)", "synthetic": m.get("source_kind") == "synthetic"})
    out.append({"spec": LIVE, "kind": "mechdog_live", "label": "MechDog LIVE (MJPEG)"})
    return out


# --------------------------------------------------------------------------------------------- TUM
def _read_tum_list(path: Path) -> list[tuple[float, str]]:
    rows = []
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        ts, name = line.split()[:2]
        rows.append((float(ts), name))
    return rows


def tum_source_info(root: Path) -> SourceInfo:
    rows = _read_tum_list(root / "rgb.txt")
    fps = (len(rows) - 1) / (rows[-1][0] - rows[0][0]) if len(rows) > 1 else None
    gt = root / "groundtruth.txt"
    derived = read_json(root / "derived.json") if (root / "derived.json").is_file() else None
    notes = ["TUM RGB-D benchmark, RGB images only (monocular). Depth images are not used."]
    if derived:
        notes.append(f"DERIVED copy of {derived['source']}: {derived['description']}")
    size = tuple(derived["image_size"]) if derived else (640, 480)
    return SourceInfo(
        spec=TUM_PREFIX + root.name, kind="public_dataset_derived" if derived else "public_dataset", path=str(root),
        timestamp_source="dataset timestamps (rgb.txt)", nominal_fps=fps, total_frames=len(rows),
        image_size=size, ground_truth=str(gt) if gt.is_file() else None, notes=notes,
    )


def derive_tum(src: Path, dst: Path, scale: float, every: int, jpeg_quality: int = 80) -> dict:
    """Downscaled / subsampled JPEG copy of a TUM sequence (e.g. MechDog-like 320x240 @ ~8 fps).
    Ground truth is copied unchanged. The copy is labelled `derived` everywhere it is used."""
    import shutil

    import cv2

    rows = _read_tum_list(src / "rgb.txt")[::every]
    (dst / "rgb").mkdir(parents=True, exist_ok=True)
    lines = ["# DERIVED dataset (Dogistics), see derived.json", "# timestamp filename"]
    size = None
    for ts, name in rows:
        img = cv2.imread(str(src / name), cv2.IMREAD_COLOR)
        img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        size = (img.shape[1], img.shape[0])
        out = f"rgb/{Path(name).stem}.jpg"
        cv2.imwrite(str(dst / out), img, [cv2.IMWRITE_JPEG_QUALITY, jpeg_quality])
        lines.append(f"{ts:.6f} {out}")
    (dst / "rgb.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    if (src / "groundtruth.txt").is_file():
        shutil.copy(src / "groundtruth.txt", dst / "groundtruth.txt")
    meta = {"source": src.name, "scale": scale, "every": every, "jpeg_quality": jpeg_quality, "image_size": list(size),
            "frames": len(rows), "description": f"resize x{scale:g} ({size[0]}x{size[1]}), every {every}th frame, JPEG q{jpeg_quality}"}
    (dst / "derived.json").write_text(__import__("json").dumps(meta, indent=2), encoding="utf-8")
    return meta


def iter_tum(root: Path) -> Iterator[SlamFrame]:
    fix = MonotonicTimestamps()
    for i, (ts, name) in enumerate(_read_tum_list(root / "rgb.txt"), start=1):
        yield SlamFrame(seq=i, timestamp_s=fix(ts), image_bytes=(root / name).read_bytes(), source_ref=name)


# --------------------------------------------------------------------------------------------- recordings
def recording_source_info(root: Path) -> SourceInfo:
    meta = read_json(root / "meta.json")
    index = [json.loads(l) for l in (root / "frames.jsonl").open(encoding="utf-8") if l.strip()]
    fps = None
    if len(index) > 1:
        dt = (index[-1]["recv_mono_ns"] - index[0]["recv_mono_ns"]) / 1e9
        fps = (len(index) - 1) / dt if dt > 0 else None
    size = None
    cs = meta.get("camera_status") or {}
    if meta.get("frame_width") and meta.get("frame_height"):
        size = (int(meta["frame_width"]), int(meta["frame_height"]))
    elif cs.get("framesize") == 5:  # ESP32 FRAMESIZE_QVGA
        size = (320, 240)
    synthetic = meta.get("source_kind") == "synthetic"
    notes = ["capture timestamp unavailable on the ESP32 camera; PC receive time is used"]
    if synthetic:
        notes.append("SYNTHETIC recording (simulation), not real camera data")
    return SourceInfo(
        spec=RECORDING_PREFIX + root.name, kind="mechdog_recording", path=str(root),
        timestamp_source="PC receive time (recv_mono_ns) of the recording", nominal_fps=fps,
        total_frames=len(index), image_size=size, synthetic=synthetic, notes=notes,
    )


def iter_recording(root: Path) -> Iterator[SlamFrame]:
    fix = MonotonicTimestamps()
    t0 = None
    with (root / "frames.jsonl").open(encoding="utf-8") as fh:
        for i, line in enumerate((l for l in fh if l.strip()), start=1):
            rec = json.loads(line)
            ns = int(rec["recv_mono_ns"])
            t0 = ns if t0 is None else t0
            yield SlamFrame(seq=i, timestamp_s=fix((ns - t0) / 1e9), image_bytes=(root / rec["file"]).read_bytes(),
                            source_ref=rec["file"], recv_mono_ns=ns)


# --------------------------------------------------------------------------------------------- LIVE
class LiveFeed:
    """Wraps the existing read-only MJPEG source. Keeps only the newest frame: when the engine is slower than
    the camera, older frames are dropped and counted (never queued, so latency stays bounded)."""

    def __init__(self, backend: str, robot_id: str, url: str, max_fps: float | None = None, triggered: bool = False):
        from localization.camera.mjpeg import make_live_source

        # 11-26: optional rate cap for the engine input (operator: ~5 frames/s like the sonar). The newest frame is
        # taken once per period; the frames in between are not sent (received - yielded).
        self.min_period_s = 1.0 / max_fps if max_fps and max_fps > 0 else 0.0
        self.yielded = 0
        # 11-26 triggered mode: one frame per trigger() (the robot's sonar telemetry, 5 Hz): the newest camera frame
        # at that moment goes to the engine and the pair (frame, trigger tag) is kept in `pairs`. Camera and robot
        # are separate devices: "same timing" = paired at PC receive time, skew = frame receive - trigger [ms].
        self.triggered = triggered
        self._pending = None  # (mono_ns, tag) of the newest unserved trigger
        self._newest = None
        self._sent_ref = None
        self.missed_triggers = 0
        self.pairs: deque = deque(maxlen=5000)  # (seq, frame_ref, skew_ms, tag)
        self._last_yield: float | None = None
        self._cv = threading.Condition()
        self._latest = None
        self.received = 0
        self.dropped = 0
        self.fix = MonotonicTimestamps()
        self._t0: int | None = None
        self.source = make_live_source(backend, robot_id, self._on_frame, url)

    def _on_frame(self, frame) -> None:
        with self._cv:
            if self._latest is not None:
                self.dropped += 1
            self._latest = frame
            self._newest = frame
            self.received += 1
            self._cv.notify_all()

    def start(self) -> None:
        self.source.start()

    def stop(self) -> None:
        self.source.stop()
        with self._cv:
            self._cv.notify_all()

    def trigger(self, tag=None) -> None:
        with self._cv:
            self._pending = (mono_ns(), tag)
            self._cv.notify_all()

    def _next_triggered(self, stop: threading.Event):
        """Wait for a trigger, then return (frame, trigger_ns, tag) with a camera frame not sent before."""
        with self._cv:
            while not stop.is_set() and self._pending is None:
                self._cv.wait(0.5)
            if self._pending is None:
                return None
            t_ns, tag = self._pending
            self._pending = None
            deadline = time.monotonic() + 0.25  # the camera (~10 fps) delivers a new frame within ~0.1 s
            while self._newest is None or self._newest.frame_id == self._sent_ref:
                left = deadline - time.monotonic()
                if left <= 0 or stop.is_set():
                    self.missed_triggers += 1
                    return False
                self._cv.wait(left)
            frame = self._newest
            self._sent_ref = frame.frame_id
            self._latest = None
            return frame, t_ns, tag

    def receive_fps(self) -> float | None:
        return self.source.meter.rate()

    def frames(self, stop: threading.Event) -> Iterator[SlamFrame]:
        seq = 0
        while not stop.is_set():
            pair = None
            if self.triggered:
                got = self._next_triggered(stop)
                if got is None:
                    break
                if got is False:
                    continue
                frame, t_ns, tag = got
                pair = (round((frame.recv_mono_ns - t_ns) / 1e6, 1), tag)
            elif self.min_period_s and self._last_yield is not None:
                wait = self.min_period_s - (time.monotonic() - self._last_yield)
                if wait > 0 and stop.wait(wait):
                    break
            if pair is None:
                with self._cv:
                    if self._latest is None:
                        self._cv.wait(0.5)
                    if self._latest is None:
                        continue
                    frame, self._latest = self._latest, None
            self._last_yield = time.monotonic()
            self.yielded += 1
            jpeg = frame.jpeg
            if jpeg is None:
                import cv2

                ok, buf = cv2.imencode(".jpg", frame.image, [cv2.IMWRITE_JPEG_QUALITY, 95])
                if not ok:
                    continue
                jpeg = buf.tobytes()
            self._t0 = frame.recv_mono_ns if self._t0 is None else self._t0
            seq += 1
            if pair is not None:
                self.pairs.append((seq, frame.frame_id, pair[0], pair[1]))
            yield SlamFrame(seq=seq, timestamp_s=self.fix((frame.recv_mono_ns - self._t0) / 1e9), image_bytes=jpeg,
                            source_ref=frame.frame_id, recv_mono_ns=frame.recv_mono_ns)


def paced(frames: Iterator[SlamFrame], speed: float, stop: threading.Event) -> Iterator[SlamFrame]:
    """Replays at `speed` x recorded rate (speed <= 0: as fast as the engine accepts)."""
    t0_wall = t0_ts = None
    for f in frames:
        if stop.is_set():
            return
        if speed > 0:
            if t0_wall is None:
                t0_wall, t0_ts = time.monotonic(), f.timestamp_s
            else:
                target = t0_wall + (f.timestamp_s - t0_ts) / speed
                while not stop.is_set():
                    rem = target - time.monotonic()
                    if rem <= 0:
                        break
                    stop.wait(min(rem, 0.05))
        yield f



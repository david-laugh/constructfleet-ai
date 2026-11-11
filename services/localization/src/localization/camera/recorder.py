"""Recording format (lossless, original JPEG bytes are stored as received).

    <recordings>/<name>/
        meta.json        recording metadata (source_kind: real_camera | synthetic)
        frames.jsonl     one line per frame: seq, file, recv_wall_s, recv_mono_ns, board_timestamp_s[, gt_yaw_rad]
        frames/000001.jpg ...
"""

from __future__ import annotations

import json
import threading
from datetime import datetime, timezone
from pathlib import Path

import cv2

from localization.camera.frame import Frame
from localization.common import read_json, utc_iso, write_bytes, write_json

RECORDING_FORMAT = "dogistics-localization-recording.v1"


def new_recording_name(prefix: str) -> str:
    return f"{prefix}_{datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')}"


class Recorder:
    def __init__(self, root: Path, name: str, meta: dict):
        self.dir = Path(root) / name
        if self.dir.exists():
            raise FileExistsError(f"recording already exists: {self.dir}")
        (self.dir / "frames").mkdir(parents=True)
        self.name = name
        self.meta = {"format": RECORDING_FORMAT, **meta}
        self.count = 0
        self.first_wall: float | None = None
        self.last_wall: float | None = None
        self.size: tuple[int, int] | None = None
        self._lock = threading.Lock()
        self._index = (self.dir / "frames.jsonl").open("w", encoding="utf-8")
        self.active = True
        write_json(self.dir / "meta.json", self.meta)

    def write(self, frame: Frame) -> None:
        with self._lock:
            if not self.active:
                return
            data = frame.jpeg
            if data is None:
                ok, enc = cv2.imencode(".jpg", frame.image, [cv2.IMWRITE_JPEG_QUALITY, 95])
                if not ok:
                    return
                data = enc.tobytes()
            self.count += 1
            fname = f"frames/{self.count:06d}.jpg"
            write_bytes(self.dir / fname, data)
            rec = {
                "seq": self.count,
                "source_seq": frame.seq,
                "file": fname,
                "recv_wall_s": frame.recv_wall_s,
                "recv_mono_ns": frame.recv_mono_ns,
                "board_timestamp_s": frame.board_timestamp_s,
            }
            if frame.gt_yaw_rad is not None:
                rec["gt_yaw_rad"] = frame.gt_yaw_rad
            self._index.write(json.dumps(rec) + "\n")
            self.first_wall = self.first_wall or frame.recv_wall_s
            self.last_wall = frame.recv_wall_s
            self.size = (frame.width, frame.height)

    def stop(self) -> dict:
        with self._lock:
            if not self.active:
                return self.summary()
            self.active = False
            self._index.close()
            self.meta.update(
                frame_count=self.count,
                frame_width=self.size[0] if self.size else None,
                frame_height=self.size[1] if self.size else None,
                start_utc=utc_iso(self.first_wall),
                end_utc=utc_iso(self.last_wall),
                duration_s=(self.last_wall - self.first_wall) if self.count > 1 else None,
            )
            write_json(self.dir / "meta.json", self.meta)
            return self.summary()

    def summary(self) -> dict:
        dur = (self.last_wall - self.first_wall) if (self.first_wall and self.last_wall) else None
        return {"name": self.name, "path": str(self.dir), "frames": self.count, "duration_s": dur,
                "active": self.active}


def list_recordings(root: Path) -> list[dict]:
    out = []
    root = Path(root)
    if not root.is_dir():
        return out
    for d in sorted(root.iterdir(), reverse=True):
        if d.is_dir() and (d / "meta.json").is_file():
            try:
                m = read_json(d / "meta.json")
            except Exception:
                continue
            out.append({
                "name": d.name, "source_kind": m.get("source_kind"), "frames": m.get("frame_count"),
                "duration_s": m.get("duration_s"), "start_utc": m.get("start_utc"),
                "resolution": [m.get("frame_width"), m.get("frame_height")],
            })
        elif d.is_file() and d.suffix.lower() in (".mp4", ".avi", ".mkv", ".mov", ".mjpeg"):
            out.append({"name": d.name, "source_kind": "video_file", "frames": None, "duration_s": None})
    return out

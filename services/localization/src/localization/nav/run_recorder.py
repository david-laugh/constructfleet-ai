"""Run recorder: every live / observe / simulated mission run gets a run_id and a folder
data/outputs/runs/<run_id>/ with events.jsonl (all events, append-only, failures never overwritten),
track.jsonl (robot poses / status, throttled), meta.json (mode, robots, config versions, map) and summary.json.
Each event is also published on MQTT  dogistics/runs/<run_id>/event  (and track samples on .../track) so the
dashboard shows them live and stores them in its own database. Mission-agnostic: the mission / task fills `data`."""

from __future__ import annotations

import json
import threading
import time
import uuid
from pathlib import Path

RUNS_DIR = Path(__file__).resolve().parents[3] / "data" / "outputs" / "runs"
T_RUN_EVENT = "dogistics/runs/{run_id}/event"
T_RUN_TRACK = "dogistics/runs/{run_id}/track"
T_RUN_META = "dogistics/runs/{run_id}/meta"
MODES = ("simulation", "observe", "dry_run", "real")
SAFETY_KINDS = {"safety_block", "pose_rejected", "pose_stale", "slam_lost", "camera_stale", "sonar_stop",
                "mqtt_timeout", "collision_risk", "hybrid_guided", "hybrid_recovery", "replan", "alignment_failed",
                "estop", "command_refused", "safety_stop"}


class RunRecorder:
    def __init__(self, mode: str, mission: str, robots: list, publish=None, run_id: str | None = None,
                 out_dir: Path | None = None, meta: dict | None = None, track_period_s: float = 1.0):
        if mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}")
        self.run_id = run_id or f"{time.strftime('%Y%m%dT%H%M%S')}-{mission}-{mode}-{uuid.uuid4().hex[:4]}"
        self.mode, self.mission, self.robots = mode, mission, list(robots)
        self.dir = (out_dir or RUNS_DIR) / self.run_id
        self.dir.mkdir(parents=True, exist_ok=True)
        self.pub = publish                      # callable(topic, payload_str, qos, retain) or None
        self.lock = threading.Lock()
        self.seq = 0
        self.track_period_s = track_period_s
        self._last_track: dict[str, float] = {}
        self.t0 = time.time()
        self.meta = {"run_id": self.run_id, "mode": mode, "mission": mission, "robots": self.robots,
                     "started": self.t0, **(meta or {})}
        (self.dir / "meta.json").write_text(json.dumps(self.meta, indent=1, default=str), encoding="utf-8")
        self._publish(T_RUN_META.format(run_id=self.run_id), self.meta, retain=True)
        self.stages: list[dict] = []
        self.event("run_started", None, mode=mode, mission=mission, robots=self.robots)

    def _publish(self, topic, obj, retain=False):
        if self.pub is None:
            return
        try:
            self.pub(topic, json.dumps(obj, default=str, ensure_ascii=False), 1 if retain else 0, retain)
        except Exception:  # noqa: BLE001  (recording must never stop a mission)
            pass

    def event(self, kind: str, robot_id: str | None, **data) -> dict:
        with self.lock:
            self.seq += 1
            ev = {"run_id": self.run_id, "seq": self.seq, "t": round(time.time(), 3), "mode": self.mode,
                  "kind": kind, "robot_id": robot_id, "safety": kind in SAFETY_KINDS, "data": data}
            with (self.dir / "events.jsonl").open("a", encoding="utf-8") as f:
                f.write(json.dumps(ev, default=str, ensure_ascii=False) + "\n")
        self._publish(T_RUN_EVENT.format(run_id=self.run_id), ev)
        return ev

    def track(self, robot_id: str, force: bool = False, **sample) -> None:
        now = time.time()
        if not force and now - self._last_track.get(robot_id, 0.0) < self.track_period_s:
            return
        self._last_track[robot_id] = now
        row = {"run_id": self.run_id, "t": round(now, 3), "robot_id": robot_id, **sample}
        with self.lock, (self.dir / "track.jsonl").open("a", encoding="utf-8") as f:
            f.write(json.dumps(row, default=str) + "\n")
        self._publish(T_RUN_TRACK.format(run_id=self.run_id), row)

    def stage(self, name: str, status: str, robots=None, **data) -> None:
        """Mission stage transition (start / ok / failed). Stages are appended, never rewritten."""
        st = {"stage": name, "status": status, "t": round(time.time(), 3), "robots": robots or [], **data}
        self.stages.append(st)
        self.event("stage", None, **st)

    def finish(self, result: str, **data) -> dict:
        summ = {**self.meta, "finished": time.time(), "result": result, "stages": self.stages, **data}
        (self.dir / "summary.json").write_text(json.dumps(summ, indent=1, default=str, ensure_ascii=False),
                                               encoding="utf-8")
        self.event("run_finished", None, result=result, **data)
        self._publish(T_RUN_META.format(run_id=self.run_id), summ, retain=True)
        return summ


def load_run(run_id: str, base: Path | None = None) -> dict:
    d = (base or RUNS_DIR) / run_id
    ev = [json.loads(x) for x in (d / "events.jsonl").read_text(encoding="utf-8").splitlines() if x.strip()]
    tr = [json.loads(x) for x in (d / "track.jsonl").read_text(encoding="utf-8").splitlines()
          if x.strip()] if (d / "track.jsonl").is_file() else []
    meta = json.loads((d / "meta.json").read_text(encoding="utf-8"))
    summ = json.loads((d / "summary.json").read_text(encoding="utf-8")) if (d / "summary.json").is_file() else None
    return {"meta": meta, "summary": summ, "events": ev, "track": tr}


__all__ = ["RunRecorder", "load_run", "RUNS_DIR", "T_RUN_EVENT", "T_RUN_TRACK", "T_RUN_META", "SAFETY_KINDS"]

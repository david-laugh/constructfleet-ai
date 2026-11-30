"""Mission runs: persistent store (SQLite, data/runs.sqlite) + mission control (MQTT dogistics/mission/control).

Inputs (MQTT, published by localization.nav.run_recorder / mission_live):
    dogistics/runs/<run_id>/meta    run metadata (retained), summary when finished
    dogistics/runs/<run_id>/event   every event (append-only; failures are never overwritten)
    dogistics/runs/<run_id>/track   robot pose / status samples (throttled by the recorder)
    dogistics/mission/state         current mission stage (retained)
    dogistics/mission/preflight     last preflight (retained)
    dogistics/mission/world         shared world snapshot for the live map
    dogistics/mission/start_result  answer to a start request
Mission-agnostic: the event `data` carries task-specific fields; robots are whatever the run lists (2..4).
"""

from __future__ import annotations

import csv
import io
import json
import sqlite3
import threading
import time
from pathlib import Path

T_RUNS = "dogistics/runs/+/{}"
T_MISSION_CONTROL = "dogistics/mission/control"
MISSION_TOPICS = ("dogistics/mission/state", "dogistics/mission/preflight", "dogistics/mission/world",
                  "dogistics/mission/start_result")


class RunStore:
    def __init__(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path = path
        self.lock = threading.Lock()
        self.db = sqlite3.connect(str(path), check_same_thread=False)
        self.db.executescript("""
            CREATE TABLE IF NOT EXISTS runs (run_id TEXT PRIMARY KEY, mode TEXT, mission TEXT, started REAL,
                finished REAL, result TEXT, meta TEXT, summary TEXT);
            CREATE TABLE IF NOT EXISTS events (run_id TEXT, seq INTEGER, t REAL, kind TEXT, robot_id TEXT,
                safety INTEGER, data TEXT, PRIMARY KEY (run_id, seq));
            CREATE TABLE IF NOT EXISTS track (run_id TEXT, t REAL, robot_id TEXT, data TEXT);
            CREATE INDEX IF NOT EXISTS track_run ON track (run_id, t);
        """)
        self.db.commit()

    def meta(self, m: dict) -> None:
        with self.lock:
            cur = self.db.execute("SELECT meta FROM runs WHERE run_id=?", (m["run_id"],)).fetchone()
            if cur is None:
                self.db.execute("INSERT INTO runs VALUES (?,?,?,?,?,?,?,?)",
                                (m["run_id"], m.get("mode"), m.get("mission"), m.get("started"), m.get("finished"),
                                 m.get("result"), json.dumps(m, default=str), None))
            elif m.get("finished"):
                self.db.execute("UPDATE runs SET finished=?, result=?, summary=? WHERE run_id=?",
                                (m.get("finished"), m.get("result"), json.dumps(m, default=str), m["run_id"]))
            self.db.commit()

    def event(self, e: dict) -> None:
        with self.lock:
            if self.db.execute("SELECT 1 FROM runs WHERE run_id=?", (e["run_id"],)).fetchone() is None:
                self.db.execute("INSERT INTO runs (run_id, mode, started) VALUES (?,?,?)",
                                (e["run_id"], e.get("mode"), e.get("t")))
            self.db.execute("INSERT OR IGNORE INTO events VALUES (?,?,?,?,?,?,?)",
                            (e["run_id"], e.get("seq"), e.get("t"), e.get("kind"), e.get("robot_id"),
                             int(bool(e.get("safety"))), json.dumps(e.get("data"), default=str)))
            self.db.commit()

    def track(self, r: dict) -> None:
        with self.lock:
            self.db.execute("INSERT INTO track VALUES (?,?,?,?)",
                            (r["run_id"], r.get("t"), r.get("robot_id"),
                             json.dumps({k: v for k, v in r.items() if k not in ("run_id", "t", "robot_id")}, default=str)))
            self.db.commit()

    def runs(self, limit: int = 100) -> list[dict]:
        with self.lock:
            rows = self.db.execute("SELECT run_id, mode, mission, started, finished, result FROM runs "
                                   "ORDER BY started DESC LIMIT ?", (limit,)).fetchall()
            cnt = dict(self.db.execute("SELECT run_id, SUM(safety) FROM events GROUP BY run_id").fetchall())
        return [{"run_id": r[0], "mode": r[1], "mission": r[2], "started": r[3], "finished": r[4], "result": r[5],
                 "safety_events": cnt.get(r[0]) or 0} for r in rows]

    def run(self, run_id: str) -> dict | None:
        with self.lock:
            r = self.db.execute("SELECT meta, summary, mode, result FROM runs WHERE run_id=?", (run_id,)).fetchone()
            if r is None:
                return None
            ev = self.db.execute("SELECT seq, t, kind, robot_id, safety, data FROM events WHERE run_id=? ORDER BY seq",
                                 (run_id,)).fetchall()
            tr = self.db.execute("SELECT t, robot_id, data FROM track WHERE run_id=? ORDER BY t", (run_id,)).fetchall()
        return {"run_id": run_id, "mode": r[2], "result": r[3], "meta": json.loads(r[0]) if r[0] else None,
                "summary": json.loads(r[1]) if r[1] else None,
                "events": [{"seq": e[0], "t": e[1], "kind": e[2], "robot_id": e[3], "safety": bool(e[4]),
                            "data": json.loads(e[5])} for e in ev],
                "track": [{"t": t[0], "robot_id": t[1], **json.loads(t[2])} for t in tr]}

    def events_csv(self, run_id: str) -> str:
        d = self.run(run_id) or {"events": []}
        buf = io.StringIO()
        w = csv.writer(buf)
        w.writerow(["seq", "time_utc", "kind", "robot_id", "safety", "data"])
        for e in d["events"]:
            w.writerow([e["seq"], time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(e["t"] or 0)), e["kind"],
                        e["robot_id"], int(e["safety"]), json.dumps(e["data"], ensure_ascii=False, default=str)])
        return buf.getvalue()


def control_message(cmd: str, mode: str | None = None, confirm: bool = False, **kw) -> dict:
    """Dashboard -> mission process. Real modes need confirm=True (the page asks the operator explicitly)."""
    allowed = ("preflight", "start", "stop", "estop", "confirm_actuation")
    if cmd not in allowed:
        raise ValueError(f"cmd must be one of {allowed}")
    msg = {"cmd": cmd, "t": time.time(), **kw}
    if mode:
        msg["mode"] = mode
    if cmd == "start":
        msg["confirm"] = bool(confirm)
    return msg


__all__ = ["RunStore", "control_message", "MISSION_TOPICS", "T_MISSION_CONTROL", "T_RUNS"]

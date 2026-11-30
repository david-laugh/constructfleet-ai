"""Receiver-side integrity / rate metrics. Pure Python so it can be unit-tested without a broker or OpenCV."""

from __future__ import annotations

from collections import Counter


def quantile(xs, q: float):
    if not xs:
        return None
    s = sorted(xs)
    i = min(len(s) - 1, max(0, int(round(q * (len(s) - 1)))))
    v = s[i]
    return round(v, 2) if isinstance(v, float) else v


class StreamMetrics:
    """Per-camera counters. Sequence accounting is per run_id (a publisher restart starts a new run)."""

    def __init__(self, robot_id: str):
        self.robot_id = robot_id
        self.valid = 0
        self.decode_fail = 0
        self.dim_mismatch = 0
        self.dup = 0
        self.out_of_order = 0
        self.missing = 0
        self.runs: list[str] = []
        self.sources: Counter = Counter()
        self.last_seq: dict[str, int] = {}
        self.seen: dict[str, set] = {}
        self.recv_ns: list[int] = []
        self.sizes: list[int] = []
        self.dims: Counter = Counter()
        self.first_seq: dict[str, int] = {}

    def on_frame(self, run_id: str, seq: int, recv_mono_ns: int, payload_len: int, *, decoded_ok: bool,
                 dims_ok: bool, width: int, height: int, source: str) -> str:
        """Returns the verdict for this frame: valid | dup | decode_fail | dim_mismatch."""
        if run_id not in self.seen:
            self.runs.append(run_id)
            self.seen[run_id] = set()
            self.first_seq[run_id] = seq
        seen = self.seen[run_id]
        if seq in seen:
            self.dup += 1
            return "dup"
        seen.add(seq)
        last = self.last_seq.get(run_id)
        if last is not None:
            if seq > last + 1:
                self.missing += seq - last - 1
            elif seq < last:
                self.out_of_order += 1
                self.missing = max(0, self.missing - 1)      # a late packet fills a gap counted earlier
        if last is None or seq > last:
            self.last_seq[run_id] = seq
        self.recv_ns.append(recv_mono_ns)
        self.sizes.append(payload_len)
        self.sources[source] += 1
        if not decoded_ok:
            self.decode_fail += 1
            return "decode_fail"
        if not dims_ok:
            self.dim_mismatch += 1
            return "dim_mismatch"
        self.valid += 1
        self.dims[f"{width}x{height}"] += 1
        return "valid"

    def report(self) -> dict:
        r = sorted(self.recv_ns)
        gaps = [(b - a) / 1e6 for a, b in zip(r, r[1:])]
        span = (r[-1] - r[0]) / 1e9 if len(r) > 1 else 0.0
        return {
            "robot_id": self.robot_id,
            "runs": self.runs,
            "sources": dict(self.sources),
            "received": len(self.recv_ns) + self.dup,
            "valid": self.valid,
            "decode_fail": self.decode_fail,
            "dim_mismatch": self.dim_mismatch,
            "duplicates": self.dup,
            "out_of_order": self.out_of_order,
            "missing_seq": self.missing,
            "first_seq": self.first_seq,
            "dims": dict(self.dims),
            "receive_rate_hz": round((len(r) - 1) / span, 3) if span > 0 else None,
            "interarrival_ms": {"p50": quantile(gaps, 0.5), "p95": quantile(gaps, 0.95),
                                "max": round(max(gaps), 2) if gaps else None},
            "payload_bytes": {"min": min(self.sizes) if self.sizes else None, "p50": quantile(self.sizes, 0.5),
                              "p95": quantile(self.sizes, 0.95), "max": max(self.sizes) if self.sizes else None},
            "payload_kbyte_s": round(sum(self.sizes) / span / 1024, 2) if span > 0 else None,
        }

"""Small shared helpers: clocks, angles, JSON IO."""

from __future__ import annotations

import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

TWO_PI = 2.0 * math.pi


def repo_root() -> Path:
    """Repository root in a checkout (…/services/localization/src/localization/common.py -> 4 levels up).

    In the Docker image only services/localization is copied (/app/src/localization/common.py), so there are fewer
    parents than that; return the filesystem root instead of raising IndexError. Repo-level files (firmware/,
    contracts/, infra/) are then simply absent and callers skip or fail with a clear "file not found".
    """
    parents = Path(__file__).resolve().parents
    return parents[4] if len(parents) > 4 else parents[-1]


def wall_time() -> float:
    """Wall-clock receive time [s since epoch]. Used only for logging / UTC stamps."""
    return time.time()


def mono_ns() -> int:
    """High-resolution monotonic clock [ns]. Used for intervals and processing latency."""
    return time.perf_counter_ns()


def utc_iso(epoch_s: float | None) -> str | None:
    """Contract style UTC timestamp (ISO 8601, millisecond precision, `Z` suffix)."""
    if epoch_s is None:
        return None
    dt = datetime.fromtimestamp(epoch_s, tz=timezone.utc)
    return dt.strftime("%Y-%m-%dT%H:%M:%S.") + f"{dt.microsecond // 1000:03d}Z"


def wrap_pi(angle: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    a = math.fmod(angle + math.pi, TWO_PI)
    if a <= 0:
        a += TWO_PI
    return a - math.pi


def write_json(path: Path, data: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    tmp.replace(path)


def read_json(path: Path) -> Any:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def write_bytes(path: Path, data: bytes) -> None:
    """Unicode-path-safe file write (cv2.imwrite fails silently on non-ASCII paths on Windows)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)

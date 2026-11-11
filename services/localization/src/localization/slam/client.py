"""TCP client for dogistics_slam_server (services/localization/slam_engine/src/main.cc).

Wire format, client -> engine: [u32 BE length][u8 type][payload]
  H hello (JSON), F frame ([f64 LE timestamp][u32 LE seq][image bytes]), S snapshot, E end.
Engine -> client: one JSON object per line.
"""

from __future__ import annotations

import json
import socket
import struct
import threading
from typing import Callable


class EngineError(RuntimeError):
    pass


def parse_address(addr: str) -> tuple[str, int]:
    host, _, port = addr.rpartition(":")
    return (host or "127.0.0.1"), int(port)


class SlamEngineClient:
    def __init__(self, address: str, on_message: Callable[[dict], None], connect_timeout: float = 5.0):
        self.address = address
        self.on_message = on_message
        self._sock = socket.create_connection(parse_address(address), timeout=connect_timeout)
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._sock.settimeout(None)
        self._send_lock = threading.Lock()
        self._cv = threading.Condition()
        self._acked_seq = 0
        self._ready: dict | None = None
        self._done: dict | None = None
        self._error: str | None = None
        self._closed = False
        self._reader = threading.Thread(target=self._read_loop, name="slam-engine-reader", daemon=True)
        self._reader.start()

    # ------------------------------------------------------------------ io
    def _send(self, kind: bytes, payload: bytes = b"") -> None:
        msg = struct.pack(">I", len(payload) + 1) + kind + payload
        with self._send_lock:
            self._sock.sendall(msg)

    def _read_loop(self) -> None:
        buf = self._sock.makefile("rb")
        try:
            for line in buf:
                if not line.strip():
                    continue
                msg = json.loads(line)
                t = msg.get("type")
                with self._cv:
                    if t == "ready":
                        self._ready = msg
                    elif t == "frame":
                        self._acked_seq = max(self._acked_seq, int(msg.get("seq", 0)))
                    elif t == "done":
                        self._done = msg
                    elif t == "error":
                        self._error = msg.get("message", "engine error")
                    self._cv.notify_all()
                self.on_message(msg)
        except (OSError, ValueError) as exc:
            with self._cv:
                if not self._done and not self._error:
                    self._error = f"engine connection lost: {exc}"
        finally:
            with self._cv:
                self._closed = True
                self._cv.notify_all()

    def _wait(self, pred, timeout: float, what: str):
        with self._cv:
            ok = self._cv.wait_for(lambda: pred() or self._error or self._closed, timeout)
            if pred():
                return
            if self._error:
                raise EngineError(self._error)
            if self._closed:
                raise EngineError(f"engine closed the connection while waiting for {what}")
            if not ok:
                raise EngineError(f"timeout waiting for {what}")

    # ------------------------------------------------------------------ api
    def hello(self, config_yaml: str, name: str, snapshot_every: int = 15, annotated_every: int = 1,
              loop_detector: bool = True, timeout: float = 60.0, map_in: str | None = None,
              map_out: str | None = None, mapping: bool = True) -> dict:
        """map_in / map_out: engine-side paths under /maps (stella_vslam map database); mapping False = localise only."""
        msg = {"config_yaml": config_yaml, "name": name, "snapshot_every": snapshot_every,
               "annotated_every": annotated_every, "loop_detector": loop_detector, "mapping": mapping}
        if map_in:
            msg["map_in"] = map_in
        if map_out:
            msg["map_out"] = map_out
        body = json.dumps(msg).encode()
        self._send(b"H", body)
        self._wait(lambda: self._ready is not None, timeout, "engine ready (vocabulary load)")
        return self._ready  # type: ignore[return-value]

    def process(self, timestamp_s: float, seq: int, image_bytes: bytes, timeout: float = 60.0) -> None:
        """Sends one frame and blocks until the engine has processed it (frame ack)."""
        self._send(b"F", struct.pack("<dI", timestamp_s, seq) + image_bytes)
        self._wait(lambda: self._acked_seq >= seq, timeout, f"frame {seq}")

    def request_snapshot(self) -> None:
        self._send(b"S")

    def finish(self, timeout: float = 120.0) -> dict:
        try:
            self._send(b"E")
        except OSError as exc:
            raise EngineError(f"engine connection lost: {exc}") from exc
        self._wait(lambda: self._done is not None, timeout, "final map")
        return self._done  # type: ignore[return-value]

    def close(self) -> None:
        try:
            self._sock.close()
        except OSError:
            pass

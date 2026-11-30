"""Camera frame packet: one JPEG per MQTT PUBLISH, binary, no Base64.

Layout (all integers big-endian):

    magic   4 bytes  b"DGCJ"
    version 1 byte   1
    hlen    2 bytes  length of the JSON header
    header  hlen     UTF-8 JSON (see FrameHeader)
    jpeg    rest     the JPEG bytes, unchanged

The header carries the JPEG length and CRC32 so the receiver can prove integrity without trusting MQTT.
"""

from __future__ import annotations

import json
import struct
import zlib
from dataclasses import asdict, dataclass

MAGIC = b"DGCJ"
VERSION = 1
MAX_PAYLOAD = 512 * 1024          # bounded payload (320x240 JPEG is ~10-15 KB; 1280x720 ~100-200 KB)
MAX_HEADER = 2048
TOPIC_FMT = "dogistics/diag/camera/{robot_id}/frame/jpeg"
STATUS_FMT = "dogistics/diag/camera/{robot_id}/status"
TOPIC_FILTER = "dogistics/diag/camera/+/frame/jpeg"
STATUS_FILTER = "dogistics/diag/camera/+/status"


class PacketError(ValueError):
    """Malformed, oversized or corrupted packet. `.kind` names the failure for metrics."""

    def __init__(self, kind: str, msg: str):
        super().__init__(f"{kind}: {msg}")
        self.kind = kind


@dataclass(frozen=True)
class FrameHeader:
    robot_id: str
    camera_id: str
    run_id: str                  # changes every publisher start (boot / run identity)
    seq: int                     # strictly increasing within one run_id, starting at 0
    capture_ts_ns: int           # publisher wall clock at capture (time.time_ns); NOT comparable across machines
    capture_mono_ns: int         # publisher monotonic clock at capture (for publisher-side intervals only)
    width: int
    height: int
    encoding: str                # "jpeg"
    source: str                  # "picamera2" | "v4l2:/dev/videoN" | "mjpeg-http:<url>" | "synthetic"
    jpeg_len: int
    jpeg_crc32: int


def pack(h: FrameHeader, jpeg: bytes, max_payload: int = MAX_PAYLOAD) -> bytes:
    if h.jpeg_len != len(jpeg) or h.jpeg_crc32 != zlib.crc32(jpeg):
        raise PacketError("header_mismatch", "jpeg_len / jpeg_crc32 do not describe the JPEG")
    hb = json.dumps(asdict(h), separators=(",", ":")).encode()
    if len(hb) > MAX_HEADER:
        raise PacketError("header_too_large", f"{len(hb)} > {MAX_HEADER}")
    out = MAGIC + struct.pack(">BH", VERSION, len(hb)) + hb + jpeg
    if len(out) > max_payload:
        raise PacketError("payload_too_large", f"{len(out)} > {max_payload}")
    return out


def make_header(*, robot_id: str, camera_id: str, run_id: str, seq: int, capture_ts_ns: int, capture_mono_ns: int,
                width: int, height: int, source: str, jpeg: bytes) -> FrameHeader:
    return FrameHeader(robot_id=robot_id, camera_id=camera_id, run_id=run_id, seq=seq, capture_ts_ns=capture_ts_ns,
                       capture_mono_ns=capture_mono_ns, width=width, height=height, encoding="jpeg", source=source,
                       jpeg_len=len(jpeg), jpeg_crc32=zlib.crc32(jpeg))


def unpack(payload: bytes, max_payload: int = MAX_PAYLOAD) -> tuple[FrameHeader, bytes]:
    if len(payload) > max_payload:
        raise PacketError("payload_too_large", f"{len(payload)} > {max_payload}")
    if len(payload) < 7 or payload[:4] != MAGIC:
        raise PacketError("bad_magic", "not a DGCJ packet")
    ver, hlen = struct.unpack(">BH", payload[4:7])
    if ver != VERSION:
        raise PacketError("bad_version", str(ver))
    if hlen > MAX_HEADER or 7 + hlen > len(payload):
        raise PacketError("bad_header_len", str(hlen))
    try:
        d = json.loads(payload[7:7 + hlen].decode())
        h = FrameHeader(**d)
    except (ValueError, TypeError) as e:
        raise PacketError("bad_header", str(e)[:80]) from e
    jpeg = payload[7 + hlen:]
    if h.encoding != "jpeg":
        raise PacketError("bad_encoding", h.encoding)
    if len(jpeg) != h.jpeg_len:
        raise PacketError("length_mismatch", f"{len(jpeg)} != {h.jpeg_len}")
    if zlib.crc32(jpeg) != h.jpeg_crc32:
        raise PacketError("crc_mismatch", "JPEG bytes corrupted")
    return h, jpeg

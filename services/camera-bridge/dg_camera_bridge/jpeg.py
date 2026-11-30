"""Tiny JPEG helpers that need no OpenCV (the Pi publisher may pass camera JPEGs through without decoding)."""

from __future__ import annotations

import struct

SOI, EOI = b"\xff\xd8", b"\xff\xd9"
# Start-of-frame markers (baseline, extended, progressive, lossless, ...); DHT/JPG/DAC (C4, C8, CC) are not SOF.
_SOF = {0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7, 0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF}


def jpeg_size(data: bytes) -> tuple[int, int] | None:
    """(width, height) from the SOF segment, or None when the bytes are not a well-formed JPEG header."""
    if len(data) < 4 or data[:2] != SOI:
        return None
    i, n = 2, len(data)
    while i + 4 <= n:
        if data[i] != 0xFF:
            return None
        m = data[i + 1]
        if m == 0xFF:                      # fill byte
            i += 1
            continue
        if m in (0xD8, 0x01) or 0xD0 <= m <= 0xD7:   # standalone markers
            i += 2
            continue
        if m == 0xD9 or m == 0xDA:         # EOI / start of scan before any SOF
            return None
        seg = struct.unpack(">H", data[i + 2:i + 4])[0]
        if m in _SOF:
            if i + 9 > n:
                return None
            h, w = struct.unpack(">HH", data[i + 5:i + 9])
            return (w, h) if w and h else None
        i += 2 + seg
    return None


def looks_complete(data: bytes) -> bool:
    """SOI at the start and EOI at the end (allowing trailing padding some encoders add)."""
    return data[:2] == SOI and EOI in data[-16:]


def split_mjpeg(buf: bytearray) -> list[bytes]:
    """Pull complete SOI..EOI images out of a multipart MJPEG byte buffer (consumes them from `buf`)."""
    out = []
    while True:
        a = buf.find(SOI)
        if a < 0:
            del buf[:max(0, len(buf) - 1)]
            return out
        b = buf.find(EOI, a + 2)
        if b < 0:
            if a > 0:
                del buf[:a]
            return out
        out.append(bytes(buf[a:b + 2]))
        del buf[:b + 2]

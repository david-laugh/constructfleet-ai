"""Factory camera image with ONLY the STA Wi-Fi password changed (2026-11-30).

Why: the KT GiGA WiFi home router requires a mixed-case Wi-Fi password, but the factory camera firmware
(Hiwonder image_transmit.bin) joins SSID "HiwonderESP" with the fixed password "hiwonder". The password is one string
literal in the app (0x18098 in the full image: "hiwonder\\0" + 3 zero padding bytes before the next literal), so a
new password of at most 11 characters fits in place. Everything else stays factory (SSID, AP, camera, stream).
The app image checksum and appended SHA-256 are recomputed with esptool, then the image is verified.

Run inside the ESP-IDF container (esptool available):
  MSYS_NO_PATHCONV=1 docker run --rm -v "<repo>:/r" -w /r espressif/idf:v5.0.6 \
      python firmware/esp32s3_camera/patch_factory_password.py "<factory image_transmit.bin>" NEWPASS \
      firmware/esp32s3_camera/out/image_transmit_pw.bin
Flash the result at 0x0 exactly like the factory image (flash_download_tool, DIO, 80 MHz).
"""
import subprocess
import sys
import tempfile
from pathlib import Path

APP_OFF = 0x10000
OLD = b"hiwonder"


def fix_app_checksum_and_hash(app: bytes) -> bytes:
    """ESP app image: 24-byte header (byte 23 = hash appended), segments (8-byte header + data), padding so that the
    checksum byte (0xEF ^ all segment data bytes) ends a 16-byte block, then SHA-256 of everything before it."""
    import hashlib
    import struct
    b = bytearray(app)
    if b[0] != 0xE9:
        raise SystemExit("not an ESP app image")
    nseg, hash_appended = b[1], b[23] == 1
    pos, csum = 24, 0xEF
    for _ in range(nseg):
        _addr, ln = struct.unpack_from("<II", b, pos)
        pos += 8
        for x in b[pos:pos + ln]:
            csum ^= x
        pos += ln
    pos += 15 - (pos % 16)                     # checksum byte is the last byte of a 16-byte block
    b[pos] = csum
    end = pos + 1
    if hash_appended:
        b[end:end + 32] = hashlib.sha256(bytes(b[:end])).digest()
    return bytes(b)


def main() -> int:
    src, new, dst = Path(sys.argv[1]), sys.argv[2].encode("ascii"), Path(sys.argv[3])
    if not (8 <= len(new) <= 11):
        raise SystemExit("password must be 8..11 ASCII characters (WPA2 minimum 8, room in the image 11)")
    full = src.read_bytes()
    i = full.find(OLD + b"\x00")
    if i < 0 or full.find(OLD + b"\x00", i + 1) >= 0:
        raise SystemExit("expected exactly one 'hiwonder\\0' in the image")
    if full[i + 9:i + 12] != b"\x00\x00\x00":
        raise SystemExit("no 3-byte zero padding after the password literal: refusing")
    patched = bytearray(full)
    patched[i:i + 12] = new.ljust(12, b"\x00")
    app = fix_app_checksum_and_hash(bytes(patched[APP_OFF:]))
    with tempfile.TemporaryDirectory() as td:
        fixed = Path(td) / "app_fixed.bin"
        fixed.write_bytes(app)
        out = subprocess.run([sys.executable, "-m", "esptool", "--chip", "esp32s3", "image_info", "--version", "2",
                              str(fixed)], capture_output=True, text=True)
        if out.returncode != 0 or "invalid" in out.stdout.lower() or out.stdout.lower().count("(valid)") < 2:
            print(out.stdout, out.stderr)
            raise SystemExit("image verification failed")
    result = bytes(patched[:APP_OFF]) + app
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_bytes(result)
    changed = [k for k in range(min(len(result), len(full))) if result[k] != full[k]]
    print(f"written {dst} ({len(result)} bytes); bytes changed vs factory: {len(changed)} "
          f"(password at {hex(i)}, plus app checksum/SHA-256)")
    print([ln for ln in out.stdout.splitlines() if "Checksum" in ln or "Validation Hash" in ln or "hash" in ln.lower()])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

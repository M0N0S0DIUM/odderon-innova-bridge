#!/usr/bin/env python3
"""Flash Odderon 5310 application firmware purely over USB-C (no SWD wires needed!)."""

from __future__ import annotations

import argparse
import glob
import os
import select
import struct
import sys
import termios
import time
import zlib
from pathlib import Path


def find_5310_acm() -> str:
    for dev in sorted(glob.glob("/dev/ttyACM*")):
        base = f"/sys/class/tty/{os.path.basename(dev)}/device/.."
        vid_p, pid_p = f"{base}/idVendor", f"{base}/idProduct"
        if os.path.exists(vid_p) and os.path.exists(pid_p):
            if Path(vid_p).read_text().strip().lower() == "1209" and Path(pid_p).read_text().strip().lower() == "0d53":
                return dev
    raise RuntimeError("Odderon 5310 USB-C device (1209:0d53) not found on /dev/ttyACM*")


def open_port(port: str) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = attrs[1] = attrs[3] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[4] = attrs[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    while select.select([fd], [], [], 0.02)[0]:
        os.read(fd, 4096)
    return fd


def xfer(fd: int, line: str, timeout: float = 3.0) -> str:
    os.write(fd, (line + "\n").encode("ascii"))
    buf = b""
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if select.select([fd], [], [], 0.02)[0]:
            buf += os.read(fd, 4096)
            if b"\n" in buf or b"\r" in buf:
                break
    return buf.decode("ascii", errors="replace").strip()


APP_BASE = 0x08004000
APP_MAX_SIZE = 48 * 1024  # Sectors 1..3: 0x08004000..0x0800FFFF (49,152 bytes)
APP_LIMIT = APP_BASE + APP_MAX_SIZE


def validate_app_image(raw: bytes) -> bytes:
    """Validate application image size and Cortex-M4 vector table BEFORE erasing device Flash."""
    if len(raw) < 8:
        raise ValueError(f"Application image too small ({len(raw)} bytes; need at least 8-byte vector table)")
    pad = (-len(raw)) % 4
    data = raw + b"\xff" * pad
    if len(data) > APP_MAX_SIZE:
        raise ValueError(
            f"Application image too large ({len(data)} bytes > {APP_MAX_SIZE} byte 48 KB slot); refusing to erase Flash"
        )
    sp, pc = struct.unpack_from("<II", data, 0)
    if not (0x20001000 <= sp <= 0x20030000):
        raise ValueError(f"Invalid initial SP 0x{sp:08x} (expected STM32F427 SRAM 0x20001000..0x20030000)")
    if not (APP_BASE <= pc < APP_LIMIT and (pc & 1) == 1):
        raise ValueError(
            f"Invalid Reset_Handler PC 0x{pc:08x} (expected odd Thumb address in 0x{APP_BASE:08x}..0x{APP_LIMIT - 1:08x})"
        )
    return data


def main() -> int:
    ap = argparse.ArgumentParser(description="Update Odderon 5310 firmware over USB-C.")
    ap.add_argument("bin_path", type=Path, help="App binary compiled for 0x08004000")
    args = ap.parse_args()

    raw = args.bin_path.read_bytes()
    data = validate_app_image(raw)
    words = list(struct.unpack(f"<{len(data)//4}I", data))
    expected_crc = zlib.crc32(data) & 0xFFFFFFFF

    port = find_5310_acm()
    fd = open_port(port)
    ver = xfer(fd, "V", timeout=1.0)
    if "ODDERON_BOOT" not in ver:
        print(f"App active ({ver!r}); sending ~BOOT to enter USB-C bootloader...")
        try:
            os.write(fd, b"~BOOT\r")
        except OSError:
            pass
        os.close(fd)
        time.sleep(1.2)
        for _ in range(20):
            try:
                port = find_5310_acm()
                fd = open_port(port)
                ver = xfer(fd, "V", timeout=1.0)
                if "ODDERON_BOOT" in ver:
                    break
                os.close(fd)
            except Exception:
                pass
            time.sleep(0.25)
    if "ODDERON_BOOT" not in ver:
        raise RuntimeError(f"Did not reach USB-C bootloader (got {ver!r})")

    print(f"Connected to {ver} on {port}")
    print("Erasing app sectors (0x08004000..0x0800FFFF)...", end=" ", flush=True)
    er = xfer(fd, "E", timeout=8.0)
    if "ERASE_OK" not in er:
        raise RuntimeError(f"Erase failed: {er!r}")
    print(er)

    t0 = time.monotonic()
    for i in range(0, len(words), 4):
        chunk = words[i : i + 4]
        addr = 0x08004000 + i * 4
        cmd = f"W {addr:08x} " + " ".join(f"{w:08x}" for w in chunk)
        r = xfer(fd, cmd, timeout=2.0)
        if r != "OK":
            raise RuntimeError(f"Write failed at 0x{addr:08x}: {r!r}")
    dt = time.monotonic() - t0
    print(f"Flashed {len(data)} bytes over USB-C in {dt:.2f}s!")

    crc_reply = xfer(fd, f"C {len(data):x}", timeout=3.0)
    expected_str = f"CRC=0x{expected_crc:08x}"
    print(f"CRC check: device={crc_reply} expected={expected_str}")
    if crc_reply.lower() != expected_str.lower():
        raise RuntimeError("CRC mismatch! Not booting.")

    print("CRC MATCH! Booting application...")
    try:
        xfer(fd, "G", timeout=1.0)
    except OSError:
        pass
    os.close(fd)
    return 0


if __name__ == "__main__":
    sys.exit(main())

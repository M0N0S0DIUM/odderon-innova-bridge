#!/usr/bin/env python3
"""Unlock RDP Level 1 -> 0 (optional) and flash/verify STM32F427ZIT6 via Nucleo-G491RE SWD probe."""

from __future__ import annotations

import argparse
import glob
import os
import select
import struct
import sys
import termios
import time
from pathlib import Path


def find_stlink_vcp() -> str:
    for dev in sorted(glob.glob("/dev/ttyACM*")):
        vp = f"/sys/class/tty/{os.path.basename(dev)}/device/../idVendor"
        if os.path.exists(vp) and Path(vp).read_text().strip().lower() == "0483":
            return dev
    raise RuntimeError("Nucleo-G491RE STLINK-V3E VCP not found")


class SwdFlasher:
    def __init__(self, port: str) -> None:
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = attrs[1] = attrs[3] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        os.write(self.fd, b"\n")
        time.sleep(0.05)
        self._drain()

    def close(self) -> None:
        os.close(self.fd)

    def _drain(self) -> None:
        while select.select([self.fd], [], [], 0.0)[0]:
            os.read(self.fd, 4096)

    def cmd(self, s: str, timeout: float = 2.0) -> str:
        self._drain()
        os.write(self.fd, (s + "\n").encode("ascii"))
        buf = b""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if select.select([self.fd], [], [], 0.005)[0]:
                buf += os.read(self.fd, 4096)
                if b"END\r\n" in buf:
                    break
        return buf.decode("ascii", errors="replace")

    def identify(self) -> str:
        out = self.cmd("i")
        if "ack=1" not in out:
            raise RuntimeError(f"SWD target not responding:\n{out}")
        return out

    def read32(self, addr: int) -> int:
        out = self.cmd(f"r {addr:08x} 1")
        for line in out.splitlines():
            if ": " in line:
                return int(line.split(": ", 1)[1].strip(), 16)
        raise RuntimeError(f"read32(0x{addr:08x}) failed:\n{out}")

    def write32(self, addr: int, val: int) -> None:
        out = self.cmd(f"w {addr:08x} {val:08x}")
        if "ack=1" not in out:
            raise RuntimeError(f"write32(0x{addr:08x}, 0x{val:08x}) failed:\n{out}")

    def prog_word(self, addr: int, val: int) -> int:
        out = self.cmd(f"f {addr:08x} {val:08x}")
        if "ack=1" not in out:
            raise RuntimeError(f"prog_word(0x{addr:08x}) failed:\n{out}")
        for tok in out.split():
            if tok.startswith("sr=0x"):
                return int(tok[3:], 16)
        return 0

    def wait_flash_ready(self, timeout_s: float = 40.0) -> int:
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            sr = self.read32(0x40023C0C)
            if not (sr & (1 << 16)):
                return sr
            print(".", end="", flush=True)
            time.sleep(0.4)
        raise TimeoutError("Timed out waiting for FLASH_SR.BSY == 0")

    def halt_core(self) -> None:
        # DHCSR = DBGKEY | C_HALT | C_DEBUGEN
        self.write32(0xE000EDF0, 0xA05F0003)

    def reset_core(self) -> None:
        # AIRCR = VECTKEY | SYSRESETREQ
        try:
            self.write32(0xE000ED0C, 0x05FA0004)
        except Exception:
            pass

    def unlock_rdp1_to_0(self) -> None:
        optcr = self.read32(0x40023C14)
        rdp = (optcr >> 8) & 0xFF
        print(f"Current FLASH_OPTCR = 0x{optcr:08x} (RDP = 0x{rdp:02x})")
        if rdp == 0xAA:
            print("Already RDP Level 0 (0xAA) — no mass erase needed.")
            return
        if rdp == 0xCC:
            raise RuntimeError("Chip is RDP Level 2 (0xCC) — permanently locked.")

        print("Unlocking FLASH_OPTCR and initiating RDP 1 -> 0 mass erase (takes ~15-30s)...")
        self.halt_core()
        self.wait_flash_ready(5.0)
        # Unlock OPTCR
        self.write32(0x40023C08, 0x08192A3B)
        self.write32(0x40023C08, 0x4C5D6E7F)
        optcr_u = self.read32(0x40023C14)
        if optcr_u & 1:
            raise RuntimeError(f"OPTLOCK still set after OPTKEYR unlock (OPTCR=0x{optcr_u:08x})")
        # Set RDP = 0xAA and OPTSTRT = bit 1 (keep all other bits intact)
        new_optcr = (optcr_u & ~0x0000FF03) | 0x0000AA02
        print(f"Writing FLASH_OPTCR = 0x{new_optcr:08x} ", end="", flush=True)
        self.write32(0x40023C14, new_optcr)
        sr = self.wait_flash_ready(45.0)
        print(f" DONE! (FLASH_SR=0x{sr:08x})")
        # Lock OPTCR and reset target so new RDP=0xAA takes effect
        self.write32(0x40023C14, (new_optcr & ~0x2) | 0x1)
        self.reset_core()
        time.sleep(0.5)
        ident = self.identify()
        print("Post-unlock SWD identify:\n" + ident.strip())
        v0 = self.read32(0x08000000)
        if v0 != 0xFFFFFFFF:
            raise RuntimeError(f"Expected 0xFFFFFFFF at 0x08000000 after mass erase, got 0x{v0:08x}")
        print("Verified RDP Level 0 + erased flash (0x08000000 = 0xFFFFFFFF)!")

    def flash_binary(self, bin_path: Path) -> None:
        raw = bin_path.read_bytes()
        pad = (-len(raw)) % 4
        data = raw + b"\xff" * pad
        words = list(struct.unpack(f"<{len(data)//4}I", data))
        if len(data) > 16384:
            raise ValueError("Binary exceeds Sector 0 (16 KB); add Sector 1 erase if needed.")

        self.halt_core()
        self.wait_flash_ready(5.0)
        # Unlock FLASH_CR
        self.write32(0x40023C04, 0x45670123)
        self.write32(0x40023C04, 0xCDEF89AB)
        cr = self.read32(0x40023C10)
        if cr & (1 << 31):
            raise RuntimeError(f"FLASH_CR still locked (0x{cr:08x})")

        # Clear error flags
        self.write32(0x40023C0C, 0x000000F2)

        # Erase Sector 0 (16 KB @ 0x08000000): PSIZE=x32 (2<<8), SER=1 (1<<1), SNB=0, STRT=1 (1<<16)
        print("Erasing Sector 0 (16 KB @ 0x08000000)...", end="", flush=True)
        self.write32(0x40023C10, (2 << 8) | (1 << 1) | (1 << 16))
        sr = self.wait_flash_ready(10.0)
        print(f" OK (SR=0x{sr:08x})")

        # Enable 32-bit programming: PSIZE=x32 (2<<8) | PG (1<<0)
        self.write32(0x40023C10, (2 << 8) | 1)
        print(f"Programming {len(data)} bytes ({len(words)} words) to 0x08000000...")
        t0 = time.monotonic()
        for idx, w in enumerate(words):
            addr = 0x08000000 + idx * 4
            sr = self.prog_word(addr, w)
            if sr & 0xF2:
                raise RuntimeError(f"Flash error at 0x{addr:08x}: SR=0x{sr:08x}")
            if (idx + 1) % 256 == 0 or idx + 1 == len(words):
                print(f"  {idx + 1}/{len(words)} words ({(idx+1)*4} B)", flush=True)
        dt = time.monotonic() - t0
        # Lock FLASH_CR
        self.write32(0x40023C10, 1 << 31)
        print(f"Programmed in {dt:.1f}s. Verifying byte-for-byte...")

        # Readback verify in 64-word chunks
        mismatches = 0
        for start in range(0, len(words), 64):
            chunk_n = min(64, len(words) - start)
            out = self.cmd(f"r {0x08000000 + start*4:08x} {chunk_n:x}", timeout=3.0)
            got = [int(l.split(": ", 1)[1], 16) for l in out.splitlines() if ": " in l]
            if len(got) != chunk_n:
                raise RuntimeError(f"Verify short read at word {start}: got {len(got)}/{chunk_n}")
            for off, (exp, act) in enumerate(zip(words[start : start + chunk_n], got)):
                if exp != act:
                    print(f"  MISMATCH @ 0x{0x08000000 + (start+off)*4:08x}: exp=0x{exp:08x} got=0x{act:08x}")
                    mismatches += 1
        if mismatches:
            raise RuntimeError(f"Verification failed with {mismatches} mismatches!")
        print("VERIFIED 100% BIT-EXACT! Resetting target into Odderon CAN firmware...")
        self.reset_core()


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--unlock-rdp1", action="store_true", help="Unlock RDP 1 -> 0 (permanent mass erase)")
    ap.add_argument("--flash", type=Path, help="Binary file to flash at 0x08000000")
    args = ap.parse_args()

    port = find_stlink_vcp()
    fl = SwdFlasher(port)
    try:
        print(fl.identify().strip())
        if args.unlock_rdp1:
            fl.unlock_rdp1_to_0()
        if args.flash:
            fl.flash_binary(args.flash)
    finally:
        fl.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())

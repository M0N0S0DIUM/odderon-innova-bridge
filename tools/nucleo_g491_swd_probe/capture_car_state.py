#!/usr/bin/env python3
"""Strictly read-only STM32F427 peripheral snapshot & diff tool over Nucleo-G491RE SWD probe.

Captures RCC, GPIOA..GPIOI (MODER/OTYPER/OSPEEDR/PUPDR/IDR/ODR/AFRL/AFRH),
CAN1/CAN2, SPI1..SPI3, I2C1..I2C3, USART1..USART6 registers to JSON for PCB
pinout & U6 (CARMD 52-1001-L) interface mapping. Never writes or modifies flash.
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import select
import sys
import termios
import time
from pathlib import Path
from typing import Any


def find_stlink_vcp() -> str:
    """Locate the STLINK-V3E Virtual COM Port (/dev/ttyACM*)."""
    for dev in sorted(glob.glob("/dev/ttyACM*")):
        name = os.path.basename(dev)
        vid_path = f"/sys/class/tty/{name}/device/../idVendor"
        if os.path.exists(vid_path):
            if Path(vid_path).read_text().strip().lower() == "0483":
                return dev
    # Fallback to last /dev/ttyACM*
    acms = sorted(glob.glob("/dev/ttyACM*"))
    if not acms:
        raise RuntimeError("No /dev/ttyACM* serial device found (plug in Nucleo-G491RE)")
    return acms[-1]


class SwdProbeClient:
    def __init__(self, port: str) -> None:
        self.port = port
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = attrs[1] = attrs[3] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        self._drain()

    def close(self) -> None:
        os.close(self.fd)

    def _drain(self) -> None:
        while select.select([self.fd], [], [], 0.05)[0]:
            os.read(self.fd, 4096)

    def cmd(self, text: str, timeout: float = 2.0) -> str:
        self._drain()
        os.write(self.fd, (text + "\n").encode("ascii"))
        buf = b""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if select.select([self.fd], [], [], 0.05)[0]:
                buf += os.read(self.fd, 4096)
                if b"END\r\n" in buf or b"OK_PING\r\n" in buf:
                    break
        return buf.decode("ascii", errors="replace")

    def identify(self) -> str:
        return self.cmd("i", timeout=2.0)

    def read_words(self, addr: int, count: int) -> list[int]:
        txt = self.cmd(f"r {addr:08x} {count:x}", timeout=max(2.0, count * 0.03))
        out: list[int] = []
        for line in txt.splitlines():
            if ": " in line:
                out.append(int(line.split(": ", 1)[1].strip(), 16))
        return out


def decode_gpio_port(port: str, w: list[int]) -> dict[str, Any]:
    if len(w) < 10:
        return {}
    modes = {0: "IN", 1: "OUT", 2: "AF", 3: "ANA"}
    pupds = {0: "NONE", 1: "PU", 2: "PD", 3: "RES"}
    moder, otyper, ospeedr, pupdr, idr, odr, _, _, afrl, afrh = w[:10]
    pins: dict[str, Any] = {}
    for p in range(16):
        m = (moder >> (p * 2)) & 3
        af = ((afrl if p < 8 else afrh) >> ((p % 8) * 4)) & 0xF
        pins[f"P{port}{p}"] = {
            "mode": modes[m],
            "af": af if m == 2 else None,
            "otype": "OD" if ((otyper >> p) & 1) else "PP",
            "pupd": pupds[(pupdr >> (p * 2)) & 3],
            "idr": (idr >> p) & 1,
            "odr": (odr >> p) & 1,
        }
    return {
        "raw": {
            "MODER": f"0x{moder:08x}",
            "OTYPER": f"0x{otyper:08x}",
            "PUPDR": f"0x{pupdr:08x}",
            "IDR": f"0x{idr:08x}",
            "ODR": f"0x{odr:08x}",
            "AFRL": f"0x{afrl:08x}",
            "AFRH": f"0x{afrh:08x}",
        },
        "pins": pins,
    }


def capture_snapshot(probe: SwdProbeClient, label: str) -> dict[str, Any]:
    ident = probe.identify()
    if "ack=1" not in ident:
        raise RuntimeError(f"SWD target did not ACK:\n{ident}")

    snap: dict[str, Any] = {
        "label": label,
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "identify": ident.strip().splitlines(),
        "rcc": {},
        "gpio": {},
        "can1": {},
        "can2": {},
        "spi": {},
        "usart": {},
        "i2c": {},
    }

    rcc_w = probe.read_words(0x40023800, 18)  # CR..APB2ENR
    snap["rcc"] = {f"0x{0x40023800 + i*4:08x}": f"0x{v:08x}" for i, v in enumerate(rcc_w)}
    if len(rcc_w) >= 18:
        apb1, apb2 = rcc_w[16], rcc_w[17]
        apb1_bits = {
            14: "SPI2", 15: "SPI3", 17: "USART2", 18: "USART3",
            19: "UART4", 20: "UART5", 21: "I2C1", 22: "I2C2", 23: "I2C3",
            25: "CAN1", 26: "CAN2", 30: "UART7", 31: "UART8",
        }
        apb2_bits = {4: "USART1", 5: "USART6", 12: "SPI1", 13: "SPI4", 20: "SPI5", 21: "SPI6"}
        snap["rcc"]["apb1_enabled"] = [n for b, n in apb1_bits.items() if apb1 & (1 << b)]
        snap["rcc"]["apb2_enabled"] = [n for b, n in apb2_bits.items() if apb2 & (1 << b)]

    for idx, port in enumerate("ABCDEFGHI"):
        base = 0x40020000 + idx * 0x400
        snap["gpio"][port] = decode_gpio_port(port, probe.read_words(base, 10))

    # CAN1 (0x40006400) & CAN2 (0x40006800)
    for cname, cbase in [("can1", 0x40006400), ("can2", 0x40006800)]:
        cw = probe.read_words(cbase, 8)  # MCR, MSR, TSR, RF0R, RF1R, IER, ESR, BTR
        names = ["MCR", "MSR", "TSR", "RF0R", "RF1R", "IER", "ESR", "BTR"]
        snap[cname] = {k: f"0x{v:08x}" for k, v in zip(names, cw)}
        if len(cw) == 8:
            btr = cw[7]
            brp = (btr & 0x3FF) + 1
            ts1 = ((btr >> 16) & 0xF) + 1
            ts2 = ((btr >> 20) & 0x7) + 1
            sjw = ((btr >> 24) & 0x3) + 1
            tq = 1 + ts1 + ts2
            snap[cname]["decoded_btr"] = {
                "brp": brp, "ts1": ts1, "ts2": ts2, "sjw": sjw,
                "tq_total": tq,
                "bitrate_at_42MHz": round(42_000_000 / (brp * tq)) if brp * tq else 0,
                "silent": bool(btr & (1 << 31)),
                "loopback": bool(btr & (1 << 30)),
            }

    # CAN1 filter config (0x40006600)
    fw = probe.read_words(0x40006600, 8)
    snap["can1"]["filters_cfg"] = [f"0x{v:08x}" for v in fw]

    # SPI1..SPI3
    for sname, sbase in [("SPI1", 0x40013000), ("SPI2", 0x40003800), ("SPI3", 0x40003C00)]:
        sw = probe.read_words(sbase, 4)
        snap["spi"][sname] = {k: f"0x{v:08x}" for k, v in zip(["CR1", "CR2", "SR", "DR"], sw)}

    # USART1..6
    for uname, ubase, pclk in [
        ("USART1", 0x40011000, 84_000_000),
        ("USART2", 0x40004400, 42_000_000),
        ("USART3", 0x40004800, 42_000_000),
        ("UART4",  0x40004C00, 42_000_000),
        ("UART5",  0x40005000, 42_000_000),
        ("USART6", 0x40011400, 84_000_000),
    ]:
        uw = probe.read_words(ubase, 6)
        if len(uw) >= 5:
            brr = uw[2] & 0xFFFF
            snap["usart"][uname] = {
                "SR": f"0x{uw[0]:08x}",
                "BRR": f"0x{brr:04x}",
                "CR1": f"0x{uw[3]:08x}",
                "CR2": f"0x{uw[4]:08x}",
                "approx_baud": round(pclk / brr) if brr else 0,
            }

    # I2C1..3
    for iname, ibase in [("I2C1", 0x40005400), ("I2C2", 0x40005800), ("I2C3", 0x40005C00)]:
        iw = probe.read_words(ibase, 3)
        snap["i2c"][iname] = {k: f"0x{v:08x}" for k, v in zip(["CR1", "CR2", "OAR1"], iw)}

    return snap


def diff_snapshots(base: dict[str, Any], cur: dict[str, Any]) -> None:
    print("\n=== DIFF vs BASELINE ===")
    print("CAN1:", base.get("can1", {}).get("MCR"), "->", cur.get("can1", {}).get("MCR"),
          "| BTR:", base.get("can1", {}).get("BTR"), "->", cur.get("can1", {}).get("BTR"),
          cur.get("can1", {}).get("decoded_btr"))
    print("CAN2:", base.get("can2", {}).get("MCR"), "->", cur.get("can2", {}).get("MCR"),
          "| BTR:", base.get("can2", {}).get("BTR"), "->", cur.get("can2", {}).get("BTR"))
    print("APB1 enabled:", base.get("rcc", {}).get("apb1_enabled"), "->", cur.get("rcc", {}).get("apb1_enabled"))
    print("APB2 enabled:", base.get("rcc", {}).get("apb2_enabled"), "->", cur.get("rcc", {}).get("apb2_enabled"))

    print("\n--- GPIO Mode / AF / ODR Changes ---")
    for port in "ABCDEFGHI":
        bp = base.get("gpio", {}).get(port, {}).get("pins", {})
        cp = cur.get("gpio", {}).get(port, {}).get("pins", {})
        for pin_name, cv in cp.items():
            bv = bp.get(pin_name, {})
            if (bv.get("mode"), bv.get("af"), bv.get("odr")) != (cv.get("mode"), cv.get("af"), cv.get("odr")):
                print(
                    f"  {pin_name}: {bv.get('mode')}(AF={bv.get('af')},ODR={bv.get('odr')}) -> "
                    f"{cv.get('mode')}(AF={cv.get('af')},ODR={cv.get('odr')},IDR={cv.get('idr')})"
                )


def main() -> int:
    ap = argparse.ArgumentParser(description="Capture STM32F427 peripheral snapshot over Nucleo SWD probe.")
    ap.add_argument("--port", help="Serial port (auto-detects STLINK-V3E VCP if omitted)")
    ap.add_argument("--label", default="snapshot", help="Snapshot label")
    ap.add_argument("--out", required=True, help="Output JSON path")
    ap.add_argument("--diff-against", help="Optional baseline JSON snapshot to diff against")
    args = ap.parse_args()

    port = args.port or find_stlink_vcp()
    print(f"Using SWD probe on {port}...")
    probe = SwdProbeClient(port)
    try:
        snap = capture_snapshot(probe, args.label)
    finally:
        probe.close()

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(snap, indent=2) + "\n", encoding="utf-8")
    print(f"Saved snapshot -> {out_path}")
    print("APB1 enabled:", snap["rcc"].get("apb1_enabled"))
    print("APB2 enabled:", snap["rcc"].get("apb2_enabled"))
    print("CAN1:", snap["can1"].get("MCR"), snap["can1"].get("MSR"), snap["can1"].get("BTR"), snap["can1"].get("decoded_btr"))
    print("CAN2:", snap["can2"].get("MCR"), snap["can2"].get("MSR"), snap["can2"].get("BTR"))
    print("SPI1:", snap["spi"].get("SPI1"))
    for port_ch in "ABCDEFGHI":
        afs = [
            f"{k}=AF{v['af']}"
            for k, v in snap["gpio"].get(port_ch, {}).get("pins", {}).items()
            if v["mode"] == "AF"
        ]
        if afs:
            print(f"GPIO{port_ch} AF:", ", ".join(afs))

    if args.diff_against and Path(args.diff_against).exists():
        base = json.loads(Path(args.diff_against).read_text(encoding="utf-8"))
        diff_snapshots(base, snap)
    return 0


if __name__ == "__main__":
    sys.exit(main())

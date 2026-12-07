"""Host-side strictly read-only SLCAN / OBD-II client for Odderon 5310 CAN Bridge (1209:0d53)."""

from __future__ import annotations

import glob
import json
import os
import select
import termios
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .vci_protocol import decode_mode01_value

ODDERON_5310_VID = "1209"
ODDERON_5310_PID = "0d53"


@dataclass(frozen=True)
class CanFrame:
    can_id: int
    extended: bool
    data: bytes
    timestamp: float

    def to_dict(self) -> dict[str, Any]:
        return {
            "t": round(self.timestamp, 4),
            "id": f"0x{self.can_id:08x}" if self.extended else f"0x{self.can_id:03x}",
            "extended": self.extended,
            "dlc": len(self.data),
            "data_hex": self.data.hex(),
        }


def find_odderon_5310_port() -> str:
    for dev in sorted(glob.glob("/dev/ttyACM*")):
        base = f"/sys/class/tty/{os.path.basename(dev)}/device/.."
        vp, pp = f"{base}/idVendor", f"{base}/idProduct"
        if os.path.exists(vp) and os.path.exists(pp):
            if (
                Path(vp).read_text().strip().lower() == ODDERON_5310_VID
                and Path(pp).read_text().strip().lower() == ODDERON_5310_PID
            ):
                return dev
    raise RuntimeError("Odderon 5310 CAN Bridge (1209:0d53) not found on /dev/ttyACM*")


def parse_slcan_frame(line: str, now: float | None = None) -> CanFrame | None:
    """Parse a Lawicel SLCAN 't' (11-bit) or 'T' (29-bit) frame."""
    s = line.strip()
    if not s or s[0] not in ("t", "T"):
        return None
    ext = s[0] == "T"
    id_len = 8 if ext else 3
    if len(s) < 1 + id_len + 1:
        return None
    try:
        can_id = int(s[1 : 1 + id_len], 16)
        dlc = int(s[1 + id_len], 16)
        if dlc < 0 or dlc > 8 or len(s) < 2 + id_len + dlc * 2:
            return None
        data = bytes.fromhex(s[2 + id_len : 2 + id_len + dlc * 2])
    except ValueError:
        return None
    return CanFrame(can_id=can_id, extended=ext, data=data, timestamp=now if now is not None else time.time())


def encode_mode01_slcan_request(pid: int, extended_29bit: bool = True) -> str:
    """Encode a strictly read-only SAE J1979 Mode 01 request frame."""
    payload = bytes([0x02, 0x01, pid & 0xFF, 0x55, 0x55, 0x55, 0x55, 0x55])
    if extended_29bit:
        return f"T18DB33F18{payload.hex().upper()}"
    return f"t7DF8{payload.hex().upper()}"


def parse_mode01_can_reply(frame: CanFrame, expected_pid: int | None = None) -> dict[str, Any] | None:
    """Decode a single-frame ISO-TP Mode 01 reply (0x7E8..0x7EF or 29-bit 0x18DAF1xx)."""
    is_obd_reply = (not frame.extended and 0x7E8 <= frame.can_id <= 0x7EF) or (
        frame.extended and (frame.can_id & 0xFFFF0000) == 0x18DA0000
    )
    if not is_obd_reply or len(frame.data) < 4:
        return None
    pci = frame.data[0]
    if pci < 3 or pci > 7:
        return None
    if frame.data[1] != 0x41:  # Positive response to Mode 01
        return None
    pid = frame.data[2]
    if expected_pid is not None and pid != (expected_pid & 0xFF):
        return None
    val_len = pci - 2
    raw = frame.data[3 : 3 + val_len]
    decoded = decode_mode01_value(pid, raw)
    decoded["ecu_id"] = f"0x{frame.can_id:08x}" if frame.extended else f"0x{frame.can_id:03x}"
    return decoded


class OdderonSlcanClient:
    def __init__(self, port: str | None = None) -> None:
        self.port = port or find_odderon_5310_port()
        self.fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = attrs[1] = attrs[3] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        self._buf = bytearray()
        self._drain()

    def __enter__(self) -> "OdderonSlcanClient":
        return self

    def __exit__(self, *exc: Any) -> None:
        try:
            self.send_cmd("C", timeout=0.3)
        except Exception:
            pass
        os.close(self.fd)

    def _drain(self) -> None:
        while select.select([self.fd], [], [], 0.02)[0]:
            os.read(self.fd, 4096)
        self._buf.clear()

    def send_cmd(self, cmd: str, timeout: float = 1.0) -> str:
        self._drain()
        os.write(self.fd, (cmd + "\r").encode("ascii"))
        out = bytearray()
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if select.select([self.fd], [], [], 0.05)[0]:
                out.extend(os.read(self.fd, 4096))
                if b"\n" in out or b"\r" in out or b"\x07" in out:
                    break
        return out.decode("ascii", errors="replace").strip()

    def read_lines(self, duration_s: float) -> list[str]:
        lines: list[str] = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < duration_s:
            rem = max(0.01, min(0.1, duration_s - (time.monotonic() - t0)))
            if select.select([self.fd], [], [], rem)[0]:
                self._buf.extend(os.read(self.fd, 4096))
                while True:
                    idx = -1
                    for sep in (b"\r", b"\n"):
                        pos = self._buf.find(sep)
                        if pos >= 0 and (idx < 0 or pos < idx):
                            idx = pos
                    if idx < 0:
                        break
                    raw_line = bytes(self._buf[:idx]).decode("ascii", errors="replace").strip()
                    del self._buf[: idx + 1]
                    if raw_line:
                        lines.append(raw_line)
        return lines


def query_can_status(port: str | None = None) -> dict[str, Any]:
    with OdderonSlcanClient(port) as c:
        status_raw = c.send_cmd("?")
        phy_raw = c.send_cmd("D")
        lb_raw = c.send_cmd("B")
        return {
            "port": c.port,
            "status": json.loads(status_raw) if status_raw.startswith("{") else status_raw,
            "u6_phy": json.loads(phy_raw) if phy_raw.startswith("{") else phy_raw,
            "loopback": json.loads(lb_raw) if lb_raw.startswith("{") else lb_raw,
        }


def sniff_can_listen_only(
    duration_s: float = 5.0,
    bitrate: int = 500000,
    port: str | None = None,
) -> dict[str, Any]:
    """Passively sniff raw CAN frames in hardware Listen-Only mode (SILM=1)."""
    with OdderonSlcanClient(port) as c:
        c.send_cmd("C")
        c.send_cmd("S5" if bitrate == 250000 else "S6")
        if "\x07" in c.send_cmd("L"):
            raise RuntimeError("Failed to open CAN1 in Listen-Only mode (is 12V OBD-II power ON?)")
        t0 = time.time()
        raw_lines = c.read_lines(duration_s)
        frames = [f for l in raw_lines if (f := parse_slcan_frame(l, now=time.time() - t0)) is not None]
        unique_ids = sorted({f.to_dict()["id"] for f in frames})
        return {
            "port": c.port,
            "mode": "listen_only",
            "bitrate": bitrate,
            "duration_s": duration_s,
            "frame_count": len(frames),
            "unique_ids": unique_ids,
            "frames": [f.to_dict() for f in frames[:200]],
        }


def poll_obd_mode01(
    pids: list[int],
    bitrate: int = 500000,
    extended_29bit: bool = True,
    port: str | None = None,
) -> dict[str, Any]:
    """Poll strictly read-only SAE J1979 Mode 01 PIDs over CAN1."""
    results: dict[str, Any] = {}
    with OdderonSlcanClient(port) as c:
        c.send_cmd("C")
        c.send_cmd("S5" if bitrate == 250000 else "S6")
        if "\x07" in c.send_cmd("O"):
            raise RuntimeError("Failed to open CAN1 in Read-Only OBD mode (is 12V OBD-II power ON?)")
        for pid in pids:
            req = encode_mode01_slcan_request(pid, extended_29bit=extended_29bit)
            c._drain()
            os.write(c.fd, (req + "\r").encode("ascii"))
            lines = c.read_lines(0.25)
            replies = []
            for line in lines:
                fr = parse_slcan_frame(line)
                if fr is not None:
                    dec = parse_mode01_can_reply(fr, expected_pid=pid)
                    if dec is not None:
                        replies.append(dec)
            results[f"0x{pid:02x}"] = replies
        return {
            "port": c.port,
            "mode": "obd_readonly",
            "bitrate": bitrate,
            "extended_29bit": extended_29bit,
            "readings": results,
        }

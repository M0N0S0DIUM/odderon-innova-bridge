"""Raw packet JSONL logging, offline replay, and Android btsnoop_hci.log ATT extractor."""

from __future__ import annotations

import json
import struct
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterator

from .catalog import BLE_NOTIFY_HANDLE, BLE_WRITE_HANDLE
from .hid_protocol import (
    is_customer_id_report,
    is_system_info_report,
    parse_customer_id,
    parse_system_info,
)


@dataclass(frozen=True)
class PacketEvent:
    ts_epoch_ms: int
    transport: str  # "usb_hid" | "ble_gatt"
    direction: str  # "tx" | "rx"
    channel: str    # e.g. "feature:0x02" or "att:0x0029"
    payload_hex: str
    note: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "ts_epoch_ms": self.ts_epoch_ms,
            "transport": self.transport,
            "direction": self.direction,
            "channel": self.channel,
            "payload_hex": self.payload_hex,
            "note": self.note,
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> "PacketEvent":
        return cls(
            ts_epoch_ms=int(d["ts_epoch_ms"]),
            transport=str(d["transport"]),
            direction=str(d["direction"]),
            channel=str(d["channel"]),
            payload_hex=str(d["payload_hex"]),
            note=str(d.get("note", "")),
        )


class PacketLogger:
    def __init__(self, path: str | Path | None) -> None:
        self.path = Path(path) if path else None
        if self.path:
            self.path.parent.mkdir(parents=True, exist_ok=True)

    def log(self, transport: str, direction: str, channel: str, payload: bytes, note: str = "") -> PacketEvent:
        evt = PacketEvent(
            ts_epoch_ms=int(time.time() * 1000),
            transport=transport,
            direction=direction,
            channel=channel,
            payload_hex=payload.hex(),
            note=note,
        )
        if self.path:
            with self.path.open("a", encoding="utf-8") as f:
                f.write(json.dumps(evt.to_dict()) + "\n")
        return evt


def load_capture_jsonl(path: str | Path) -> list[PacketEvent]:
    events: list[PacketEvent] = []
    with Path(path).open("r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            events.append(PacketEvent.from_dict(json.loads(line)))
    return events


def decode_captured_event(event: PacketEvent) -> dict[str, Any]:
    """Decode known verified frames offline without assuming unverified commands."""
    raw = bytes.fromhex(event.payload_hex)
    decoded: dict[str, Any] = {
        "ts_epoch_ms": event.ts_epoch_ms,
        "transport": event.transport,
        "direction": event.direction,
        "channel": event.channel,
        "length": len(raw),
        "decoded": None,
    }
    if event.transport == "usb_hid" and event.direction == "rx":
        if is_customer_id_report(raw):
            decoded["decoded"] = {"type": "customer_id", "customer_id": parse_customer_id(raw)}
        elif is_system_info_report(raw):
            decoded["decoded"] = {"type": "system_info", **parse_system_info(raw).to_dict()}
    elif event.transport == "ble_gatt":
        decoded["decoded"] = {
            "type": "ble_raw_frame",
            "ascii_preview": "".join(chr(b) if 32 <= b < 127 else "." for b in raw[:64]),
        }
    return decoded


# RFC 1761 / Android btsnoop_hci.log ATT extractor for BLE GATT handle correlation
_BTSNOOP_MAGIC = b"btsnoop\x00"
_BTSNOOP_EPOCH_DELTA_US = 0x00DCDBB30F2F8000  # 0000-01-01 to 1970-01-01 in microseconds


def iter_btsnoop_att_events(
    path: str | Path,
    handles: set[int] | None = None,
) -> Iterator[PacketEvent]:
    """Extract BLE ATT Write Request/Command (0x12/0x52) & Handle Value Notify (0x1B) frames."""
    target_handles = handles if handles is not None else {BLE_NOTIFY_HANDLE, BLE_WRITE_HANDLE}
    data = Path(path).read_bytes()
    if len(data) < 16 or data[:8] != _BTSNOOP_MAGIC:
        raise ValueError("Not a valid btsnoop file (missing 'btsnoop\\0' header)")
    version, datalink = struct.unpack(">II", data[8:16])
    if version != 1:
        raise ValueError(f"Unsupported btsnoop version: {version}")
    if datalink not in (1001, 1002):
        raise ValueError(f"Unsupported btsnoop datalink type: {datalink} (expected HCI H1/H4)")

    offset = 16
    while offset + 24 <= len(data):
        orig_len, incl_len, flags, _drops, ts_us = struct.unpack(">IIIIQ", data[offset : offset + 24])
        offset += 24
        pkt = data[offset : offset + incl_len]
        offset += incl_len
        if len(pkt) < 10:
            continue

        # H4 (datalink 1002): first byte is HCI packet type; 0x02 = ACL Data
        idx = 0
        if datalink == 1002:
            if pkt[0] != 0x02:
                continue
            idx = 1

        if idx + 8 > len(pkt):
            continue
        _acl_hdr, acl_len = struct.unpack_from("<HH", pkt, idx)
        idx += 4
        if idx + 4 > len(pkt):
            continue
        l2cap_len, cid = struct.unpack_from("<HH", pkt, idx)
        idx += 4
        if cid != 0x0004:  # ATT fixed channel
            continue
        att = pkt[idx : idx + l2cap_len]
        if len(att) < 3:
            continue
        opcode = att[0]
        if opcode not in (0x12, 0x52, 0x1B, 0x1D):  # Write Req/Cmd, Notify, Indicate
            continue
        handle = struct.unpack_from("<H", att, 1)[0]
        if target_handles and handle not in target_handles:
            continue
        payload = att[3:]
        direction = "rx" if (flags & 0x01) else "tx"
        unix_ms = max(0, (ts_us - _BTSNOOP_EPOCH_DELTA_US) // 1000)
        op_name = {0x12: "write_req", 0x52: "write_cmd", 0x1B: "notify", 0x1D: "indicate"}[opcode]
        yield PacketEvent(
            ts_epoch_ms=unix_ms,
            transport="ble_gatt",
            direction=direction,
            channel=f"att:0x{handle:04x}",
            payload_hex=payload.hex(),
            note=f"btsnoop:{op_name} orig_len={orig_len}",
        )

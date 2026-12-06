"""Offline tests for JSONL packet capture/replay and Android btsnoop ATT frame extraction."""

from __future__ import annotations

import struct
from pathlib import Path

from odderon_innova_bridge.capture import (
    PacketLogger,
    decode_captured_event,
    iter_btsnoop_att_events,
    load_capture_jsonl,
)


def test_jsonl_capture_and_offline_replay(tmp_path: Path) -> None:
    log_path = tmp_path / "capture.jsonl"
    logger = PacketLogger(log_path)

    sys_buf = bytearray(528)
    sys_buf[0] = 0x02
    sys_buf[6:22] = bytes.fromhex("443322116655887799aabbccddeeff00")
    sys_buf[58:66] = b"25.03.01"
    sys_buf[74:82] = b"02.00.01"
    sys_buf[90:98] = b"25.01.00"

    logger.log("usb_hid", "rx", "feature:0x02", bytes(sys_buf), "ReadSystemInfo")
    logger.log("ble_gatt", "rx", "att:0x0029", b"\xaa\x55OK", "notify")

    events = load_capture_jsonl(log_path)
    assert len(events) == 2

    d0 = decode_captured_event(events[0])
    assert d0["decoded"]["type"] == "system_info"
    assert d0["decoded"]["firmware_version"] == "25.03.01"

    d1 = decode_captured_event(events[1])
    assert d1["decoded"]["type"] == "ble_raw_frame"
    assert d1["decoded"]["ascii_preview"] == ".UOK"


def test_parse_btsnoop_extracts_ffe4_and_ffe9_att_frames(tmp_path: Path) -> None:
    btsnoop_file = tmp_path / "btsnoop_hci.log"
    # Build minimal valid H4 btsnoop with 1 ATT Write (0x002c) and 1 ATT Notify (0x0029)
    header = b"btsnoop\x00" + struct.pack(">II", 1, 1002)

    def make_h4_att(flags: int, opcode: int, handle: int, payload: bytes) -> bytes:
        att = bytes([opcode]) + struct.pack("<H", handle) + payload
        l2cap = struct.pack("<HH", len(att), 0x0004) + att
        acl = b"\x02" + struct.pack("<HH", 0x0040, len(l2cap)) + l2cap
        ts_us = 0x00DCDBB30F2F8000 + 1_765_000_000_000_000
        rec = struct.pack(">IIIIQ", len(acl), len(acl), flags, 0, ts_us)
        return rec + acl

    raw = (
        header
        + make_h4_att(0x00, 0x12, 0x002C, b"\x01\x02\x03")  # TX write to 0xFFE9
        + make_h4_att(0x01, 0x1B, 0x0029, b"\x04\x05\x06\x07")  # RX notify from 0xFFE4
        + make_h4_att(0x01, 0x1B, 0x0099, b"\xff")  # Ignored handle
    )
    btsnoop_file.write_bytes(raw)

    events = list(iter_btsnoop_att_events(btsnoop_file))
    assert len(events) == 2
    assert events[0].direction == "tx"
    assert events[0].channel == "att:0x002c"
    assert events[0].payload_hex == "010203"
    assert events[1].direction == "rx"
    assert events[1].channel == "att:0x0029"
    assert events[1].payload_hex == "04050607"

"""Offline unit tests for verified Innova 5310 USB HID descriptors and ReadSystemInfo/CustomerId framing."""

from __future__ import annotations

import struct
from pathlib import Path

from odderon_innova_bridge.hid_protocol import (
    CMD_READ_CUSTOMER_ID,
    CMD_READ_SYSTEM_INFO,
    CUSTOMER_ID_SUBMARKER,
    REPORT_ID_FEATURE_15,
    REPORT_ID_FEATURE_527,
    build_read_customer_id_request,
    build_read_system_info_request,
    decode_hid_report_descriptor,
    is_customer_id_report,
    is_system_info_report,
    parse_customer_id,
    parse_dotnet_guid,
    parse_system_info,
)

EVIDENCE_DIR = Path(__file__).resolve().parents[1] / "evidence"


def test_decode_captured_85b_hid_report_descriptor() -> None:
    raw = bytes.fromhex((EVIDENCE_DIR / "hid_report_descriptor_85b.hex").read_text().strip())
    assert len(raw) == 85
    specs = decode_hid_report_descriptor(raw)
    assert [(s.report_id, s.kind, s.payload_bytes) for s in specs] == [
        (0x21, "output", 7),
        (0x01, "feature", 2063),
        (0x02, "feature", 527),
        (0x03, "feature", 63),
        (0x04, "feature", 15),
    ]


def test_build_read_only_requests() -> None:
    sys_req = build_read_system_info_request()
    assert len(sys_req) == 16
    assert sys_req[0] == REPORT_ID_FEATURE_15
    assert sys_req[4] == CMD_READ_SYSTEM_INFO

    cid_req = build_read_customer_id_request()
    assert len(cid_req) == 16
    assert cid_req[0] == REPORT_ID_FEATURE_527
    assert cid_req[4] == CMD_READ_CUSTOMER_ID
    assert cid_req[9] == CUSTOMER_ID_SUBMARKER


def test_parse_system_info_and_dotnet_guid() -> None:
    buf = bytearray(528)
    buf[0] = 0x02
    # .NET mixed-endian GUID: 11223344-5566-7788-99aa-bbccddeeff00
    buf[6:22] = bytes.fromhex("443322116655887799aabbccddeeff00")
    buf[58:66] = b"24.01.05"
    buf[74:82] = b"01.02.03"
    buf[90:98] = b"24.06.00"

    assert is_system_info_report(bytes(buf))
    assert not is_customer_id_report(bytes(buf))
    info = parse_system_info(bytes(buf), customer_id=42)
    assert info.guid == "11223344-5566-7788-99aa-bbccddeeff00"
    assert info.firmware_version == "24.01.05"
    assert info.bootloader_version == "01.02.03"
    assert info.database_version == "24.06.00"
    assert info.customer_id == 42


def test_zero_guid_and_customer_id_report_filtering() -> None:
    assert parse_dotnet_guid(bytes(30)) is None

    cid = bytearray(528)
    cid[0] = 0x02
    cid[4] = CMD_READ_CUSTOMER_ID
    cid[9] = CUSTOMER_ID_SUBMARKER
    struct.pack_into("<h", cid, 16, 1024)

    assert is_customer_id_report(bytes(cid))
    assert not is_system_info_report(bytes(cid))
    assert parse_customer_id(bytes(cid)) == 1024

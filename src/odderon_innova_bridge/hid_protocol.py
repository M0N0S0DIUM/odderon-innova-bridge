"""Verified read-only USB HID framing & parsers for Innova 5310 (1720:03E0).

Strictly read-only commands are implemented here:
- ReadSystemInfo (0x04): queries tool GUID, firmware, bootloader, and database versions.
- ReadCustomerId (0x63 / 0xFD): queries 16-bit customer ID.

Write/flash/reset/mass-storage commands are intentionally NOT implemented.
"""

from __future__ import annotations

import re
import struct
from dataclasses import dataclass

# Verified HID Report IDs from 85-byte sysfs report_descriptor on 1720:03e0
REPORT_ID_FEATURE_2063 = 0x01  # 2063-byte feature payload (2064 with report ID)
REPORT_ID_FEATURE_527 = 0x02   # 527-byte feature payload (528 = 0x210 with report ID)
REPORT_ID_FEATURE_63 = 0x03    # 63-byte feature payload (64 with report ID)
REPORT_ID_FEATURE_15 = 0x04    # 15-byte feature payload (16 with report ID)
REPORT_ID_OUTPUT_7 = 0x21      # 7-byte output payload

# Verified read-only USB HID command bytes (placed at offset 4 of 16-byte feature request)
CMD_READ_SYSTEM_INFO = 0x04
CMD_READ_CUSTOMER_ID = 0x63
CUSTOMER_ID_SUBMARKER = 0xFD

SYSTEM_INFO_READ_LEN = 0x210  # 528 bytes (Report ID 0x02 + 527 payload bytes)
MIN_SYSTEM_INFO_LEN = 98
_VERSION_RE = re.compile(r"^\d+\.\d+\.\d+$")


@dataclass(frozen=True)
class HidReportSpec:
    report_id: int
    kind: str  # "input", "output", "feature"
    payload_bytes: int


@dataclass(frozen=True)
class SystemInfo:
    guid: str | None
    firmware_version: str
    bootloader_version: str
    database_version: str
    customer_id: int | None = None

    def to_dict(self) -> dict[str, object]:
        return {
            "guid": self.guid,
            "firmware_version": self.firmware_version,
            "bootloader_version": self.bootloader_version,
            "database_version": self.database_version,
            "customer_id": self.customer_id,
        }


def build_read_system_info_request() -> bytes:
    """Build verified 16-byte HID Feature Report for ReadSystemInfo (Report ID 0x04, cmd 0x04)."""
    buf = bytearray(16)
    buf[0] = REPORT_ID_FEATURE_15
    buf[4] = CMD_READ_SYSTEM_INFO
    return bytes(buf)


def build_read_customer_id_request() -> bytes:
    """Build verified 16-byte HID Feature Report for ReadCustomerId (Report ID 0x02, cmd 0x63)."""
    buf = bytearray(16)
    buf[0] = REPORT_ID_FEATURE_527
    buf[4] = CMD_READ_CUSTOMER_ID
    buf[8] = 0x00
    buf[9] = CUSTOMER_ID_SUBMARKER
    return bytes(buf)


def is_customer_id_report(buf: bytes) -> bool:
    return len(buf) > 9 and buf[4] == CMD_READ_CUSTOMER_ID and buf[9] == CUSTOMER_ID_SUBMARKER


def is_system_info_report(buf: bytes) -> bool:
    return len(buf) >= MIN_SYSTEM_INFO_LEN and not is_customer_id_report(buf)


def parse_dotnet_guid(buf: bytes) -> str | None:
    """Decode .NET mixed-endian 16-byte GUID at offset 6..22 of a SystemInfo feature reply."""
    if len(buf) < 22:
        return None
    raw = buf[6:22]
    if all(b == 0 for b in raw):
        return None
    d1, d2, d3 = struct.unpack("<IHH", raw[:8])
    d4 = raw[8:10].hex()
    d5 = raw[10:16].hex()
    return f"{d1:08x}-{d2:04x}-{d3:04x}-{d4}-{d5}"


def parse_fw_versions(buf: bytes) -> tuple[str, str, str]:
    """Decode (firmware, bootloader, database) ASCII version triplets at offsets 58, 74, 90."""
    out: list[str] = []
    for base in (57, 73, 89):
        raw = buf[base + 1 : base + 9]
        if len(raw) < 8 or all(b == 0 for b in raw):
            out.append("00.00.00")
            continue
        text = raw.decode("ascii", errors="ignore").strip("\x00 ")
        out.append(text if _VERSION_RE.match(text) else "00.00.00")
    return out[0], out[1], out[2]


def parse_system_info(buf: bytes, customer_id: int | None = None) -> SystemInfo:
    if not is_system_info_report(buf):
        raise ValueError(f"Buffer ({len(buf)} bytes) is not a valid SystemInfo report")
    fw, bl, db = parse_fw_versions(buf)
    return SystemInfo(
        guid=parse_dotnet_guid(buf),
        firmware_version=fw,
        bootloader_version=bl,
        database_version=db,
        customer_id=customer_id,
    )


def parse_customer_id(buf: bytes) -> int | None:
    if not is_customer_id_report(buf) or len(buf) < 18:
        return None
    return struct.unpack_from("<h", buf, 16)[0]


def decode_hid_report_descriptor(desc: bytes) -> list[HidReportSpec]:
    """Decode standard short-item USB HID Report Descriptor into (report_id, kind, payload_bytes)."""
    specs: list[HidReportSpec] = []
    i = 0
    report_id = 0
    report_size = 0
    report_count = 0
    while i < len(desc):
        prefix = desc[i]
        i += 1
        if prefix == 0xFE:  # Long item
            if i + 1 >= len(desc):
                break
            data_len = desc[i]
            i += 2 + data_len
            continue
        size_code = prefix & 0x03
        size = 4 if size_code == 3 else size_code
        item_type = (prefix >> 2) & 0x03
        tag = (prefix >> 4) & 0x0F
        val = int.from_bytes(desc[i : i + size], "little") if size else 0
        i += size

        if item_type == 1:  # Global
            if tag == 7:  # Report Size
                report_size = val
            elif tag == 8:  # Report ID
                report_id = val
            elif tag == 9:  # Report Count
                report_count = val
        elif item_type == 0:  # Main
            if tag in (8, 9, 11):  # Input, Output, Feature
                kind = {8: "input", 9: "output", 11: "feature"}[tag]
                specs.append(
                    HidReportSpec(
                        report_id=report_id,
                        kind=kind,
                        payload_bytes=(report_size * report_count) // 8,
                    )
                )
    return specs

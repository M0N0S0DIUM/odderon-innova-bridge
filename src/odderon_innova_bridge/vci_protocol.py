"""Verified Innova BLE VCI binary protocol (0xAD request / 0xDA data / 0xDD status).

Protocol framing, checksums, command IDs, error codes, and Mode 01 live PID streaming
payloads are verified directly from Innova's RepairSolutions2 SDK (com.innova.sdk_core).

STRICTLY READ-ONLY: destructive commands (DTC erase, firmware flash, bootloader jump,
reboot, factory reset, GUID write, actuator/service resets) are intentionally omitted.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
from typing import Any

REQUEST_HEADER = 0xAD  # 173
DATA_HEADER = 0xDA     # 218
STATUS_HEADER = 0xDD   # 221

NOTIFY_RESPONSE_ID = 0xC1       # 193
BUSY_RESPONSE_ID = 0xC3         # 195
TOOL_STATUS_RESPONSE_ID = 0xC6  # 198


class VciReadOnlyCommand(IntEnum):
    """Strictly read-only subset of Innova VciCommandEnum."""
    GET_VEHICLE_DATA = 0x01
    GET_FREEZE_FRAME_DATA = 0x03
    GET_RAW_SID5 = 0x04
    GET_RAW_SID6 = 0x05
    GET_ODOMETER_2019_RULE = 0x07
    GET_DTCS = 0x3F
    GET_VIN = 0x40
    GET_SUPPORTED_PIDS = 0x41
    REGISTER_PIDS = 0x42
    UNREGISTER_PIDS = 0x43
    POLL = 0x44
    READ_REGISTERED_PIDS = 0x45
    STREAM = 0x46
    START_VEHICLE_DISCOVERY = 0x48
    GET_IM_READINESS = 0x4B
    GET_OEM_SUPPORTED_PIDS = 0x61
    GET_OEM_PID_DATA = 0x62
    GET_OEM_BUFFER = 0x70
    GET_OEM_DTC = 0x71
    GET_VEHICLE_V5_DATA = 0x80
    GET_STORED_VEHICLES = 0x81
    REGISTER_NOTIFICATION_QFREE = 0xCE
    GET_TOOL_SETTINGS = 0xE1
    GET_GUID = 0xE5
    GET_USB_PRODUCT_ID = 0xE7


HHT_NOTIFY_FLAG_VEHICLE_DATA = 0x00000100

HHT_EVENT_SUB_IDS: dict[int, str] = {
    1: "vinProfile",
    2: "guidAndVin",
    4: "obd2LiveDataPidSupported",
    5: "obd2LiveDataPidValue",
    11: "odb2MonitorAndSupportedPid",
    12: "obd2ReadableFreezeFrame",
    13: "obd2Dtcs",
    15: "obd2VehicleInfo",
    16: "obd2RecordedLiveData",
    20: "obd2ExtraData",
    51: "oemModuleBuffer",
    112: "obd2FreezeFrameRaw",
    1004: "oemLiveDataPidValue",
    1005: "oemLiveDataPidSupported",
    5063: "readableVinProfile",
    5064: "readableFreezeFrame",
    5065: "readableObd2LiveData",
    5068: "readableBatteryVoltage",
}


class VciStatusMarker(IntEnum):
    ACK = 0xC1
    NACK = 0xC2
    MULTI_FRAME_ACK = 0xC4
    REQUEST_ACK = 0xC5


class VciErrorCode(IntEnum):
    ERROR_NO_PROTOCOL = 0
    ERROR_NO_VIN = 1
    ERROR_NO_VEHICLE_DATA = 2
    ERROR_INVALID_PARAMETER = 3
    ERROR_MSG_NOT_SUPPORTED = 4
    ERROR_GENERAL = 5
    ERROR_PROCESS_NOT_READY = 6
    ERROR_UPGRADE_WRITE_FAIL = 7
    ERROR_UPGRADE_EXIST_PROFILE = 8
    ERROR_UPGRADE_BLOCK_INDEX_MISMATCHED = 9
    ERROR_MSG_MISSING_SECURITY_KEY = 10
    ERROR_FAIL_MSG_CRC = 11
    ERROR_FAIL_MSG_LENGTH = 12


# Standard SAE J1979 Mode 01 data byte counts for multi-PID stream parsing
MODE01_PID_SIZES: dict[int, int] = {
    0x00: 4, 0x01: 4, 0x02: 2, 0x04: 1, 0x05: 1, 0x06: 1, 0x07: 1,
    0x08: 1, 0x09: 1, 0x0A: 1, 0x0B: 1, 0x0C: 2, 0x0D: 1, 0x0E: 1,
    0x0F: 1, 0x10: 2, 0x11: 1, 0x1F: 2, 0x20: 4, 0x21: 2, 0x22: 2,
    0x23: 2, 0x24: 4, 0x2F: 1, 0x33: 1, 0x34: 4, 0x3C: 2, 0x40: 4,
    0x41: 4, 0x42: 2, 0x43: 2, 0x44: 2, 0x45: 1, 0x46: 1, 0x4F: 1,
    0x50: 1, 0x5B: 1, 0x5C: 1, 0x5E: 2, 0x60: 4, 0x80: 4, 0x9A: 6, 0xA0: 4, 0xA6: 4, 0xB7: 7,
}


@dataclass(frozen=True)
class VciFrame:
    kind: str  # "data", "status", "request_ack", "busy", "multi_frame_ack", "notify", "tool_status"
    command_id: int
    response_id: int
    payload: bytes
    raw: bytes
    status_marker: int | None = None
    error_code: int | None = None

    @property
    def error_name(self) -> str | None:
        if self.error_code is None:
            return None
        try:
            return VciErrorCode(self.error_code).name
        except ValueError:
            return f"UNKNOWN_{self.error_code}"

    def to_dict(self) -> dict[str, Any]:
        return {
            "kind": self.kind,
            "command_id": f"0x{self.command_id:02x}",
            "response_id": f"0x{self.response_id:02x}",
            "payload_len": len(self.payload),
            "payload_hex": self.payload.hex(),
            "status_marker": f"0x{self.status_marker:02x}" if self.status_marker is not None else None,
            "error_code": self.error_code,
            "error_name": self.error_name,
        }


def vci_checksum(data: bytes) -> int:
    """Innova VciChecksum: unsigned 8-bit sum of bytes mod 256."""
    return sum(data) & 0xFF


def encode_vci_request(command_id: int, payload: bytes = b"") -> bytes:
    """Encode an Innova VCI request frame: [0xAD][cmd][len...][payload][checksum]."""
    size = len(payload)
    if size <= 127:
        len_bytes = bytes([size])
    else:
        len_bytes = bytes([(size & 0xFF) | 0x80, (size >> 8) & 0xFF])
    body = bytes([REQUEST_HEADER, command_id & 0xFF]) + len_bytes + payload
    return body + bytes([vci_checksum(body)])


def is_valid_vci_frame(frame: bytes) -> bool:
    return len(frame) >= 5 and vci_checksum(frame[:-1]) == frame[-1]


def vci_frame_length(buf: bytes, offset: int = 0) -> int:
    if len(buf) - offset < 4:
        return -1
    payload_len = buf[offset + 2] | (buf[offset + 3] << 8)
    return payload_len + 5


def decode_vci_frame(frame: bytes) -> VciFrame:
    """Decode a complete Innova VCI response frame (0xDA data or 0xDD status)."""
    if len(frame) < 5:
        raise ValueError(f"VCI frame too short ({len(frame)} bytes)")
    if not is_valid_vci_frame(frame):
        raise ValueError(f"VCI checksum mismatch: expected 0x{vci_checksum(frame[:-1]):02x}, got 0x{frame[-1]:02x}")
    header = frame[0]
    resp_id = frame[1]
    cmd_id = (resp_id - 1) & 0xFF
    payload_len = frame[2] | (frame[3] << 8)
    if payload_len + 5 != len(frame):
        raise ValueError(f"VCI length mismatch: header says {payload_len}, frame is {len(frame)} bytes")
    payload = frame[4 : 4 + payload_len]

    if resp_id == BUSY_RESPONSE_ID:
        return VciFrame("busy", cmd_id, resp_id, payload, frame)

    # Multi-frame ACK check (matches VciFrameCodec.isMultiFrameAck)
    if (
        len(frame) >= 8
        and header in (DATA_HEADER, STATUS_HEADER)
        and payload_len == 4
        and payload[0] == VciStatusMarker.MULTI_FRAME_ACK
        and payload[1] == 0
        and payload[2] <= 48
        and payload[3] == 0
    ):
        return VciFrame("multi_frame_ack", cmd_id, resp_id, payload, frame, status_marker=payload[0])

    if header == DATA_HEADER:
        if resp_id == NOTIFY_RESPONSE_ID:
            return VciFrame("notify", cmd_id, resp_id, payload, frame)
        if resp_id == TOOL_STATUS_RESPONSE_ID:
            return VciFrame("tool_status", cmd_id, resp_id, payload, frame)
        return VciFrame("data", cmd_id, resp_id, payload, frame)

    if header == STATUS_HEADER:
        if len(payload) < 2:
            raise ValueError(f"Status frame needs 2 payload bytes, got {len(payload)}")
        marker = payload[0]
        if marker == VciStatusMarker.REQUEST_ACK:
            return VciFrame("request_ack", cmd_id, resp_id, payload, frame, status_marker=marker)
        return VciFrame(
            "status",
            cmd_id,
            resp_id,
            payload,
            frame,
            status_marker=marker,
            error_code=payload[1] if marker == VciStatusMarker.NACK else None,
        )

    raise ValueError(f"Unknown VCI response header: 0x{header:02x}")


class VciStreamAssembler:
    """Reassembles fragmented BLE notifications from 0xFFE4 into complete VciFrame objects."""

    def __init__(self) -> None:
        self._buf = bytearray()

    def reset(self) -> None:
        self._buf.clear()

    def feed(self, fragment: bytes) -> list[VciFrame]:
        self._buf.extend(fragment)
        frames: list[VciFrame] = []
        while len(self._buf) >= 4:
            hdr = self._buf[0]
            if hdr not in (DATA_HEADER, STATUS_HEADER):
                # Resynchronize to next valid response header if noise precedes frame
                next_pos = -1
                for i in range(1, len(self._buf)):
                    if self._buf[i] in (DATA_HEADER, STATUS_HEADER):
                        next_pos = i
                        break
                if next_pos < 0:
                    self._buf.clear()
                    break
                del self._buf[:next_pos]
                continue
            total_len = vci_frame_length(self._buf)
            if total_len < 5 or len(self._buf) < total_len:
                break
            raw = bytes(self._buf[:total_len])
            del self._buf[:total_len]
            frames.append(decode_vci_frame(raw))
        return frames


def build_register_pids_payload(pids: list[int], interval_ms: int = 500, stream: bool = True) -> bytes:
    """Build REGISTER_PIDS (0x42) payload matching VciLiveDataFormat.registerPayload."""
    ticks = max(0, min(65535, (interval_ms + 5) // 10))
    unique_pids = list(dict.fromkeys(p & 0xFF for p in pids))
    out = bytearray(3 + len(unique_pids))
    out[0] = ticks & 0xFF
    out[1] = (ticks >> 8) & 0xFF
    out[2] = 1 if stream else 0
    for idx, pid in enumerate(unique_pids):
        out[3 + idx] = pid
    return bytes(out)


def parse_live_pid_payload(
    payload: bytes,
    registered: set[int] | None = None,
    pid_sizes: dict[int, int] | None = None,
) -> list[tuple[int, bytes]]:
    """Decode READ_REGISTERED_PIDS (0x45) streaming payload into [(pid, raw_bytes), ...]."""
    if not payload:
        return []
    count = payload[0]
    if count == 1:
        if len(payload) < 3:
            return []
        return [(payload[1], payload[2:])]

    sizes = pid_sizes or MODE01_PID_SIZES
    reg = registered or set(sizes.keys())
    samples: list[tuple[int, bytes]] = []
    pos = 1
    for _ in range(count):
        if pos >= len(payload):
            break
        pid = payload[pos]
        if reg and pid not in reg:
            return []
        pos += 1
        nbytes = sizes.get(pid, 1)
        end = pos + nbytes
        if end > len(payload):
            return []
        samples.append((pid, payload[pos:end]))
        pos = end
    return samples


def decode_mode01_value(pid: int, data: bytes) -> dict[str, Any]:
    """Decode standard SAE J1979 Mode 01 raw data bytes into physical engineering units."""
    a = data[0] if len(data) >= 1 else None
    b = data[1] if len(data) >= 2 else None
    out: dict[str, Any] = {"pid": f"0x{pid:02x}", "raw_hex": data.hex()}
    if a is None:
        return out
    if pid == 0x0D:
        out.update({"signal": "speed", "value": float(a), "unit": "km/h"})
    elif pid == 0x0C and b is not None:
        out.update({"signal": "rpm", "value": (a * 256 + b) / 4.0, "unit": "rpm"})
    elif pid == 0x04:
        out.update({"signal": "engine_load", "value": round(a * 100.0 / 255.0, 2), "unit": "%"})
    elif pid == 0x05:
        out.update({"signal": "coolant_temp", "value": float(a - 40), "unit": "C"})
    elif pid == 0x06:
        out.update({"signal": "stft_bank1", "value": round((a - 128) * 100.0 / 128.0, 2), "unit": "%"})
    elif pid == 0x07:
        out.update({"signal": "ltft_bank1", "value": round((a - 128) * 100.0 / 128.0, 2), "unit": "%"})
    elif pid == 0x08:
        out.update({"signal": "stft_bank2", "value": round((a - 128) * 100.0 / 128.0, 2), "unit": "%"})
    elif pid == 0x09:
        out.update({"signal": "ltft_bank2", "value": round((a - 128) * 100.0 / 128.0, 2), "unit": "%"})
    elif pid == 0x0A:
        out.update({"signal": "fuel_pressure", "value": round(a * 3.0, 1), "unit": "kPa"})
    elif pid == 0x0B:
        out.update({"signal": "intake_map", "value": float(a), "unit": "kPa"})
    elif pid == 0x0E:
        out.update({"signal": "timing_advance", "value": round(a / 2.0 - 64.0, 1), "unit": "deg"})
    elif pid == 0x0F:
        out.update({"signal": "intake_temp", "value": float(a - 40), "unit": "C"})
    elif pid == 0x10 and b is not None:
        out.update({"signal": "maf", "value": round((a * 256 + b) / 100.0, 2), "unit": "g/s"})
    elif pid == 0x11:
        out.update({"signal": "throttle", "value": round(a * 100.0 / 255.0, 2), "unit": "%"})
    elif pid == 0x22 and b is not None:
        out.update({"signal": "fuel_rail_pressure_rel", "value": round((a * 256 + b) * 0.079, 1), "unit": "kPa"})
    elif pid == 0x23 and b is not None:
        out.update({"signal": "fuel_rail_pressure_gauge", "value": round((a * 256 + b) * 10.0, 1), "unit": "kPa"})
    elif pid == 0x24 and len(data) >= 4:
        lam = round(((a * 256 + b) * 2.0) / 65536.0, 4)
        volts = round(((data[2] * 256 + data[3]) * 8.0) / 65536.0, 3)
        out.update({"signal": "o2_b1s1_lambda", "value": lam, "unit": "lambda", "voltage_v": volts})
    elif pid == 0x2F:
        out.update({"signal": "fuel_level", "value": round(a * 100.0 / 255.0, 2), "unit": "%"})
    elif pid == 0x33:
        out.update({"signal": "baro_pressure", "value": float(a), "unit": "kPa"})
    elif pid == 0x34 and len(data) >= 4:
        lam = round(((a * 256 + b) * 2.0) / 65536.0, 4)
        curr_ma = round((data[2] * 256 + data[3]) / 256.0 - 128.0, 3)
        out.update({"signal": "o2_b1s1_wideband_lambda", "value": lam, "unit": "lambda", "current_ma": curr_ma})
    elif pid == 0x3C and b is not None:
        out.update({"signal": "catalyst_temp_b1s1", "value": round((a * 256 + b) / 10.0 - 40.0, 1), "unit": "C"})
    elif pid == 0x42 and b is not None:
        out.update({"signal": "module_voltage", "value": round((a * 256 + b) / 1000.0, 3), "unit": "V"})
    elif pid == 0x44 and b is not None:
        out.update({"signal": "commanded_lambda", "value": round(((a * 256 + b) * 2.0) / 65536.0, 4), "unit": "lambda"})
    elif pid == 0x46:
        out.update({"signal": "ambient_temp", "value": float(a - 40), "unit": "C"})
    elif pid == 0x5B:
        out.update({"signal": "hv_battery_soc", "value": round(a * 100.0 / 255.0, 2), "unit": "%"})
    elif pid == 0x5C:
        out.update({"signal": "oil_temp", "value": float(a - 40), "unit": "C"})
    elif pid == 0x5E and b is not None:
        out.update({"signal": "fuel_rate", "value": round((a * 256 + b) / 20.0, 3), "unit": "L/h"})
    elif pid == 0x9A and len(data) == 6:
        # SAE J1979DA PID 0x9A: per-field support bitmask in data[0] governs availability.
        support = data[0]
        chg_state = int(data[1]) if (support & 0x01) else None
        pack_v = round(int.from_bytes(data[2:4], "big") / 64.0, 3) if (support & 0x02) else None
        pack_a = round(int.from_bytes(data[4:6], "big", signed=True) / 10.0, 2) if (support & 0x04) else None
        out.update({
            "signal": "hv_battery_system",
            "support_mask": f"0x{support:02x}",
            "charging_state_raw": chg_state,
            "pack_voltage_v": pack_v,
            "pack_current_a": pack_a,
            "unit": "V,A",
        })
    elif pid == 0xA6 and len(data) >= 4:
        raw_odo = int.from_bytes(data[:4], "big")
        out.update({"signal": "odometer", "value": raw_odo / 10.0, "unit": "km"})
    elif pid == 0xB7 and len(data) == 7:
        # SAE J1979DA PID 0xB7: per-field support bitmask in data[0] governs temperature slots & thermal state.
        support = data[0]
        temps = {
            name: float(data[offset] - 40) if (support & (1 << bit)) else None
            for name, offset, bit in (
                ("cell_min_c", 1, 0),
                ("cell_max_c", 2, 1),
                ("cell_avg_c", 3, 2),
                ("bus_bar_c", 4, 3),
                ("battery_coolant_c", 5, 4),
            )
        }
        thermal_state = int(data[6]) if (support & 0x20) else None
        out.update({
            "signal": "hv_battery_temps",
            "support_mask": f"0x{support:02x}",
            "unit": "°C",
            "thermal_state_raw": thermal_state,
            **temps,
        })
    return out


def build_hht_register_payload(bit_flags: int = HHT_NOTIFY_FLAG_VEHICLE_DATA) -> bytes:
    """Build 4-byte LE bitmask for RegisterNotificationQFree (0xCE)."""
    return int(bit_flags & 0xFFFFFFFF).to_bytes(4, "little")


def decode_hht_notification(frame: VciFrame) -> dict[str, Any] | None:
    """Decode an Innova Handheld Tool (HHT) 0xDA 0xC1 vehicle data notification frame.

    Verified against RepairSolutions2 (ToolVehicleDataNotificationService) and live
    captures from an Innova 5310 (CarScan31, 0x03E0) connected to a 2024 Honda Accord.
    """
    if frame.kind != "notify" or frame.response_id != NOTIFY_RESPONSE_ID or len(frame.payload) < 2:
        return None
    nid = frame.payload[0]
    if nid == 0x11:  # eventData
        status_code = frame.payload[1]
        status_name = {0: "notReady", 1: "ready", 2: "transferCompleted"}.get(status_code, f"unknown_{status_code}")
        return {"notification_type": "eventData", "status_code": status_code, "status": status_name}

    if nid == 0x10 and len(frame.payload) >= 4:  # payloadData
        sub_id = int.from_bytes(frame.payload[1:3], "little")
        status_code = frame.payload[3]
        status_name = {0: "complete", 1: "init", 2: "payload"}.get(status_code, f"unknown_{status_code}")
        body = frame.payload[4:]
        out: dict[str, Any] = {
            "notification_type": "payloadData",
            "event_sub_id": sub_id,
            "event_sub_name": HHT_EVENT_SUB_IDS.get(sub_id, f"sub_{sub_id}"),
            "status_code": status_code,
            "status": status_name,
            "data_len": len(body),
        }
        if status_code == 1 and len(body) >= 4:
            out["announced_crc32_hex"] = body[:4].hex()
        elif status_code == 2 and len(body) >= 21:
            total_len = int.from_bytes(body[0:4], "little")
            version = body[4]
            inner_len = int.from_bytes(body[5:9], "little")
            record_type = int.from_bytes(body[9:13], "little")
            encrypted_flag = int.from_bytes(body[17:21], "little")
            inner = body[21:]
            out.update(
                {
                    "total_len": total_len,
                    "version": version,
                    "inner_len": inner_len,
                    "record_type": record_type,
                    "encrypted": bool(encrypted_flag),
                    "inner_bytes": len(inner),
                }
            )
            if not encrypted_flag:
                text = inner.decode("ascii", errors="replace").rstrip("\x00")
                out["plaintext_ascii"] = text
                if sub_id == 2:  # guidAndVin
                    out["guid"] = text[:36] if len(text) >= 36 else text
                    if len(text) >= 53:
                        out["vin"] = text[36:53]
            else:
                blocks = [inner[i : i + 16].hex() for i in range(0, len(inner) - (len(inner) % 16), 16)]
                out["aes16_block_count"] = len(blocks)
                out["aes16_unique_blocks"] = len(set(blocks))
                out["payload_hex"] = body.hex()
        return out

    return None

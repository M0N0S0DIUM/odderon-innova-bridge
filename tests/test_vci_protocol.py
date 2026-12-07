"""Unit tests for verified Innova BLE VCI protocol (0xAD / 0xDA / 0xDD) and live PID streaming."""

from __future__ import annotations

from pathlib import Path
import json

from odderon_innova_bridge.vci_protocol import (
    DATA_HEADER,
    HHT_NOTIFY_FLAG_VEHICLE_DATA,
    STATUS_HEADER,
    VciErrorCode,
    VciReadOnlyCommand,
    VciStatusMarker,
    VciStreamAssembler,
    build_hht_register_payload,
    build_register_pids_payload,
    decode_hht_notification,
    decode_mode01_value,
    decode_vci_frame,
    encode_vci_request,
    parse_live_pid_payload,
    vci_checksum,
)


def _make_response(header: int, resp_id: int, payload: bytes) -> bytes:
    body = bytes([header, resp_id, len(payload) & 0xFF, (len(payload) >> 8) & 0xFF]) + payload
    return body + bytes([vci_checksum(body)])


def test_encode_vci_requests_match_sdk_checksum() -> None:
    # GET_VIN (0x40) with empty payload: 0xAD 0x40 0x00, sum = 0xED
    assert encode_vci_request(VciReadOnlyCommand.GET_VIN) == bytes.fromhex("ad4000ed")
    # GET_USB_PRODUCT_ID (0xE7): 0xAD 0xE7 0x00, sum = 0x94
    assert encode_vci_request(VciReadOnlyCommand.GET_USB_PRODUCT_ID) == bytes.fromhex("ade70094")
    # STREAM start (0x46, payload=0x01): 0xAD 0x46 0x01 0x01, sum = 0xF5
    assert encode_vci_request(VciReadOnlyCommand.STREAM, b"\x01") == bytes.fromhex("ad460101f5")


def test_decode_data_status_and_fragmented_reassembly() -> None:
    # Data reply to GET_USB_PRODUCT_ID (0xE7 -> resp_id 0xE8) with payload 0xE0 0x03
    data_raw = _make_response(DATA_HEADER, 0xE8, b"\xe0\x03")
    nack_raw = _make_response(STATUS_HEADER, 0x42, bytes([VciStatusMarker.NACK, VciErrorCode.ERROR_MSG_NOT_SUPPORTED]))

    d = decode_vci_frame(data_raw)
    assert d.kind == "data"
    assert d.command_id == 0xE7
    assert d.payload == b"\xe0\x03"

    s = decode_vci_frame(nack_raw)
    assert s.kind == "status"
    assert s.error_code == VciErrorCode.ERROR_MSG_NOT_SUPPORTED
    assert s.error_name == "ERROR_MSG_NOT_SUPPORTED"

    # Reassemble across arbitrary BLE notification fragments
    asm = VciStreamAssembler()
    combined = data_raw + nack_raw
    out = []
    for i in range(0, len(combined), 3):
        out.extend(asm.feed(combined[i : i + 3]))
    assert len(out) == 2
    assert out[0].command_id == 0xE7
    assert out[1].error_name == "ERROR_MSG_NOT_SUPPORTED"


def test_live_pid_register_payload_and_decoding() -> None:
    # 500 ms -> 50 ticks (0x0032 LE), stream=True (1), PIDs 0x0D (Speed), 0x0C (RPM), 0x5B (HV SoC)
    reg = build_register_pids_payload([0x0D, 0x0C, 0x5B], interval_ms=500, stream=True)
    assert reg == bytes([0x32, 0x00, 0x01, 0x0D, 0x0C, 0x5B])

    # Simulated READ_REGISTERED_PIDS (0x45) streaming payload: 3 PIDs
    # Speed=88 km/h (0x58), RPM=1650 (0x19C8), HV SoC=66.7% (0xAA)
    stream_payload = bytes([3, 0x0D, 0x58, 0x0C, 0x19, 0xC8, 0x5B, 0xAA])
    parsed = parse_live_pid_payload(stream_payload, registered={0x0D, 0x0C, 0x5B})
    assert len(parsed) == 3

    decoded = [decode_mode01_value(pid, raw) for pid, raw in parsed]
    assert decoded[0]["signal"] == "speed" and decoded[0]["value"] == 88.0
    assert decoded[1]["signal"] == "rpm" and decoded[1]["value"] == 1650.0
    assert decoded[2]["signal"] == "hv_battery_soc" and abs(decoded[2]["value"] - 66.67) < 0.05


def test_hht_register_payload_and_real_car_capture_replay() -> None:
    # RegisterNotificationQFree (0xCE) with VEHICLE_DATA_NOTIFICATION (0x00000100 LE)
    payload = build_hht_register_payload(HHT_NOTIFY_FLAG_VEHICLE_DATA)
    assert payload == bytes([0x00, 0x01, 0x00, 0x00])
    assert encode_vci_request(VciReadOnlyCommand.REGISTER_NOTIFICATION_QFREE, payload) == bytes.fromhex(
        "adce040001000080"
    )

    capture = Path(__file__).resolve().parents[1] / "evidence" / "5310_car_hht_test.jsonl"
    assert capture.exists()
    asm = VciStreamAssembler()
    hht_events = []
    for line in capture.read_text(encoding="utf-8").splitlines():
        rec = json.loads(line)
        if rec["direction"] == "rx":
            for frame in asm.feed(bytes.fromhex(rec["payload_hex"])):
                dec = decode_hht_notification(frame)
                if dec is not None:
                    hht_events.append(dec)

    assert len(hht_events) == 14
    assert hht_events[0] == {"notification_type": "eventData", "status_code": 1, "status": "ready"}
    assert hht_events[-1] == {"notification_type": "eventData", "status_code": 2, "status": "transferCompleted"}

    guid_evt = [e for e in hht_events if e.get("event_sub_name") == "guidAndVin" and e.get("status") == "payload"][0]
    assert guid_evt["encrypted"] is False
    assert guid_evt["guid"] == "bb6cf55e-b8e6-46d5-8b90-71f50a6fca05"

    vinfo_evt = [
        e for e in hht_events if e.get("event_sub_name") == "obd2VehicleInfo" and e.get("status") == "payload"
    ][0]
    assert vinfo_evt["encrypted"] is True
    assert vinfo_evt["aes16_block_count"] == 35
    assert vinfo_evt["aes16_unique_blocks"] == 7

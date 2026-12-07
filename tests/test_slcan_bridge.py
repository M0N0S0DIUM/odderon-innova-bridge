"""Unit tests for Odderon 5310 SLCAN / read-only Mode 01 bridge."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from odderon_innova_bridge.dtc_lookup import describe_dtc
from odderon_innova_bridge.slcan_bridge import (
    _encode_isotp_tx_frames,
    decode_im_readiness,
    decode_obd_dtc_payload,
    decode_sae_j2012_dtc,
    decode_uds19_dtc_payload,
    decode_uds22_did_payload,
    decode_uds_response,
    encode_mode01_slcan_request,
    is_readonly_uds_request,
    parse_mode01_can_reply,
    parse_slcan_frame,
    parse_supported_pid_bitmap,
    send_uds_command,
    summarize_obd_snapshot,
)
from odderon_innova_bridge.vci_protocol import decode_mode01_value


def test_parse_slcan_11bit_and_29bit_frames() -> None:
    f11 = parse_slcan_frame("t7E8404410C1AF800", now=1.0)
    assert f11 is not None and not f11.extended and f11.can_id == 0x7E8
    f29 = parse_slcan_frame("T18DAF110804410C1AF8555555", now=2.0)
    assert f29 is not None and f29.extended and f29.can_id == 0x18DAF110
    assert f29.data == bytes.fromhex("04410C1AF8555555")


def test_encode_and_decode_honda_29bit_mode01() -> None:
    assert encode_mode01_slcan_request(0x0C, extended_29bit=True) == "T18DB33F1802010C5555555555"
    assert encode_mode01_slcan_request(0x0D, extended_29bit=False) == "t7DF802010D5555555555"

    # Simulated 2024 Honda Accord PCM (0x18DAF110) reply: RPM = 0x1AF8 / 4 = 1726.0 rpm
    fr = parse_slcan_frame("T18DAF110804410C1AF8555555")
    assert fr is not None
    dec = parse_mode01_can_reply(fr, expected_pid=0x0C)
    assert dec is not None
    assert dec["signal"] == "rpm"
    assert dec["value"] == 1726.0
    assert dec["ecu_id"] == "0x18daf110"


def test_parse_supported_pid_bitmap_from_real_accord_pcm() -> None:
    # Real 2024 Honda Accord PCM (0x18DAF110) Mode 01 PID 0x00 bitmap: b63ca813
    pcm_pids = parse_supported_pid_bitmap(0x00, bytes.fromhex("b63ca813"))
    assert 0x0C in pcm_pids  # RPM
    assert 0x0D in pcm_pids  # Vehicle speed
    assert 0x11 in pcm_pids  # Throttle position
    assert 0x20 in pcm_pids  # Next PID block supported

    # Real 2024 Honda Accord hybrid ECU (0x18DAF101) bitmap: 98188013 (reports coolant temp 0x05)
    ecu01_pids = parse_supported_pid_bitmap(0x00, bytes.fromhex("98188013"))
    assert 0x05 in ecu01_pids
    assert 0x0C in ecu01_pids
    assert 0x20 in ecu01_pids


def test_summarize_obd_snapshot_from_real_accord_capture() -> None:
    capture = Path(__file__).resolve().parents[1] / "evidence" / "accord_live_can_obd.json"
    data = json.loads(capture.read_text(encoding="utf-8"))
    summary = summarize_obd_snapshot(data["readings"])
    # Primary PCM (0x18daf110) must be selected for multi-ECU PIDs like 0x42
    assert summary["rpm"] == 0.0
    assert summary["speed"] == 0.0
    assert summary["speed_mph"] == 0.0
    assert summary["coolant_temp"] == 28.0
    assert summary["coolant_temp_f"] == 82.4
    assert summary["hv_battery_soc"] == 20.78
    assert summary["fuel_level"] == 47.45
    assert summary["module_voltage"] == 14.517
    assert summary["throttle"] == 17.65


def test_decode_sae_j2012_dtcs_and_payload() -> None:
    assert decode_sae_j2012_dtc(0x03, 0x01) == "P0301"
    assert decode_sae_j2012_dtc(0x40, 0x35) == "C0035"
    assert decode_sae_j2012_dtc(0x90, 0x00) == "B1000"
    assert decode_sae_j2012_dtc(0xC1, 0x00) == "U0100"
    assert decode_sae_j2012_dtc(0x00, 0x00) is None

    # Mode 03 positive response (0x43), 3 DTCs: P0301, P0420, U0100 + 0x0000 padding
    payload = bytes.fromhex("430303010420C1000000")
    assert decode_obd_dtc_payload(payload) == ["P0301", "P0420", "U0100"]


def test_decode_uds19_3byte_dtcs_and_descriptions() -> None:
    # UDS 0x59 0x02 availMask=0xFF + C0035-14 (confirmed+MIL 0x89) + U0121-87 (pending 0x04)
    payload = bytes.fromhex("5902FF40351489C1218704")
    dtcs = decode_uds19_dtc_payload(payload)
    assert len(dtcs) == 2
    assert dtcs[0]["code"] == "C0035-14"
    assert dtcs[0]["confirmed"] is True and dtcs[0]["mil_requested"] is True
    assert "Wheel Speed" in dtcs[0]["description"]
    assert dtcs[1]["code"] == "U0121-87"
    assert dtcs[1]["pending"] is True and dtcs[1]["confirmed"] is False
    assert "ABS" in dtcs[1]["description"]
    assert "Honda EVAP" in describe_dtc("P1456")
    assert "Manufacturer-Specific" in describe_dtc("P1999")


def test_decode_uds22_did_and_uds_responses() -> None:
    # UDS 0x62 F1 90 + 17-char ASCII VIN
    vin_payload = bytes([0x62, 0xF1, 0x90]) + b"1HGCY2F80RA000123"
    dec = decode_uds22_did_payload(vin_payload)
    assert dec is not None
    assert dec["did"] == "0xf190"
    assert dec["name"] == "vin"
    assert dec["ascii"] == "1HGCY2F80RA000123"

    # Negative response 0x7F 0x2E 0x33 (securityAccessDenied)
    neg = decode_uds_response(0x2E, bytes([0x7F, 0x2E, 0x33]))
    assert neg["positive"] is False
    assert neg["requested_service"] == "0x2e"
    assert neg["nrc_hex"] == "0x33"
    assert neg["nrc_name"] == "securityAccessDenied"

    # Positive response 0x50 0x03 (Extended Diagnostic Session)
    pos = decode_uds_response(0x10, bytes([0x50, 0x03, 0x00, 0x32, 0x01, 0xF4]))
    assert pos["positive"] is True
    assert pos["response_sid"] == "0x50"


def test_uds_safety_guard_blocks_writes_without_explicit_flag() -> None:
    assert is_readonly_uds_request(bytes([0x22, 0xF1, 0x90])) is True
    assert is_readonly_uds_request(bytes([0x19, 0x02, 0x8F])) is True
    assert is_readonly_uds_request(bytes([0x3E, 0x00])) is True
    assert is_readonly_uds_request(bytes([0x04])) is False
    assert is_readonly_uds_request(bytes([0x11, 0x03])) is False
    assert is_readonly_uds_request(bytes([0x2E, 0xF1, 0x90, 0x01])) is False
    assert is_readonly_uds_request(bytes([0x2F, 0x01, 0x02, 0x03])) is False
    assert is_readonly_uds_request(bytes([0x31, 0x01, 0xFF, 0x00])) is False

    for dangerous in (
        bytes([0x04]),
        bytes([0x10, 0x03]),
        bytes([0x11, 0x03]),
        bytes([0x14, 0xFF, 0xFF, 0xFF]),
        bytes([0x2E, 0xF1, 0x90, 0x01]),
        bytes([0x2F, 0x01, 0x02, 0x03]),
        bytes([0x31, 0x01, 0xFF, 0x00]),
    ):
        with pytest.raises(PermissionError):
            send_uds_command(0x18DA10F1, dangerous, allow_write=False)


def test_decode_im_readiness_and_extended_pids() -> None:
    # MIL OFF, 0 DTCs, Spark ignition, Misfire/Fuel/Comp ready, Catalyst+EVAP+O2+O2Htr+EGR ready
    rdy = decode_im_readiness(bytes([0x00, 0x07, 0xE5, 0x00]))
    assert rdy["mil_on"] is False
    assert rdy["smog_ready"] is True
    assert rdy["monitors"]["catalyst"] == "READY"
    assert rdy["monitors"]["evap_system"] == "READY"
    assert rdy["monitors"]["secondary_air"] == "N/A"

    # EVAP incomplete (bit 2 in byte D) -> not smog ready
    inc = decode_im_readiness(bytes([0x00, 0x07, 0xE5, 0x04]))
    assert inc["smog_ready"] is False
    assert inc["incomplete_monitors"] == ["evap_system"]

    # Fuel trims, timing, MAF, oil temp
    assert decode_mode01_value(0x06, bytes([128]))["value"] == 0.0
    assert decode_mode01_value(0x07, bytes([144]))["value"] == 12.5
    assert decode_mode01_value(0x0E, bytes([158]))["value"] == 15.0
    assert decode_mode01_value(0x10, bytes([0x01, 0xF4]))["value"] == 5.0
    assert decode_mode01_value(0x5C, bytes([130]))["value"] == 90.0


def test_encode_isotp_single_and_multiframe_tx() -> None:
    sf = _encode_isotp_tx_frames(0x7E0, False, bytes([0x22, 0xF1, 0x90]))
    assert sf == ["t7E080322F19055555555"]

    # 20-byte UDS 0x2E F1 90 + 17-char VIN -> 1 First Frame (6 bytes) + 2 Consecutive Frames (7 + 7 bytes)
    payload = bytes([0x2E, 0xF1, 0x90]) + b"1HGCY2F80RA000123"
    mf = _encode_isotp_tx_frames(0x18DA10F1, True, payload)
    assert len(mf) == 3
    assert mf[0].startswith("T18DA10F1810142EF190")
    assert mf[1].startswith("T18DA10F1821")
    assert mf[2].startswith("T18DA10F1822")


def test_decode_mode06_misfire_and_signed_records() -> None:
    from odderon_innova_bridge.slcan_bridge import decode_mode06_payload

    # 0x46 + Cyl 1 (MID 0xA2) TID 0x0C (current cycle) UASID 0x24 (counts): val=3, min=0, max=2 -> FAIL
    #      + Cyl 2 (MID 0xA3) TID 0x0C UASID 0x24: val=0, min=0, max=2 -> PASS
    payload = bytes(
        [
            0x46,
            0xA2, 0x0C, 0x24, 0x00, 0x03, 0x00, 0x00, 0x00, 0x02,
            0xA3, 0x0C, 0x24, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02,
        ]
    )
    recs = decode_mode06_payload(payload)
    assert len(recs) == 2
    assert recs[0]["monitor"] == "Misfire Cylinder 1 Data"
    assert recs[0]["value"] == 3.0
    assert recs[0]["passed"] is False
    assert recs[0]["is_misfire_mid"] is True
    assert recs[1]["monitor"] == "Misfire Cylinder 2 Data"
    assert recs[1]["value"] == 0.0
    assert recs[1]["passed"] is True


def test_extended_mode01_pids_and_honda_dtc_lookup() -> None:
    from odderon_innova_bridge.dtc_lookup import describe_dtc

    assert decode_mode01_value(0x08, bytes([128]))["value"] == 0.0
    assert decode_mode01_value(0x09, bytes([112]))["value"] == -12.5
    assert decode_mode01_value(0x0B, bytes([101]))["value"] == 101.0
    assert decode_mode01_value(0x23, bytes([0x01, 0x00]))["value"] == 2560.0
    lam = decode_mode01_value(0x24, bytes([0x80, 0x00, 0x20, 0x00]))
    assert lam["signal"] == "o2_b1s1_lambda" and lam["value"] == 1.0 and lam["voltage_v"] == 1.0
    wb = decode_mode01_value(0x34, bytes([0x80, 0x00, 0x80, 0x00]))
    assert wb["signal"] == "o2_b1s1_wideband_lambda" and wb["value"] == 1.0 and wb["current_ma"] == 0.0
    assert decode_mode01_value(0x3C, bytes([0x13, 0x88]))["value"] == 460.0

    assert "VTEC" in describe_dtc("P2646")
    assert "EVAP" in describe_dtc("P1456")
    assert "Hybrid" in describe_dtc("P1433")
    assert "Honda Sensing" in describe_dtc("B2A60")
    assert "F-CAN" in describe_dtc("U1280")


def test_render_inspection_markdown() -> None:
    from odderon_innova_bridge.slcan_bridge import render_inspection_markdown

    md = render_inspection_markdown(
        {
            "timestamp_utc": "2026-12-07T17:00:00Z",
            "vin": "1HGCY2F80RA000123",
            "bitrate": 500000,
            "extended_29bit": True,
            "all_systems": {"all_dtcs": [{"code": "P1456", "kind": "stored", "ecu_id": "0x18daf110"}]},
            "readiness": {"mil_on": False, "dtc_count": 1, "smog_ready": True, "monitors": {"Catalyst": "READY"}},
            "mode06_misfires": {"total_tests": 1, "failed_count": 0, "nonzero_misfire_count": 0, "results": []},
            "engine_snapshot": {"module_voltage": {"value": 14.4, "unit": "V", "ecu_id": "0x18daf110"}},
            "battery_health": {"verdict": "HEALTHY", "min_v": 14.3, "avg_v": 14.4, "max_v": 14.5},
        }
    )
    assert "1HGCY2F80RA000123" in md
    assert "P1456" in md
    assert "EVAP" in md
    assert "HEALTHY" in md
    assert "\u2014" not in md


class _FakeSlcanClient:
    """In-memory SLCAN pipe client for deterministic offline ISO-TP testing."""

    def __init__(self, rx_batches: list[list[str]]) -> None:
        import os

        self._rfd, self.fd = os.pipe()
        self._batches = list(rx_batches)
        self.writes: list[str] = []

    def _drain(self) -> None:
        pass

    def _collect_writes(self) -> list[str]:
        import os, select

        while select.select([self._rfd], [], [], 0.0)[0]:
            chunk = os.read(self._rfd, 4096).decode("ascii")
            self.writes.extend(line for line in chunk.split("\r") if line)
        return self.writes

    def read_lines(self, _timeout: float = 0.03) -> list[str]:
        self._collect_writes()
        if self._batches:
            return self._batches.pop(0)
        return []

    def close(self) -> None:
        import os

        self._collect_writes()
        os.close(self._rfd)
        os.close(self.fd)


def test_isotp_multiframe_tx_aborts_without_flow_control() -> None:
    from odderon_innova_bridge.slcan_bridge import IsoTpError, _isotp_query_id

    payload = bytes([0x2E, 0xF1, 0x90]) + b"1HGCY2F80RA000123"
    client = _FakeSlcanClient([])
    try:
        with pytest.raises(IsoTpError, match="Flow Control"):
            _isotp_query_id(client, 0x18DA10F1, True, payload, wait_s=0.1, allow_write=True)  # type: ignore[arg-type]
    finally:
        client.close()
    # Must ONLY transmit the First Frame; zero Consecutive Frames without CTS FC!
    assert len(client.writes) == 1
    assert client.writes[0].startswith("T18DA10F1810142EF190")


def test_isotp_multiframe_tx_aborts_on_fc_overflow() -> None:
    from odderon_innova_bridge.slcan_bridge import IsoTpError, _isotp_query_id

    payload = bytes([0x2E, 0xF1, 0x90]) + b"1HGCY2F80RA000123"
    client = _FakeSlcanClient([["T18DAF11083200005555555555"]])
    try:
        with pytest.raises(IsoTpError, match="Overflow"):
            _isotp_query_id(client, 0x18DA10F1, True, payload, wait_s=0.1, allow_write=True)  # type: ignore[arg-type]
    finally:
        client.close()
    assert len(client.writes) == 1


def test_isotp_multiframe_tx_respects_flow_control_and_block_size() -> None:
    from odderon_innova_bridge.slcan_bridge import _isotp_query_id

    payload = bytes([0x2E, 0xF1, 0x90]) + b"1HGCY2F80RA000123"
    # FC #1 (BS=1, ST=0) allows CF1; FC #2 (BS=1, ST=0) allows CF2; then positive reply 0x6E F1 90
    client = _FakeSlcanClient(
        [
            ["T18DAF11083001005555555555"],
            ["T18DAF11083001005555555555"],
            ["T18DAF1108036EF19055555555"],
        ]
    )
    try:
        resps = _isotp_query_id(client, 0x18DA10F1, True, payload, wait_s=0.1, allow_write=True)  # type: ignore[arg-type]
    finally:
        client.close()
    assert len(client.writes) == 3
    assert client.writes[1].startswith("T18DA10F1821")
    assert client.writes[2].startswith("T18DA10F1822")
    assert resps == {"0x18daf110": bytes([0x6E, 0xF1, 0x90])}


def test_isotp_multiframe_rx_rejects_truncated_response() -> None:
    from odderon_innova_bridge.slcan_bridge import IsoTpError, _isotp_query, _isotp_query_id

    # ECU advertises 20-byte VIN response (0x10 0x14) with 6 bytes in FF, then stops
    ff = "T18DAF11081014490201314847"
    for fn in (
        lambda c: _isotp_query(c, bytes([0x09, 0x02]), extended_29bit=True, wait_s=0.05),
        lambda c: _isotp_query_id(c, 0x18DB33F1, True, bytes([0x09, 0x02]), wait_s=0.05),
    ):
        client = _FakeSlcanClient([[ff]])
        try:
            with pytest.raises(IsoTpError, match="Incomplete ISO-TP"):
                fn(client)  # type: ignore[arg-type]
        finally:
            client.close()


def test_isotp_multiframe_rx_rejects_sequence_mismatch() -> None:
    from odderon_innova_bridge.slcan_bridge import IsoTpError, _isotp_query_id

    ff = "T18DAF11081014490201314847"
    bad_cf = "T18DAF11082243593246383052"  # SN=2 instead of expected SN=1
    client = _FakeSlcanClient([[ff], [bad_cf]])
    try:
        with pytest.raises(IsoTpError, match="sequence mismatch"):
            _isotp_query_id(client, 0x18DB33F1, True, bytes([0x09, 0x02]), wait_s=0.05)  # type: ignore[arg-type]
    finally:
        client.close()


def test_usb_boot_flash_validates_size_and_vectors_before_erase() -> None:
    import importlib.util
    import struct

    mod_path = Path(__file__).resolve().parents[1] / "tools" / "usb_boot_flash.py"
    spec = importlib.util.spec_from_file_location("usb_boot_flash", mod_path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    valid_hdr = struct.pack("<II", 0x2002FF00, 0x08004051)
    assert len(mod.validate_app_image(valid_hdr + b"\x00" * 100)) == 108

    with pytest.raises(ValueError, match="too small"):
        mod.validate_app_image(b"\x00\x01")
    with pytest.raises(ValueError, match="too large"):
        mod.validate_app_image(valid_hdr + b"\x00" * (48 * 1024))
    with pytest.raises(ValueError, match="initial SP"):
        mod.validate_app_image(struct.pack("<II", 0x00000000, 0x08004051))
    with pytest.raises(ValueError, match="Reset_Handler"):
        mod.validate_app_image(struct.pack("<II", 0x2002FF00, 0x08004050))  # Missing Thumb bit
    with pytest.raises(ValueError, match="Reset_Handler"):
        mod.validate_app_image(struct.pack("<II", 0x2002FF00, 0x08010001))  # Past 48 KB slot


def test_parse_did_ranges() -> None:
    from odderon_innova_bridge.slcan_bridge import parse_did_ranges

    assert parse_did_ranges("F187,F189-F18B,7029") == [0xF187, 0xF189, 0xF18A, 0xF18B, 0x7029]
    with pytest.raises(ValueError):
        parse_did_ranges("F190-F180")

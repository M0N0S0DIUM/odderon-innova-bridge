"""Unit tests for Odderon 5310 SLCAN / read-only Mode 01 bridge."""

from __future__ import annotations

from odderon_innova_bridge.slcan_bridge import (
    encode_mode01_slcan_request,
    parse_mode01_can_reply,
    parse_slcan_frame,
)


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

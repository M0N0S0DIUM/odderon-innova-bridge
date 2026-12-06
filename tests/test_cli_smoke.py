"""Smoke tests for odderon-innova-bridge CLI JSON output."""

from __future__ import annotations

import json
from pathlib import Path

from odderon_innova_bridge.cli import main

EVIDENCE_DIR = Path(__file__).resolve().parents[1] / "evidence"


def test_cli_decode_hid_outputs_json(capsys) -> None:
    rc = main(["decode-hid", str(EVIDENCE_DIR / "hid_report_descriptor_85b.hex")])
    assert rc == 0
    out = json.loads(capsys.readouterr().out)
    assert out["length_bytes"] == 85
    assert len(out["reports"]) == 5
    assert out["reports"][0]["report_id"] == "0x21"
    assert out["reports"][1]["payload_bytes"] == 2063


def test_cli_discover_usb_skip_ble(capsys) -> None:
    rc = main(["discover", "--skip-ble"])
    assert rc == 0
    out = json.loads(capsys.readouterr().out)
    assert "usb" in out
    assert out["ble"] == []

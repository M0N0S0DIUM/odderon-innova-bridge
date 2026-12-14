"""Synthetic CAN fixtures. IDs and recorded times are bench inputs."""
import json
from pathlib import Path
import subprocess
import sys

import pytest

from odderon_innova_bridge.diagnostic_transport import Address, Replay, Reply, transact
from odderon_innova_bridge.diagnostics import (
    EMPTY, ERROR, PRESENT, REJECTED, RESTRICTED, TIMEOUT, UNSUPPORTED, UNTESTED, dtc_result,
)

FIXTURES = Path(__file__).with_name("fixtures")


def test_srs_regression_through_cli(tmp_path):
    evidence = tmp_path / "result.jsonl"
    # Import the normal entry point directly; the package is also usable without its console script.
    proc = subprocess.run(
        [sys.executable, "-c", "from odderon_innova_bridge.cli import main; main()",
         "can-scan-all", "--profile", str(FIXTURES / "srs_profile.json"),
         "--replay", str(FIXTURES / "srs_replay.json"), "--output", str(evidence)],
        text=True, capture_output=True, check=True,
    )
    inventory = json.loads(proc.stdout)
    assert inventory["source"] == "replay"
    assert inventory["coverage"] == "partial"
    modules = inventory["modules"]
    srs = modules["Simulated SRS"]
    assert srs["status"] == PRESENT
    assert srs["dtc_list"]["raw_payloads"] == ["7f1978", "59022b8001132980020102"]
    codes = srs["dtc_list"]["dtcs"]
    assert [dtc["code"] for dtc in codes] == ["B0001-13", "B0002-01"]
    assert codes[0]["status_bits"]["confirmed"] is True
    assert codes[1]["status_bits"]["test_failed_this_operation_cycle"] is True
    assert codes[1]["status_bits"]["pending"] is None
    assert srs["identity"]["ecu_part_number"]["value"]["ascii"] == "AB"
    assert srs["identity"]["ecu_software_version"]["status"] == RESTRICTED
    assert srs["identity"]["system_name"]["status"] == REJECTED
    assert modules["Wrong response address"]["status"] == UNSUPPORTED
    assert modules["Silent module"]["status"] == TIMEOUT
    assert modules["Unknown module"]["status"] == UNTESTED
    assert inventory["obd"]["stored"]["responders"]["0x18DAF110"]["status"] == EMPTY
    assert inventory["obd"]["stored"]["responders"]["0x18DAF111"]["status"] == PRESENT
    events = [json.loads(line) for line in evidence.read_text().splitlines()]
    assert [(e["id"], e["data_hex"][:6]) for e in events if e["event"] == "flow_control"] == [
        ("0x741", "300805")]
    assert evidence.stat().st_mode & 0o777 == 0o600


@pytest.mark.parametrize(("hex_data", "status"), [
    ("5902FF", EMPTY), ("590200", UNSUPPORTED), ("5902FF800113", ERROR),
    ("59020280011308", ERROR), ("7F1978", TIMEOUT), ("7F197E", RESTRICTED),
    ("7F1922", REJECTED), ("7F1911", UNSUPPORTED),
])
def test_dtc_outcomes(hex_data, status):
    assert dtc_result(Reply([bytes.fromhex(hex_data)]), bytes.fromhex("1902FF"))["status"] == status


def test_interleaved_multiframe_and_a_sequence_failure():
    def frame(at, can_id, data):
        return {"at": at, "id": can_id, "extended": True, "data": data}

    replay = Replay({"0x18DB33F1/03": [
        frame(.03, "18DAF110", "1008430303010302"),
        frame(.04, "18DAF111", "1008430303010302"),
        frame(.05, "18DAF112", "1008430303010302"),
        frame(.06, "18DA0110", "1008430303010302"),
        frame(.07, "18DAF110", "210303"),
        frame(.08, "18DAF111", "220304"),
        frame(.09, "18DAF113", "1008430303010302"),
        frame(.10, "18DAF113", "210305"),
    ]})
    events = []
    replies = transact(replay, Address(0x18DB33F1, True), b"\x03",
                       clock=lambda: replay.now, record=events.append)
    assert replies[Address(0x18DAF110, True)].payloads == [bytes.fromhex("4303030103020303")]
    assert replies[Address(0x18DAF111, True)].error == "ISO-TP sequence or length mismatch"
    assert replies[Address(0x18DAF112, True)].error == "Incomplete ISO-TP message"
    assert replies[Address(0x18DAF113, True)].payloads == [bytes.fromhex("4303030103020305")]
    assert Address(0x18DA0110, True) not in replies
    assert [e["id"] for e in events if e["event"] == "flow_control"] == [
        "0x18DA10F1", "0x18DA11F1", "0x18DA12F1", "0x18DA13F1"]


@pytest.mark.parametrize("request_hex", ["04", "1003", "1101", "14FFFFFF", "2701", "2EF19000", "3101", "3E00"])
def test_prohibited_services_have_no_transmit(request_hex):
    class NeverConnect:
        def begin(self):
            pytest.fail("Disallowed request reached transport")

    with pytest.raises(ValueError, match="allowlist"):
        transact(NeverConnect(), Address(0x7DF), bytes.fromhex(request_hex))


def test_long_message_wraps_sequence_and_sends_block_flow_control():
    tx, rx = Address(0x715), Address(0x71D)
    pdu = bytes.fromhex("62F187") + bytes(range(120))
    total = len(pdu)
    frames = [{"at": .01, "id": "71D", "extended": False,
               "data": (bytes((0x10 | (total >> 8), total & 255)) + pdu[:6]).hex()}]
    for index, offset in enumerate(range(6, total, 7), start=1):
        frames.append({"at": .01 + index * .01, "id": "71D", "extended": False,
                       "data": (bytes((0x20 | index & 15,)) + pdu[offset:offset + 7]).hex()})
    replay = Replay({"0x715/22F187": frames})
    events = []
    replies = transact(replay, tx, bytes.fromhex("22F187"), expected=rx,
                       clock=lambda: replay.now, record=events.append)
    assert replies[rx].payloads == [pdu]
    assert len([event for event in events if event["event"] == "flow_control"]) == 3


def test_profile_did_scaling_uses_exact_layout(tmp_path):
    from odderon_innova_bridge.diagnostics import read_profile, scan

    profile = json.loads((FIXTURES / "srs_profile.json").read_text())
    definition = {"module": "Simulated SRS", "did": "E001", "model_years": [2024],
                  "unit": "°C", "offset": 1, "width": 2, "length": 3, "signed": True,
                  "scale": .25, "bias": 5, "evidence": "Synthetic test layout", "enabled": True}
    profile["did_signals"] = [definition]
    path = tmp_path / "profile.json"
    path.write_text(json.dumps(profile))
    loaded, modules = read_profile(path)
    replay = Replay({"0x741/22E001": [
        {"at": .02, "id": "749", "extended": False, "data": "0662E00100FFEC"},
    ]})

    report = scan(replay, loaded, modules, lambda event: None, samples=1, clock=lambda: replay.now,
                  sleep=lambda seconds: setattr(replay, "now", replay.now + seconds))
    reading = report["telemetry"]["Simulated SRS/22E001"]
    assert reading["definition"]["unit"] == "°C"
    assert reading["samples"] == [{"raw_payloads": ["62e00100ffec"], "status": "responded", "value": 0}]
    assert all(entry["status"] == UNTESTED for key, entry in report["telemetry"].items() if key.startswith("01"))


def test_replay_only_profile_never_opens_a_live_port(tmp_path):
    from odderon_innova_bridge.diagnostics import acquire

    with pytest.raises(ValueError, match="restricted to replay"):
        acquire(port="/dev/no-scanner", confirmation_path=tmp_path / "missing.json", replay_path=None,
                output=tmp_path / "out.jsonl", profile_path=FIXTURES / "srs_profile.json")

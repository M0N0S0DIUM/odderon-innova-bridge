import json
from pathlib import Path
import subprocess
import sys

import pytest

from odderon_innova_bridge.diagnostic_contract import Timing
from odderon_innova_bridge.diagnostic_simulator import VirtualVehicle
from odderon_innova_bridge.diagnostic_transport import Address, Replay, transact
from odderon_innova_bridge.diagnostics import ERROR, PRESENT, RESTRICTED, TIMEOUT, UNTESTED, response

FIXTURES = Path(__file__).with_name("fixtures")


def test_virtual_ecu_waits_for_matched_flow_control():
    scenario = json.loads((FIXTURES / "srs_scenario.json").read_text())
    simulator = VirtualVehicle(scenario)
    simulator.begin()
    simulator.send_frame(Address(0x741), bytes.fromhex("031902FF"))
    flow = bytes.fromhex("300805")
    simulator.send_frame(Address(0x741), flow)
    frames = list(simulator.receive(1.0))
    assert [frame.data[0] for frame in frames] == [3, 3, 0x10]
    simulator.send_frame(Address(0x742), flow)
    assert not list(simulator.receive(.01))
    simulator.send_frame(Address(0x741), flow)
    assert [frame.data[0] for frame in simulator.receive(.01)] == [0x21]


def test_deep_cli_uses_profiles_without_emissions_discovery(tmp_path):
    result = subprocess.run([
        sys.executable, "-c", "from odderon_innova_bridge.cli import main; main()",
        "can-discover-deep", "--profile", str(FIXTURES / "srs_profile.json"),
        "--simulate", str(FIXTURES / "srs_scenario.json"), "--catalog", "--did-ranges", "E001",
        "--output", str(tmp_path / "inventory.jsonl"),
    ], capture_output=True, text=True, check=True)
    inventory = json.loads(result.stdout)
    assert inventory["schema"] == 1
    assert inventory["source"] == "simulator"
    modules = inventory["modules"]
    assert modules["Simulated SRS"]["status"] == PRESENT
    assert modules["Simulated SRS"]["dtc_list"]["dtcs"][0]["code"] == "B0001-13"
    assert modules["Simulated SRS"]["supported_dtc_catalog"]["supported_dtcs"][2]["status_byte"] == 0
    assert modules["Simulated SRS"]["identity"]["did_0xe001"]["value"]["raw_hex"] == "37"
    assert modules["Wrong response address"]["status"] == RESTRICTED
    assert modules["Silent module"]["status"] == TIMEOUT
    assert modules["Unknown module"]["status"] == UNTESTED
    assert inventory["obd"]["stored"]["responders"]["0x18DAF112"]["status"] == ERROR
    assert inventory["coverage_summary"]["dtc_results"] == 1


@pytest.mark.parametrize(("delay", "window", "expected"), [(0.25, 100, TIMEOUT), (0.25, 300, "responded")])
def test_p2_star_is_per_responder_and_configurable(delay, window, expected):
    tx, rx = Address(0x741), Address(0x749)
    replay = Replay({"0x741/1902FF": [
        {"at": .05, "id": "749", "extended": False, "data": "037F1978"},
        {"at": delay, "id": "749", "extended": False, "data": "035902FF"},
        {"at": .12, "id": "74A", "extended": False, "data": "037F1978"},
    ]})
    timing = Timing.from_profile({"p2_star_ms": window})
    replies = transact(replay, tx, bytes.fromhex("1902FF"), expected=rx, timing=timing, clock=lambda: replay.now)
    outcome, payload = response(replies[rx])
    assert (outcome.get("status", "responded") == expected)
    assert (payload is not None) == (expected == "responded")


def test_repeated_pending_is_bounded():
    replay = Replay({"0x741/1902FF": [{"at": index / 100, "id": "749", "extended": False,
                                     "data": "037F1978"} for index in range(1, 20)]})
    reply = transact(replay, Address(0x741), bytes.fromhex("1902FF"), expected=Address(0x749),
                     timing=Timing.from_profile({"max_pending": 3}), clock=lambda: replay.now)[Address(0x749)]
    assert response(reply)[0]["status"] == TIMEOUT
    assert len(reply.payloads) == 4


def test_embedded_inventory_uses_shared_status_without_opening_can(monkeypatch):
    from odderon_innova_bridge import diagnostics

    commands = []

    class MetadataClient:
        def __init__(self, port, record):
            assert port == "/dev/fixture"

        def __enter__(self):
            return self

        def __exit__(self, *exc):
            pass

        def send_cmd(self, command):
            commands.append(command)
            return {"V": "V0110", "N": "N5310",
                    "~DREST": '{"schema":1,"modules":[{"tx":"0x741","rx":"0x749","status_id":6}]}'}[command]

    monkeypatch.setattr(diagnostics, "BoundedClient", MetadataClient)
    result = diagnostics.embedded_inventory("/dev/fixture")
    assert result["modules"][0]["status"] == TIMEOUT
    assert result["coverage_summary"] == {TIMEOUT: 1}
    assert commands == ["V", "N", "~DREST"]

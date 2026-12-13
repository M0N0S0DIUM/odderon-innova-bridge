import json
import unittest
from unittest.mock import patch

from odderon_innova_bridge.passive_capture import BoundedClient, capture_receipt, passive_capture


class FakePassiveClient:
    def __init__(self, frames=None, tx_hex="0x00000000", overrides=None):
        self.mode = "closed"
        self.commands = []
        self.tx_hex = tx_hex
        self._batches = list(frames or [])
        self.overrides = overrides or {}
        self.received = 0

    def send_cmd(self, command, timeout=1.0):
        self.commands.append(command)
        if command == "V":
            return "V0101"
        if command == "N":
            return "N5310"
        if command == "~DHOLD":
            self.mode = "closed"
            return "DIAGNOSTIC_HOLD"
        if command == "L":
            self.mode = "listen_only"
            return ""
        if command == "C":
            self.mode = "closed"
            return ""
        if command == "?":
            return json.dumps({
                "diagnostic_hold": True,
                "pro_unlocked": False,
                "wireless": "off",
                "bus": "hscan_p6_14",
                "bitrate": 500000,
                "tx_hex": self.tx_hex,
                "rx_hex": f"0x{self.received:08X}",
                "blocked_hex": "0x00000000",
                "can1_esr": "0x00000000",
                "can1_btr": "0x80380005" if self.mode == "listen_only" else "0x00380005",
                "mode": self.mode,
                **self.overrides.get(self.commands.count("?"), {}),
            })
        return ""

    def tokens(self, seconds):
        if self._batches:
            batch = self._batches.pop(0)
            self.received += len(batch)
            return iter(batch)
        return iter(())


class PassiveCaptureTests(unittest.TestCase):
    def test_listen_only_capture_never_opens_active_tx_and_records_unique_ids(self):
        client = FakePassiveClient(frames=[
            ["t17C8000105DC00000012", "t1838123400000000001A", "T18DAF107803415B3555555555"],
        ])
        now = [0.0]

        def clock():
            t = now[0]
            now[0] += 0.5
            return t

        events = []
        summary = passive_capture(client, 1.0, events.append, clock=clock)
        self.assertEqual(summary["mode"], "listen_only")
        self.assertEqual(summary["tx_frames"], 0)
        self.assertEqual(summary["total_frames"], 3)
        self.assertEqual(summary["unique_can_ids"], ["0x17c", "0x183", "0x18daf107"])
        self.assertNotIn("O", client.commands)
        self.assertIn("L", client.commands)
        self.assertIn("~DHOLD", client.commands)

    def test_nonzero_tx_counter_fails_closed(self):
        client = FakePassiveClient(tx_hex="0x00000001")
        with self.assertRaisesRegex(RuntimeError, "Unsafe or unexpected passive scanner state"):
            passive_capture(client, 1.0, lambda e: None)

    def _receipt(self, overrides, events, *, omit_close_status=False):
        # Use the production context manager with no device or serial I/O.
        usb = FakePassiveClient(frames=[["t17C8000105DC00000012"]], overrides=overrides)
        client = object.__new__(BoundedClient)
        client.held, client.fd = True, -1
        client.send_cmd, client.tokens = usb.send_cmd, usb.tokens

        def connect(port, record):
            client.record = (lambda event: None) if omit_close_status else record
            return client

        with patch("odderon_innova_bridge.passive_capture.BoundedClient", connect), \
                patch("odderon_innova_bridge.bounded_battery.os.close") as close:
            try:
                return capture_receipt("fake", 1, events.append, iter([0, .1, 1, 1]).__next__)
            finally:
                close.assert_called_once_with(-1)
                self.assertEqual(usb.commands[-2:], ["C", "?"])
                self.assertNotIn("O", usb.commands)

    def test_register_attestation_required_on_open_and_at_end(self):
        for sample in (2, 3):
            for register in (None, "0x00380005", "0xC0380005", "0x8038000B"):
                with self.subTest(sample=sample, register=register):
                    events = []
                    with self.assertRaisesRegex(RuntimeError, "Unsafe or unexpected"):
                        self._receipt({sample: {"can1_btr": register}}, events)
                    self.assertFalse(any("result" in e for e in events))

    def test_counter_regression_or_blocked_transmission_fails_receipt(self):
        for overrides in ({1: {"rx_hex": "0x00000001"}}, {3: {"rx_hex": "0x00000000"}},
                          {4: {"rx_hex": "0x00000000"}}, {4: {"blocked_hex": "0x00000001"}},
                          {4: {"tx_hex": "0x00000001"}}, {4: {"tx_hex": None}}):
            with self.subTest(overrides=overrides):
                events = []
                with self.assertRaisesRegex(RuntimeError, "Unsafe or unexpected"):
                    self._receipt(overrides, events)
                self.assertFalse(any("result" in e or "passive_summary" in e for e in events))

    def test_no_receipt_without_closed_status(self):
        events = []
        with self.assertRaisesRegex(RuntimeError, "Unsafe or unexpected"):
            self._receipt({}, events, omit_close_status=True)
        self.assertFalse(any("result" in e or "passive_summary" in e for e in events))

    def test_verified_close_precedes_success(self):
        events = []
        summary = self._receipt({}, events)
        self.assertEqual(summary["rx_counter_delta"], 1)
        self.assertEqual(events[-3]["final_status"]["mode"], "closed")
        self.assertEqual(events[-2], {"passive_summary": summary})
        self.assertEqual(events[-1], {"result": summary})

    def test_duration_bounds_enforced(self):
        client = FakePassiveClient()
        for bad in (0.5, 31.0):
            with self.assertRaises(ValueError):
                passive_capture(client, bad, lambda e: None)


if __name__ == "__main__":
    unittest.main()

import json
import unittest

from odderon_innova_bridge.passive_capture import passive_capture


class FakePassiveClient:
    def __init__(self, frames=None, tx_hex="0x0"):
        self.mode = "closed"
        self.commands = []
        self.tx_hex = tx_hex
        self._batches = list(frames or [])

    def send_cmd(self, command):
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
                "can1_esr": "0x0",
                "mode": self.mode,
            })
        return ""

    def tokens(self, seconds):
        if self._batches:
            return iter(self._batches.pop(0))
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
        client = FakePassiveClient(tx_hex="0x1")
        with self.assertRaisesRegex(RuntimeError, "Unsafe or unexpected passive scanner state"):
            passive_capture(client, 1.0, lambda e: None)

    def test_duration_bounds_enforced(self):
        client = FakePassiveClient()
        for bad in (0.5, 31.0):
            with self.assertRaises(ValueError):
                passive_capture(client, bad, lambda e: None)


if __name__ == "__main__":
    unittest.main()

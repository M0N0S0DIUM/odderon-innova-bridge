"""An isolated virtual CAN bus. ECUs release consecutive frames only on matched CTS."""
from collections import deque
from dataclasses import dataclass
import heapq
import itertools

from .diagnostic_transport import Address
from .slcan_bridge import CanFrame


@dataclass
class Transfer:
    rx: Address
    remaining: deque
    delay: float
    first_at: float


class VirtualVehicle:
    def __init__(self, scenario):
        if scenario.get("schema") != 1:
            raise ValueError("Unsupported simulator scenario version")
        self.exchanges = scenario["exchanges"]
        self.now = 0.0
        self.order = itertools.count()
        self.frames = []
        self.transfers = {}
        self.transmitted = []

    def begin(self):
        self.frames.clear()
        self.transfers.clear()

    def schedule(self, rx, data, at):
        heapq.heappush(self.frames, (at, next(self.order), CanFrame(rx.can_id, rx.extended, data, at)))

    @staticmethod
    def address(text):
        digits = text.removeprefix("0x")
        return Address(int(digits, 16), len(digits) > 3)

    def send_frame(self, address, data):
        self.transmitted.append((self.now, address, data))
        if data[0] == 0x30:
            transfer = self.transfers.get(address)
            if transfer and self.now >= transfer.first_at:
                if data[2] > 0x7F:
                    raise ValueError("Simulator expects millisecond flow-control separation")
                separation = max(transfer.delay, data[2] / 1000)
                block = data[1] or len(transfer.remaining)
                at = self.now
                for _ in range(min(block, len(transfer.remaining))):
                    at += separation
                    self.schedule(transfer.rx, transfer.remaining.popleft(), at)
                if not transfer.remaining:
                    del self.transfers[address]
            return
        request = data[1:1 + data[0]].hex().upper()
        for reply in self.exchanges.get(f"{address.label}/{request}", []):
            rx = self.address(reply["rx"])
            at = self.now + reply["delay_ms"] / 1000
            if "frame" in reply:
                self.schedule(rx, bytes.fromhex(reply["frame"]), at)
                continue
            payload = bytes.fromhex(reply["payload"])
            if not 1 <= len(payload) <= 4095:
                raise ValueError("Simulator payload must be 1–4095 bytes")
            if len(payload) <= 7:
                self.schedule(rx, bytes((len(payload),)) + payload, at)
                continue
            fc = self.address(reply["fc"])
            first = bytes((0x10 | len(payload) >> 8, len(payload) & 255)) + payload[:6]
            remaining = deque(bytes((0x20 | (i & 15),)) + payload[offset:offset + 7]
                              for i, offset in enumerate(range(6, len(payload), 7), 1))
            fault = reply.get("fault")
            if fault == "missing_cf":
                remaining.pop()
            elif fault == "wrong_sequence":
                remaining[0] = bytes((0x22,)) + remaining[0][1:]
            elif fault is not None:
                raise ValueError("Unknown simulator fault type")
            self.schedule(rx, first, at)
            self.transfers[fc] = Transfer(rx, remaining, reply.get("cf_ms", 5) / 1000, at)

    def receive(self, seconds):
        end = self.now + seconds
        while self.frames and self.frames[0][0] <= end:
            at, _, frame = heapq.heappop(self.frames)
            self.now = max(self.now, at)
            yield frame
        self.now = end

    def finish(self):
        pass

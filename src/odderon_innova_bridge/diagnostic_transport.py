"""Bounded, receive-side classic CAN ISO-TP for allowlisted diagnostic reads."""
from dataclasses import dataclass, field
from collections import deque
import time

from .diagnostic_contract import DEFAULT_TIMING
from .slcan_bridge import CanFrame


@dataclass(frozen=True)
class Address:
    can_id: int
    extended: bool = False

    @property
    def label(self):
        return f"0x{self.can_id:08X}" if self.extended else f"0x{self.can_id:03X}"


@dataclass
class Reply:
    payloads: list[bytes] = field(default_factory=list)
    error: str | None = None
    remaining: int = 0
    sequence: int = 1
    frames_in_block: int = 0
    buffer: bytearray = field(default_factory=bytearray)
    expires: float = 0.0
    pending_count: int = 0
    timed_out: bool = False

    def awaiting_final(self):
        return bool(self.remaining or (self.payloads and self.payloads[-1][:1] == b"\x7f"
                                       and self.payloads[-1][-1] == 0x78))

    def expire(self, now):
        if self.error or self.timed_out or not self.awaiting_final() or now < self.expires:
            return
        if self.remaining:
            self.error = "Incomplete ISO-TP message"
        else:
            self.timed_out = True


def request_allowed(request):
    return (request in (b"\x03", b"\x07", b"\x0a", b"\x19\x0a")
            or (len(request) == 2 and request[0] in (1, 6, 9))
            or (len(request) == 3 and request[0] == 0x22)
            or (len(request) == 3 and request[:2] in (b"\x19\x01", b"\x19\x02")
                and request[2] != 0))


def functional_route(rx):
    """Only documented OBD response ranges may generate functional flow control."""
    if rx.extended and rx.can_id & 0xFFFFFF00 == 0x18DAF100 and rx.can_id & 0xFF != 0xF1:
        return Address(0x18DA00F1 | ((rx.can_id & 0xFF) << 8), True)
    if not rx.extended and 0x7E8 <= rx.can_id <= 0x7EF:
        return Address(rx.can_id - 8)


def matches(payload, request):
    if payload[:2] == bytes((0x7F, request[0])):
        return True
    if payload[:1] != bytes((request[0] + 0x40,)):
        return False
    return payload[1:len(request)] == request[1:] if request[0] in (1, 6, 9, 0x22) else (
        request[0] != 0x19 or payload[1:2] == request[1:2])


def transact(io, tx, request, *, expected=None, timing=DEFAULT_TIMING,
             record=lambda event: None, clock=time.monotonic):
    """Receive classic CAN ISO-TP up to 4095 bytes, with independently timed peers."""
    if not request_allowed(request):
        raise ValueError("Request outside diagnostic read allowlist")
    if expected is None and tx not in (Address(0x18DB33F1, True), Address(0x7DF)):
        raise ValueError("Physical transactions require an explicit response address")

    def send(address, data, event):
        padded = data.ljust(8, b"\x55")
        record({"event": event, "id": address.label, "data_hex": padded.hex()})
        io.send_frame(address, padded)

    def flow(address):
        send(address, bytes((0x30, timing.block_size, timing.stmin_ms)), "flow_control")

    io.begin()
    start = clock()
    send(tx, bytes((len(request),)) + request, "request")
    initial_end = start + timing.p2_ms / 1000
    hard_end = start + timing.deadline_ms / 1000
    replies = {}
    while (now := clock()) < hard_end:
        for reply in replies.values():
            reply.expire(now)
        open_peers = [peer.expires for peer in replies.values()
                      if not peer.error and not peer.timed_out and peer.awaiting_final()]
        if not open_peers and (now >= initial_end or expected in replies):
            break
        next_event = min([hard_end, *open_peers, *([initial_end] if now < initial_end else [])])
        for frame in io.receive(min(0.015, next_event - now)):
            received = clock()
            if received > hard_end:
                break
            rx = Address(frame.can_id, frame.extended)
            fc_address = (tx if rx == expected else None) if expected else (
                functional_route(rx) if rx.extended == tx.extended else None)
            if fc_address is None:
                continue
            reply = replies.get(rx)
            if reply:
                reply.expire(received)
                if reply.error or reply.timed_out or (reply.payloads and not reply.awaiting_final()):
                    continue
            elif received > initial_end:
                continue
            data = frame.data
            record({"event": "response_frame", **frame.to_dict()})
            if not data:
                if expected:
                    replies[rx] = Reply(error="Empty CAN frame at response address")
                continue
            kind, low = data[0] >> 4, data[0] & 15
            if kind in (0, 1):
                prefix = data[2:] if kind else data[1:1 + low]
                if not matches(prefix, request):
                    continue
                if reply is None:
                    if len(replies) == 32:
                        raise RuntimeError("ISO-TP responder capacity exceeded")
                    reply = replies[rx] = Reply()
                if reply.remaining:
                    reply.error = "New ISO-TP message before previous message completed"
                elif kind == 0:
                    if not 1 <= low <= 7 or len(data) <= low or (prefix[0] == 0x7F and low != 3):
                        reply.error = "Malformed ISO-TP single frame"
                    else:
                        reply.payloads.append(prefix)
                        if reply.awaiting_final():
                            reply.pending_count += 1
                            reply.expires = received + timing.p2_star_ms / 1000
                            if reply.pending_count > timing.max_pending:
                                reply.timed_out = True
                else:
                    total = (low << 8) | data[1]
                    if len(data) != 8 or total < 8 or prefix[0] == 0x7F:
                        reply.error = "Invalid or unsupported ISO-TP first frame"
                    else:
                        reply.remaining = total - 6
                        reply.buffer = bytearray(prefix)
                        reply.sequence = 1
                        reply.frames_in_block = 0
                        reply.expires = received + timing.n_cr_ms / 1000
                        flow(fc_address)
            elif kind == 2 and reply and reply.remaining:
                size = min(7, reply.remaining)
                if low != reply.sequence or len(data) <= size:
                    reply.error = "ISO-TP sequence or length mismatch"
                    continue
                reply.buffer.extend(data[1:1 + size])
                reply.remaining -= size
                reply.sequence = (low + 1) & 15
                reply.frames_in_block += 1
                reply.expires = received + timing.n_cr_ms / 1000
                if not reply.remaining:
                    reply.payloads.append(bytes(reply.buffer))
                elif reply.frames_in_block == timing.block_size:
                    reply.frames_in_block = 0
                    flow(fc_address)
    io.finish()
    for reply in replies.values():
        reply.expire(float("inf"))
    return replies


class Replay:
    """Request-keyed frames with virtual time. Uses the same receiver as serial I/O."""
    def __init__(self, exchanges):
        self.exchanges = exchanges
        self.now = 0.0

    def begin(self):
        self.frames = []
        self.start = self.now

    def send_frame(self, address, data):
        if data[0] == 0x30:
            return
        key = address.label + "/" + data[1:1 + data[0]].hex().upper()
        self.frames = deque(sorted(self.exchanges.get(key, []), key=lambda frame: frame["at"]))

    def receive(self, seconds):
        end = self.now + seconds
        while self.frames and self.start + self.frames[0]["at"] <= end:
            frame = self.frames.popleft()
            self.now = max(self.now, self.start + frame["at"])
            yield CanFrame(int(frame["id"], 16), frame["extended"],
                           bytes.fromhex(frame["data"]), self.now)
        self.now = end

    def finish(self):
        pass

"""Strictly passive hardware Listen-Only (SILM=1) CAN capture under V0101 ~DHOLD.

Verifies the source-identified Odderon 5310 CAN Bridge (1209:0d53, serial 53100001,
firmware V0101), arms ~DHOLD (disabling wireless, PRO write mode, and standalone
polling), requests CAN1 Listen-Only mode and records raw frames to a new JSONL
receipt. Samples of the controller register and resettable TX counter cannot
independently prove electrical silence between checks or before host attachment.
"""
from __future__ import annotations

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import re
import time

from .bounded_battery import BoundedClient
from .slcan_bridge import parse_slcan_frame


def _validate_status(status, expected_mode: str, minimum_rx: int = 0):
    # V0101 can1_open(1, 500000) sets SILM, clears LBKM and uses 0x00380005.
    # The closed controller may retain an earlier bit timing register.
    if (
        not isinstance(status, dict)
        or status.get("diagnostic_hold") is not True
        or status.get("pro_unlocked") is not False
        or status.get("wireless") != "off"
        or status.get("bus") != "hscan_p6_14"
        or status.get("bitrate") != 500000
        or status.get("mode") != expected_mode
        or status.get("tx_hex") != "0x00000000"
        or status.get("blocked_hex") != "0x00000000"
        or status.get("can1_esr") != "0x00000000"
        or not isinstance(status.get("rx_hex"), str)
        or not re.fullmatch(r"0x[0-9a-fA-F]{8}", status["rx_hex"])
        or int(status["rx_hex"], 16) < minimum_rx
        or (expected_mode == "listen_only" and status.get("can1_btr") != "0x80380005")
    ):
        raise RuntimeError(f"Unsafe or unexpected passive scanner state: {status}")
    return status


def check_passive_status(client, expected_mode: str, minimum_rx: int = 0):
    return _validate_status(json.loads(client.send_cmd("?")), expected_mode, minimum_rx)


def passive_capture(client, duration_s: float, record, clock=time.monotonic):
    """Collect a provisional window. Only capture_receipt verifies closure."""
    if not 1.0 <= duration_s <= 30.0:
        raise ValueError("Passive capture duration must be between 1 and 30 seconds")
    if client.send_cmd("V") not in ("V0101", "V0102", "V0110", "V0111") or client.send_cmd("N") != "N5310":
        raise RuntimeError("Diagnostic-hold firmware and N5310 required")
    if client.send_cmd("~DHOLD") != "DIAGNOSTIC_HOLD":
        raise RuntimeError("Diagnostic hold not acknowledged")
    before = check_passive_status(client, "closed")
    if client.send_cmd("S6") or client.send_cmd("L"):
        raise RuntimeError("Failed to open CAN1 in hardware Listen-Only mode")
    open_status = check_passive_status(client, "listen_only", int(before["rx_hex"], 16))
    record({"passive_open": open_status})

    counts: Counter[str] = Counter()
    total_frames = 0
    started = clock()
    deadline = started + duration_s
    while True:
        remaining = deadline - clock()
        if remaining <= 0:
            break
        for line in client.tokens(min(0.25, remaining)):
            frame = parse_slcan_frame(line, now=time.time())
            if frame is None:
                if line:
                    raise RuntimeError(f"Unexpected non-frame USB line during listen-only capture: {line!r}")
                continue
            can_id = f"0x{frame.can_id:08x}" if frame.extended else f"0x{frame.can_id:03x}"
            counts[can_id] += 1
            total_frames += 1
            record({
                "frame": {
                    "id": can_id,
                    "extended": frame.extended,
                    "dlc": len(frame.data),
                    "data_hex": frame.data.hex(),
                }
            })

    initial_rx = int(open_status["rx_hex"], 16)
    after_status = check_passive_status(client, "listen_only", initial_rx + total_frames)
    final_rx = int(after_status["rx_hex"], 16)
    summary = {
        "mode": "listen_only",
        "duration_s": round(clock() - started, 3),
        "total_frames": total_frames,
        "unique_can_ids": sorted(counts),
        "frame_counts": dict(sorted(counts.items())),
        "tx_frames": int(after_status["tx_hex"], 16),
        "rx_counter_after": final_rx,
        "rx_counter_delta": final_rx - initial_rx,
    }
    return summary


def capture_receipt(port, duration_s, record, clock=time.monotonic):
    """Require the shared client's post-close receipt before declaring success."""
    closed = None

    def observe(event):
        nonlocal closed
        record(event)
        if "final_status" in event:
            closed = event["final_status"]

    with BoundedClient(port, observe) as client:
        summary = passive_capture(client, duration_s, record, clock)
    _validate_status(closed, "closed", summary["rx_counter_after"])
    record({"passive_summary": summary})
    record({"result": summary})
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="Explicit /dev/serial/by-id/... device path")
    parser.add_argument("--duration", type=float, default=5.0, help="Listen-only capture duration in seconds (1..30)")
    parser.add_argument("--output", type=Path, required=True, help="New exclusive-create JSONL receipt path")
    args = parser.parse_args()
    os.umask(0o077)
    with args.output.open("x") as stream:
        def record(event):
            stream.write(json.dumps({"epoch": time.time(), **event}) + "\n")
            stream.flush()
            os.fsync(stream.fileno())

        try:
            capture_receipt(args.port, args.duration, record)
        except Exception as exc:
            record({"stopped": type(exc).__name__, "reason": str(exc)})
            raise


if __name__ == "__main__":
    main()

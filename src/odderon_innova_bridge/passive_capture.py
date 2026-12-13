"""Strictly passive hardware Listen-Only (SILM=1) CAN capture under V0101 ~DHOLD.

Verifies the source-identified Odderon 5310 CAN Bridge (1209:0d53, serial 53100001,
firmware V0101), arms ~DHOLD (disabling wireless, PRO write mode, and standalone
polling), opens CAN1 strictly in hardware Listen-Only mode (`L`, SILM=1 — physically
unable to transmit or ACK on the bus), records raw frames to an exclusive-create
JSONL receipt, and verifies CAN close with zero transmitted frames throughout.
"""
from __future__ import annotations

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import time

from .bounded_battery import BoundedClient
from .slcan_bridge import parse_slcan_frame


def check_passive_status(client, expected_mode: str):
    status = json.loads(client.send_cmd("?"))
    if (
        not status.get("diagnostic_hold")
        or status["pro_unlocked"]
        or status["wireless"] != "off"
        or status["bus"] != "hscan_p6_14"
        or status["bitrate"] != 500000
        or int(status["tx_hex"], 16) != 0
        or int(status["can1_esr"], 16) != 0
        or status["mode"] != expected_mode
    ):
        raise RuntimeError(f"Unsafe or unexpected passive scanner state: {status}")
    return status


def passive_capture(client, duration_s: float, record, clock=time.monotonic):
    if not 1.0 <= duration_s <= 30.0:
        raise ValueError("Passive capture duration must be between 1 and 30 seconds")
    if client.send_cmd("V") != "V0101" or client.send_cmd("N") != "N5310":
        raise RuntimeError("Diagnostic-hold V0101/N5310 firmware required")
    if client.send_cmd("~DHOLD") != "DIAGNOSTIC_HOLD":
        raise RuntimeError("Diagnostic hold not acknowledged")
    check_passive_status(client, "closed")
    if client.send_cmd("S6") or client.send_cmd("L"):
        raise RuntimeError("Failed to open CAN1 in hardware Listen-Only mode")
    open_status = check_passive_status(client, "listen_only")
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

    after_status = check_passive_status(client, "listen_only")
    summary = {
        "mode": "listen_only",
        "duration_s": round(clock() - started, 3),
        "total_frames": total_frames,
        "unique_can_ids": sorted(counts),
        "frame_counts": dict(sorted(counts.items())),
        "tx_frames": int(after_status["tx_hex"], 16),
    }
    record({"passive_summary": summary})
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
            with BoundedClient(args.port, record) as client:
                summary = passive_capture(client, args.duration, record)
            record({"result": summary})
        except Exception as exc:
            record({"stopped": type(exc).__name__, "reason": str(exc)})
            raise


if __name__ == "__main__":
    main()

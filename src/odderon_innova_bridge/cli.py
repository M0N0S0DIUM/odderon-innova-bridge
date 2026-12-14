"""CLI entry point for odderon-innova-bridge (strictly read-only)."""

from __future__ import annotations

import argparse
import asyncio
import json
import sys
from pathlib import Path
from typing import Any

from .ble_transport import (
    dump_ble_gatt,
    passive_ble_listen,
    probe_ble_readonly,
    pull_hht_notifications,
    scan_innova_ble,
    stream_ble_live_pids,
)
from .capture import PacketLogger, decode_captured_event, iter_btsnoop_att_events, load_capture_jsonl
from .dtc_lookup import describe_dtc
from .hid_protocol import decode_hid_report_descriptor
from .mqtt_pub import publish_json
from .signal_analyzer import (
    analyze_captures,
    export_route_geojson,
    export_route_map_html,
    render_analysis_markdown,
    render_blackbox_summary_markdown,
    summarize_blackbox_records,
)
from .slcan_bridge import (
    discover_obd_pids,
    discover_vehicle_deep,
    generate_inspection_report,
    manage_5310_blackbox,
    poll_obd_mode01,
    query_can_status,
    read_ecu_info_uds22,
    read_freeze_frame,
    read_im_readiness,
    read_obd_dtcs,
    read_obd_mode06,
    read_obd_vin,
    run_battery_health_test,
    run_live_tui,
    send_uds_command,
    set_5310_backlight,
    set_5310_view,
    sniff_can_listen_only,
    stream_obd_mode01,
)
from .usb_transport import discover_usb_devices, read_usb_system_info


def _emit(payload: Any, mqtt_broker: str | None = None, mqtt_topic: str | None = None) -> None:
    print(json.dumps(payload, indent=2))
    if mqtt_broker and mqtt_topic:
        publish_json(mqtt_broker, mqtt_topic, payload if isinstance(payload, dict) else {"data": payload})


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="innova-bridge",
        description="Read-only USB HID & BLE interoperability CLI for Innova 5310 CarScan Inspector.",
    )
    p.add_argument("--mqtt-broker", help="Optional MQTT broker host to publish JSON result")
    p.add_argument("--mqtt-topic", default="odderon/innova/5310", help="MQTT topic (default: odderon/innova/5310)")
    p.add_argument("--log-packets", help="Optional JSONL path to log raw TX/RX packets")
    sub = p.add_subparsers(dest="cmd", required=True)

    d = sub.add_parser("discover", help="Discover Innova 5310 over USB sysfs and BLE advertisements")
    d.add_argument("--ble-timeout", type=float, default=5.0)
    d.add_argument("--skip-ble", action="store_true")

    u = sub.add_parser("usb-info", help="Read verified USB HID SystemInfo (0x04) & CustomerId (0x63)")
    u.add_argument("--hidraw", help="Explicit /dev/hidrawX path")

    hd = sub.add_parser("decode-hid", help="Decode an Innova HID report descriptor from hex file or hex string")
    hd.add_argument("source", help="Path to .hex file or raw hex string")

    bs = sub.add_parser("ble-scan", help="Scan for Innova CarScan BLE advertisements")
    bs.add_argument("--timeout", type=float, default=6.0)
    bs.add_argument("--all", action="store_true", help="Include non-Innova BLE devices")

    bg = sub.add_parser("ble-gatt", help="Connect via BlueZ Bearer.LE1 and dump GATT table (read-only)")
    bg.add_argument("address", help="BLE MAC address (e.g. 8C:CE:4E:BC:D4:86)")
    bg.add_argument("--timeout", type=float, default=8.0)

    bl = sub.add_parser("ble-listen", help="Passively subscribe to 0xFFE4 notifications (writes zero bytes)")
    bl.add_argument("address", help="BLE MAC address")
    bl.add_argument("--duration", type=float, default=10.0)

    bp = sub.add_parser("ble-probe", help="Run SDK-verified read-only VCI probe (0xE7, 0xE5, 0xE1, 0x81, 0x40, 0x41)")
    bp.add_argument("address", help="BLE MAC address (e.g. 8C:CE:4E:BC:D4:86)")

    blive = sub.add_parser("ble-live", help="Stream read-only Mode 01 live PIDs via verified VCI 0x42/0x46 sequence")
    blive.add_argument("address", help="BLE MAC address (e.g. 8C:CE:4E:BC:D4:86)")
    blive.add_argument("--pids", default="0D,0C,05,5B,42", help="Comma-separated hex Mode 01 PIDs (default: 0D,0C,05,5B,42)")
    blive.add_argument("--interval-ms", type=int, default=500)
    blive.add_argument("--duration", type=float, default=10.0)

    bhht = sub.add_parser("ble-hht-pull", help="Register HHT vehicle data notifications (0xCE) and decode 0xDA 0xC1 blocks")
    bhht.add_argument("address", help="BLE MAC address (e.g. 8C:CE:4E:BC:D4:86)")
    bhht.add_argument("--duration", type=float, default=10.0)

    rp = sub.add_parser("replay", help="Decode an offline JSONL packet capture")
    rp.add_argument("jsonl_path", help="Path to packet capture JSONL")

    bt = sub.add_parser("parse-btsnoop", help="Extract 0xFFE4/0xFFE9 ATT frames from Android btsnoop_hci.log")
    bt.add_argument("btsnoop_path", help="Path to btsnoop_hci.log")
    bt.add_argument("--out-jsonl", help="Write extracted ATT events to JSONL")
    bt.add_argument("--all-handles", action="store_true", help="Include all ATT handles, not just 0x0029/0x002c")

    cs = sub.add_parser("can-status", help="Query Odderon 5310 CAN Bridge (1209:0d53) status, U6 PHY echo & loopback")
    cs.add_argument("--port", help="Explicit /dev/ttyACMx path")

    csn = sub.add_parser("can-sniff", help="Passively sniff raw CAN frames in hardware Listen-Only mode (SILM=1)")
    csn.add_argument("--duration", type=float, default=5.0)
    csn.add_argument("--bitrate", type=int, default=500000, choices=[250000, 500000])
    csn.add_argument("--port", help="Explicit /dev/ttyACMx path")

    co = sub.add_parser("can-obd", help="Poll strictly read-only SAE J1979 Mode 01 PIDs over CAN1")
    co.add_argument("--pids", default="0C,0D,05,5B,42,2F", help="Comma-separated hex Mode 01 PIDs")
    co.add_argument("--bitrate", type=int, default=500000, choices=[250000, 500000])
    co.add_argument("--std11", action="store_true", help="Use 11-bit 0x7DF instead of 29-bit Honda 0x18DB33F1")
    co.add_argument("--port", help="Explicit /dev/ttyACMx path")

    cst = sub.add_parser("can-stream", help="Continuously stream read-only Mode 01 telemetry (JSONL / MQTT)")
    cst.add_argument("--pids", default="0D,5B,0C,2F,05,42,11", help="Comma-separated hex Mode 01 PIDs")
    cst.add_argument("--bitrate", type=int, default=500000, choices=[250000, 500000])
    cst.add_argument("--std11", action="store_true", help="Use 11-bit 0x7DF instead of 29-bit 0x18DB33F1")
    cst.add_argument("--interval", type=float, default=0.5, help="Seconds between poll cycles (default: 0.5)")
    cst.add_argument("--duration", type=float, help="Optional total run duration in seconds")
    cst.add_argument("--count", type=int, help="Optional fixed number of samples to capture")
    cst.add_argument("--jsonl", help="Optional path to append JSONL telemetry snapshots")
    cst.add_argument("--port", help="Explicit /dev/ttyACMx path")

    cdp = sub.add_parser("can-discover-pids", help="Discover all supported Mode 01 PIDs across responding ECUs")
    cdp.add_argument("--bitrate", type=int, default=500000, choices=[250000, 500000])
    cdp.add_argument("--std11", action="store_true", help="Use 11-bit 0x7DF instead of 29-bit 0x18DB33F1")
    cdp.add_argument("--port", help="Explicit /dev/ttyACMx path")

    cdt = sub.add_parser("can-dtcs", help="Read MIL + Stored (03), Pending (07), Permanent (0A) DTCs (read-only)")
    cdt.add_argument("--bitrate", type=int, default=500000, choices=[250000, 500000])
    cdt.add_argument("--std11", action="store_true", help="Use 11-bit 0x7DF instead of 29-bit 0x18DB33F1")
    cdt.add_argument("--port", help="Explicit /dev/ttyACMx path")

    cvin = sub.add_parser("can-vin", help="Read vehicle VIN via Mode 09 PID 02 (ISO-TP multi-frame, read-only)")
    cvin.add_argument("--bitrate", type=int, default=500000, choices=[250000, 500000])
    cvin.add_argument("--std11", action="store_true", help="Use 11-bit 0x7DF instead of 29-bit 0x18DB33F1")
    cvin.add_argument("--port", help="Explicit /dev/ttyACMx path")

    csa = sub.add_parser("can-scan-all", help="Profile-based read-only ECU inventory with explicit coverage")
    source = csa.add_mutually_exclusive_group(required=True)
    source.add_argument("--replay", type=Path, help="Simulated request-keyed CAN responses; no USB access")
    source.add_argument("--confirmation", type=Path, help="Fresh stationary operator authorization JSON")
    csa.add_argument("--profile", type=Path, help="Vehicle profile JSON (default: 2024 Accord EX-L Hybrid)")
    csa.add_argument("--output", type=Path, required=True, help="New private JSONL evidence and inventory file")
    csa.add_argument("--port", help="Scanner's exclusive /dev/ttyACMx path for an authorized live scan")
    csa.add_argument("--samples", type=int, choices=range(4), default=0,
                     help="Samples per advertised battery-related PID")

    cei = sub.add_parser("can-ecu-info", help="Read-only ISO 14229 UDS 0x22 ECU identity sweep (VIN, part/SW/HW numbers)")
    cei.add_argument("--dids", default="F190,F187,F189,F18C,F191,F197", help="Comma-separated 16-bit hex DIDs")
    cei.add_argument("--bitrate", type=int, default=500000, choices=[125000, 250000, 500000])
    cei.add_argument("--std11", action="store_true", help="Use 11-bit standard CAN IDs (default: 29-bit)")
    cei.add_argument("--mscan", action="store_true", help="Use MS-CAN OBD-II pins 3 & 11 (default: HS-CAN pins 6 & 14)")
    cei.add_argument("--port", help="Explicit /dev/ttyACMx path")

    cuds = sub.add_parser(
        "can-uds",
        help="Send an ISO 14229 UDS request (read-only immediate; writes require --i-understand-risks + 5310 Pro Unlock)",
    )
    cuds.add_argument("tx_id", help="Target CAN ID in hex (e.g. 18DA10F1, 18DB33F1, 7E0, 7DF)")
    cuds.add_argument("payload_hex", help="UDS payload bytes in hex (e.g. 22F190, 1003, 1103, 14FFFFFF, 2F..., 31...)")
    cuds.add_argument("--bitrate", type=int, default=500000, choices=[125000, 250000, 500000])
    cuds.add_argument("--mscan", action="store_true", help="Use MS-CAN OBD-II pins 3 & 11 (default: HS-CAN pins 6 & 14)")
    cuds.add_argument("--wait", type=float, default=0.35, help="Response timeout in seconds (default: 0.35)")
    cuds.add_argument(
        "--i-understand-risks",
        action="store_true",
        help="Acknowledge risk for write/control UDS services (10/11/14/2E/2F/31); ALSO requires physical 5310 Pro Unlock",
    )
    cuds.add_argument("--port", help="Explicit /dev/ttyACMx path")

    crdy = sub.add_parser("can-readiness", help="Read full SAE J1979 I/M Smog/Emissions Readiness monitors & MIL distance")
    crdy.add_argument("--bitrate", type=int, default=500000, choices=[250000, 500000])
    crdy.add_argument("--std11", action="store_true", help="Use 11-bit 0x7DF instead of 29-bit 0x18DB33F1")
    crdy.add_argument("--port", help="Explicit /dev/ttyACMx path")

    cff = sub.add_parser("can-freeze-frame", help="Read SAE J1979 Mode 02 Freeze Frame snapshot (fault trigger + telemetry)")
    cff.add_argument("--frame", type=int, default=0, help="Freeze frame index (default: 0)")
    cff.add_argument("--bitrate", type=int, default=500000, choices=[250000, 500000])
    cff.add_argument("--std11", action="store_true", help="Use 11-bit 0x7DF instead of 29-bit 0x18DB33F1")
    cff.add_argument("--port", help="Explicit /dev/ttyACMx path")

    cbat = sub.add_parser("can-battery-test", help="Run live 12V battery / cranking sag / alternator-DC-DC health test")
    cbat.add_argument("--duration", type=float, default=10.0, help="Test window in seconds (default: 10)")
    cbat.add_argument("--bitrate", type=int, default=500000, choices=[250000, 500000])
    cbat.add_argument("--std11", action="store_true", help="Use 11-bit 0x7DF instead of 29-bit 0x18DB33F1")
    cbat.add_argument("--port", help="Explicit /dev/ttyACMx path")

    ctui = sub.add_parser("can-live-tui", help="Launch live ANSI terminal telemetry dashboard (Ctrl+C to exit)")
    ctui.add_argument("--interval", type=float, default=0.4, help="Refresh interval seconds (default: 0.4)")
    ctui.add_argument("--bitrate", type=int, default=500000, choices=[250000, 500000])
    ctui.add_argument("--std11", action="store_true", help="Use 11-bit 0x7DF instead of 29-bit 0x18DB33F1")
    ctui.add_argument("--port", help="Explicit /dev/ttyACMx path")

    cv = sub.add_parser("can-view", help="Switch 5310 TFT LCD view (cluster/monitor/dtcs/wireless/service/graph/readiness/menu/blackbox/toggle)")
    cv.add_argument("view", choices=["cluster", "monitor", "dtcs", "wireless", "service", "graph", "readiness", "menu", "blackbox", "toggle"])
    cv.add_argument("--port", help="Explicit /dev/ttyACMx path")

    cbl = sub.add_parser("can-backlight", help="Turn 5310 display/backlight on or off (Stealth Mode)")
    cbl.add_argument("state", choices=["on", "off"])
    cbl.add_argument("--port", help="Explicit /dev/ttyACMx path")

    cbb = sub.add_parser("can-blackbox", help="Inspect, dump/export JSONL, summarize, or clear the 5310 896 KB Flash black-box logger")
    cbb.add_argument("--dump", action="store_true", help="Print stored black-box records as JSON")
    cbb.add_argument("--export", help="Export all stored black-box records to a JSONL file")
    cbb.add_argument("--summary", action="store_true", help="Print EV/ICE/HV/thermal/12V trip summary (Markdown)")
    cbb.add_argument("--file", help="Summarize an existing local black-box JSONL file offline (no 5310 required)")
    cbb.add_argument("--clear", action="store_true", help="Erase all Bank-2 black-box sectors")
    cbb.add_argument("--port", help="Explicit /dev/ttyACMx path")

    cm6 = sub.add_parser("can-mode06", help="Read Mode 06 on-board monitoring test results & per-cylinder misfire counts")
    cm6.add_argument("--mids", help="Comma-separated hex MIDs (default: auto-discover)")
    cm6.add_argument("--misfires-only", action="store_true", help="Query only misfire MIDs (0xA1..0xAD)")
    cm6.add_argument("--bitrate", type=int, default=500000, choices=[250000, 500000])
    cm6.add_argument("--std11", action="store_true", help="Use 11-bit 0x7DF instead of 29-bit 0x18DB33F1")
    cm6.add_argument("--port", help="Explicit /dev/ttyACMx path")

    crep = sub.add_parser("can-report", help="Run a one-command customer vehicle inspection (VIN, DTCs, Smog, Misfires, Trims, 12V)")
    crep.add_argument("--out", help="Optional Markdown file path to save the formatted inspection report")
    crep.add_argument("--bitrate", type=int, default=500000, choices=[125000, 250000, 500000])
    crep.add_argument("--std11", action="store_true", help="Use 11-bit 0x7DF instead of 29-bit 0x18DB33F1")
    crep.add_argument("--mscan", action="store_true", help="Switch U6 mux to MS-CAN (pins 3 & 11)")
    crep.add_argument("--skip-battery", action="store_true", help="Skip the 5-second 12V battery/charging check")
    crep.add_argument("--battery-duration", type=float, default=5.0, help="Battery test duration seconds (default: 5)")
    crep.add_argument("--port", help="Explicit /dev/ttyACMx path")

    cdtc = sub.add_parser("dtc-lookup", help="Offline SAE J2012 & Honda/Acura DTC code description lookup")
    cdtc.add_argument("codes", nargs="+", help="One or more DTC codes (e.g. P0420 P1456 P0A80 U1280)")

    cdeep = sub.add_parser("can-discover-deep", help="Strictly read-only deep harvester: all Mode 01/09 PIDs + UDS 0x22 DID sweep + optional passive CAN sniff")
    cdeep.add_argument("--did-ranges", default="F180-F1A0,2000-203F,7000-7040,0100-013F", help="Comma-separated hex UDS 0x22 DID ranges to probe")
    cdeep.add_argument("--sniff", type=float, default=0.0, help="Optional passive listen-only CAN sniff seconds before polling")
    cdeep.add_argument("--out", help="Output JSONL file path for all raw discovered data points")
    cdeep.add_argument("--bitrate", type=int, default=500000, choices=[125000, 250000, 500000])
    cdeep.add_argument("--std11", action="store_true", help="Use 11-bit 0x7DF instead of 29-bit 0x18DB33F1")
    cdeep.add_argument("--mscan", action="store_true", help="Switch U6 mux to MS-CAN (pins 3 & 11)")
    cdeep.add_argument("--port", help="Explicit /dev/ttyACMx path")

    can = sub.add_parser("can-analyze", help="Offline mystery PID / UDS 0x22 correlator & trip analyzer (accepts JSONL files or folders)")
    can.add_argument("paths", nargs="+", help="One or more JSONL files or directories containing drive/discovery captures")
    can.add_argument("--top", type=int, default=20, help="Maximum top correlations to report (default: 20)")
    can.add_argument("--min-r", type=float, default=0.45, help="Minimum |r| Pearson correlation threshold (default: 0.45)")
    can.add_argument("--out", help="Optional Markdown file path to save the analysis report")
    can.add_argument("--map", help="Optional HTML file path to export interactive EV/ICE/Regen/Grade Leaflet route map")
    can.add_argument("--geojson", help="Optional GeoJSON file path to export GPS + telemetry route features")
    can.add_argument("--json", action="store_true", help="Output raw JSON instead of formatted Markdown")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    logger = PacketLogger(args.log_packets) if args.log_packets else None

    if args.cmd == "discover":
        usb_devs = [d.to_dict() for d in discover_usb_devices()]
        ble_devs = [] if args.skip_ble else [b.to_dict() for b in asyncio.run(scan_innova_ble(timeout=args.ble_timeout))]
        _emit({"usb": usb_devs, "ble": ble_devs}, args.mqtt_broker, args.mqtt_topic)
        return 0

    if args.cmd == "usb-info":
        info = read_usb_system_info(hidraw_path=args.hidraw, logger=logger)
        _emit(info.to_dict(), args.mqtt_broker, args.mqtt_topic)
        return 0

    if args.cmd == "decode-hid":
        src = Path(args.source)
        hex_str = src.read_text(encoding="utf-8").strip() if src.exists() else args.source.strip()
        raw = bytes.fromhex(hex_str.replace(" ", "").replace("\n", ""))
        specs = decode_hid_report_descriptor(raw)
        _emit(
            {
                "length_bytes": len(raw),
                "reports": [
                    {"report_id": f"0x{s.report_id:02x}", "kind": s.kind, "payload_bytes": s.payload_bytes}
                    for s in specs
                ],
            }
        )
        return 0

    if args.cmd == "ble-scan":
        devs = [d.to_dict() for d in asyncio.run(scan_innova_ble(timeout=args.timeout, all_devices=args.all))]
        _emit({"ble": devs}, args.mqtt_broker, args.mqtt_topic)
        return 0

    if args.cmd == "ble-gatt":
        dump = asyncio.run(dump_ble_gatt(args.address, timeout=args.timeout))
        _emit(dump, args.mqtt_broker, args.mqtt_topic)
        return 0

    if args.cmd == "ble-listen":
        frames = asyncio.run(passive_ble_listen(args.address, duration_s=args.duration, logger=logger))
        _emit({"address": args.address, "frames": frames}, args.mqtt_broker, args.mqtt_topic)
        return 0

    if args.cmd == "ble-probe":
        result = asyncio.run(probe_ble_readonly(args.address, logger=logger))
        _emit(result, args.mqtt_broker, args.mqtt_topic)
        return 0

    if args.cmd == "ble-live":
        pids = [int(p.strip(), 16) for p in args.pids.split(",") if p.strip()]
        result = asyncio.run(
            stream_ble_live_pids(
                args.address,
                pids=pids,
                interval_ms=args.interval_ms,
                duration_s=args.duration,
                logger=logger,
            )
        )
        _emit(result, args.mqtt_broker, args.mqtt_topic)
        return 0

    if args.cmd == "ble-hht-pull":
        result = asyncio.run(pull_hht_notifications(args.address, duration_s=args.duration, logger=logger))
        _emit(result, args.mqtt_broker, args.mqtt_topic)
        return 0

    if args.cmd == "replay":
        events = load_capture_jsonl(args.jsonl_path)
        decoded = [decode_captured_event(e) for e in events]
        _emit({"count": len(decoded), "events": decoded}, args.mqtt_broker, args.mqtt_topic)
        return 0

    if args.cmd == "parse-btsnoop":
        handles = set() if args.all_handles else None
        events = list(iter_btsnoop_att_events(args.btsnoop_path, handles=handles))
        if args.out_jsonl:
            out = Path(args.out_jsonl)
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_text("\n".join(json.dumps(e.to_dict()) for e in events) + ("\n" if events else ""), encoding="utf-8")
        _emit({"count": len(events), "events": [e.to_dict() for e in events[:50]]})
        return 0

    if args.cmd == "can-status":
        _emit(query_can_status(port=args.port), args.mqtt_broker, args.mqtt_topic)
        return 0

    if args.cmd == "can-sniff":
        _emit(
            sniff_can_listen_only(duration_s=args.duration, bitrate=args.bitrate, port=args.port),
            args.mqtt_broker,
            args.mqtt_topic,
        )
        return 0

    if args.cmd == "can-obd":
        pids = [int(p.strip(), 16) for p in args.pids.split(",") if p.strip()]
        _emit(
            poll_obd_mode01(
                pids=pids,
                bitrate=args.bitrate,
                extended_29bit=not args.std11,
                port=args.port,
            ),
            args.mqtt_broker,
            args.mqtt_topic,
        )
        return 0

    if args.cmd == "can-stream":
        pids = [int(p.strip(), 16) for p in args.pids.split(",") if p.strip()]
        stream_obd_mode01(
            pids=pids,
            bitrate=args.bitrate,
            extended_29bit=not args.std11,
            interval_s=args.interval,
            duration_s=args.duration,
            count=args.count,
            jsonl_path=args.jsonl,
            mqtt_broker=args.mqtt_broker,
            mqtt_topic=args.mqtt_topic,
            port=args.port,
        )
        return 0

    if args.cmd == "can-discover-pids":
        _emit(
            discover_obd_pids(
                bitrate=args.bitrate,
                extended_29bit=not args.std11,
                port=args.port,
            ),
            args.mqtt_broker,
            args.mqtt_topic,
        )
        return 0

    if args.cmd == "can-dtcs":
        _emit(
            read_obd_dtcs(bitrate=args.bitrate, extended_29bit=not args.std11, port=args.port),
            args.mqtt_broker,
            args.mqtt_topic,
        )
        return 0

    if args.cmd == "can-vin":
        _emit(
            read_obd_vin(bitrate=args.bitrate, extended_29bit=not args.std11, port=args.port),
            args.mqtt_broker,
            args.mqtt_topic,
        )
        return 0

    if args.cmd == "can-scan-all":
        from .diagnostics import acquire

        if args.confirmation and not args.port:
            raise SystemExit("Live diagnostic scan requires --port")
        if args.replay and args.port:
            raise SystemExit("Replay does not accept --port")
        if args.mqtt_broker:
            raise SystemExit("Diagnostic inventory may contain a VIN; use the local evidence file")
        try:
            result = acquire(port=args.port, confirmation_path=args.confirmation, replay_path=args.replay,
                             output=args.output, profile_path=args.profile, samples=args.samples)
        except (OSError, RuntimeError, ValueError, KeyError) as exc:
            raise SystemExit(str(exc)) from exc
        _emit(result, None, None)
        return 0

    if args.cmd == "can-ecu-info":
        dids = [int(d.strip(), 16) for d in args.dids.split(",") if d.strip()]
        _emit(
            read_ecu_info_uds22(
                dids=dids,
                bitrate=args.bitrate,
                extended_29bit=not args.std11,
                mscan=args.mscan,
                port=args.port,
            ),
            args.mqtt_broker,
            args.mqtt_topic,
        )
        return 0

    if args.cmd == "can-uds":
        tx_id = int(args.tx_id, 16)
        payload = bytes.fromhex(args.payload_hex.replace(" ", ""))
        if args.i_understand_risks:
            print(
                "[WARNING] Bidirectional UDS mode enabled. Vehicle MUST be PARKED (speed == 0) "
                "and 5310 physically unlocked in View 4 (SERVICE -> PRO WRITE MODE).",
                file=sys.stderr,
            )
        _emit(
            send_uds_command(
                tx_id=tx_id,
                payload=payload,
                bitrate=args.bitrate,
                mscan=args.mscan,
                wait_s=args.wait,
                allow_write=args.i_understand_risks,
                port=args.port,
            ),
            args.mqtt_broker,
            args.mqtt_topic,
        )
        return 0

    if args.cmd == "can-readiness":
        _emit(
            read_im_readiness(bitrate=args.bitrate, extended_29bit=not args.std11, port=args.port),
            args.mqtt_broker,
            args.mqtt_topic,
        )
        return 0

    if args.cmd == "can-freeze-frame":
        _emit(
            read_freeze_frame(
                frame_idx=args.frame,
                bitrate=args.bitrate,
                extended_29bit=not args.std11,
                port=args.port,
            ),
            args.mqtt_broker,
            args.mqtt_topic,
        )
        return 0

    if args.cmd == "can-battery-test":
        _emit(
            run_battery_health_test(
                duration_s=args.duration,
                bitrate=args.bitrate,
                extended_29bit=not args.std11,
                port=args.port,
            ),
            args.mqtt_broker,
            args.mqtt_topic,
        )
        return 0

    if args.cmd == "can-live-tui":
        run_live_tui(
            bitrate=args.bitrate,
            extended_29bit=not args.std11,
            interval_s=args.interval,
            port=args.port,
        )
        return 0

    if args.cmd == "can-view":
        _emit(set_5310_view(args.view, port=args.port))
        return 0

    if args.cmd == "can-backlight":
        _emit(set_5310_backlight(args.state == "on", port=args.port))
        return 0

    if args.cmd == "can-blackbox":
        if args.file:
            p = Path(args.file)
            recs = [json.loads(l) for l in p.read_text(encoding="utf-8").splitlines() if l.strip()]
            summary = summarize_blackbox_records(recs)
            if args.summary:
                print(render_blackbox_summary_markdown(summary))
            else:
                _emit(summary, args.mqtt_broker, args.mqtt_topic)
            return 0
        res = manage_5310_blackbox(
            dump=args.dump or args.summary,
            export_path=args.export,
            clear=args.clear,
            port=args.port,
        )
        if args.summary:
            summary = summarize_blackbox_records(res.get("records", []))
            print(render_blackbox_summary_markdown(summary))
        else:
            _emit(res, args.mqtt_broker, args.mqtt_topic)
        return 0

    if args.cmd == "can-mode06":
        mids = [int(x.strip(), 16) for x in args.mids.split(",") if x.strip()] if args.mids else None
        _emit(
            read_obd_mode06(
                mids=mids,
                misfires_only=args.misfires_only,
                bitrate=args.bitrate,
                extended_29bit=not args.std11,
                port=args.port,
            ),
            args.mqtt_broker,
            args.mqtt_topic,
        )
        return 0

    if args.cmd == "can-report":
        res = generate_inspection_report(
            bitrate=args.bitrate,
            extended_29bit=not args.std11,
            mscan=args.mscan,
            include_battery=not args.skip_battery,
            battery_duration_s=args.battery_duration,
            out_markdown=args.out,
            port=args.port,
        )
        if args.out:
            print(res["markdown"])
            print(f"Saved report to {args.out}", file=sys.stderr)
        else:
            _emit(res, args.mqtt_broker, args.mqtt_topic)
        return 0

    if args.cmd == "dtc-lookup":
        _emit({c.upper(): describe_dtc(c) for c in args.codes})
        return 0

    if args.cmd == "can-discover-deep":
        _emit(
            discover_vehicle_deep(
                bitrate=args.bitrate,
                extended_29bit=not args.std11,
                mscan=args.mscan,
                did_ranges=args.did_ranges,
                sniff_s=args.sniff,
                out_jsonl=args.out,
                port=args.port,
            ),
            args.mqtt_broker,
            args.mqtt_topic,
        )
        return 0

    if args.cmd == "can-analyze":
        res = analyze_captures(args.paths, top_n=args.top, min_abs_r=args.min_r)
        gps_pts = res.get("gps_points", [])
        if args.map:
            mp = Path(args.map)
            mp.parent.mkdir(parents=True, exist_ok=True)
            mp.write_text(export_route_map_html(gps_pts), encoding="utf-8")
            print(f"Saved interactive route map ({len(gps_pts)} GPS points) to {mp}", file=sys.stderr)
        if args.geojson:
            gp = Path(args.geojson)
            gp.parent.mkdir(parents=True, exist_ok=True)
            gp.write_text(json.dumps(export_route_geojson(gps_pts), indent=2), encoding="utf-8")
            print(f"Saved GeoJSON ({len(gps_pts)} GPS points) to {gp}", file=sys.stderr)
        md = render_analysis_markdown(res)
        if args.out:
            out_p = Path(args.out)
            out_p.parent.mkdir(parents=True, exist_ok=True)
            out_p.write_text(md, encoding="utf-8")
            print(f"Saved analysis report to {out_p}", file=sys.stderr)
        if args.json:
            # Omit full gps_points array from stdout JSON unless needed; keep count
            compact = {k: v for k, v in res.items() if k != "gps_points"}
            _emit(compact, args.mqtt_broker, args.mqtt_topic)
        else:
            print(md)
        return 0

    return 1


if __name__ == "__main__":
    sys.exit(main())

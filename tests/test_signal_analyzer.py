"""Unit tests for offline mystery-PID correlation and 5310 black-box trip analytics."""

from __future__ import annotations

import json
import struct
from pathlib import Path

from odderon_innova_bridge.signal_analyzer import (
    analyze_captures,
    extract_mode01_payload_bytes,
    render_analysis_markdown,
    render_blackbox_summary_markdown,
    summarize_blackbox_records,
)


def test_extract_mode01_payload_bytes_with_and_without_headers() -> None:
    assert extract_mode01_payload_bytes("019A", "18DAF110 41 9A 0E 10 FF 9C") == bytes.fromhex("0E10FF9C")
    assert extract_mode01_payload_bytes("019D", "419D00FA") == bytes.fromhex("00FA")
    assert extract_mode01_payload_bytes("010D", "NO DATA") is None


def test_summarize_blackbox_hybrid_trip() -> None:
    recs = [
        {"t": 0, "f": 255, "kph": 0, "rpm": 0, "soc": 60.0, "fuel": 50.0, "cool_c": 25, "vbus_mv": 14500, "thr": 15.0, "load": 0.0},
        {"t": 1, "f": 255, "kph": 36, "rpm": 0, "soc": 59.5, "fuel": 50.0, "cool_c": 26, "vbus_mv": 14510, "thr": 18.0, "load": 0.0},
        {"t": 2, "f": 255, "kph": 36, "rpm": 1500, "soc": 60.5, "fuel": 49.5, "cool_c": 35, "vbus_mv": 14490, "thr": 25.0, "load": 60.0},
        {"t": 3, "f": 255, "kph": 0, "rpm": 0, "soc": 61.0, "fuel": 50.0, "cool_c": 38, "vbus_mv": 14500, "thr": 15.0, "load": 0.0},
    ]
    s = summarize_blackbox_records(recs)
    assert s["records"] == 4
    assert s["duration_s"] == 3
    assert s["ev_frames"] == 3 and s["ice_frames"] == 1
    assert s["ev_while_moving_pct"] == 50.0
    assert s["hv_soc"]["delta"] == 1.0
    assert s["vbus_12v"]["verdict"] == "DC_DC_HEALTHY"
    assert s["distance_km"] > 0.01
    md = render_blackbox_summary_markdown(s)
    assert "DC_DC_HEALTHY" in md
    assert "75.0% EV" in md


def test_analyze_captures_identifies_planted_mystery_hv_current_and_rpm(tmp_path: Path) -> None:
    # Plant a mystery PID 019A where i16_be[0:2] tracks d(SOC)/dt (HV current)
    # and a mystery PID 01B1 where u8[0] tracks RPM, plus a static PID 01C2.
    stream_file = tmp_path / "obd-raw-stream-test.jsonl"
    disc_file = tmp_path / "accord_deep_parked.jsonl"

    socs = [60.0, 59.0, 57.5, 57.5, 59.0, 61.5, 64.5, 65.0, 64.0, 62.0]
    rpms = [0, 0, 0, 1200, 1500, 2200, 2500, 1000, 0, 0]
    lines: list[str] = []
    for i, (soc, rpm) in enumerate(zip(socs, rpms)):
        dsoc = 0.0 if i == 0 else (soc - socs[i - 1])
        hv_curr_raw = int(round(dsoc * 100))  # signed 16-bit big-endian
        p9a = struct.pack(">hB", hv_curr_raw, 0x2A).hex().upper()
        pb1 = bytes([min(255, rpm // 12), 0x00]).hex().upper()
        lines.append(
            json.dumps(
                {
                    "ts_ms": 1700000000000 + i * 1000,
                    "mono_ms": i * 1000,
                    "kph": float(i * 5),
                    "rpm": float(rpm),
                    "soc": soc,
                    "thr": 15.0 + (rpm / 100.0),
                    "load": float(rpm) / 40.0,
                    "raw": {
                        "019A": f"419A{p9a}",
                        "01B1": f"41B1{pb1}",
                        "01C2": "41C2CAFE",
                    },
                }
            )
        )
    stream_file.write_text("\n".join(lines) + "\n", encoding="utf-8")

    disc_lines = [
        json.dumps({"stage": "mode09", "cmd": "090A", "ecu": "0x18daf110", "ascii": "ECM-EngineControl"}),
        json.dumps({"stage": "uds22_hit", "tx_id": "0x18da10f1", "did": "0x7029", "len": 2, "raw": "012c", "ascii": ".."}),
    ]
    disc_file.write_text("\n".join(disc_lines) + "\n", encoding="utf-8")

    res = analyze_captures([tmp_path], top_n=15)
    assert res["raw_stream_frames"] == 10
    assert "01C2" in res["static_pids"]
    assert res["ecu_names"]["0x18daf110"] == "ECM-EngineControl"
    assert res["uds22_positive_hits"] == 1

    # Verify the correlator surfaced BOTH planted mystery signals with |r| > 0.99
    top = res["top_correlations"]
    assert any(c["pid"] == "019A" and c["channel"] == "i16_be[0:2]" and c["target"] == "dsoc_dt" and c["abs_r"] > 0.99 for c in top)
    assert any(c["pid"] == "01B1" and c["channel"] == "u8[0]" and c["target"] == "rpm" and c["abs_r"] > 0.99 for c in top)

    md = render_analysis_markdown(res)
    assert "ECM-EngineControl" in md
    assert "019A" in md
    assert "0x7029" in md


def test_gps_envelope_export_geojson_and_html_map(tmp_path: Path) -> None:
    from odderon_innova_bridge.signal_analyzer import export_route_geojson, export_route_map_html

    env_file = tmp_path / "accord-gps.jsonl"
    frames = [
        {
            "schemaVersion": "1.1.0",
            "routeId": "accord-test",
            "gps": {"lat": 32.5100, "lon": -93.7500, "alt_m": 60.0, "grade_pct": 0.0},
            "samples": [
                {"namespace": "obd2", "signal": "vehicle_speed", "value": 20.0},
                {"namespace": "obd2", "signal": "engine_speed", "value": 0.0},
                {"namespace": "obd2", "signal": "hybrid_battery_remaining_charge", "value": 60.0},
            ],
        },
        {
            "schemaVersion": "1.1.0",
            "routeId": "accord-test",
            "gps": {"lat": 32.5110, "lon": -93.7500, "alt_m": 65.0, "grade_pct": 4.5},
            "samples": [
                {"namespace": "obd2", "signal": "vehicle_speed", "value": 45.0},
                {"namespace": "obd2", "signal": "engine_speed", "value": 1800.0},
                {"namespace": "obd2", "signal": "hybrid_battery_remaining_charge", "value": 59.5},
            ],
        },
        {
            "schemaVersion": "1.1.0",
            "routeId": "accord-test",
            "gps": {"lat": 32.5120, "lon": -93.7500, "alt_m": 61.0, "grade_pct": -3.6},
            "samples": [
                {"namespace": "obd2", "signal": "vehicle_speed", "value": 35.0},
                {"namespace": "obd2", "signal": "engine_speed", "value": 0.0},
                {"namespace": "obd2", "signal": "hybrid_battery_remaining_charge", "value": 60.5},
            ],
        },
    ]
    env_file.write_text("\n".join(json.dumps(f) for f in frames) + "\n", encoding="utf-8")

    res = analyze_captures([env_file])
    assert res["gps_points_count"] == 3
    modes = [p["mode"] for p in res["gps_points"]]
    assert modes == ["EV", "ICE", "REGEN"]

    gj = export_route_geojson(res["gps_points"])
    assert gj["type"] == "FeatureCollection"
    assert gj["features"][0]["geometry"]["type"] == "LineString"
    assert len(gj["features"]) == 4

    html_doc = export_route_map_html(res["gps_points"])
    assert "leaflet" in html_doc.lower()
    assert "REGEN" in html_doc

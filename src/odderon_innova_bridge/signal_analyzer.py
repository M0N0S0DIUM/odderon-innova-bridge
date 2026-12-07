"""Offline signal correlation, mystery PID reverse-engineering, and black-box trip analytics.

Pure Python stdlib (zero external deps). Consumes:
  - Odderon Vehicle 0.9.6+ `obd-raw-stream-*.jsonl` (unknown Mode 01 PID time series synced with live signals)
  - Odderon Vehicle 0.9.6+ `obd-discovery-*.jsonl` and `innova-bridge can-discover-deep` JSONL captures
  - Innova 5310 Bank-2 Flash `5310_blackbox.jsonl` 1 Hz drive captures
"""

from __future__ import annotations

import json
import math
import re
from pathlib import Path
from typing import Any


def _pearson_r(xs: list[float], ys: list[float]) -> float | None:
    n = len(xs)
    if n < 4 or n != len(ys):
        return None
    mx = sum(xs) / n
    my = sum(ys) / n
    num = 0.0
    dx2 = 0.0
    dy2 = 0.0
    for x, y in zip(xs, ys):
        dx = x - mx
        dy = y - my
        num += dx * dy
        dx2 += dx * dx
        dy2 += dy * dy
    if dx2 <= 1e-12 or dy2 <= 1e-12:
        return None
    return num / math.sqrt(dx2 * dy2)


def extract_mode01_payload_bytes(cmd: str, raw_elm: str) -> bytes | None:
    """Extract raw data bytes after `41 <PID>` from an ELM327 reply (with or without CAN headers/spaces)."""
    c = cmd.strip().upper()
    if len(c) != 4 or not c.startswith("01"):
        return None
    pid_hex = c[2:4]
    marker = f"41{pid_hex}"
    for seg in re.split(r"[|\r\n]+", raw_elm.upper()):
        hex_only = re.sub(r"[^0-9A-F]", "", seg)
        idx = hex_only.find(marker)
        if idx < 0:
            continue
        payload_hex = hex_only[idx + 4 :]
        if len(payload_hex) >= 2:
            if len(payload_hex) % 2 == 1:
                payload_hex = payload_hex[:-1]
            try:
                return bytes.fromhex(payload_hex)
            except ValueError:
                continue
    return None


def _decode_candidate_channels(payload: bytes) -> dict[str, float]:
    """Expand raw bytes into all standard 8-bit & 16-bit candidate numeric interpretations."""
    out: dict[str, float] = {}
    n = len(payload)
    for i in range(n):
        b = payload[i]
        out[f"u8[{i}]"] = float(b)
        out[f"i8[{i}]"] = float(b - 256 if b >= 128 else b)
    for i in range(n - 1):
        be = (payload[i] << 8) | payload[i + 1]
        le = (payload[i + 1] << 8) | payload[i]
        out[f"u16_be[{i}:{i+2}]"] = float(be)
        out[f"i16_be[{i}:{i+2}]"] = float(be - 65536 if be >= 32768 else be)
        if payload[i] != payload[i + 1]:
            out[f"u16_le[{i}:{i+2}]"] = float(le)
            out[f"i16_le[{i}:{i+2}]"] = float(le - 65536 if le >= 32768 else le)
    return out


def _hypothesis_for_target(target: str, r: float) -> str:
    sign = "positive" if r >= 0 else "inverse"
    if target == "dsoc_dt":
        return f"strong {sign} match with d(SOC)/dt -> candidate HV battery current/power (kW/A)"
    if target == "soc":
        return f"strong {sign} match with HV SOC -> candidate HV pack state/voltage"
    if target == "rpm":
        return f"strong {sign} match with RPM -> candidate engine/generator/fuel/air rate"
    if target == "kph":
        return f"strong {sign} match with Speed -> candidate motor speed/wheel speed/gear ratio"
    if target == "load":
        return f"strong {sign} match with Engine Load -> candidate torque/fuel/manifold pressure"
    if target == "thr":
        return f"strong {sign} match with Throttle -> candidate pedal/intake/actuator position"
    if target == "ice_on":
        return f"strong {sign} match with ICE ON/OFF -> candidate hybrid state/clutch/generator flag"
    if target == "grade_pct":
        return f"strong {sign} match with Road Grade % -> candidate pitch/incline/torque/load sensor"
    if target == "alt_m":
        return f"strong {sign} match with Altitude -> candidate barometric/elevation sensor"
    return f"{sign} correlation with {target}"


def summarize_blackbox_records(records: list[dict[str, Any]]) -> dict[str, Any]:
    """Compute comprehensive EV/ICE/thermal/12V/distance trip analytics from 5310 black-box records."""
    if not records:
        return {"records": 0, "empty": True}

    ts = [int(r["t"]) for r in records if "t" in r]
    duration_s = (max(ts) - min(ts)) if len(ts) >= 2 else len(records)

    kphs = [float(r["kph"]) for r in records if "kph" in r]
    rpms = [int(r["rpm"]) for r in records if "rpm" in r]
    socs = [float(r["soc"]) for r in records if "soc" in r]
    fuels = [float(r["fuel"]) for r in records if "fuel" in r]
    cools = [float(r["cool_c"]) for r in records if "cool_c" in r]
    volts = [float(r["vbus_mv"]) / 1000.0 for r in records if "vbus_mv" in r]
    loads = [float(r["load"]) for r in records if "load" in r]
    thrs = [float(r["thr"]) for r in records if "thr" in r]

    # Estimate distance by trapezoidal integration of kph over consecutive timestamps
    dist_km = 0.0
    prev_t: int | None = None
    prev_kph: float | None = None
    for r in records:
        if "t" not in r or "kph" not in r:
            continue
        t_cur = int(r["t"])
        k_cur = float(r["kph"])
        if prev_t is not None and prev_kph is not None:
            dt = t_cur - prev_t
            if 0 < dt <= 10:
                dist_km += 0.5 * (prev_kph + k_cur) * (dt / 3600.0)
        prev_t, prev_kph = t_cur, k_cur

    n_total = len(records)
    ev_frames = sum(1 for r in records if r.get("rpm", 0) == 0)
    ice_frames = sum(1 for r in records if r.get("rpm", 0) > 0)
    moving_frames = sum(1 for r in records if r.get("kph", 0) > 0)
    ev_moving_frames = sum(1 for r in records if r.get("kph", 0) > 0 and r.get("rpm", 0) == 0)

    v_min = round(min(volts), 3) if volts else None
    v_max = round(max(volts), 3) if volts else None
    v_avg = round(sum(volts) / len(volts), 3) if volts else None
    if v_min is None:
        v_verdict = "NO_DATA"
    elif v_min < 11.8:
        v_verdict = "LOW_12V_WARNING"
    elif v_max is not None and v_max >= 13.4:
        v_verdict = "DC_DC_HEALTHY"
    else:
        v_verdict = "BATTERY_ONLY"

    max_kph = max(kphs) if kphs else 0.0
    return {
        "records": n_total,
        "duration_s": duration_s,
        "duration_hms": f"{duration_s // 3600:02d}:{(duration_s % 3600) // 60:02d}:{duration_s % 60:02d}",
        "distance_km": round(dist_km, 3),
        "distance_mi": round(dist_km * 0.621371, 3),
        "moving_frames": moving_frames,
        "moving_pct": round(100.0 * moving_frames / n_total, 1),
        "ev_frames": ev_frames,
        "ev_pct": round(100.0 * ev_frames / n_total, 1),
        "ice_frames": ice_frames,
        "ice_pct": round(100.0 * ice_frames / n_total, 1),
        "ev_while_moving_pct": round(100.0 * ev_moving_frames / moving_frames, 1) if moving_frames else 0.0,
        "peak_kph": round(max_kph, 1),
        "peak_mph": round(max_kph * 0.621371, 1),
        "peak_rpm": max(rpms) if rpms else 0,
        "peak_load_pct": round(max(loads), 1) if loads else None,
        "peak_throttle_pct": round(max(thrs), 1) if thrs else None,
        "hv_soc": {
            "start": socs[0],
            "end": socs[-1],
            "min": min(socs),
            "max": max(socs),
            "delta": round(socs[-1] - socs[0], 1),
        } if socs else None,
        "fuel_pct": {
            "start": fuels[0],
            "end": fuels[-1],
            "min": min(fuels),
            "max": max(fuels),
        } if fuels else None,
        "coolant": {
            "start_c": cools[0],
            "end_c": cools[-1],
            "max_c": max(cools),
            "start_f": round(cools[0] * 1.8 + 32.0, 1),
            "end_f": round(cools[-1] * 1.8 + 32.0, 1),
            "max_f": round(max(cools) * 1.8 + 32.0, 1),
        } if cools else None,
        "vbus_12v": {
            "min_v": v_min,
            "avg_v": v_avg,
            "max_v": v_max,
            "verdict": v_verdict,
        },
    }


def render_blackbox_summary_markdown(summary: dict[str, Any]) -> str:
    if summary.get("empty"):
        return "# Odderon 5310 Black-Box Trip Summary\n\nNo records found.\n"
    lines = [
        "# Odderon 5310 Black-Box Trip Summary",
        "",
        f"- **Duration:** `{summary['duration_hms']}` ({summary['records']} records @ ~1 Hz)",
        f"- **Estimated Distance:** `{summary['distance_mi']} mi` (`{summary['distance_km']} km`)",
        f"- **Peak Speed / RPM:** `{summary['peak_mph']} mph` (`{summary['peak_kph']} km/h`) / `{summary['peak_rpm']} RPM`",
        f"- **Hybrid Split:** **{summary['ev_pct']}% EV** ({summary['ev_frames']}s) vs **{summary['ice_pct']}% ICE** ({summary['ice_frames']}s) — **{summary['ev_while_moving_pct']}% EV while moving**",
    ]
    if summary.get("hv_soc"):
        s = summary["hv_soc"]
        sign = "+" if s["delta"] >= 0 else ""
        lines.append(f"- **HV Battery SOC:** `{s['start']}%` -> `{s['end']}%` ({sign}{s['delta']}%, range `{s['min']}%..{s['max']}%`)")
    if summary.get("coolant"):
        c = summary["coolant"]
        lines.append(f"- **Coolant Temp:** `{c['start_f']} F` -> `{c['end_f']} F` (peak `{c['max_f']} F` / `{c['max_c']} C`)")
    if summary.get("fuel_pct"):
        f = summary["fuel_pct"]
        lines.append(f"- **Fuel Level:** `{f['start']}%` -> `{f['end']}%` (slosh range `{f['min']}%..{f['max']}%`)")
    if summary.get("vbus_12v"):
        v = summary["vbus_12v"]
        lines.append(f"- **12V Bus Health:** `{v['verdict']}` (min `{v['min_v']} V`, avg `{v['avg_v']} V`, max `{v['max_v']} V`)")
    return "\n".join(lines) + "\n"


def _collect_jsonl_files(paths: list[str | Path]) -> list[Path]:
    found: list[Path] = []
    for p in paths:
        path = Path(p)
        if path.is_dir():
            found.extend(sorted(path.rglob("*.jsonl")))
        elif path.is_file():
            found.append(path)
    return found


def analyze_captures(
    paths: list[str | Path],
    top_n: int = 20,
    min_abs_r: float = 0.45,
) -> dict[str, Any]:
    """Analyze any mix of raw-stream, discovery, and black-box JSONL files to uncover mystery vehicle signals."""
    files = _collect_jsonl_files(paths)

    blackbox_recs: list[dict[str, Any]] = []
    raw_stream_rows: list[dict[str, Any]] = []
    gps_points: list[dict[str, Any]] = []
    ecu_names: dict[str, str] = {}
    mode09_info: dict[str, dict[str, Any]] = {}
    mode01_discovery: dict[str, list[dict[str, Any]]] = {}
    uds22_hits: dict[str, dict[str, Any]] = {}
    passive_can_ids: dict[str, int] = {}

    def _extract_envelope_gps_point(rec: dict[str, Any]) -> dict[str, Any] | None:
        g = rec.get("gps")
        if not isinstance(g, dict) or "lat" not in g or "lon" not in g:
            return None
        pt: dict[str, Any] = {
            "lat": float(g["lat"]),
            "lon": float(g["lon"]),
            "alt_m": g.get("alt_m"),
            "grade_pct": g.get("grade_pct"),
            "brg": g.get("brg"),
            "acc_m": g.get("acc_m"),
        }
        if isinstance(rec.get("samples"), list):
            for s in rec["samples"]:
                sig = s.get("signal")
                val = s.get("value")
                if val is None:
                    continue
                if sig == "vehicle_speed":
                    pt["kph"] = float(val)
                elif sig == "engine_speed":
                    pt["rpm"] = float(val)
                elif sig == "hybrid_battery_remaining_charge":
                    pt["soc"] = float(val)
                elif sig == "coolant_temperature":
                    pt["cool_c"] = float(val)
                elif sig == "engine_load":
                    pt["load"] = float(val)
                elif sig == "throttle_position":
                    pt["thr"] = float(val)
                elif sig == "fuel_level":
                    pt["fuel"] = float(val)
                elif sig == "control_module_voltage":
                    pt["vbus_v"] = float(val)
                if "t_s" not in pt and isinstance(s.get("sampledAtMonotonicNs"), (int, float)):
                    pt["t_s"] = round(float(s["sampledAtMonotonicNs"]) / 1e9, 2)
        else:
            for k in ("kph", "rpm", "soc", "thr", "load"):
                if rec.get(k) is not None:
                    pt[k] = float(rec[k])
            if isinstance(rec.get("mono_ms"), (int, float)):
                pt["t_s"] = round(float(rec["mono_ms"]) / 1000.0, 2)
        kph = pt.get("kph", 0.0)
        rpm = pt.get("rpm", 0.0)
        pt["mph"] = round(kph * 0.621371, 1)
        if kph < 0.5 and rpm < 50.0:
            pt["mode"] = "STOP"
        elif rpm >= 50.0:
            pt["mode"] = "ICE"
        else:
            pt["mode"] = "EV"
        return pt

    for f in files:
        for line in f.read_text(encoding="utf-8", errors="replace").splitlines():
            s = line.strip()
            if not s or not s.startswith("{"):
                continue
            try:
                rec = json.loads(s)
            except json.JSONDecodeError:
                continue
            if not isinstance(rec, dict):
                continue

            # 0. Telemetry Envelope 1.1.0 with GPS (Odderon Vehicle 0.9.7+)
            if rec.get("schemaVersion") and isinstance(rec.get("samples"), list):
                gpt = _extract_envelope_gps_point(rec)
                if gpt is not None:
                    gps_points.append(gpt)
                continue

            # 1. 5310 black-box record
            if "t" in rec and "f" in rec and "stage" not in rec and "raw" not in rec:
                blackbox_recs.append(rec)
                continue

            # 2. Odderon Vehicle 0.9.6+ raw-stream row (may also carry gps)
            if "raw" in rec and isinstance(rec["raw"], dict) and "ts_ms" in rec:
                raw_stream_rows.append(rec)
                if isinstance(rec.get("gps"), dict):
                    gpt = _extract_envelope_gps_point(rec)
                    if gpt is not None and not gps_points:
                        # Keep raw-stream GPS as fallback if no envelope file was passed
                        pass
                continue

            # 3. Discovery record (from either Odderon Vehicle 0.9.6+ or can-discover-deep)
            stage = rec.get("stage")
            if stage == "passive_sniff" and isinstance(rec.get("unique_ids"), dict):
                for cid, cnt in rec["unique_ids"].items():
                    passive_can_ids[cid] = passive_can_ids.get(cid, 0) + int(cnt)
            elif stage == "mode09":
                cmd = str(rec.get("cmd", ""))
                ecu = str(rec.get("ecu") or rec.get("hdr") or "FUNC")
                ascii_txt = str(rec.get("ascii") or rec.get("raw") or "")
                mode09_info.setdefault(cmd, {})[ecu] = ascii_txt
                if cmd.upper() == "090A" and ascii_txt:
                    ecu_names[ecu] = ascii_txt
            elif stage in ("mode01_raw", "mode01_all"):
                pid_k = str(rec.get("pid") or rec.get("cmd") or "")
                if pid_k:
                    mode01_discovery.setdefault(pid_k, []).append(
                        {"ecu": rec.get("ecu") or rec.get("hdr"), "raw": rec.get("raw"), "decoded": rec.get("decoded")}
                    )
            elif stage in ("uds22_hit", "uds22"):
                ecu = str(rec.get("tx_id") or rec.get("hdr") or rec.get("ecu") or "?")
                did = str(rec.get("did") or rec.get("cmd") or "?")
                uds22_hits.setdefault(ecu, {})[did] = {
                    "raw": rec.get("raw"),
                    "len": rec.get("len"),
                    "ascii": rec.get("ascii"),
                }

    # Build time-series correlation table from raw_stream_rows
    raw_stream_rows.sort(key=lambda r: (r.get("mono_ms") or r.get("ts_ms") or 0))
    # Compute smoothed d(SOC)/dt on each row that has SOC
    prev_soc_t: float | None = None
    prev_soc_v: float | None = None
    for row in raw_stream_rows:
        t_s = float(row.get("mono_ms") or row.get("ts_ms") or 0) / 1000.0
        soc = row.get("soc")
        dsoc_dt = None
        if isinstance(soc, (int, float)):
            if prev_soc_t is not None and prev_soc_v is not None and (t_s - prev_soc_t) > 0.2:
                dsoc_dt = (float(soc) - prev_soc_v) / (t_s - prev_soc_t)
            prev_soc_t = t_s
            prev_soc_v = float(soc)
        row["_dsoc_dt"] = dsoc_dt
        rpm = row.get("rpm")
        row["_ice_on"] = (1.0 if float(rpm) > 50.0 else 0.0) if isinstance(rpm, (int, float)) else None
        g = row.get("gps")
        row["_grade_pct"] = float(g["grade_pct"]) if isinstance(g, dict) and isinstance(g.get("grade_pct"), (int, float)) else None
        row["_alt_m"] = float(g["alt_m"]) if isinstance(g, dict) and isinstance(g.get("alt_m"), (int, float)) else None

    if not gps_points:
        for row in raw_stream_rows:
            gpt = _extract_envelope_gps_point(row)
            if gpt is not None:
                gps_points.append(gpt)

    # Mark EV points with rising SOC as REGEN on the GPS track
    for i in range(1, len(gps_points)):
        prev_soc = gps_points[i - 1].get("soc")
        cur_soc = gps_points[i].get("soc")
        if gps_points[i]["mode"] == "EV" and isinstance(prev_soc, (int, float)) and isinstance(cur_soc, (int, float)):
            if cur_soc > prev_soc + 0.05:
                gps_points[i]["mode"] = "REGEN"

    # Group candidate channels per unknown PID
    pid_series: dict[str, dict[str, list[tuple[float, dict[str, Any]]]]] = {}
    pid_raw_examples: dict[str, list[str]] = {}
    for row in raw_stream_rows:
        for cmd, raw_str in row.get("raw", {}).items():
            if not isinstance(raw_str, str):
                continue
            payload = extract_mode01_payload_bytes(cmd, raw_str)
            if not payload:
                continue
            ex = pid_raw_examples.setdefault(cmd, [])
            h = payload.hex()
            if h not in ex and len(ex) < 5:
                ex.append(h)
            chans = _decode_candidate_channels(payload)
            p_map = pid_series.setdefault(cmd, {})
            for ch_name, val in chans.items():
                p_map.setdefault(ch_name, []).append((val, row))

    targets = (
        ("kph", "kph"),
        ("rpm", "rpm"),
        ("soc", "soc"),
        ("thr", "thr"),
        ("load", "load"),
        ("dsoc_dt", "_dsoc_dt"),
        ("ice_on", "_ice_on"),
        ("grade_pct", "_grade_pct"),
        ("alt_m", "_alt_m"),
    )

    correlations: list[dict[str, Any]] = []
    static_pids: dict[str, dict[str, Any]] = {}

    for cmd, chan_map in sorted(pid_series.items()):
        any_dynamic = False
        best_for_pid: dict[str, dict[str, Any]] = {}
        for ch_name, pts in chan_map.items():
            vals_all = [p[0] for p in pts]
            if len(set(vals_all)) <= 1:
                continue
            any_dynamic = True
            for t_name, row_key in targets:
                xs: list[float] = []
                ys: list[float] = []
                for v, row in pts:
                    tv = row.get(row_key)
                    if isinstance(tv, (int, float)) and math.isfinite(float(tv)):
                        xs.append(v)
                        ys.append(float(tv))
                r_val = _pearson_r(xs, ys)
                if r_val is None or abs(r_val) < min_abs_r:
                    continue
                cand = {
                    "pid": cmd,
                    "channel": ch_name,
                    "target": t_name,
                    "r": round(r_val, 4),
                    "abs_r": round(abs(r_val), 4),
                    "samples": len(xs),
                    "min": min(xs),
                    "max": max(xs),
                    "hypothesis": _hypothesis_for_target(t_name, r_val),
                    "raw_examples": pid_raw_examples.get(cmd, [])[:3],
                }
                prev = best_for_pid.get(f"{ch_name}:{t_name}")
                if prev is None or cand["abs_r"] > prev["abs_r"]:
                    best_for_pid[f"{ch_name}:{t_name}"] = cand
        if not any_dynamic:
            static_pids[cmd] = {
                "samples": len(next(iter(chan_map.values()), [])),
                "raw_examples": pid_raw_examples.get(cmd, []),
            }
        else:
            correlations.extend(best_for_pid.values())

    correlations.sort(key=lambda c: (-c["abs_r"], -c["samples"], c["pid"], c["channel"]))

    return {
        "files_analyzed": [str(f) for f in files],
        "blackbox_summary": summarize_blackbox_records(blackbox_recs) if blackbox_recs else None,
        "raw_stream_frames": len(raw_stream_rows),
        "unknown_pids_seen": sorted(pid_series.keys()),
        "top_correlations": correlations[:top_n],
        "static_pids": static_pids,
        "ecu_names": ecu_names,
        "mode09_info": mode09_info,
        "mode01_discovered_pids": sorted(mode01_discovery.keys()),
        "uds22_positive_hits": sum(len(v) for v in uds22_hits.values()),
        "uds22_hits": uds22_hits,
        "passive_can_ids": passive_can_ids,
        "gps_points_count": len(gps_points),
        "gps_points": gps_points,
    }


def export_route_geojson(gps_points: list[dict[str, Any]]) -> dict[str, Any]:
    """Build a standard GeoJSON FeatureCollection (route LineString + telemetry Point features)."""
    features: list[dict[str, Any]] = []
    if len(gps_points) >= 2:
        coords = [
            [p["lon"], p["lat"], p["alt_m"]] if isinstance(p.get("alt_m"), (int, float)) else [p["lon"], p["lat"]]
            for p in gps_points
        ]
        features.append(
            {
                "type": "Feature",
                "geometry": {"type": "LineString", "coordinates": coords},
                "properties": {"kind": "route", "points": len(gps_points)},
            }
        )
    for p in gps_points:
        coord = [p["lon"], p["lat"], p["alt_m"]] if isinstance(p.get("alt_m"), (int, float)) else [p["lon"], p["lat"]]
        props = {k: v for k, v in p.items() if k not in ("lat", "lon") and v is not None}
        features.append(
            {
                "type": "Feature",
                "geometry": {"type": "Point", "coordinates": coord},
                "properties": props,
            }
        )
    return {"type": "FeatureCollection", "features": features}


def export_route_map_html(gps_points: list[dict[str, Any]], title: str = "Odderon Hybrid Route Telemetry") -> str:
    """Render a self-contained dark-mode interactive Leaflet route map colored by EV/ICE/Regen, SOC, Speed, or Grade."""
    pts_json = json.dumps(gps_points)
    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>{title}</title>
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css" />
<style>
  html, body, #map {{ margin:0; padding:0; width:100%; height:100%; background:#0a0e14; font-family:ui-monospace,monospace; color:#eef2f7; }}
  .panel {{ position:fixed; top:12px; right:12px; z-index:1000; background:rgba(12,16,24,0.92); border:1px solid #263244; border-radius:10px; padding:12px 14px; font-size:12px; }}
  .panel h3 {{ margin:0 0 8px 0; font-size:13px; color:#4fd1a5; }}
  .btns button {{ background:#161e2b; color:#cbd5e1; border:1px solid #2d3b50; border-radius:6px; padding:5px 9px; margin:2px; cursor:pointer; font-family:inherit; font-size:11px; }}
  .btns button.active {{ background:#1e3a34; color:#4fd1a5; border-color:#4fd1a5; }}
  .legend {{ margin-top:8px; color:#94a3b8; font-size:11px; }}
</style>
</head>
<body>
<div id="map"></div>
<div class="panel">
  <h3>{title}</h3>
  <div class="btns">
    <button class="active" onclick="draw('mode', this)">EV / ICE / Regen</button>
    <button onclick="draw('soc', this)">HV SOC %</button>
    <button onclick="draw('mph', this)">Speed MPH</button>
    <button onclick="draw('grade', this)">Hill Grade %</button>
  </div>
  <div class="legend" id="legend">Green=EV &middot; Amber=ICE &middot; Cyan=Regen &middot; Gray=Stop</div>
</div>
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
<script>
const PTS = {pts_json};
const map = L.map('map', {{ preferCanvas: true }});
L.tileLayer('https://{{s}}.basemaps.cartocdn.com/dark_all/{{z}}/{{x}}/{{y}}{{r}}.png', {{
  attribution: '&copy; OpenStreetMap &copy; CARTO', maxZoom: 19
}}).addTo(map);
let layer = L.layerGroup().addTo(map);
function colorFor(p, kind) {{
  if (kind === 'mode') {{
    if (p.mode === 'EV') return '#4fd1a5';
    if (p.mode === 'REGEN') return '#48bfe3';
    if (p.mode === 'ICE') return '#e8a855';
    return '#64748b';
  }}
  if (kind === 'soc') {{
    const s = p.soc ?? 50;
    return s < 35 ? '#e06c65' : (s < 55 ? '#e8a855' : '#4fd1a5');
  }}
  if (kind === 'mph') {{
    const m = p.mph ?? 0;
    return m < 20 ? '#48bfe3' : (m < 50 ? '#4fd1a5' : '#e8a855');
  }}
  const g = p.grade_pct ?? 0;
  return g > 2.5 ? '#e06c65' : (g < -2.5 ? '#48bfe3' : '#4fd1a5');
}}
function draw(kind, btn) {{
  document.querySelectorAll('.btns button').forEach(b => b.classList.remove('active'));
  if (btn) btn.classList.add('active');
  const leg = document.getElementById('legend');
  leg.innerHTML = kind === 'mode' ? 'Green=EV &middot; Amber=ICE &middot; Cyan=Regen &middot; Gray=Stop'
    : kind === 'soc' ? 'Red &lt;35% &middot; Amber 35-55% &middot; Green &gt;55%'
    : kind === 'mph' ? 'Cyan &lt;20 &middot; Green 20-50 &middot; Amber &gt;50 mph'
    : 'Red Uphill &gt;2.5% &middot; Green Flat &middot; Cyan Downhill &lt;-2.5%';
  layer.clearLayers();
  for (let i = 1; i < PTS.length; i++) {{
    const a = PTS[i-1], b = PTS[i];
    L.polyline([[a.lat, a.lon], [b.lat, b.lon]], {{ color: colorFor(b, kind), weight: 5, opacity: 0.9 }}).addTo(layer);
  }}
  for (let i = 0; i < PTS.length; i++) {{
    const p = PTS[i];
    const pop = `<b>${{p.mode}}</b> &middot; ${{p.mph ?? '--'}} mph &middot; ${{p.rpm ?? '--'}} RPM<br>`
      + `HV SOC: ${{p.soc != null ? p.soc.toFixed(1) + '%' : '--'}} &middot; Load: ${{p.load != null ? p.load.toFixed(0) + '%' : '--'}}<br>`
      + `Alt: ${{p.alt_m != null ? p.alt_m.toFixed(1) + 'm' : '--'}} &middot; Grade: ${{p.grade_pct != null ? p.grade_pct.toFixed(1) + '%' : '--'}}`;
    L.circleMarker([p.lat, p.lon], {{ radius: 4, color: colorFor(p, kind), fillOpacity: 0.9, weight: 1 }}).bindPopup(pop).addTo(layer);
  }}
}}
if (PTS.length > 0) {{
  draw('mode', document.querySelector('.btns button'));
  map.fitBounds(PTS.map(p => [p.lat, p.lon]), {{ padding: [30, 30] }});
}}
</script>
</body>
</html>
"""


def render_analysis_markdown(res: dict[str, Any]) -> str:
    lines = ["# Odderon Signal Discovery & Correlation Report", ""]
    lines.append(f"- **Files analyzed:** `{len(res.get('files_analyzed', []))}`")
    lines.append(f"- **Raw-stream frames:** `{res.get('raw_stream_frames', 0)}` | **Unknown PIDs tracked:** `{len(res.get('unknown_pids_seen', []))}`")
    lines.append(f"- **UDS 0x22 positive hits:** `{res.get('uds22_positive_hits', 0)}` | **Passive CAN IDs:** `{len(res.get('passive_can_ids', {}))}`")
    lines.append("")

    if res.get("blackbox_summary"):
        lines.append(render_blackbox_summary_markdown(res["blackbox_summary"]).strip())
        lines.append("")

    if res.get("ecu_names"):
        lines.append("## Discovered ECUs (Mode 09 0x0A)")
        for ecu, name in sorted(res["ecu_names"].items()):
            lines.append(f"- `{ecu}`: `{name}`")
        lines.append("")

    top = res.get("top_correlations", [])
    if top:
        lines.append("## Top Mystery Signal Correlations")
        lines.append("")
        lines.append("| PID | Channel | Target | r | N | Range | Hypothesis |")
        lines.append("| --- | --- | --- | --- | --- | --- | --- |")
        for c in top:
            lines.append(
                f"| `{c['pid']}` | `{c['channel']}` | `{c['target']}` | `{c['r']:+.3f}` | {c['samples']} | `{c['min']}..{c['max']}` | {c['hypothesis']} |"
            )
        lines.append("")

    if res.get("uds22_hits"):
        lines.append("## Positive UDS 0x22 DID Hits")
        lines.append("")
        lines.append("| ECU | DID | Len | Raw Hex | ASCII |")
        lines.append("| --- | --- | --- | --- | --- |")
        for ecu, dids in sorted(res["uds22_hits"].items()):
            for did, info in sorted(dids.items()):
                lines.append(f"| `{ecu}` | `{did}` | {info.get('len', '?')} | `{info.get('raw', '')}` | `{info.get('ascii', '')}` |")
        lines.append("")

    if res.get("static_pids"):
        lines.append("## Constant / Static Unknown PIDs")
        for pid, info in sorted(res["static_pids"].items()):
            lines.append(f"- `{pid}` ({info['samples']} samples): `{', '.join(info['raw_examples'])}`")
        lines.append("")

    return "\n".join(lines).strip() + "\n"

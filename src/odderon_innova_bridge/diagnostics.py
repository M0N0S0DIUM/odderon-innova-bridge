"""Vehicle profiles, diagnostic outcomes, and guarded acquisition over the 5310."""
from collections import Counter
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import time

from .bounded_battery import BoundedClient, check_status, decode_battery_sample, validate_confirmation
from .diagnostic_contract import (EMPTY, ERROR, PRESENT, REJECTED, RESPONDED, RESTRICTED,
                                  CONTRACT, SCHEMA_VERSION, STATUS_BITS, TIMEOUT, UNSUPPORTED, UNTESTED, Timing)
from .diagnostic_transport import Address, Replay, functional_route, transact
from .slcan_bridge import (decode_mode01_value, decode_obd_dtc_payload, decode_sae_j2012_dtc, decode_uds22_did_payload,
                           parse_slcan_frame, parse_supported_pid_bitmap, STANDARD_UDS_DIDS,
                           UDS_NRC_DESCRIPTIONS)

MAX_REQUESTS = 48
SAE_SOURCE = "SAE J1979 Mode 01; existing bounded-battery decoder (see docs/BOUNDED-BATTERY.md)"
BATTERY_SIGNALS = {
    0x42: {"ecu_supply_v": "V"},
    0x5B: {"soc_pct": "%"},
    0x9A: {"charging_state_raw": "raw", "pack_voltage_v": "V", "pack_current_a": "A"},
    0xB7: {"cell_min_c": "°C", "cell_max_c": "°C", "cell_avg_c": "°C", "bus_bar_c": "°C",
           "battery_coolant_c": "°C", "thermal_state_raw": "raw"},
}


@dataclass(frozen=True)
class Module:
    name: str
    evidence: str
    tx: Address | None = None
    rx: Address | None = None
    probe: bool = False


def read_profile(path=None):
    source = Path(path) if path else Path(__file__).with_name("rhonda_2024.json")
    profile = json.loads(source.read_text())
    if profile.get("schema", SCHEMA_VERSION) != SCHEMA_VERSION:
        raise ValueError("Unsupported vehicle profile schema")
    Timing.from_profile(profile.get("timing"))
    mask = profile.get("dtc_status_mask", 255)
    if type(mask) is not int or not 1 <= mask <= 255:
        raise ValueError("DTC status mask must be a nonzero byte")
    if type(profile["model_year"]) is not int or not profile["vehicle"]:
        raise ValueError("Profile requires a model year and vehicle")
    if type(profile.get("functional_extended", True)) is not bool or type(profile.get("replay_only", False)) is not bool:
        raise ValueError("Functional addressing format and replay-only scope must be Boolean")
    identity = [int(did, 16) for did in profile.get("identity_dids", ["F187", "F189", "F197"])]
    if len(identity) > 5 or len(set(identity)) != len(identity) or any(not 0 <= did <= 0xFFFF for did in identity):
        raise ValueError("Select up to five unique 16-bit identity DIDs")
    modules = []
    endpoints = set()
    requests = set()
    names = set()
    for entry in profile["modules"]:
        name, evidence = entry["name"], entry["evidence"]
        if not name or name in names or not evidence.strip():
            raise ValueError("Each module needs a unique name and provenance")
        names.add(name)
        if "tx" not in entry and "rx" not in entry and not entry.get("probe"):
            modules.append(Module(name, evidence))
            continue
        extension = entry["extended"]
        if type(extension) is not bool or type(entry.get("probe", False)) is not bool:
            raise ValueError("Address format and probe must be Boolean")
        tx, rx = (Address(int(entry[key], 16), extension) for key in ("tx", "rx"))
        if extension:
            valid = (rx.can_id & 0xFFFFFF00 == 0x18DAF100
                     and rx.can_id & 0xFF != 0xF1
                     and tx == functional_route(rx))
        else:
            valid = 0x700 <= tx.can_id <= 0x7FF and tx.can_id != 0x7DF and 0 < rx.can_id <= 0x7FF
        if not valid or rx in endpoints or tx in requests or tx == rx:
            raise ValueError("Invalid or ambiguous physical address pair")
        endpoints.add(rx)
        requests.add(tx)
        modules.append(Module(name, evidence, tx, rx, entry.get("probe", False)))
    if sum(module.probe for module in modules) > 5:
        raise ValueError("Profile exceeds the five-module physical probe budget")
    definitions = profile.get("did_signals", [])
    if len(definitions) > 4:
        raise ValueError("Profile exceeds the manufacturer signal budget")
    keys = set()
    for signal in definitions:
        module_name, did = signal["module"], int(signal["did"], 16)
        width, offset, length = signal["width"], signal["offset"], signal["length"]
        if (module_name not in names or (module_name, did) in keys or not 0 <= did <= 0xFFFF
                or type(width) is not int or type(offset) is not int or type(length) is not int
                or not 1 <= width <= 4 or not 0 <= offset <= length - width or length > 4092
                or type(signal.get("signed", False)) is not bool
                or type(signal.get("enabled", False)) is not bool
                or signal.get("byteorder", "big") not in ("big", "little")
                or not all(type(signal[key]) in (int, float) and math.isfinite(signal[key])
                           for key in ("scale", "bias"))
                or not signal["unit"].strip() or not signal["evidence"].strip()
                or type(signal["model_years"]) is not list
                or any(type(year) is not int for year in signal["model_years"])):
            raise ValueError("Invalid, duplicate, or undocumented DID signal definition")
        keys.add((module_name, did))
    return profile, modules


def response(reply, empty_reason="No matching final response"):
    raw = [payload.hex() for payload in reply.payloads] if reply else []
    result = {"raw_payloads": raw}
    if reply and reply.error:
        return {**result, "status": ERROR, "detail": reply.error}, None
    if not raw or reply.awaiting_final():
        detail = "Response pending without a final reply before the timing limit" if raw else empty_reason
        return {**result, "status": TIMEOUT, "detail": detail}, None
    payload = reply.payloads[-1]
    if payload[0] == 0x7F:
        if len(payload) != 3:
            return {**result, "status": ERROR, "detail": "Malformed diagnostic negative response"}, None
        nrc = payload[2]
        status = (UNSUPPORTED if nrc in (0x11, 0x12) else
                  RESTRICTED if nrc in (0x33, 0x34, 0x38, 0x7E, 0x7F) else REJECTED)
        return {**result, "status": status, "nrc": nrc,
                "detail": UDS_NRC_DESCRIPTIONS.get(nrc, "unknownNRC")}, None
    return result, payload


def dtc_result(reply, request, dtc_format=None):
    result, payload = response(reply)
    if payload is None:
        return result
    if payload[0] != request[0] + 0x40 or (request[0] == 0x19 and payload[1:2] != request[1:2]):
        return {**result, "status": ERROR, "detail": "Unexpected diagnostic response echo"}
    if request[0] != 0x19:
        if len(payload) < 2 or len(payload) != 2 + 2 * payload[1] or any(
                payload[i:i + 2] == b"\x00\x00" for i in range(2, len(payload), 2)):
            return {**result, "status": ERROR, "detail": "Malformed CAN OBD DTC list"}
        codes = [{"code": code} for code in decode_obd_dtc_payload(payload)]
        return {**result, "status": PRESENT if codes else EMPTY, "dtcs": codes}

    if request[1] == 1:
        if len(payload) != 6:
            return {**result, "status": ERROR, "detail": "Malformed UDS DTC count response"}
        return {**result, "status": "responded", "availability_mask": payload[2],
                "format": payload[3], "matching_count": int.from_bytes(payload[4:], "big")}

    if len(payload) < 3 or (len(payload) - 3) % 4:
        return {**result, "status": ERROR, "detail": "Malformed UDS DTC record list"}
    availability = payload[2]
    supported_list = request[1] == 0x0A
    effective = availability if supported_list else availability & request[2]
    result.update(availability_mask=availability)
    if not supported_list:
        result.update(requested_mask=request[2], effective_mask=effective)
    if not effective and not supported_list:
        return {**result, "status": UNSUPPORTED, "detail": "No requested status bits are supported"}
    codes = []
    for offset in range(3, len(payload), 4):
        high, low, third, status = payload[offset:offset + 4]
        raw_code = payload[offset:offset + 3].hex().upper()
        if (not supported_list and not (status & effective)) or raw_code == "000000":
            return {**result, "status": ERROR, "detail": "DTC record does not match requested status mask"}
        base = decode_sae_j2012_dtc(high, low) if dtc_format in (0, 4) else None
        codes.append({"code": f"{base}-{third:02X}" if base else raw_code,
                      "raw_dtc": raw_code, "format": dtc_format, "status_byte": status,
                      "status_bits": {name: bool(status & (1 << bit)) if availability & (1 << bit)
                                      else None for bit, name in enumerate(STATUS_BITS)}})
    if supported_list:
        return {**result, "status": RESPONDED, "supported_dtcs": codes}
    return {**result, "status": PRESENT if codes else EMPTY, "dtcs": codes}


def scan(io, profile, modules, record, *, samples=0, require_stationary=False,
         catalog=False, deep=False, extra_dids=(), clock=time.monotonic, sleep=time.sleep):
    if samples not in range(4):
        raise ValueError("Select zero to three samples per advertised PID")
    functional = Address(0x18DB33F1, True) if profile.get("functional_extended", True) else Address(0x7DF)
    timing = Timing.from_profile(profile.get("timing"))
    mask = profile.get("dtc_status_mask", 255)
    count = 0
    next_query = clock()
    deadline = next_query + 75
    report = {"schema": SCHEMA_VERSION, "vehicle": profile["vehicle"], "model_year": profile["model_year"],
              "interface": "hscan_p6_14", "bitrate": 500000, "coverage": "partial",
              "modules": {}, "obd": {}, "telemetry": {}}

    def query(request, tx=functional, expected=None):
        nonlocal count, next_query
        if count >= MAX_REQUESTS:
            raise RuntimeError("Diagnostic request budget exhausted")
        sleep(max(0, next_query - clock()))
        if clock() >= deadline:
            raise RuntimeError("Diagnostic time budget exhausted")
        if require_stationary:
            check_status(io)
        next_query = clock() + 1.0
        count += 1
        replies = transact(io, tx, request, expected=expected, timing=timing, record=record, clock=clock)
        if require_stationary:
            check_status(io)
        record({"event": "transaction", "tx": tx.label, "request": request.hex(),
                "replies": {rx.label: {"payloads": [p.hex() for p in reply.payloads], "error": reply.error}
                            for rx, reply in replies.items()}})
        return replies

    def capacity():
        return count < MAX_REQUESTS and max(clock(), next_query) < deadline

    for module in modules:
        report["modules"][module.name] = {"status": UNTESTED, "evidence": module.evidence,
                                          "probe_enabled": module.probe,
                                          "tx": module.tx.label if module.tx else None,
                                          "rx": module.rx.label if module.rx else None}

    speed = query(b"\x01\x0d")
    if require_stationary and (not speed or any(reply.error or reply.payloads != [b"\x41\x0d\x00"]
                                                 for reply in speed.values())):
        raise RuntimeError("No consistent zero speed response")
    for name, request in (("mil", b"\x01\x01"), ("stored", b"\x03"), ("pending", b"\x07"),
                          ("permanent", b"\x0a"), ("vin", b"\x09\x02")):
        replies = query(request)
        entries = {}
        for addr in speed.keys() | replies.keys():
            reply = replies.get(addr)
            if name not in ("mil", "vin"):
                entries[addr.label] = dtc_result(reply, request)
                continue
            result, payload = response(reply)
            if payload is not None:
                if name == "mil" and len(payload) == 6:
                    result.update(status="responded", mil=bool(payload[2] & 0x80),
                                  reported_emissions_dtc_count=payload[2] & 0x7F)
                elif name == "vin" and len(payload) == 20 and payload[2] == 1 and payload[3:].isalnum():
                    result.update(status="responded", vin=payload[3:].decode("ascii"))
                else:
                    result.update(status=ERROR, detail="Malformed standard OBD response")
            entries[addr.label] = result
        report["obd"][name] = {"responders": entries, "status": "attempted" if replies else TIMEOUT}

    for module in modules:
        if not module.probe:
            continue
        row = report["modules"][module.name]
        try:
            address = module.tx, module.rx

            def read(request):
                return query(request, *address).get(module.rx)

            if not capacity():
                row["detail"] = "Diagnostic budget exhausted"
                continue
            count_request, list_request = bytes((0x19, 1, mask)), bytes((0x19, 2, mask))
            count_result = dtc_result(read(count_request), count_request)
            row["dtc_count"] = count_result
            list_result = (dtc_result(read(list_request), list_request, count_result.get("format"))
                           if capacity() else {"status": UNTESTED, "detail": "Diagnostic budget exhausted"})
            row["dtc_list"] = list_result
            row["status"] = list_result["status"]
            if ("dtcs" in list_result and "matching_count" in count_result
                    and len(list_result["dtcs"]) != count_result["matching_count"]):
                row["detail"] = "DTC count and list disagree; retained both service results"
                if row["status"] == EMPTY:
                    row["status"] = ERROR
            if catalog:
                row["supported_dtc_catalog"] = (
                    dtc_result(read(b"\x19\x0a"), b"\x19\x0a", count_result.get("format"))
                    if capacity() else {"status": UNTESTED, "detail": "Diagnostic budget exhausted"})
            row["identity"] = {}
            identity = [int(encoded, 16) for encoded in profile.get("identity_dids", ["F187", "F189", "F197"])]
            for did in dict.fromkeys([*identity, *extra_dids]):
                name = STANDARD_UDS_DIDS.get(did, f"did_0x{did:04x}")
                if not capacity():
                    row["identity"][name] = {"status": UNTESTED, "detail": "Diagnostic budget exhausted"}
                    continue
                result, payload = response(read(b"\x22" + did.to_bytes(2, "big")))
                if payload is not None:
                    decoded = decode_uds22_did_payload(payload)
                    if decoded:
                        result.update(status="responded", value=decoded)
                        if deep:
                            record({"stage": "uds22_hit", "did": f"0x{did:04x}", "tx_id": module.tx.label,
                                    "ecu": module.rx.label, "raw": decoded["raw_hex"],
                                    "len": len(payload) - 3, "ascii": decoded["ascii"]})
                    else:
                        result.update(status=ERROR)
                row["identity"][name] = result
        except (OSError, RuntimeError) as exc:
            if row["status"] == UNTESTED:
                row.update(status=ERROR, detail=str(exc))
            record({"event": "partial_inventory", "inventory": report})
            raise

    if samples or deep:
        supported = {}
        for base in range(0, 0x100 if deep else 0xC0, 0x20):
            eligible = {addr for addr, pids in supported.items() if base in pids}
            if not capacity() or (base and not eligible):
                break
            for addr, reply in query(bytes((1, base))).items():
                _, payload = response(reply)
                if (not base or addr in eligible) and payload and len(payload) == 6:
                    supported.setdefault(addr, set()).update(parse_supported_pid_bitmap(base, payload[2:]))
        report["supported_pids"] = {addr.label: sorted(pids) for addr, pids in supported.items()}

    if samples:
        for pid, units in BATTERY_SIGNALS.items():
            entry = {"units": units, "source": SAE_SOURCE, "model_year": profile["model_year"],
                     "samples": [], "status": UNTESTED}
            report["telemetry"][f"01{pid:02X}"] = entry
            eligible = {addr for addr, pids in supported.items() if pid in pids}
            if not eligible:
                continue
            for _ in range(samples):
                if not capacity():
                    entry["detail"] = "Remaining samples exceed request budget"
                    break
                replies = query(bytes((1, pid)))
                sample = {}
                for addr in eligible:
                    result, payload = response(replies.get(addr))
                    if payload is not None:
                        try:
                            result.update(status="responded", values=decode_battery_sample(pid, payload))
                        except ValueError as exc:
                            result.update(status=ERROR, detail=str(exc))
                    sample[addr.label] = result
                entry["status"] = "attempted"
                entry["samples"].append(sample)
    module_lookup = {module.name: module for module in modules}
    for signal in profile.get("did_signals", []):
        module = module_lookup[signal["module"]]
        did = int(signal["did"], 16)
        entry = {"definition": signal, "samples": [], "status": UNTESTED}
        report["telemetry"][f"{module.name}/22{did:04X}"] = entry
        if (not module.probe or profile["model_year"] not in signal["model_years"]
                or not signal.get("enabled", False)):
            continue
        for _ in range(samples):
            if not capacity():
                entry["detail"] = "Remaining samples exceed request budget"
                break
            reply = query(b"\x22" + did.to_bytes(2, "big"), module.tx, module.rx).get(module.rx)
            result, payload = response(reply)
            if payload is not None:
                if len(payload) == signal["length"] + 3:
                    start = 3 + signal["offset"]
                    raw = int.from_bytes(payload[start:start + signal["width"]],
                                         byteorder=signal.get("byteorder", "big"),
                                         signed=signal.get("signed", False))
                    result.update(status="responded", value=raw * signal["scale"] + signal["bias"])
                else:
                    result.update(status=ERROR, detail="DID data length differs from profile")
            entry["samples"].append(result)
            entry["status"] = "attempted"
    if deep:
        report["deep"] = {}
        requests = [bytes((9, pid)) for pid in (0, 4, 6, 0x0A)] + [b"\x06\x00"]
        standard_pids = sorted(set().union(*supported.values()) - set(range(0, 256, 0x20)))
        requests.extend(bytes((1, pid)) for pid in standard_pids)
        for request in requests:
            if not capacity():
                report["deep"][request.hex()] = {"status": UNTESTED, "detail": "Diagnostic budget exhausted"}
                continue
            reads = query(request)
            outcomes = {}
            addresses = (reads.keys() if request[0] != 1 else
                         {addr for addr, pids in supported.items() if request[1] in pids})
            for addr in addresses:
                outcome, payload = response(reads.get(addr))
                if payload is not None:
                    outcome["status"] = RESPONDED
                    if request[0] == 1:
                        record({"stage": "mode01_raw", "pid": request.hex().upper(),
                                "ecu": addr.label, "raw": payload.hex(),
                                "decoded": decode_mode01_value(request[1], payload[2:])})
                    elif request[0] == 9:
                        record({"stage": "mode09", "cmd": request.hex().upper(), "ecu": addr.label,
                                "raw": payload.hex(), "ascii": "".join(
                                    chr(byte) if 32 <= byte <= 126 else " " for byte in payload[3:]).strip()})
                outcomes[addr.label] = outcome
            report["deep"][request.hex()] = {
                "status": "attempted" if reads else TIMEOUT, "responders": outcomes,
            }
    statuses = Counter(row["status"] for row in report["modules"].values())
    report["coverage_summary"] = {
        "profile_modules": len(modules), "status_counts": dict(sorted(statuses.items())),
        "dtc_results": statuses[PRESENT] + statuses[EMPTY], "requests": count,
    }
    return report


class DiagnosticClient(BoundedClient):
    """Use the existing USB identity, exclusive ownership, hold and close checks."""
    def begin(self):
        self._drain()
        self.acknowledgments = []
        self.expected_acknowledgments = []
        self.last_frame = float("-inf")

    def send_frame(self, address, data):
        prefix = "T" if address.extended else "t"
        raw = f"{prefix}{address.label[2:]}8{data.hex().upper()}\r".encode("ascii")
        time.sleep(max(0, 0.003 - (time.monotonic() - self.last_frame)))
        if os.write(self.fd, raw) != len(raw):
            raise ConnectionError("Partial USB transmission")
        self.last_frame = time.monotonic()
        self.expected_acknowledgments.append("Z" if address.extended else "z")

    def receive(self, seconds):
        for line in self.tokens(seconds):
            frame = parse_slcan_frame(line)
            if frame is not None:
                yield frame
            elif line in ("Z", "z"):
                self.acknowledgments.append(line)
            elif line:
                raise RuntimeError("Unexpected USB response")

    def finish(self):
        if self.acknowledgments != self.expected_acknowledgments:
            raise RuntimeError("Missing or unexpected USB transmit acknowledgment")


def acquire(*, port, confirmation_path, replay_path, output, profile_path=None, samples=0,
            catalog=False, deep=False, extra_dids=(), sniff_s=0, simulator_path=None):
    profile, modules = read_profile(profile_path)
    if len(extra_dids) > 8 or not math.isfinite(sniff_s) or not 0 <= sniff_s <= 10:
        raise ValueError("Select up to eight extra DIDs and at most ten seconds of passive capture")
    offline = replay_path or simulator_path
    source = "simulator" if simulator_path else ("replay" if replay_path else "scanner")
    if sniff_s and offline:
        raise ValueError("Passive capture requires a separate physical scanner connection")
    if profile.get("replay_only") and not offline:
        raise ValueError("Synthetic profile is restricted to replay")
    with os.fdopen(os.open(output, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w") as stream:
        def record(event):
            stream.write(json.dumps({"epoch": time.time(), **event}) + "\n")
            stream.flush()

        record({"event": "start", "schema": SCHEMA_VERSION, "source": source,
                "profile": profile})
        try:
            if offline:
                if simulator_path:
                    from .diagnostic_simulator import VirtualVehicle
                    io = VirtualVehicle(json.loads(Path(simulator_path).read_text()))
                else:
                    io = Replay(json.loads(Path(replay_path).read_text()))
                report = scan(io, profile, modules, record, samples=samples, catalog=catalog, deep=deep,
                              extra_dids=extra_dids, clock=lambda: io.now,
                              sleep=lambda seconds: setattr(io, "now", io.now + seconds))
            else:
                confirmation = json.loads(Path(confirmation_path).read_text())
                validate_confirmation(confirmation)
                if confirmation.get("authorize_diagnostic_scan") is not True:
                    raise ValueError("Operator authorization for diagnostic scan required")
                record({"event": "operator_confirmation", "ignition": confirmation["ignition"],
                        "confirmed_epoch": confirmation["confirmed_epoch"], "park": True,
                        "parking_brake": True})
                with DiagnosticClient(port, record) as io:
                    if io.send_cmd("V") not in ("V0101", "V0102", "V0110") or io.send_cmd("N") != "N5310":
                        raise RuntimeError("Expected scanner and diagnostic-hold firmware")
                    if io.send_cmd("~DHOLD") != "DIAGNOSTIC_HOLD":
                        raise RuntimeError("Diagnostic hold not acknowledged")
                    check_status(io, closed=True)
                    if io.send_cmd("S6"):
                        raise RuntimeError("CAN bitrate setup failed")
                    if sniff_s:
                        from .passive_capture import check_passive_status
                        if io.send_cmd("L"):
                            raise RuntimeError("CAN listen-only initialization failed")
                        check_passive_status(io, "listen_only")
                        observed = Counter()
                        for line in io.tokens(sniff_s):
                            if frame := parse_slcan_frame(line):
                                raw_frame = frame.to_dict()
                                observed[raw_frame["id"]] += 1
                                record({"event": "passive_frame", **raw_frame})
                        record({"stage": "passive_sniff", "unique_ids": dict(observed), "duration_s": sniff_s})
                        if io.send_cmd("C"):
                            raise RuntimeError("CAN listen-only close failed")
                        check_status(io, closed=True)
                    if io.send_cmd("O"):
                        raise RuntimeError("CAN initialization failed")
                    report = scan(io, profile, modules, record, samples=samples, catalog=catalog,
                                  deep=deep, extra_dids=extra_dids, require_stationary=True)
            report["source"] = source
            record({"event": "inventory", "inventory": report})
            os.fsync(stream.fileno())
            return report
        except Exception as exc:
            record({"event": "stopped", "reason": str(exc)})
            os.fsync(stream.fileno())
            raise


def embedded_inventory(port):
    """Read the scanner's saved standalone coverage without opening CAN."""
    with BoundedClient(port, lambda event: None) as io:
        if io.send_cmd("V") != "V0110" or io.send_cmd("N") != "N5310":
            raise RuntimeError("The standalone inventory requires V0110 firmware")
        report = json.loads(io.send_cmd("~DREST"))
    if report.get("schema") != SCHEMA_VERSION:
        raise ValueError("Unsupported embedded inventory schema")
    labels = CONTRACT["status"]
    for row in report["modules"]:
        code = row["status_id"]
        if type(code) is not int or not 0 <= code < len(labels):
            raise ValueError("Invalid embedded module status")
        row["status"] = labels[code]
    report["coverage_summary"] = dict(sorted(Counter(row["status"] for row in report["modules"]).items()))
    report["source"] = "standalone"
    return report

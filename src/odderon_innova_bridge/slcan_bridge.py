"""Host-side strictly read-only SLCAN / OBD-II client for Odderon 5310 CAN Bridge (1209:0d53)."""

from __future__ import annotations

import glob
import json
import os
import select
import termios
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .dtc_lookup import describe_dtc
from .mqtt_pub import publish_json
from .vci_protocol import decode_mode01_value

ODDERON_5310_VID = "1209"
ODDERON_5310_PID = "0d53"
PRIMARY_ECU_IDS = ("0x18daf110", "0x7e8")
DEFAULT_STREAM_PIDS = (0x0D, 0x5B, 0x0C, 0x2F, 0x05, 0x42, 0x11)


class IsoTpError(RuntimeError):
    """Raised on ISO 15765-2 Flow Control failure, sequence mismatch, or truncated multi-frame reply."""


@dataclass(frozen=True)
class CanFrame:
    can_id: int
    extended: bool
    data: bytes
    timestamp: float

    def to_dict(self) -> dict[str, Any]:
        return {
            "t": round(self.timestamp, 4),
            "id": f"0x{self.can_id:08x}" if self.extended else f"0x{self.can_id:03x}",
            "extended": self.extended,
            "dlc": len(self.data),
            "data_hex": self.data.hex(),
        }


def find_odderon_5310_port() -> str:
    for dev in sorted(glob.glob("/dev/ttyACM*")):
        base = f"/sys/class/tty/{os.path.basename(dev)}/device/.."
        vp, pp = f"{base}/idVendor", f"{base}/idProduct"
        if os.path.exists(vp) and os.path.exists(pp):
            if (
                Path(vp).read_text().strip().lower() == ODDERON_5310_VID
                and Path(pp).read_text().strip().lower() == ODDERON_5310_PID
            ):
                return dev
    raise RuntimeError("Odderon 5310 CAN Bridge (1209:0d53) not found on /dev/ttyACM*")


def parse_slcan_frame(line: str, now: float | None = None) -> CanFrame | None:
    """Parse a Lawicel SLCAN 't' (11-bit) or 'T' (29-bit) frame."""
    s = line.strip()
    if not s or s[0] not in ("t", "T"):
        return None
    ext = s[0] == "T"
    id_len = 8 if ext else 3
    if len(s) < 1 + id_len + 1:
        return None
    try:
        can_id = int(s[1 : 1 + id_len], 16)
        dlc = int(s[1 + id_len], 16)
        if dlc < 0 or dlc > 8 or len(s) < 2 + id_len + dlc * 2:
            return None
        data = bytes.fromhex(s[2 + id_len : 2 + id_len + dlc * 2])
    except ValueError:
        return None
    return CanFrame(can_id=can_id, extended=ext, data=data, timestamp=now if now is not None else time.time())


def encode_mode01_slcan_request(pid: int, extended_29bit: bool = True) -> str:
    """Encode a strictly read-only SAE J1979 Mode 01 request frame."""
    payload = bytes([0x02, 0x01, pid & 0xFF, 0x55, 0x55, 0x55, 0x55, 0x55])
    if extended_29bit:
        return f"T18DB33F18{payload.hex().upper()}"
    return f"t7DF8{payload.hex().upper()}"


def parse_mode01_can_reply(frame: CanFrame, expected_pid: int | None = None) -> dict[str, Any] | None:
    """Decode a single-frame ISO-TP Mode 01 reply (0x7E8..0x7EF or 29-bit 0x18DAF1xx)."""
    is_obd_reply = (not frame.extended and 0x7E8 <= frame.can_id <= 0x7EF) or (
        frame.extended and (frame.can_id & 0xFFFF0000) == 0x18DA0000
    )
    if not is_obd_reply or len(frame.data) < 4:
        return None
    pci = frame.data[0]
    if pci < 3 or pci > 7:
        return None
    if frame.data[1] != 0x41:  # Positive response to Mode 01
        return None
    pid = frame.data[2]
    if expected_pid is not None and pid != (expected_pid & 0xFF):
        return None
    val_len = pci - 2
    raw = frame.data[3 : 3 + val_len]
    decoded = decode_mode01_value(pid, raw)
    decoded["ecu_id"] = f"0x{frame.can_id:08x}" if frame.extended else f"0x{frame.can_id:03x}"
    return decoded


class OdderonSlcanClient:
    def __init__(self, port: str | None = None) -> None:
        self.port = port or find_odderon_5310_port()
        self.fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = attrs[1] = attrs[3] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        self._buf = bytearray()
        self._drain()

    def __enter__(self) -> "OdderonSlcanClient":
        return self

    def __exit__(self, *exc: Any) -> None:
        try:
            self.send_cmd("C", timeout=0.3)
        except Exception:
            pass
        os.close(self.fd)

    def _drain(self) -> None:
        while select.select([self.fd], [], [], 0.02)[0]:
            os.read(self.fd, 4096)
        self._buf.clear()

    def send_cmd(self, cmd: str, timeout: float = 1.0) -> str:
        self._drain()
        os.write(self.fd, (cmd + "\r").encode("ascii"))
        out = bytearray()
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if select.select([self.fd], [], [], 0.05)[0]:
                out.extend(os.read(self.fd, 4096))
                if b"\n" in out or b"\r" in out or b"\x07" in out:
                    break
        return out.decode("ascii", errors="replace").strip()

    def read_lines(self, duration_s: float) -> list[str]:
        lines: list[str] = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < duration_s:
            rem = max(0.01, min(0.1, duration_s - (time.monotonic() - t0)))
            if select.select([self.fd], [], [], rem)[0]:
                self._buf.extend(os.read(self.fd, 4096))
                while True:
                    idx = -1
                    for sep in (b"\r", b"\n"):
                        pos = self._buf.find(sep)
                        if pos >= 0 and (idx < 0 or pos < idx):
                            idx = pos
                    if idx < 0:
                        break
                    raw_line = bytes(self._buf[:idx]).decode("ascii", errors="replace").strip()
                    del self._buf[: idx + 1]
                    if raw_line:
                        lines.append(raw_line)
        return lines


def query_can_status(port: str | None = None) -> dict[str, Any]:
    with OdderonSlcanClient(port) as c:
        status_raw = c.send_cmd("?")
        phy_raw = c.send_cmd("D")
        lb_raw = c.send_cmd("B")
        return {
            "port": c.port,
            "status": json.loads(status_raw) if status_raw.startswith("{") else status_raw,
            "u6_phy": json.loads(phy_raw) if phy_raw.startswith("{") else phy_raw,
            "loopback": json.loads(lb_raw) if lb_raw.startswith("{") else lb_raw,
        }


def sniff_can_listen_only(
    duration_s: float = 5.0,
    bitrate: int = 500000,
    port: str | None = None,
) -> dict[str, Any]:
    """Passively sniff raw CAN frames in hardware Listen-Only mode (SILM=1)."""
    with OdderonSlcanClient(port) as c:
        c.send_cmd("C")
        c.send_cmd("S5" if bitrate == 250000 else "S6")
        if "\x07" in c.send_cmd("L"):
            raise RuntimeError("Failed to open CAN1 in Listen-Only mode (is 12V OBD-II power ON?)")
        t0 = time.time()
        raw_lines = c.read_lines(duration_s)
        frames = [f for l in raw_lines if (f := parse_slcan_frame(l, now=time.time() - t0)) is not None]
        unique_ids = sorted({f.to_dict()["id"] for f in frames})
        return {
            "port": c.port,
            "mode": "listen_only",
            "bitrate": bitrate,
            "duration_s": duration_s,
            "frame_count": len(frames),
            "unique_ids": unique_ids,
            "frames": [f.to_dict() for f in frames[:200]],
        }


def parse_supported_pid_bitmap(base_pid: int, raw: bytes) -> list[int]:
    """Decode a 4-byte SAE J1979 Mode 01 supported-PID bitmap (0x00, 0x20, 0x40, ...)."""
    if len(raw) < 4:
        return []
    mask = int.from_bytes(raw[:4], "big")
    supported: list[int] = []
    for bit in range(32):
        if mask & (1 << (31 - bit)):
            supported.append((base_pid & 0xFF) + bit + 1)
    return supported


def summarize_obd_snapshot(readings: dict[str, list[dict[str, Any]]]) -> dict[str, Any]:
    """Select the primary ECU value per signal and add US/metric convenience fields."""
    summary: dict[str, Any] = {}
    for entries in readings.values():
        if not entries:
            continue
        chosen = next((e for e in entries if e.get("ecu_id") in PRIMARY_ECU_IDS), entries[0])
        sig = chosen.get("signal")
        val = chosen.get("value")
        if not sig or val is None:
            continue
        summary[sig] = val
        if sig == "speed":
            summary["speed_mph"] = round(float(val) * 0.621371, 2)
        elif sig == "coolant_temp":
            summary["coolant_temp_f"] = round(float(val) * 9.0 / 5.0 + 32.0, 1)
        elif sig == "ambient_temp":
            summary["ambient_temp_f"] = round(float(val) * 9.0 / 5.0 + 32.0, 1)
        elif sig == "intake_temp":
            summary["intake_temp_f"] = round(float(val) * 9.0 / 5.0 + 32.0, 1)
    return summary


def poll_obd_mode01(
    pids: list[int],
    bitrate: int = 500000,
    extended_29bit: bool = True,
    port: str | None = None,
    per_pid_timeout_s: float = 0.20,
) -> dict[str, Any]:
    """Poll strictly read-only SAE J1979 Mode 01 PIDs over CAN1."""
    results: dict[str, list[dict[str, Any]]] = {}
    with OdderonSlcanClient(port) as c:
        c.send_cmd("C")
        c.send_cmd("S5" if bitrate == 250000 else "S6")
        if "\x07" in c.send_cmd("O"):
            raise RuntimeError("Failed to open CAN1 in Read-Only OBD mode (is 12V OBD-II power ON?)")
        for pid in pids:
            req = encode_mode01_slcan_request(pid, extended_29bit=extended_29bit)
            c._drain()
            os.write(c.fd, (req + "\r").encode("ascii"))
            lines = c.read_lines(per_pid_timeout_s)
            replies = []
            for line in lines:
                fr = parse_slcan_frame(line)
                if fr is not None:
                    dec = parse_mode01_can_reply(fr, expected_pid=pid)
                    if dec is not None:
                        replies.append(dec)
            results[f"0x{pid:02x}"] = replies
        return {
            "port": c.port,
            "mode": "obd_readonly",
            "bitrate": bitrate,
            "extended_29bit": extended_29bit,
            "summary": summarize_obd_snapshot(results),
            "readings": results,
        }


def discover_obd_pids(
    bitrate: int = 500000,
    extended_29bit: bool = True,
    port: str | None = None,
) -> dict[str, Any]:
    """Discover all supported Mode 01 PIDs (0x00..0xE0) across responding ECUs (strictly read-only)."""
    by_ecu: dict[str, set[int]] = {}
    with OdderonSlcanClient(port) as c:
        c.send_cmd("C")
        c.send_cmd("S5" if bitrate == 250000 else "S6")
        if "\x07" in c.send_cmd("O"):
            raise RuntimeError("Failed to open CAN1 in Read-Only OBD mode (is 12V OBD-II power ON?)")
        for base in (0x00, 0x20, 0x40, 0x60, 0x80, 0xA0, 0xC0):
            req = encode_mode01_slcan_request(base, extended_29bit=extended_29bit)
            c._drain()
            os.write(c.fd, (req + "\r").encode("ascii"))
            lines = c.read_lines(0.25)
            next_supported = False
            for line in lines:
                fr = parse_slcan_frame(line)
                if fr is None:
                    continue
                dec = parse_mode01_can_reply(fr, expected_pid=base)
                if dec is None:
                    continue
                ecu = dec["ecu_id"]
                raw = bytes.fromhex(dec["raw_hex"])
                pids = parse_supported_pid_bitmap(base, raw)
                by_ecu.setdefault(ecu, set()).update(pids)
                if (base + 0x20) in pids:
                    next_supported = True
            if not next_supported:
                break
    ecus_out = {ecu: [f"0x{p:02x}" for p in sorted(pset)] for ecu, pset in sorted(by_ecu.items())}
    all_pids = sorted({p for pset in by_ecu.values() for p in pset})
    return {
        "port": c.port,
        "mode": "obd_readonly",
        "bitrate": bitrate,
        "extended_29bit": extended_29bit,
        "ecu_count": len(ecus_out),
        "supported_union": [f"0x{p:02x}" for p in all_pids],
        "by_ecu": ecus_out,
    }


def stream_obd_mode01(
    pids: list[int] | None = None,
    bitrate: int = 500000,
    extended_29bit: bool = True,
    interval_s: float = 0.5,
    duration_s: float | None = None,
    count: int | None = None,
    jsonl_path: str | None = None,
    mqtt_broker: str | None = None,
    mqtt_topic: str = "odderon/innova/5310/live",
    port: str | None = None,
) -> list[dict[str, Any]]:
    """Continuously stream strictly read-only Mode 01 telemetry snapshots to stdout/JSONL/MQTT."""
    poll_pids = pids if pids else list(DEFAULT_STREAM_PIDS)
    snapshots: list[dict[str, Any]] = []
    out_file = None
    if jsonl_path:
        p = Path(jsonl_path)
        p.parent.mkdir(parents=True, exist_ok=True)
        out_file = p.open("a", encoding="utf-8")

    try:
        with OdderonSlcanClient(port) as c:
            c.send_cmd("C")
            c.send_cmd("S5" if bitrate == 250000 else "S6")
            if "\x07" in c.send_cmd("O"):
                raise RuntimeError("Failed to open CAN1 in Read-Only OBD mode (is 12V OBD-II power ON?)")
            t_start = time.monotonic()
            sample_idx = 0
            while True:
                if count is not None and sample_idx >= count:
                    break
                if duration_s is not None and (time.monotonic() - t_start) >= duration_s:
                    break
                t_loop = time.monotonic()
                readings: dict[str, list[dict[str, Any]]] = {}
                for pid in poll_pids:
                    req = encode_mode01_slcan_request(pid, extended_29bit=extended_29bit)
                    c._drain()
                    os.write(c.fd, (req + "\r").encode("ascii"))
                    lines = c.read_lines(0.08)
                    replies = []
                    for line in lines:
                        fr = parse_slcan_frame(line)
                        if fr is not None:
                            dec = parse_mode01_can_reply(fr, expected_pid=pid)
                            if dec is not None:
                                replies.append(dec)
                    readings[f"0x{pid:02x}"] = replies

                snap = {
                    "t": round(time.time(), 3),
                    "sample": sample_idx,
                    "source": "odderon-5310",
                    "summary": summarize_obd_snapshot(readings),
                }
                snapshots.append(snap)
                line_json = json.dumps(snap)
                print(line_json, flush=True)
                if out_file is not None:
                    out_file.write(line_json + "\n")
                    out_file.flush()
                if mqtt_broker:
                    publish_json(mqtt_broker, mqtt_topic, snap)

                sample_idx += 1
                rem = interval_s - (time.monotonic() - t_loop)
                if rem > 0:
                    time.sleep(rem)
    except KeyboardInterrupt:
        pass
    finally:
        if out_file is not None:
            out_file.close()
    return snapshots


def decode_sae_j2012_dtc(hi: int, lo: int) -> str | None:
    """Decode a 2-byte SAE J2012 OBD-II DTC (e.g. 0x03 0x01 -> 'P0301', 0x0000 -> None)."""
    if hi == 0 and lo == 0:
        return None
    prefix = ("P", "C", "B", "U")[(hi >> 6) & 0x03]
    digit1 = (hi >> 4) & 0x03
    return f"{prefix}{digit1}{hi & 0x0F:X}{lo:02X}"


def decode_obd_dtc_payload(payload: bytes) -> list[str]:
    """Extract unique SAE J2012 DTC strings from a reassembled Mode 03/07/0A CAN ISO-TP payload.

    In ISO 15765-4 CAN, byte 0 is 0x43/0x47/0x4A, byte 1 is DTC count, and bytes 2.. are 2-byte DTCs.
    """
    if len(payload) < 4:
        return []
    out: list[str] = []
    for i in range(2, len(payload) - 1, 2):
        code = decode_sae_j2012_dtc(payload[i], payload[i + 1])
        if code and code not in out:
            out.append(code)
    return out


def _isotp_fc_slcan(rx_id: int, extended: bool) -> str | None:
    fc = "3000005555555555"
    if not extended and 0x7E8 <= rx_id <= 0x7EF:
        return f"t{rx_id - 8:03X}8{fc}"
    if extended and (rx_id & 0xFFFF0000) == 0x18DA0000:
        ecu = rx_id & 0xFF
        return f"T{0x18DA00F1 | (ecu << 8):08X}8{fc}"
    return None


def _isotp_query(
    client: OdderonSlcanClient,
    req_bytes: bytes,
    extended_29bit: bool = True,
    wait_s: float = 0.30,
) -> dict[str, bytes]:
    """Send a strictly read-only OBD-II query (Modes 01/03/06/07/09/0A) with ISO-TP multi-frame FC reassembly."""
    if not req_bytes or req_bytes[0] not in (0x01, 0x03, 0x06, 0x07, 0x09, 0x0A):
        raise ValueError("Refusing non-read-only OBD-II service")
    pad = bytes([len(req_bytes)]) + req_bytes + bytes([0x55] * (7 - len(req_bytes)))
    req_slcan = f"T18DB33F18{pad.hex().upper()}" if extended_29bit else f"t7DF8{pad.hex().upper()}"
    exp_pos = req_bytes[0] + 0x40

    client._drain()
    os.write(client.fd, (req_slcan + "\r").encode("ascii"))

    reassembled: dict[str, bytes] = {}
    pending: dict[int, tuple[int, bytearray, bool, int]] = {}
    t0 = time.monotonic()
    while time.monotonic() - t0 < wait_s:
        lines = client.read_lines(0.05)
        for line in lines:
            fr = parse_slcan_frame(line)
            if fr is None or len(fr.data) < 2:
                continue
            ptype = fr.data[0] >> 4
            ecu_key = f"0x{fr.can_id:08x}" if fr.extended else f"0x{fr.can_id:03x}"
            if ptype == 0 and fr.data[1] == exp_pos:
                flen = fr.data[0] & 0x0F
                if flen == 0 or 1 + flen > len(fr.data):
                    raise IsoTpError(f"Malformed ISO-TP single frame from {ecu_key}: len={flen}, dlc={len(fr.data)}")
                reassembled[ecu_key] = bytes(fr.data[1 : 1 + flen])
            elif ptype == 1 and len(fr.data) >= 3 and fr.data[2] == exp_pos:
                total = ((fr.data[0] & 0x0F) << 8) | fr.data[1]
                if total < 8:
                    raise IsoTpError(f"Malformed ISO-TP first frame from {ecu_key}: total={total}")
                buf = bytearray(fr.data[2:8])
                pending[fr.can_id] = (total, buf, fr.extended, 1)
                fc = _isotp_fc_slcan(fr.can_id, fr.extended)
                if fc:
                    os.write(client.fd, (fc + "\r").encode("ascii"))
            elif ptype == 2 and fr.can_id in pending:
                total, buf, ext, exp_sn = pending[fr.can_id]
                got_sn = fr.data[0] & 0x0F
                if got_sn != exp_sn:
                    raise IsoTpError(
                        f"ISO-TP sequence mismatch from {ecu_key}: expected SN {exp_sn}, got {got_sn}"
                    )
                buf.extend(fr.data[1:8])
                if len(buf) >= total:
                    reassembled[ecu_key] = bytes(buf[:total])
                    del pending[fr.can_id]
                else:
                    pending[fr.can_id] = (total, buf, ext, (exp_sn + 1) & 0x0F)
    if pending:
        details = ", ".join(
            f"{(f'0x{cid:08x}' if ext else f'0x{cid:03x}')} ({len(buf)}/{total}B)"
            for cid, (total, buf, ext, _sn) in pending.items()
        )
        raise IsoTpError(f"Incomplete ISO-TP multi-frame response: {details}")
    return reassembled


def read_obd_dtcs(
    bitrate: int = 500000,
    extended_29bit: bool = True,
    port: str | None = None,
) -> dict[str, Any]:
    """Read MIL/DTC status (Mode 01 PID 01) + Stored (03), Pending (07), and Permanent (0A) DTCs."""
    with OdderonSlcanClient(port) as c:
        c.send_cmd("C")
        c.send_cmd("S5" if bitrate == 250000 else "S6")
        if "\x07" in c.send_cmd("O"):
            raise RuntimeError("Failed to open CAN1 in Read-Only OBD mode (is 12V OBD-II power ON?)")

        mil_resps = _isotp_query(c, bytes([0x01, 0x01]), extended_29bit=extended_29bit)
        mil_on = False
        mil_count = 0
        for payload in mil_resps.values():
            if len(payload) >= 3:
                if payload[2] & 0x80:
                    mil_on = True
                mil_count = max(mil_count, payload[2] & 0x7F)

        out_modes: dict[str, dict[str, list[str]]] = {}
        for name, svc in (("stored", 0x03), ("pending", 0x07), ("permanent", 0x0A)):
            resps = _isotp_query(c, bytes([svc]), extended_29bit=extended_29bit)
            out_modes[name] = {ecu: decode_obd_dtc_payload(p) for ecu, p in sorted(resps.items())}

        all_stored = sorted({d for lst in out_modes["stored"].values() for d in lst})
        all_pending = sorted({d for lst in out_modes["pending"].values() for d in lst})
        all_perm = sorted({d for lst in out_modes["permanent"].values() for d in lst})
        return {
            "port": c.port,
            "mode": "obd_readonly",
            "bitrate": bitrate,
            "extended_29bit": extended_29bit,
            "mil_on": mil_on,
            "mil_dtc_count": mil_count,
            "stored": all_stored,
            "pending": all_pending,
            "permanent": all_perm,
            "by_ecu": out_modes,
        }


def read_obd_vin(
    bitrate: int = 500000,
    extended_29bit: bool = True,
    port: str | None = None,
) -> dict[str, Any]:
    """Read vehicle VIN via strictly read-only SAE J1979 Mode 09 PID 02 (ISO-TP multi-frame)."""
    with OdderonSlcanClient(port) as c:
        c.send_cmd("C")
        c.send_cmd("S5" if bitrate == 250000 else "S6")
        if "\x07" in c.send_cmd("O"):
            raise RuntimeError("Failed to open CAN1 in Read-Only OBD mode (is 12V OBD-II power ON?)")
        resps = _isotp_query(c, bytes([0x09, 0x02]), extended_29bit=extended_29bit, wait_s=0.45)
        vins: dict[str, str] = {}
        for ecu, payload in sorted(resps.items()):
            # Payload: [0x49, 0x02, 0x01, <17 ASCII VIN chars>]
            if len(payload) >= 20:
                vins[ecu] = payload[3:20].decode("ascii", errors="replace").strip("\x00 ")
        primary_vin = next(iter(vins.values()), None)
        return {
            "port": c.port,
            "mode": "obd_readonly",
            "bitrate": bitrate,
            "extended_29bit": extended_29bit,
            "vin": primary_vin,
            "by_ecu": vins,
        }


def decode_uds19_dtc_payload(payload: bytes) -> list[dict[str, Any]]:
    """Decode ISO 14229 UDS 0x59 0x02 <availMask> [hi, lo, ftb, status]... into structured DTCs."""
    if len(payload) < 7 or payload[0] != 0x59 or payload[1] != 0x02:
        return []
    out: list[dict[str, Any]] = []
    for i in range(3, len(payload) - 3, 4):
        hi, lo, ftb, status = payload[i], payload[i + 1], payload[i + 2], payload[i + 3]
        base = decode_sae_j2012_dtc(hi, lo)
        if not base:
            continue
        code = f"{base}-{ftb:02X}" if ftb else base
        out.append(
            {
                "code": code,
                "description": describe_dtc(code),
                "status_hex": f"0x{status:02x}",
                "confirmed": bool(status & 0x08),
                "pending": bool(status & 0x04),
                "test_failed": bool(status & 0x01),
                "mil_requested": bool(status & 0x80),
            }
        )
    return out


STANDARD_UDS_DIDS: dict[int, str] = {
    0xF187: "ecu_part_number",
    0xF189: "ecu_software_version",
    0xF18C: "ecu_serial_number",
    0xF190: "vin",
    0xF191: "ecu_hardware_number",
    0xF194: "supplier_software_number",
    0xF195: "supplier_software_version",
    0xF197: "system_name",
}

UDS_NRC_DESCRIPTIONS: dict[int, str] = {
    0x10: "generalReject",
    0x11: "serviceNotSupported",
    0x12: "subFunctionNotSupported",
    0x13: "incorrectMessageLengthOrInvalidFormat",
    0x14: "responseTooLong",
    0x21: "busyRepeatRequest",
    0x22: "conditionsNotCorrect",
    0x24: "requestSequenceError",
    0x31: "requestOutOfRange",
    0x33: "securityAccessDenied",
    0x35: "invalidKey",
    0x36: "exceededNumberOfAttempts",
    0x37: "requiredTimeDelayNotExpired",
    0x70: "uploadDownloadNotAccepted",
    0x72: "generalProgrammingFailure",
    0x78: "requestCorrectlyReceivedResponsePending",
    0x7E: "subFunctionNotSupportedInActiveSession",
    0x7F: "serviceNotSupportedInActiveSession",
}

READONLY_UDS_SERVICES = frozenset({0x01, 0x02, 0x03, 0x07, 0x09, 0x0A, 0x19, 0x22, 0x3E})
ALLOWED_PRO_UDS_SERVICES = frozenset({0x04, 0x10, 0x11, 0x14, 0x2E, 0x2F, 0x31})


def is_readonly_uds_request(req_bytes: bytes) -> bool:
    """Return True iff req_bytes is a strictly read-only OBD-II/UDS diagnostic request."""
    if not req_bytes:
        return False
    svc = req_bytes[0]
    if svc == 0x19:
        return len(req_bytes) >= 2 and req_bytes[1] in (0x01, 0x02, 0x0A)
    return svc in READONLY_UDS_SERVICES


def decode_uds_response(req_svc: int, payload: bytes) -> dict[str, Any]:
    """Decode an ISO 14229 positive (svc+0x40) or negative (0x7F) UDS response."""
    if len(payload) >= 3 and payload[0] == 0x7F:
        nrc = payload[2]
        return {
            "positive": False,
            "requested_service": f"0x{payload[1]:02x}",
            "nrc_hex": f"0x{nrc:02x}",
            "nrc_name": UDS_NRC_DESCRIPTIONS.get(nrc, "unknownNRC"),
            "raw_hex": payload.hex(),
        }
    pos_sid = (req_svc + 0x40) & 0xFF
    data = payload[1:] if payload and payload[0] == pos_sid else payload
    printable = "".join(chr(b) if 32 <= b <= 126 else "." for b in data)
    out: dict[str, Any] = {
        "positive": bool(payload and payload[0] == pos_sid),
        "response_sid": f"0x{payload[0]:02x}" if payload else None,
        "raw_hex": payload.hex(),
    }
    if data and sum(32 <= b <= 126 for b in data) >= max(3, len(data) // 2):
        out["ascii"] = printable.strip(". ")
    return out


def decode_uds22_did_payload(payload: bytes) -> dict[str, Any] | None:
    """Decode an ISO 14229 UDS 0x62 (ReadDataByIdentifier) positive response."""
    if len(payload) < 4 or payload[0] != 0x62:
        return None
    did = (payload[1] << 8) | payload[2]
    val = payload[3:]
    ascii_str = val.decode("ascii", errors="replace").strip("\x00 ")
    is_printable = bool(val) and all(32 <= b <= 126 or b == 0 for b in val)
    return {
        "did": f"0x{did:04x}",
        "name": STANDARD_UDS_DIDS.get(did, f"did_0x{did:04x}"),
        "raw_hex": val.hex(),
        "ascii": ascii_str if is_printable and ascii_str else None,
    }


def _encode_isotp_tx_frames(tx_id: int, extended_29bit: bool, payload: bytes) -> list[str]:
    """Encode 1..64-byte payload into ISO 15765-2 Single Frame or First+Consecutive SLCAN frames."""
    if not payload or len(payload) > 64:
        raise ValueError("ISO-TP payload must be 1..64 bytes")

    def fmt(data: bytes) -> str:
        padded = (data + bytes([0x55] * (8 - len(data))))[:8]
        if extended_29bit:
            return f"T{tx_id:08X}8{padded.hex().upper()}"
        return f"t{tx_id:03X}8{padded.hex().upper()}"

    if len(payload) <= 7:
        return [fmt(bytes([len(payload)]) + payload)]

    # Multi-frame ISO-TP: First Frame (0x10..0x1F) + Consecutive Frames (0x21..0x2F, 0x20..)
    n = len(payload)
    frames = [fmt(bytes([0x10 | ((n >> 8) & 0x0F), n & 0xFF]) + payload[:6])]
    pos = 6
    seq = 1
    while pos < n:
        frames.append(fmt(bytes([0x20 | (seq & 0x0F)]) + payload[pos : pos + 7]))
        pos += 7
        seq = (seq + 1) & 0x0F
    return frames


def _wait_isotp_fc(client: OdderonSlcanClient, timeout_s: float = 0.25) -> tuple[int, float]:
    """Wait for ISO 15765-2 Flow Control (0x30 CTS / 0x31 WAIT / 0x32 OVFLW).

    Returns (block_size, st_min_s) on CTS, or raises IsoTpError on overflow/wait-limit/timeout.
    """
    waits_seen = 0
    fc_t0 = time.monotonic()
    while time.monotonic() - fc_t0 < timeout_s:
        for line in client.read_lines(0.03):
            fr = parse_slcan_frame(line)
            if fr is None or len(fr.data) < 3 or (fr.data[0] >> 4) != 0x3:
                continue
            fs = fr.data[0] & 0x0F
            bs = fr.data[1]
            st_raw = fr.data[2]
            if fs == 0x0:
                if st_raw <= 0x7F:
                    st_min_s = min(0.127, max(0.001, st_raw / 1000.0))
                elif 0xF1 <= st_raw <= 0xF9:
                    st_min_s = 0.001
                else:
                    st_min_s = 0.005
                return bs, st_min_s
            if fs == 0x1:
                waits_seen += 1
                if waits_seen > 3:
                    raise IsoTpError("ISO-TP Flow Control WAIT (0x31) limit exceeded")
                fc_t0 = time.monotonic()
                continue
            if fs == 0x2:
                raise IsoTpError("ISO-TP Flow Control Overflow (0x32) from ECU")
            raise IsoTpError(f"Invalid ISO-TP Flow Control status 0x3{fs:X} from ECU")
    raise IsoTpError("ISO-TP timeout waiting for Flow Control (0x30) from ECU")


def _isotp_query_id(
    client: OdderonSlcanClient,
    tx_id: int,
    extended_29bit: bool,
    req_bytes: bytes,
    wait_s: float = 0.25,
    allow_write: bool = False,
) -> dict[str, bytes]:
    """Send an OBD-II / UDS query (single or multi-frame ISO-TP TX/RX) to a specific CAN ID."""
    if not req_bytes or len(req_bytes) > 64:
        raise ValueError("UDS request must be 1..64 bytes")
    svc = req_bytes[0]
    if not is_readonly_uds_request(req_bytes):
        if not allow_write or svc not in ALLOWED_PRO_UDS_SERVICES:
            raise PermissionError(
                f"Refusing non-read-only UDS service 0x{svc:02x} without explicit allow_write=True"
            )
    tx_frames = _encode_isotp_tx_frames(tx_id, extended_29bit, req_bytes)
    exp_pos = (svc + 0x40) & 0xFF

    client._drain()
    os.write(client.fd, (tx_frames[0] + "\r").encode("ascii"))

    # Multi-frame TX requires explicit ECU ISO-TP Flow Control (0x30 CTS) before sending CFs
    if len(tx_frames) > 1:
        bs, st_min_s = _wait_isotp_fc(client, timeout_s=0.25)
        sent_in_block = 0
        for idx, cf in enumerate(tx_frames[1:]):
            os.write(client.fd, (cf + "\r").encode("ascii"))
            sent_in_block += 1
            if idx + 1 < len(tx_frames) - 1:
                if bs > 0 and sent_in_block >= bs:
                    bs, st_min_s = _wait_isotp_fc(client, timeout_s=0.25)
                    sent_in_block = 0
                else:
                    time.sleep(st_min_s)

    reassembled: dict[str, bytes] = {}
    pending: dict[int, tuple[int, bytearray, bool, int]] = {}
    t0 = time.monotonic()
    while time.monotonic() - t0 < wait_s:
        lines = client.read_lines(0.03)
        fc_sent_in_batch = False
        for line in lines:
            fr = parse_slcan_frame(line)
            if fr is None or len(fr.data) < 2:
                continue
            ptype = fr.data[0] >> 4
            ecu_key = f"0x{fr.can_id:08x}" if fr.extended else f"0x{fr.can_id:03x}"
            if ptype == 0 and (
                fr.data[1] == exp_pos or (fr.data[1] == 0x7F and len(fr.data) >= 4 and fr.data[2] == svc)
            ):
                flen = fr.data[0] & 0x0F
                if flen == 0 or 1 + flen > len(fr.data):
                    raise IsoTpError(f"Malformed ISO-TP single frame from {ecu_key}: len={flen}, dlc={len(fr.data)}")
                reassembled[ecu_key] = bytes(fr.data[1 : 1 + flen])
            elif ptype == 1 and len(fr.data) >= 3 and fr.data[2] == exp_pos:
                total = ((fr.data[0] & 0x0F) << 8) | fr.data[1]
                if total < 8:
                    raise IsoTpError(f"Malformed ISO-TP first frame from {ecu_key}: total={total}")
                buf = bytearray(fr.data[2:8])
                pending[fr.can_id] = (total, buf, fr.extended, 1)
                fc = _isotp_fc_slcan(fr.can_id, fr.extended)
                if fc:
                    if fc_sent_in_batch:
                        # Pace back-to-back Flow Controls so STM32 CAN1 Mailbox 0 drains (~0.3 ms wire time).
                        time.sleep(0.003)
                    os.write(client.fd, (fc + "\r").encode("ascii"))
                    fc_sent_in_batch = True
            elif ptype == 2 and fr.can_id in pending:
                total, buf, ext, exp_sn = pending[fr.can_id]
                got_sn = fr.data[0] & 0x0F
                if got_sn != exp_sn:
                    raise IsoTpError(
                        f"ISO-TP sequence mismatch from {ecu_key}: expected SN {exp_sn}, got {got_sn}"
                    )
                buf.extend(fr.data[1:8])
                if len(buf) >= total:
                    reassembled[ecu_key] = bytes(buf[:total])
                    del pending[fr.can_id]
                else:
                    pending[fr.can_id] = (total, buf, ext, (exp_sn + 1) & 0x0F)
    if pending:
        details = ", ".join(
            f"{(f'0x{cid:08x}' if ext else f'0x{cid:03x}')} ({len(buf)}/{total}B)"
            for cid, (total, buf, ext, _sn) in pending.items()
        )
        raise IsoTpError(f"Incomplete ISO-TP multi-frame response: {details}")
    return reassembled


def scan_all_systems_readonly(
    bitrate: int = 500000,
    extended_29bit: bool = True,
    mscan: bool = False,
    port: str | None = None,
) -> dict[str, Any]:
    """Legacy inspection-report OBD summary. Use can-scan-all for profile scans."""
    from .diagnostic_transport import Address, transact
    from .diagnostics import PRESENT, dtc_result

    class ReportTransport:
        def begin(self):
            c._drain()

        def send_frame(self, address, data):
            address_text = address.label[2:]
            prefix = "T" if address.extended else "t"
            os.write(c.fd, f"{prefix}{address_text}8{data.hex().upper()}\r".encode("ascii"))
            time.sleep(0.003)

        def receive(self, seconds):
            for line in c.read_lines(seconds):
                frame = parse_slcan_frame(line)
                if frame:
                    yield frame

        def finish(self):
            pass

    with OdderonSlcanClient(port) as c:
        c.send_cmd("C")
        c.send_cmd("U1" if mscan else "U0")
        br_cmd = "S4" if bitrate == 125000 else ("S5" if bitrate == 250000 else "S6")
        c.send_cmd(br_cmd)
        if "\x07" in c.send_cmd("O"):
            raise RuntimeError("Failed to open CAN1 in Read-Only OBD mode (is 12V OBD-II power ON?)")

        functional = Address(0x18DB33F1, True) if extended_29bit else Address(0x7DF)
        io = ReportTransport()
        mil_resps = transact(io, functional, b"\x01\x01")
        observed = {addr for addr, reply in mil_resps.items()
                    if not reply.error and reply.payloads and len(reply.payloads[-1]) == 6
                    and reply.payloads[-1][:2] == b"\x41\x01"}
        mil_on = any(mil_resps[addr].payloads[-1][2] & 0x80 for addr in observed) if observed else None
        obd_dtcs = {}
        obd_results = {}
        all_dtcs = []
        for name, svc in (("stored", 0x03), ("pending", 0x07), ("permanent", 0x0A)):
            req = bytes((svc,))
            replies = transact(io, functional, req)
            entries = {addr.label: dtc_result(replies.get(addr), req) for addr in observed | replies.keys()}
            codes = set()
            for ecu, result in entries.items():
                if result["status"] == PRESENT:
                    for dtc in result["dtcs"]:
                        code = dtc["code"]
                        codes.add(code)
                        all_dtcs.append({"code": code, "kind": name, "ecu_id": ecu,
                                         "description": describe_dtc(code)})
            obd_dtcs[name] = [{"code": code, "description": describe_dtc(code)} for code in sorted(codes)]
            obd_results[name] = entries

        vin_resps = transact(io, functional, b"\x09\x02")
        vin = next((p[3:].decode("ascii") for reply in vin_resps.values() if not reply.error
                    for p in reply.payloads if len(p) == 20 and p[:3] == b"\x49\x02\x01"
                    and p[3:].isalnum()), None)
        if mscan:
            c.send_cmd("C")
            c.send_cmd("U0")
        return {
            "port": c.port,
            "mode": "obd_inspection_readonly",
            "coverage": "emissions",
            "bus": "mscan_p3_11" if mscan else "hscan_p6_14",
            "bitrate": bitrate,
            "extended_29bit": extended_29bit,
            "vin": vin,
            "mil_on": mil_on,
            "obd_dtcs": obd_dtcs,
            "obd_results": obd_results,
            "all_dtcs": all_dtcs,
        }

def read_ecu_info_uds22(
    dids: list[int] | None = None,
    bitrate: int = 500000,
    extended_29bit: bool = True,
    mscan: bool = False,
    port: str | None = None,
) -> dict[str, Any]:
    """Read-only ISO 14229 UDS 0x22 (ReadDataByIdentifier) sweep across ECUs."""
    query_dids = dids if dids else [0xF190, 0xF187, 0xF189, 0xF18C, 0xF191, 0xF197]
    by_ecu: dict[str, list[dict[str, Any]]] = {}
    with OdderonSlcanClient(port) as c:
        c.send_cmd("C")
        c.send_cmd("U1" if mscan else "U0")
        br_cmd = "S4" if bitrate == 125000 else ("S5" if bitrate == 250000 else "S6")
        c.send_cmd(br_cmd)
        if "\x07" in c.send_cmd("O"):
            raise RuntimeError("Failed to open CAN1 in Read-Only OBD mode (is 12V OBD-II power ON?)")

        func_id = 0x18DB33F1 if extended_29bit else 0x7DF
        for did in query_dids:
            req = bytes([0x22, (did >> 8) & 0xFF, did & 0xFF])
            for ecu, payload in _isotp_query_id(c, func_id, extended_29bit, req, wait_s=0.22).items():
                dec = decode_uds22_did_payload(payload)
                if dec is not None:
                    by_ecu.setdefault(ecu, []).append(dec)

        if mscan:
            c.send_cmd("C")
            c.send_cmd("U0")

        return {
            "port": c.port,
            "mode": "uds22_readonly",
            "bus": "mscan_p3_11" if mscan else "hscan_p6_14",
            "bitrate": bitrate,
            "extended_29bit": extended_29bit,
            "dids_queried": [f"0x{d:04x}" for d in query_dids],
            "ecu_count": len(by_ecu),
            "by_ecu": by_ecu,
        }


def send_uds_command(
    tx_id: int,
    payload: bytes,
    bitrate: int = 500000,
    mscan: bool = False,
    wait_s: float = 0.35,
    allow_write: bool = False,
    port: str | None = None,
) -> dict[str, Any]:
    """Send an ISO 14229 UDS diagnostic request to tx_id (11-bit or 29-bit).

    Read-only services (0x01/0x03/0x07/0x09/0x0A/0x19[01,02,0A]/0x22/0x3E) work immediately.
    Write/control services (0x04/0x10/0x11/0x14/0x2E/0x2F/0x31) require BOTH:
      1. allow_write=True (--i-understand-risks) on the host CLI, AND
      2. Physical Pro Write unlock on the 5310's own buttons (View 4 SERVICE -> 5. PRO WRITE MODE).
    """
    if not payload or len(payload) > 64:
        raise ValueError("UDS payload must be 1..64 bytes")
    readonly = is_readonly_uds_request(payload)
    if not readonly:
        if not allow_write:
            raise PermissionError(
                f"Refusing write/control UDS service 0x{payload[0]:02x} without allow_write=True (--i-understand-risks)"
            )
        if payload[0] not in ALLOWED_PRO_UDS_SERVICES:
            raise PermissionError(f"Unsupported UDS service 0x{payload[0]:02x}")

    extended = tx_id > 0x7FF
    with OdderonSlcanClient(port) as c:
        if not readonly:
            st_raw = c.send_cmd("?")
            st = json.loads(st_raw) if st_raw.startswith("{") else {}
            if not st.get("pro_unlocked"):
                raise RuntimeError(
                    "5310 is locked in READ-ONLY mode! On the 5310 screen: open View 4 (SERVICE) -> "
                    "5. PRO WRITE MODE -> press ENTER to confirm unlock (parked only, 5-min auto-lock)."
                )
        c.send_cmd("C")
        c.send_cmd("U1" if mscan else "U0")
        br_cmd = "S4" if bitrate == 125000 else ("S5" if bitrate == 250000 else "S6")
        c.send_cmd(br_cmd)
        if "\x07" in c.send_cmd("O"):
            raise RuntimeError("Failed to open CAN1 (is 12V OBD-II power ON?)")

        raw_resps = _isotp_query_id(
            c, tx_id, extended, payload, wait_s=wait_s, allow_write=allow_write
        )
        decoded = {
            ecu: decode_uds_response(payload[0], raw)
            for ecu, raw in sorted(raw_resps.items())
        }
        if mscan:
            c.send_cmd("C")
            c.send_cmd("U0")

        return {
            "port": c.port,
            "tx_id": f"0x{tx_id:08x}" if extended else f"0x{tx_id:03x}",
            "extended_29bit": extended,
            "request_hex": payload.hex(),
            "readonly": readonly,
            "bus": "mscan_p3_11" if mscan else "hscan_p6_14",
            "bitrate": bitrate,
            "responses": decoded,
        }


def decode_im_readiness(raw_abcd: bytes) -> dict[str, Any]:
    """Decode SAE J1979 Mode 01 PID 0x01 (4 bytes A, B, C, D) into I/M emissions readiness."""
    if len(raw_abcd) < 4:
        raise ValueError("Mode 01 PID 01 requires 4 bytes (A, B, C, D)")
    a, b, c, d = raw_abcd[0], raw_abcd[1], raw_abcd[2], raw_abcd[3]
    mil_on = bool(a & 0x80)
    dtc_count = a & 0x7F
    compression = bool(b & 0x08)

    def _state(avail: bool, inc: bool) -> str:
        if not avail:
            return "N/A"
        return "INCOMPLETE" if inc else "READY"

    monitors: dict[str, str] = {
        "misfire": _state(bool(b & 0x01), bool(b & 0x10)),
        "fuel_system": _state(bool(b & 0x02), bool(b & 0x20)),
        "components": _state(bool(b & 0x04), bool(b & 0x40)),
    }
    non_cont_names = (
        ("nmhc_catalyst", "nox_scr", "boost_pressure", "exhaust_gas_sensor", "pm_filter", "egr_vvt")
        if compression
        else (
            "catalyst",
            "heated_catalyst",
            "evap_system",
            "secondary_air",
            "ac_refrigerant",
            "oxygen_sensor",
            "oxygen_sensor_heater",
            "egr_vvt",
        )
    )
    bit_positions = (0, 1, 3, 5, 6, 7) if compression else (0, 1, 2, 3, 4, 5, 6, 7)
    for name, bit in zip(non_cont_names, bit_positions):
        monitors[name] = _state(bool(c & (1 << bit)), bool(d & (1 << bit)))

    incomplete = [k for k, v in monitors.items() if v == "INCOMPLETE"]
    return {
        "mil_on": mil_on,
        "dtc_count": dtc_count,
        "ignition_type": "compression_diesel" if compression else "spark_gas_hybrid",
        "smog_ready": (not mil_on) and (len(incomplete) == 0),
        "incomplete_count": len(incomplete),
        "incomplete_monitors": incomplete,
        "monitors": monitors,
    }


def read_im_readiness(
    bitrate: int = 500000,
    extended_29bit: bool = True,
    port: str | None = None,
) -> dict[str, Any]:
    """Read full SAE J1979 I/M Emissions Readiness (PID 01) + distance with MIL / since clear."""
    with OdderonSlcanClient(port) as c:
        c.send_cmd("C")
        c.send_cmd("S5" if bitrate == 250000 else "S6")
        if "\x07" in c.send_cmd("O"):
            raise RuntimeError("Failed to open CAN1 in Read-Only OBD mode (is 12V OBD-II power ON?)")
        func_id = 0x18DB33F1 if extended_29bit else 0x7DF
        r01 = _isotp_query_id(c, func_id, extended_29bit, bytes([0x01, 0x01]), wait_s=0.25)
        by_ecu: dict[str, dict[str, Any]] = {}
        for ecu, payload in sorted(r01.items()):
            if len(payload) >= 6 and payload[0] == 0x41 and payload[1] == 0x01:
                by_ecu[ecu] = decode_im_readiness(payload[2:6])

        dist_mil_km = None
        for payload in _isotp_query_id(c, func_id, extended_29bit, bytes([0x01, 0x21]), wait_s=0.20).values():
            if len(payload) >= 4 and payload[0] == 0x41 and payload[1] == 0x21:
                dist_mil_km = (payload[2] << 8) | payload[3]
                break

        dist_clr_km = None
        for payload in _isotp_query_id(c, func_id, extended_29bit, bytes([0x01, 0x31]), wait_s=0.20).values():
            if len(payload) >= 4 and payload[0] == 0x41 and payload[1] == 0x31:
                dist_clr_km = (payload[2] << 8) | payload[3]
                break

        primary = next((by_ecu[e] for e in PRIMARY_ECU_IDS if e in by_ecu), next(iter(by_ecu.values()), None))
        return {
            "port": c.port,
            "mode": "im_readiness_readonly",
            "bitrate": bitrate,
            "extended_29bit": extended_29bit,
            "primary": primary,
            "distance_with_mil_km": dist_mil_km,
            "distance_since_clear_km": dist_clr_km,
            "distance_since_clear_mi": round(dist_clr_km * 0.621371, 1) if dist_clr_km is not None else None,
            "by_ecu": by_ecu,
        }


def read_freeze_frame(
    frame_idx: int = 0,
    bitrate: int = 500000,
    extended_29bit: bool = True,
    port: str | None = None,
) -> dict[str, Any]:
    """Read strictly read-only SAE J1979 Mode 02 Freeze Frame snapshot."""
    ff_pids = (0x04, 0x05, 0x06, 0x07, 0x0C, 0x0D, 0x0F, 0x11)
    with OdderonSlcanClient(port) as c:
        c.send_cmd("C")
        c.send_cmd("S5" if bitrate == 250000 else "S6")
        if "\x07" in c.send_cmd("O"):
            raise RuntimeError("Failed to open CAN1 in Read-Only OBD mode (is 12V OBD-II power ON?)")
        func_id = 0x18DB33F1 if extended_29bit else 0x7DF
        trig = _isotp_query_id(c, func_id, extended_29bit, bytes([0x02, 0x02, frame_idx & 0xFF]), wait_s=0.22)
        trigger_dtc = None
        for payload in trig.values():
            if len(payload) >= 5 and payload[0] == 0x42 and payload[1] == 0x02:
                trigger_dtc = decode_sae_j2012_dtc(payload[3], payload[4])
                if trigger_dtc:
                    break

        snapshot: dict[str, Any] = {}
        for pid in ff_pids:
            resps = _isotp_query_id(c, func_id, extended_29bit, bytes([0x02, pid, frame_idx & 0xFF]), wait_s=0.16)
            for payload in resps.values():
                if len(payload) >= 4 and payload[0] == 0x42 and payload[1] == pid:
                    dec = decode_mode01_value(pid, payload[3:])
                    if dec.get("signal"):
                        snapshot[dec["signal"]] = dec["value"]
                        break
        return {
            "port": c.port,
            "mode": "freeze_frame_readonly",
            "frame": frame_idx,
            "trigger_dtc": trigger_dtc,
            "trigger_description": describe_dtc(trigger_dtc) if trigger_dtc else None,
            "snapshot": snapshot,
        }


def run_battery_health_test(
    duration_s: float = 10.0,
    bitrate: int = 500000,
    extended_29bit: bool = True,
    port: str | None = None,
) -> dict[str, Any]:
    """Monitor 12V bus voltage (Mode 01 PID 0x42) to evaluate battery / crank sag / charging health."""
    samples_v: list[float] = []
    with OdderonSlcanClient(port) as c:
        c.send_cmd("C")
        c.send_cmd("S5" if bitrate == 250000 else "S6")
        if "\x07" in c.send_cmd("O"):
            raise RuntimeError("Failed to open CAN1 in Read-Only OBD mode (is 12V OBD-II power ON?)")
        t0 = time.monotonic()
        req = encode_mode01_slcan_request(0x42, extended_29bit=extended_29bit)
        while time.monotonic() - t0 < duration_s:
            c._drain()
            os.write(c.fd, (req + "\r").encode("ascii"))
            for line in c.read_lines(0.15):
                fr = parse_slcan_frame(line)
                if fr is None:
                    continue
                dec = parse_mode01_can_reply(fr, expected_pid=0x42)
                if dec and dec.get("value") is not None:
                    samples_v.append(float(dec["value"]))
                    break
            time.sleep(0.10)

    if not samples_v:
        return {"port": c.port, "samples": 0, "verdict": "NO_DATA"}
    vmin, vmax, vavg = min(samples_v), max(samples_v), sum(samples_v) / len(samples_v)
    if vmax > 15.2:
        verdict = "OVERCHARGING_WARNING"
    elif vmin < 9.8:
        verdict = "WEAK_BATTERY_CRANK_SAG"
    elif vmax >= 13.4:
        verdict = "CHARGING_GOOD"
    elif vmin >= 12.2:
        verdict = "BATTERY_RESTING_GOOD"
    else:
        verdict = "LOW_CHARGE"
    return {
        "port": c.port,
        "duration_s": duration_s,
        "samples": len(samples_v),
        "min_v": round(vmin, 3),
        "avg_v": round(vavg, 3),
        "max_v": round(vmax, 3),
        "verdict": verdict,
    }


def run_live_tui(
    bitrate: int = 500000,
    extended_29bit: bool = True,
    interval_s: float = 0.4,
    port: str | None = None,
) -> None:
    """Zero-dependency live ANSI terminal dashboard for Odderon 5310 (Ctrl+C to exit)."""
    pids = [0x0D, 0x5B, 0x0C, 0x2F, 0x05, 0x42, 0x11, 0x04, 0x06, 0x07, 0x0F]
    vmin: float | None = None
    vmax: float | None = None
    with OdderonSlcanClient(port) as c:
        c.send_cmd("C")
        c.send_cmd("S5" if bitrate == 250000 else "S6")
        if "\x07" in c.send_cmd("O"):
            raise RuntimeError("Failed to open CAN1 in Read-Only OBD mode (is 12V OBD-II power ON?)")
        try:
            while True:
                t_loop = time.monotonic()
                readings: dict[str, list[dict[str, Any]]] = {}
                for pid in pids:
                    req = encode_mode01_slcan_request(pid, extended_29bit=extended_29bit)
                    c._drain()
                    os.write(c.fd, (req + "\r").encode("ascii"))
                    replies = []
                    for line in c.read_lines(0.06):
                        fr = parse_slcan_frame(line)
                        if fr is not None:
                            dec = parse_mode01_can_reply(fr, expected_pid=pid)
                            if dec is not None:
                                replies.append(dec)
                    readings[f"0x{pid:02x}"] = replies
                s = summarize_obd_snapshot(readings)
                v = s.get("module_voltage")
                if v is not None:
                    vmin = v if vmin is None else min(vmin, v)
                    vmax = v if vmax is None else max(vmax, v)
                lines = [
                    "\x1b[2J\x1b[H",
                    "==============================================================",
                    f"  ODDERON 5310 LIVE TELEMETRY TUI   ({c.port} @ {bitrate//1000}k {'29b' if extended_29bit else '11b'})",
                    "==============================================================",
                    f"  SPEED    : {s.get('speed_mph', '--'):>6} MPH   ({s.get('speed', '--')} km/h)",
                    f"  HV SOC   : {s.get('hv_battery_soc', '--'):>6} %",
                    f"  ENGINE   : {s.get('rpm', '--'):>6} RPM   | LOAD: {s.get('engine_load', '--')}%  THR: {s.get('throttle', '--')}%",
                    f"  FUEL     : {s.get('fuel_level', '--'):>6} %     | STFT: {s.get('stft_bank1', '--')}%  LTFT: {s.get('ltft_bank1', '--')}%",
                    f"  COOLANT  : {s.get('coolant_temp_f', '--'):>6} F     ({s.get('coolant_temp', '--')} C) | IAT: {s.get('intake_temp_f', '--')} F",
                    f"  12V BUS  : {s.get('module_voltage', '--'):>6} V     (MIN: {vmin if vmin is not None else '--'}V  MAX: {vmax if vmax is not None else '--'}V)",
                    "==============================================================",
                    "  Press Ctrl+C to exit (READ-ONLY mode active)",
                ]
                print("\n".join(lines), flush=True)
                rem = interval_s - (time.monotonic() - t_loop)
                if rem > 0:
                    time.sleep(rem)
        except KeyboardInterrupt:
            print("\nExited Odderon Live TUI.")


def set_5310_view(view: str, port: str | None = None) -> dict[str, Any]:
    """Switch the 5310's TFT LCD between cluster/monitor/dtcs/wireless/service/graph/readiness/menu/blackbox/toggle."""
    code = {
        "cluster": "W0",
        "monitor": "W1",
        "dtcs": "W2",
        "wireless": "W3",
        "service": "W4",
        "graph": "W5",
        "readiness": "W6",
        "menu": "W7",
        "blackbox": "W8",
        "toggle": "WT",
    }[view]
    with OdderonSlcanClient(port) as c:
        resp = c.send_cmd(code)
        return {"port": c.port, "requested": view, "response": resp}


def set_5310_backlight(on: bool, port: str | None = None) -> dict[str, Any]:
    """Toggle the 5310 display & backlight (on=True normal, on=False Stealth Mode)."""
    with OdderonSlcanClient(port) as c:
        resp = c.send_cmd("~BL1" if on else "~BL0")
        return {"port": c.port, "backlight": on, "response": resp}


def manage_5310_blackbox(
    *,
    dump: bool = False,
    export_path: str | None = None,
    clear: bool = False,
    port: str | None = None,
) -> dict[str, Any]:
    """Inspect, dump/export to JSONL, or erase the 5310's 896 KB Bank-2 Flash black-box logger."""
    with OdderonSlcanClient(port) as c:
        if clear:
            os.write(c.fd, b"~BBCLR\r")
            buf = b""
            t0 = time.monotonic()
            while time.monotonic() - t0 < 15.0:
                if select.select([c.fd], [], [], 0.1)[0]:
                    buf += os.read(c.fd, 4096)
                    if b"BB_CLEARED" in buf:
                        break
            stat_raw = c.send_cmd("~BBSTAT", timeout=1.5)
            return {
                "port": c.port,
                "cleared": b"BB_CLEARED" in buf,
                "status": json.loads(stat_raw) if stat_raw.startswith("{") else stat_raw,
            }

        stat_raw = c.send_cmd("~BBSTAT", timeout=1.5)
        status = json.loads(stat_raw) if stat_raw.startswith("{") else {"raw": stat_raw}
        if not dump and not export_path:
            return {"port": c.port, "status": status}

        os.write(c.fd, b"~BBDUMP\r")
        buf = b""
        t0 = time.monotonic()
        last_rx = t0
        while time.monotonic() - t0 < 60.0:
            if select.select([c.fd], [], [], 0.1)[0]:
                chunk = os.read(c.fd, 8192)
                if chunk:
                    buf += chunk
                    last_rx = time.monotonic()
                    if b"END_BBDUMP" in buf:
                        break
            elif time.monotonic() - last_rx > 3.0:
                break

        lines = [
            ln.strip()
            for ln in buf.decode("ascii", errors="replace").splitlines()
            if ln.strip().startswith("{")
        ]
        if export_path:
            out = Path(export_path)
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")
        result: dict[str, Any] = {
            "port": c.port,
            "status": status,
            "dumped_records": len(lines),
        }
        if export_path:
            result["exported_to"] = str(export_path)
        if dump:
            result["records"] = [json.loads(ln) for ln in lines[:200]]
            if len(lines) > 200:
                result["truncated_at"] = 200
        return result


# ---- SAE J1979-DA Mode 06 (On-Board Monitoring & Per-Cylinder Misfire Counts) ----
MODE06_MID_NAMES: dict[int, str] = {
    0x01: "O2 Sensor Monitor Bank 1 Sensor 1",
    0x02: "O2 Sensor Monitor Bank 1 Sensor 2",
    0x03: "O2 Sensor Monitor Bank 1 Sensor 3",
    0x05: "O2 Sensor Monitor Bank 2 Sensor 1",
    0x06: "O2 Sensor Monitor Bank 2 Sensor 2",
    0x21: "Catalyst Monitor Bank 1",
    0x22: "Catalyst Monitor Bank 2",
    0x31: "EGR / VVT Monitor Bank 1",
    0x32: "EGR / VVT Monitor Bank 2",
    0x3A: "EVAP Monitor (Cap Off)",
    0x3B: "EVAP Monitor (0.090 in)",
    0x3C: "EVAP Monitor (0.040 in)",
    0x3D: "EVAP Monitor (0.020 in)",
    0x41: "O2 Sensor Heater Monitor Bank 1 Sensor 1",
    0x42: "O2 Sensor Heater Monitor Bank 1 Sensor 2",
    0xA1: "Misfire Monitor General Data",
    **{0xA1 + cyl: f"Misfire Cylinder {cyl} Data" for cyl in range(1, 13)},
}

MODE06_TID_NAMES: dict[int, str] = {
    0x01: "Rich to lean sensor threshold voltage",
    0x02: "Lean to rich sensor threshold voltage",
    0x05: "Rich to lean switch time",
    0x06: "Lean to rich switch time",
    0x07: "Minimum sensor voltage for test cycle",
    0x08: "Maximum sensor voltage for test cycle",
    0x0B: "EWMA misfire counts (last 10 driving cycles)",
    0x0C: "Misfire counts (last/current driving cycle)",
}

# Common SAE J1979-DA UASID scaling: (scale, offset, unit, signed)
MODE06_UASIDS: dict[int, tuple[float, float, str, bool]] = {
    0x01: (1.0, 0.0, "count", False),
    0x02: (0.1, 0.0, "count", False),
    0x0A: (0.000122, 0.0, "V", False),
    0x0B: (0.001, 0.0, "V", False),
    0x0C: (0.01, 0.0, "V", False),
    0x10: (1.0, 0.0, "ms", False),
    0x11: (100.0, 0.0, "ms", False),
    0x12: (1.0, 0.0, "s", False),
    0x20: (0.00390625, 0.0, "ratio", False),
    0x24: (1.0, 0.0, "counts", False),
    0x27: (0.01, 0.0, "g/s", False),
    0x29: (0.25, 0.0, "Pa", False),
    0x2A: (0.001, 0.0, "kg/h", False),
    0x81: (1.0, 0.0, "count", True),
    0x8B: (0.001, 0.0, "V", True),
    0x8C: (0.01, 0.0, "V", True),
    0x96: (0.1, 0.0, "C", True),
    0x9D: (0.01, 0.0, "kPa", True),
    0xA9: (0.25, 0.0, "Pa", True),
}


def _u16_to_s16(val: int) -> int:
    return val - 0x10000 if val >= 0x8000 else val


def decode_mode06_payload(payload: bytes) -> list[dict[str, Any]]:
    """Decode an ISO-15765-4 Mode 06 positive response (0x46 + N x 9-byte test records)."""
    if len(payload) < 10 or payload[0] != 0x46:
        return []
    body = payload[1:]
    records: list[dict[str, Any]] = []
    pos = 0
    while pos + 9 <= len(body):
        mid = body[pos]
        tid = body[pos + 1]
        uasid = body[pos + 2]
        raw_val = (body[pos + 3] << 8) | body[pos + 4]
        raw_min = (body[pos + 5] << 8) | body[pos + 6]
        raw_max = (body[pos + 7] << 8) | body[pos + 8]
        pos += 9

        scale, offset, unit, signed = MODE06_UASIDS.get(uasid, (1.0, 0.0, f"uas_0x{uasid:02x}", uasid >= 0x80))
        v_int = _u16_to_s16(raw_val) if signed else raw_val
        lo_int = _u16_to_s16(raw_min) if signed else raw_min
        hi_int = _u16_to_s16(raw_max) if signed else raw_max

        val = round(v_int * scale + offset, 4)
        lo = round(lo_int * scale + offset, 4)
        hi = round(hi_int * scale + offset, 4)
        passed = lo <= val <= hi
        records.append(
            {
                "mid": f"0x{mid:02x}",
                "monitor": MODE06_MID_NAMES.get(mid, f"Monitor 0x{mid:02X}"),
                "tid": f"0x{tid:02x}",
                "test": MODE06_TID_NAMES.get(tid, f"Test 0x{tid:02X}"),
                "uasid": f"0x{uasid:02x}",
                "value": val,
                "min": lo,
                "max": hi,
                "unit": unit,
                "passed": passed,
                "is_misfire_mid": 0xA1 <= mid <= 0xAD,
            }
        )
    return records


def _parse_mode06_supported_mask(base_mid: int, payload: bytes) -> list[int]:
    if len(payload) < 6 or payload[0] != 0x46 or payload[1] != (base_mid & 0xFF):
        return []
    mask = int.from_bytes(payload[2:6], "big")
    out: list[int] = []
    for bit in range(32):
        if mask & (1 << (31 - bit)):
            out.append(base_mid + 1 + bit)
    return out


def read_obd_mode06(
    mids: list[int] | None = None,
    *,
    misfires_only: bool = False,
    bitrate: int = 500000,
    extended_29bit: bool = True,
    port: str | None = None,
) -> dict[str, Any]:
    """Read strictly read-only SAE J1979 Mode 06 on-board test results and per-cylinder misfire counts."""
    with OdderonSlcanClient(port) as c:
        c.send_cmd("C")
        c.send_cmd("S6" if bitrate == 500000 else "S5")
        if c.send_cmd("O") == "\x07":
            raise RuntimeError("Failed to open CAN1 in read-only OBD mode")

        supported_mids: set[int] = set()
        if mids is None:
            for base in (0x00, 0x20, 0x40, 0x60, 0x80, 0xA0):
                if base > 0x00 and base not in supported_mids:
                    continue
                replies = _isotp_query(c, bytes([0x06, base]), extended_29bit=extended_29bit, wait_s=0.30)
                for pl in replies.values():
                    supported_mids.update(_parse_mode06_supported_mask(base, pl))
            if misfires_only:
                target_mids = sorted(m for m in supported_mids if 0xA1 <= m <= 0xAD) or list(range(0xA1, 0xAA))
            else:
                priority = [0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8, 0xA9, 0x21, 0x22, 0x01, 0x02, 0x31, 0x3C, 0x3D]
                target_mids = [m for m in priority if (not supported_mids or m in supported_mids)]
        else:
            target_mids = [m & 0xFF for m in mids]

        results: list[dict[str, Any]] = []
        for mid in target_mids:
            replies = _isotp_query(c, bytes([0x06, mid]), extended_29bit=extended_29bit, wait_s=0.35)
            for ecu_id, pl in replies.items():
                for rec in decode_mode06_payload(pl):
                    rec["ecu_id"] = ecu_id
                    results.append(rec)

        c.send_cmd("C")

    failed = [r for r in results if not r["passed"]]
    nonzero_misfires = [r for r in results if r["is_misfire_mid"] and r["value"] > 0]
    return {
        "port": c.port,
        "bitrate": bitrate,
        "extended_29bit": extended_29bit,
        "supported_mids": [f"0x{m:02x}" for m in sorted(supported_mids)],
        "total_tests": len(results),
        "failed_count": len(failed),
        "nonzero_misfire_count": len(nonzero_misfires),
        "failed_tests": failed,
        "nonzero_misfires": nonzero_misfires,
        "results": results,
    }


PRO_DIAG_PIDS: list[int] = [
    0x0C, 0x0D, 0x04, 0x05, 0x0F, 0x11,
    0x06, 0x07, 0x08, 0x09, 0x0B, 0x0E,
    0x10, 0x23, 0x24, 0x34, 0x3C, 0x42,
    0x2F, 0x5B,
]


def render_inspection_markdown(report: dict[str, Any]) -> str:
    """Format a customer-ready Markdown vehicle diagnostic & health inspection report."""
    vin = report.get("vin") or "Unavailable"
    ts = report.get("timestamp_utc") or ""
    lines = [
        "# Vehicle Diagnostic Inspection Report",
        "",
        f"- **Generated (UTC):** {ts}",
        f"- **VIN:** `{vin}`",
        f"- **Bus:** `{report.get('bitrate', 500000)} bps` ({'29-bit CAN' if report.get('extended_29bit', True) else '11-bit CAN'})",
        "",
    ]

    # 1. DTC Summary
    scan = report.get("all_systems", {})
    dtcs = scan.get("all_dtcs", [])
    lines.append("## 1. DTCs from responding ECUs")
    if not dtcs:
        lines.append("No DTCs listed. Coverage depends on which diagnostic requests returned a valid response.")
    else:
        lines.append("| Code | Type | Module / ECU | Description |")
        lines.append("| --- | --- | --- | --- |")
        for d in dtcs:
            code = d.get("code", "?")
            kind = d.get("kind") or d.get("source") or "DTC"
            ecu = d.get("module") or d.get("ecu_id") or "?"
            desc = d.get("description") or describe_dtc(code)
            lines.append(f"| `{code}` | {kind} | `{ecu}` | {desc} |")
    lines.append("")

    # 2. Smog / I/M Readiness
    rdy = report.get("readiness", {})
    lines.append("## 2. Smog / I/M Emissions Readiness")
    if rdy:
        lines.append(f"- **MIL (Check Engine Light):** `{'ON' if rdy.get('mil_on') else 'OFF'}` (DTC count: `{rdy.get('dtc_count', 0)}`)")
        lines.append(f"- **Smog Ready:** `{'YES' if rdy.get('smog_ready') else 'INCOMPLETE'}`")
        mons = rdy.get("monitors", {})
        if isinstance(mons, dict) and mons:
            lines.append("")
            lines.append("| Monitor | Status |")
            lines.append("| --- | --- |")
            for k, v in mons.items():
                lines.append(f"| {k} | `{v}` |")
    else:
        lines.append("Readiness data unavailable.")
    lines.append("")

    # 3. Mode 06 Misfire Check
    m06 = report.get("mode06_misfires", {})
    lines.append("## 3. Mode 06 Per-Cylinder Misfire Check")
    m_res = m06.get("results", [])
    if not m_res:
        lines.append("No Mode 06 misfire counters returned (engine may be off or ECU does not expose MIDs A1-AD).")
    else:
        lines.append(f"- **Tests checked:** `{m06.get('total_tests', len(m_res))}` | **Failed:** `{m06.get('failed_count', 0)}` | **Non-zero misfires:** `{m06.get('nonzero_misfire_count', 0)}`")
        lines.append("")
        lines.append("| Monitor | Test | Value | Range | Result |")
        lines.append("| --- | --- | --- | --- | --- |")
        for r in m_res:
            verdict = "PASS" if r.get("passed") else "FAIL"
            lines.append(
                f"| {r['monitor']} | {r['test']} | `{r['value']} {r['unit']}` | `{r['min']}..{r['max']}` | **{verdict}** |"
            )
    lines.append("")

    # 4. Live Engine & Hybrid Telemetry
    live = report.get("engine_snapshot", {})
    lines.append("## 4. Live Engine & Electrical Snapshot")
    if not live:
        lines.append("No live Mode 01 readings returned.")
    else:
        lines.append("| Signal | Value | ECU |")
        lines.append("| --- | --- | --- |")
        for sig, entry in live.items():
            lines.append(f"| {sig} | `{entry.get('value')} {entry.get('unit', '')}` | `{entry.get('ecu_id', '')}` |")
    lines.append("")

    # 5. 12V Battery / Charging Health
    bat = report.get("battery_health")
    if bat:
        lines.append("## 5. 12V Battery & Charging Health")
        lines.append(f"- **Verdict:** `{bat.get('verdict', 'N/A')}`")
        lines.append(f"- **Min / Avg / Max:** `{bat.get('min_v')} V` / `{bat.get('avg_v')} V` / `{bat.get('max_v')} V`")
        lines.append("")

    lines.append("*Generated strictly in READ-ONLY mode by Odderon 5310 (`odderon-innova-bridge`).*")
    return "\n".join(lines) + "\n"


def generate_inspection_report(
    *,
    bitrate: int = 500000,
    extended_29bit: bool = True,
    mscan: bool = False,
    include_battery: bool = True,
    battery_duration_s: float = 5.0,
    out_markdown: str | None = None,
    port: str | None = None,
) -> dict[str, Any]:
    """Run a complete strictly read-only customer vehicle inspection and optionally write a Markdown report."""
    from datetime import datetime, timezone

    vin_info = read_obd_vin(bitrate=bitrate, extended_29bit=extended_29bit, port=port)
    all_sys = scan_all_systems_readonly(bitrate=bitrate, extended_29bit=extended_29bit, mscan=mscan, port=port)
    readiness = read_im_readiness(bitrate=bitrate, extended_29bit=extended_29bit, port=port)
    mode06 = read_obd_mode06(misfires_only=True, bitrate=bitrate, extended_29bit=extended_29bit, port=port)
    live_raw = poll_obd_mode01(PRO_DIAG_PIDS, bitrate=bitrate, extended_29bit=extended_29bit, port=port)

    engine_snapshot: dict[str, dict[str, Any]] = {}
    for entries in live_raw.get("readings", {}).values():
        for e in entries:
            sig = e.get("signal")
            if sig and sig not in engine_snapshot:
                engine_snapshot[sig] = e

    freeze = None
    if all_sys.get("all_dtcs"):
        freeze = read_freeze_frame(bitrate=bitrate, extended_29bit=extended_29bit, port=port)

    battery = None
    if include_battery:
        battery = run_battery_health_test(
            duration_s=battery_duration_s,
            bitrate=bitrate,
            extended_29bit=extended_29bit,
            port=port,
        )

    report: dict[str, Any] = {
        "timestamp_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "bitrate": bitrate,
        "extended_29bit": extended_29bit,
        "vin": vin_info.get("vin"),
        "all_systems": all_sys,
        "readiness": readiness,
        "mode06_misfires": mode06,
        "engine_snapshot": engine_snapshot,
        "freeze_frame": freeze,
        "battery_health": battery,
    }
    md = render_inspection_markdown(report)
    if out_markdown:
        out_path = Path(out_markdown)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(md, encoding="utf-8")
        report["markdown_file"] = str(out_path)
    report["markdown"] = md
    return report


def parse_did_ranges(spec: str) -> list[int]:
    """Parse comma-separated hex DID specs like 'F180-F1A0,2000-203F,7029' into unique 16-bit DIDs."""
    dids: list[int] = []
    seen: set[int] = set()
    for part in spec.split(","):
        tok = part.strip()
        if not tok:
            continue
        if "-" in tok:
            lo_s, hi_s = tok.split("-", 1)
            lo = int(lo_s.strip(), 16)
            hi = int(hi_s.strip(), 16)
            if lo < 0 or hi > 0xFFFF or lo > hi:
                raise ValueError(f"Invalid DID range: {tok!r}")
            for d in range(lo, hi + 1):
                if d not in seen:
                    seen.add(d)
                    dids.append(d)
        else:
            d = int(tok, 16)
            if not (0 <= d <= 0xFFFF):
                raise ValueError(f"Invalid DID: {tok!r}")
            if d not in seen:
                seen.add(d)
                dids.append(d)
    return dids


def discover_vehicle_deep(
    bitrate: int = 500000,
    extended_29bit: bool = True,
    mscan: bool = False,
    did_ranges: str = "F180-F1A0,2000-203F,7000-7040,0100-013F",
    sniff_s: float = 0.0,
    out_jsonl: str | None = None,
    port: str | None = None,
) -> dict[str, Any]:
    """Strictly read-only deep vehicle data harvester over USB-C SLCAN.

    Captures:
      1. Optional passive Listen-Only CAN broadcast inventory (--sniff)
      2. ALL supported Mode 01 PIDs (0100..01E0) with raw hex replies per ECU
      3. Mode 09 ECU names (090A), Cal IDs (0904), CVNs (0906) (VIN 0902 omitted for privacy)
      4. Mode 06 supported monitor IDs
      5. UDS 0x22 ReadDataByIdentifier sweep across discovered ECUs for every DID in did_ranges
    """
    from datetime import datetime, timezone

    dids = parse_did_ranges(did_ranges) if did_ranges.strip() else []
    records: list[dict[str, Any]] = []
    out_fp = None
    if out_jsonl:
        p = Path(out_jsonl)
        p.parent.mkdir(parents=True, exist_ok=True)
        out_fp = p.open("w", encoding="utf-8")

    def log_rec(rec: dict[str, Any]) -> None:
        records.append(rec)
        if out_fp is not None:
            out_fp.write(json.dumps(rec) + "\n")
            out_fp.flush()

    try:
        passive_ids: dict[str, int] = {}
        if sniff_s > 0:
            sn = sniff_can_listen_only(duration_s=sniff_s, bitrate=bitrate, port=port)
            for fr in sn.get("frames", []):
                cid = str(fr.get("id"))
                passive_ids[cid] = passive_ids.get(cid, 0) + 1
            log_rec({"stage": "passive_sniff", "duration_s": sniff_s, "unique_ids": passive_ids})

        with OdderonSlcanClient(port) as c:
            c.send_cmd("C")
            c.send_cmd("U1" if mscan else "U0")
            br_cmd = "S4" if bitrate == 125000 else ("S5" if bitrate == 250000 else "S6")
            c.send_cmd(br_cmd)
            if "\x07" in c.send_cmd("O"):
                raise RuntimeError("Failed to open CAN1 in Read-Only OBD mode (is 12V OBD-II power ON?)")

            func_id = 0x18DB33F1 if extended_29bit else 0x7DF
            supported_by_ecu: dict[str, set[int]] = {}
            all_supported_pids: set[int] = set()
            ecu_tx_ids: list[int] = []

            def remember_ecu_from_reply(ecu_hex: str) -> None:
                val = int(ecu_hex, 16)
                if extended_29bit and (val & 0xFFFF0000) == 0x18DA0000:
                    tx = 0x18DA00F1 | ((val & 0xFF) << 8)
                elif not extended_29bit and 0x7E8 <= val <= 0x7EF:
                    tx = val - 8
                else:
                    return
                if tx not in ecu_tx_ids:
                    ecu_tx_ids.append(tx)

            # 1. Mode 01 supported PID bitmasks (0x00..0xE0)
            for base in (0x00, 0x20, 0x40, 0x60, 0x80, 0xA0, 0xC0, 0xE0):
                if base > 0 and base not in all_supported_pids:
                    break
                try:
                    resps = _isotp_query_id(c, func_id, extended_29bit, bytes([0x01, base]), wait_s=0.22)
                except IsoTpError:
                    continue
                for ecu, payload in sorted(resps.items()):
                    remember_ecu_from_reply(ecu)
                    if len(payload) >= 6 and payload[0] == 0x41 and payload[1] == base:
                        pids = parse_supported_pid_bitmap(base, payload[2:6])
                        supported_by_ecu.setdefault(ecu, set()).update(pids)
                        all_supported_pids.update(pids)
                        log_rec({"stage": "mode01_mask", "ecu": ecu, "base": f"0x{base:02x}", "raw": payload.hex()})

            # 2. Query EVERY supported non-mask Mode 01 PID + 0x9A / 0x9D raw per ECU
            mask_set = {0x00, 0x20, 0x40, 0x60, 0x80, 0xA0, 0xC0, 0xE0}
            to_query = sorted((all_supported_pids - mask_set) | {0x9A, 0x9D})
            mode01_raw: dict[str, dict[str, str]] = {}
            for pid in to_query:
                try:
                    resps = _isotp_query_id(c, func_id, extended_29bit, bytes([0x01, pid]), wait_s=0.14)
                except IsoTpError as exc:
                    log_rec({"stage": "mode01_error", "pid": f"0x{pid:02x}", "error": str(exc)})
                    continue
                for ecu, payload in sorted(resps.items()):
                    remember_ecu_from_reply(ecu)
                    pid_k = f"01{pid:02X}"
                    mode01_raw.setdefault(pid_k, {})[ecu] = payload.hex()
                    dec = decode_mode01_value(pid, payload[2:]) if len(payload) > 2 else None
                    log_rec({
                        "stage": "mode01_raw",
                        "pid": pid_k,
                        "ecu": ecu,
                        "raw": payload.hex(),
                        "decoded": dec,
                    })

            # 3. Mode 09 ECU Names & Calibration IDs (read-only; skip 0902 VIN)
            mode09_raw: dict[str, dict[str, Any]] = {}
            for info_type in (0x00, 0x04, 0x06, 0x0A):
                try:
                    resps = _isotp_query_id(c, func_id, extended_29bit, bytes([0x09, info_type]), wait_s=0.30)
                except IsoTpError as exc:
                    log_rec({"stage": "mode09_error", "info": f"0x{info_type:02x}", "error": str(exc)})
                    continue
                for ecu, payload in sorted(resps.items()):
                    remember_ecu_from_reply(ecu)
                    ascii_txt = "".join(chr(b) if 32 <= b <= 126 else " " for b in payload[3:]).strip()
                    mode09_raw.setdefault(f"09{info_type:02X}", {})[ecu] = {"raw": payload.hex(), "ascii": ascii_txt}
                    log_rec({"stage": "mode09", "cmd": f"09{info_type:02X}", "ecu": ecu, "raw": payload.hex(), "ascii": ascii_txt})

            # 4. Read-only UDS 0x22 DID sweep across every discovered ECU
            uds_hits: dict[str, dict[str, Any]] = {}
            if dids and ecu_tx_ids:
                for tx_id in ecu_tx_ids:
                    tx_hex = f"0x{tx_id:08x}" if extended_29bit else f"0x{tx_id:03x}"
                    for did in dids:
                        req = bytes([0x22, (did >> 8) & 0xFF, did & 0xFF])
                        try:
                            resps = _isotp_query_id(c, tx_id, extended_29bit, req, wait_s=0.045)
                        except IsoTpError:
                            continue
                        for ecu, payload in sorted(resps.items()):
                            if len(payload) >= 3 and payload[0] == 0x62 and payload[1] == req[1] and payload[2] == req[2]:
                                val_bytes = payload[3:]
                                ascii_txt = "".join(chr(b) if 32 <= b <= 126 else "." for b in val_bytes)
                                did_hex = f"0x{did:04x}"
                                uds_hits.setdefault(tx_hex, {})[did_hex] = {
                                    "ecu": ecu,
                                    "raw": val_bytes.hex(),
                                    "len": len(val_bytes),
                                    "ascii": ascii_txt,
                                }
                                log_rec({
                                    "stage": "uds22_hit",
                                    "tx_id": tx_hex,
                                    "ecu": ecu,
                                    "did": did_hex,
                                    "raw": val_bytes.hex(),
                                    "len": len(val_bytes),
                                    "ascii": ascii_txt,
                                })
            c.send_cmd("C")

        return {
            "timestamp_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            "bitrate": bitrate,
            "extended_29bit": extended_29bit,
            "discovered_ecus": [f"0x{x:08x}" if extended_29bit else f"0x{x:03x}" for x in ecu_tx_ids],
            "supported_mode01_count": len(all_supported_pids),
            "mode01_raw_hits": len(mode01_raw),
            "mode09": mode09_raw,
            "uds22_dids_scanned_per_ecu": len(dids),
            "uds22_positive_hits": sum(len(v) for v in uds_hits.values()),
            "uds22_hits": uds_hits,
            "passive_can_ids": passive_ids,
            "out_jsonl": out_jsonl,
            "total_records_logged": len(records),
        }
    finally:
        if out_fp is not None:
            out_fp.close()

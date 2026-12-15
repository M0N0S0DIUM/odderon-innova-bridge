"""One bounded, operator-confirmed Mode 01 capture; no session changes or retries."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import select
import termios
import time

from .slcan_bridge import (OdderonSlcanClient, _isotp_query_id, parse_slcan_frame,
                           parse_supported_pid_bitmap)

PIDS = {0x00, 0x20, 0x40, 0x60, 0x80, 0xA0, 0xC0, 0x0D, 0x42, 0x5B, 0x9A, 0xB7}
BATTERY_HEALTH_WATCHLIST = (0x5B, 0x9A, 0xB2, 0xB7, 0xB8, 0xBE, 0xBF, 0xC1)


def decode_battery_sample(pid, payload):
    """Scale ECU reports; individual support bits govern availability, never plausible bytes.

    Bit/scaling reference: OBDb SAEJ1979 signalsets/v3/default.json (CC BY-SA 4.0).
    Current polarity and physical battery condition require vehicle validation.
    """
    sizes = {0x5B: 1, 0x42: 2, 0x9A: 6, 0xB7: 7}
    if pid not in sizes or payload[:2] != bytes((0x41, pid)) or len(payload) != sizes[pid]+2:
        raise ValueError('Unexpected battery response format')
    data = payload[2:]
    if pid == 0x5B:
        return {'soc_pct': data[0]*100/255}
    if pid == 0x42:
        return {'ecu_supply_v': int.from_bytes(data, 'big')/1000}
    if pid == 0x9A:
        voltage = int.from_bytes(data[2:4], 'big')/64 if data[0]&2 else None
        current = int.from_bytes(data[4:6], 'big', signed=True)/10 if data[0]&4 else None
        return {'charging_state_raw': data[1] if data[0]&1 else None,
                'pack_voltage_v': voltage, 'pack_current_a': current,
                'pack_power_kw_raw_polarity': round(voltage*current/1000, 3)
                if voltage is not None and current is not None else None}
    decoded = {name: data[offset]-40 if data[0] & (1 << bit) else None
               for name,offset,bit in (('cell_min_c',1,0),('cell_max_c',2,1),('cell_avg_c',3,2),
                                       ('bus_bar_c',4,3),('battery_coolant_c',5,4))}
    decoded['thermal_state_raw'] = data[6] if data[0] & 0x20 else None
    low, high = decoded['cell_min_c'], decoded['cell_max_c']
    decoded['cell_temperature_spread_c'] = high-low if low is not None and high is not None and high >= low else None
    return decoded


class BoundedClient(OdderonSlcanClient):
    def __init__(self, port, record):
        device = (Path('/sys/class/tty')/Path(port).resolve().name/'device').resolve().parent
        if ((device/'idVendor').read_text().strip() != '1209'
            or (device/'idProduct').read_text().strip() != '0d53'
            or (device/'serial').read_text().strip() != '53100001'):
            raise ValueError('Not the source-identified scanner')
        self.record = record
        self.pid = None
        self.pending = set()
        self.ack = False
        self.held = False
        super().__init__(port)
        try: fcntl.ioctl(self.fd, termios.TIOCEXCL)
        except OSError:
            os.close(self.fd); raise

    def __exit__(self, exc_type, exc, traceback):
        try:
            if self.held:
                if self.send_cmd('C', timeout=0.5) != '':
                    raise RuntimeError('CAN-close reply was unexpected')
                self.record({'final_status': check_status(self, closed=True)})
        except Exception as close_error:
            self.record({'cleanup_error': str(close_error)})
            if exc is None:
                raise
        finally:
            os.close(self.fd)

    def _drain(self):
        end = time.monotonic()+0.05
        while time.monotonic() < end and select.select([self.fd], [], [], 0)[0]:
            os.read(self.fd, 8192)
        self._buf.clear()

    def tokens(self, seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            if select.select([self.fd], [], [], min(.02, max(0, end-time.monotonic())))[0]:
                raw = os.read(self.fd, 8192)
                if not raw: raise ConnectionError('USB disconnected')
                for byte in raw:
                    if byte == 7: raise RuntimeError('Scanner rejected command; stop without retry')
                    if byte == 10: continue
                    if byte == 13:
                        line = self._buf.decode('ascii'); self._buf.clear(); yield line
                    else:
                        self._buf.append(byte)
                        if len(self._buf) > 4096: raise RuntimeError('Oversized serial response')

    def send_cmd(self, command, timeout=1.0):
        if command not in ('V', 'N', '?', '~DREST', '~DHOLD', 'C', 'S6', 'L', 'O'):
            raise ValueError('Not an approved metadata/connection command')
        self._drain(); self.record({'usb_command': command})
        os.write(self.fd, (command+'\r').encode())
        for line in self.tokens(timeout):
            if parse_slcan_frame(line): continue
            if command == '?' and not line.startswith('{'): continue
            self.record({'usb_reply': line})
            if command == '~DHOLD' and line == 'DIAGNOSTIC_HOLD':
                self.held = True
            return line
        raise TimeoutError('No command acknowledgment; stop without retry')

    def read_lines(self, seconds):
        result = []
        for line in self.tokens(seconds):
            if line == 'Z': self.ack = True; continue
            frame = parse_slcan_frame(line)
            if not frame:
                if line: raise RuntimeError('Unexpected USB response')
                continue
            if not frame.extended or frame.can_id & 0xFFFFFF00 != 0x18DAF100: continue
            data = frame.data
            self.record({'reply_can_id': f'{frame.can_id:08X}', 'data_hex': data.hex()})
            if not data: raise RuntimeError('Empty diagnostic frame')
            kind = data[0] >> 4
            if kind in (0, 1):
                payload = data[1:] if kind == 0 else data[2:]
                if payload[:1] == b'\x7f': raise RuntimeError('Negative diagnostic response')
                if payload[:2] != bytes((0x41, self.pid)):
                    raise RuntimeError('Unrequested or stale diagnostic response')
                if kind == 1:
                    total = ((data[0] & 15) << 8) | data[1]
                    if total > 16: raise RuntimeError('Unexpected response length')
                    self.pending.add(frame.can_id)
            elif kind != 2 or frame.can_id not in self.pending:
                raise RuntimeError('Unexpected ISO-TP frame')
            result.append(line)
        return result

    def query(self, pid):
        if pid not in PIDS: raise ValueError('PID outside approved capture')
        self.pid = pid; self.pending.clear(); self.ack = False
        self.record({'request': f'01{pid:02X}', 'can_id': '18DB33F1'})
        replies = _isotp_query_id(self, 0x18DB33F1, True, bytes((1, pid)), wait_s=.6)
        if not self.ack or not replies: raise RuntimeError('No acknowledged reply; stop without retry')
        if any(payload[:2] != bytes((0x41, pid)) for payload in replies.values()):
            raise RuntimeError('Unexpected reassembled payload')
        return replies


def check_status(client, closed=False):
    status = json.loads(client.send_cmd('?'))
    if (not status.get('diagnostic_hold') or status['pro_unlocked'] or status['wireless'] != 'off'
        or status['bus'] != 'hscan_p6_14' or status['bitrate'] != 500000
        or int(status['can1_esr'], 16) != 0
        or status['mode'] != ('closed' if closed else 'obd_readonly')):
        raise RuntimeError('Unsafe or unexpected scanner state')
    return status


def validate_confirmation(confirmation):
    if (confirmation.get('park') is not True or confirmation.get('parking_brake') is not True
        or confirmation.get('ignition') not in ('ON_NOT_READY', 'READY')
        or (confirmation.get('ignition') == 'READY' and confirmation.get('well_ventilated') is not True)
        or not 0 <= time.time()-confirmation.get('confirmed_epoch', 0) <= 300):
        raise ValueError('Requires fresh operator confirmation; no ignition change is automatic')


def capture(client, confirmation, record, clock=time.monotonic, sleep=time.sleep):
    validate_confirmation(confirmation)
    if client.send_cmd('V') not in ('V0101', 'V0102', 'V0110', 'V0111'): raise RuntimeError('Diagnostic-hold firmware required')
    if client.send_cmd('~DHOLD') != 'DIAGNOSTIC_HOLD': raise RuntimeError('Hold not acknowledged')
    check_status(client, closed=True)
    if client.send_cmd('S6') or client.send_cmd('O'): raise RuntimeError('CAN initialization failed')
    supported = {}; last = float('-inf'); deadline = clock()+30; count = 0
    def query(pid):
        nonlocal last, count
        # Leave margin for independent host/MCU clocks and USB scheduling.
        sleep(max(0, 1.10-(clock()-last)))
        if clock() > deadline or count >= 12: raise RuntimeError('Acquisition budget exhausted')
        check_status(client)
        last = clock(); count += 1
        replies = client.query(pid)
        record({'pid': f'{pid:02X}', 'payloads': {ecu: p.hex() for ecu,p in replies.items()}})
        check_status(client)
        return replies
    for base in (0, 0x20, 0x40, 0x60, 0x80, 0xA0, 0xC0):
        if base and not any(base in values for values in supported.values()): break
        for ecu, payload in query(base).items():
            if len(payload) != 6: raise RuntimeError('Malformed support bitmap')
            supported.setdefault(ecu, set()).update(parse_supported_pid_bitmap(base, payload[2:]))
    record({
        'supported_pids_by_ecu': {
            ecu: [f'{p:02X}' for p in sorted(values)] for ecu, values in sorted(supported.items())
        },
        'advertised_battery_watchlist': {
            f'{p:02X}': sorted(ecu for ecu, values in supported.items() if p in values)
            for p in BATTERY_HEALTH_WATCHLIST
        },
    })
    result = {}
    for pid in (0x0D, 0x5B, 0x42, 0x9A, 0xB7):
        if not any(pid in values for values in supported.values()):
            if pid == 0x0D: raise RuntimeError('Zero-speed evidence unavailable; stop')
            result[f'{pid:02X}'] = {'status': 'not_advertised'}; continue
        replies = query(pid)
        result[f'{pid:02X}'] = {'status': 'captured', 'ecu_count': len(replies)}
        if pid == 0x0D and any(len(p) != 3 or p[2] != 0 or pid not in supported.get(ecu, ())
                              for ecu, p in replies.items()):
            raise RuntimeError('Vehicle not reporting zero speed from advertised responders; stop')
        if pid != 0x0D:
            readings = {ecu: decode_battery_sample(pid, payload) for ecu, payload in replies.items()
                        if pid in supported.get(ecu, ())}
            if not readings:
                raise RuntimeError('No response from an ECU advertising this PID; stop')
            result[f'{pid:02X}']['readings_by_ecu'] = readings
            record({'scaled_ecu_reports': readings, 'pid': f'{pid:02X}',
                    'qualification': 'ECU-reported; physical context and current polarity not independently validated'})
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--confirmation', type=Path)
    mode.add_argument('--confirm-usb-only', action='store_true',
                      help='OBD physically disconnected; verify and arm hold over USB only')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    os.umask(0o077)
    confirmation = None if args.confirm_usb_only else json.loads(args.confirmation.read_text())
    if not args.confirm_usb_only:
        validate_confirmation(confirmation)
    with args.output.open('x') as stream:
        def record(event):
            stream.write(json.dumps({'epoch': time.time(), **event})+'\n'); stream.flush(); os.fsync(stream.fileno())
        try:
            with BoundedClient(args.port, record) as client:
                if args.confirm_usb_only:
                    if client.send_cmd('V') not in ('V0101', 'V0102', 'V0110', 'V0111') or client.send_cmd('N') != 'N5310':
                        raise RuntimeError('Unexpected scanner version or serial reply')
                    before = json.loads(client.send_cmd('?'))
                    if before.get('mode') != 'closed' or int(before['tx_hex'], 16) != 0:
                        raise RuntimeError('USB-only preflight requires closed CAN and zero transmitted frames')
                    if client.send_cmd('~DHOLD') != 'DIAGNOSTIC_HOLD':
                        raise RuntimeError('Hold not acknowledged')
                    status = check_status(client, closed=True)
                    if int(status['tx_hex'], 16) != 0:
                        raise RuntimeError('Unexpected transmit counter during USB-only preflight')
                    record({'bench_check': 'hold_verified', 'status': status})
                else:
                    record({'operator_confirmation': {
                        key: confirmation[key] for key in ('park', 'parking_brake', 'ignition',
                                                            'well_ventilated', 'confirmed_epoch')
                        if key in confirmation
                    }})
                    result = capture(client, confirmation, record)
            if not args.confirm_usb_only:
                record({'result': result})
        except Exception as exc:
            record({'stopped': type(exc).__name__, 'reason': str(exc)}); raise


if __name__ == '__main__': main()

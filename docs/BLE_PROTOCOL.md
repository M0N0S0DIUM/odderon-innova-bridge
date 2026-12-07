# Innova 5310 Bluetooth Low Energy Interface (`CarScan31`)

All advertisement and GATT findings below were **directly captured** from the physical Innova 5310 (`8C:CE:4E:BC:D4:86`), and the binary wire protocol was verified directly from Innova's official `RepairSolutions2` Android SDK (`com.innova.sdk_core.protocol.vci`).

## 1. Advertisement & Radio Hardware

- **Address:** `8C:CE:4E:BC:D4:86` (Public)
- **OUI `8C:CE:4E`:** **Espressif Inc.** (classic dual-mode **ESP32** supporting both BLE and BR/EDR)
- **Local Name:** `CarScan31`
- **RSSI / TX Power:** `-65 dBm` / `+4 dBm`
- **Advertising Flags:** `0x0A` (LE General Discoverable + Simultaneous LE and BR/EDR Controller)
- **Advertised Service UUID:** `0000180d-0000-1000-8000-00805f9b34fb` (Heart Rate Service `0x180D`)
- **Manufacturer Data:** Key `0x1720` (5920 decimal — Innova Electronics ID matching USB VID `0x1720`), Value `01 00`

## 2. Linux BlueZ Dual-Mode Connection Workaround

Because `CarScan31` advertises dual-mode flags (`0x0A`) and exposes both `org.bluez.Bearer.LE1` and `org.bluez.Bearer.BREDR1`, standard `Device1.Connect()` / `BleakClient.connect()` times out attempting BR/EDR. Calling **`org.bluez.Bearer.LE1.Connect()`** directly over system D-Bus connects cleanly with **no pairing, no PIN, and no authentication**.

## 3. Verified Live GATT Table

| Service UUID | Characteristic UUID | Handle | Flags | Role |
| --- | --- | --- | --- | --- |
| **`0000ffe0-...`** | **`0000ffe4-...`** | `0x0029` | `notify` | Scanner → Host VCI RX stream |
| **`0000ffe0-...`** | **`0000ffe9-...`** | `0x002c` | `write` | Host → Scanner VCI TX stream |

## 4. Verified Innova VCI Wire Protocol (`0xAD` / `0xDA` / `0xDD`)

From `com.innova.sdk_core.protocol.vci.VciFrameCodec` & `VciChecksum` (used for both `ToolMode.DONGLE` and `ToolMode.HANDHELD`):

### Request Frame (TX to `0xFFE9`)
```text
[0xAD] [command_id] [length] [payload...] [checksum]
```
- `length`: 1 byte if `<= 127`; 2 bytes `[(len & 0xFF) | 0x80, (len >> 8) & 0xFF]` for `> 127`.
- `checksum`: `sum(all preceding bytes) & 0xFF`.

### Response Frame (RX on `0xFFE4`, fragmented across BLE notifications)
```text
[header] [response_id] [len_lo] [len_hi] [payload...] [checksum]
```
- `header`: `0xDA` (Data) or `0xDD` (Status)
- `response_id`: `command_id + 1` (special IDs: `0xC1` Notify, `0xC3` Busy, `0xC6` ToolStatus)
- `payload_len`: `len_lo | (len_hi << 8)`, total frame length = `payload_len + 5`
- `checksum`: `sum(frame[:-1]) & 0xFF`
- Status markers (`0xDD`): `0xC1` ACK, `0xC2` NACK (`payload[1]` = `VciErrorCode`, e.g. `0x04` = `ERROR_MSG_NOT_SUPPORTED`, `0x00` = `ERROR_NO_PROTOCOL`), `0xC4` MultiFrameAck, `0xC5` RequestAck.

### Verified Read-Only VCI Command IDs

| ID | Name | Example Request Hex | Purpose |
| --- | --- | --- | --- |
| `0x01` | `GET_VEHICLE_DATA` | `AD 01 00 AE` | Read stored vehicle diagnostic buffer |
| `0x3F` | `GET_DTCS` | `AD 3F 00 EC` | Read OBD-II DTCs |
| `0x40` | `GET_VIN` | `AD 40 00 ED` | Read VIN |
| `0x41` | `GET_SUPPORTED_PIDS` | `AD 41 00 EE` | Supported Mode 01 PID list |
| `0x42` | `REGISTER_PIDS` | `AD 42 ...` | Register Mode 01 PIDs: `[ticks_lo, ticks_hi, stream(1), pid1, ...]` (`1 tick = 10 ms`) |
| `0x43` | `UNREGISTER_PIDS` | `AD 43 00 F0` | Clear registered PIDs |
| `0x45` | `READ_REGISTERED_PIDS` | *(unsolicited RX `0x46`)* | Live PID stream data frame: `[count, pid1, data1..., pid2, data2...]` |
| `0x46` | `STREAM` | `AD 46 01 01 F5` | Start (`0x01`) / Stop (`0x00`) live PID streaming |
| `0x80` | `GET_VEHICLE_V5_DATA` | `AD 80 00 2D` | Stored vehicle V5 report buffer |
| `0x81` | `GET_STORED_VEHICLES` | `AD 81 00 2E` | List stored vehicles on scanner |
| `0xE1` | `GET_TOOL_SETTINGS` | `AD E1 00 8E` | Tool settings / firmware metadata |
| `0xE5` | `GET_GUID` | `AD E5 00 92` | Tool GUID |
| `0xE7` | `GET_USB_PRODUCT_ID` | `AD E7 00 94` | Tool USB Product ID (`0x03E0`) |

### Next Live Bench Verification Step
Unplug the Innova 5310 from USB (so `CarScan31` resumes BLE advertising) and run:
```bash
innova-bridge ble-probe 8C:CE:4E:BC:D4:86 --log-packets captures/5310-probe.jsonl
```
That safely tests `0xE7`, `0xE5`, `0xE1`, `0x81`, `0x40`, and `0x41` on the bench and reveals immediately which commands the 5310 handheld firmware implements vs. returns `NACK (ERROR_MSG_NOT_SUPPORTED)`. If `0x41`/`0x42`/`0x46` are accepted when plugged into the vehicle, run:
```bash
innova-bridge ble-live 8C:CE:4E:BC:D4:86 --pids 0D,0C,05,5B,42 --interval-ms 500 --duration 15
```

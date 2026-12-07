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

### 5. Verified Live In-Car Test Results (Innova 5310 `0x03E0` in 2024 Honda Accord)

Tested live over BLE against physical `CarScan31` (`8C:CE:4E:BC:D4:86`, FW `V18.04.03`, DB `V18.04.11`) while plugged into the vehicle's OBD-II port (`evidence/5310_ble_probe.jsonl`, `evidence/5310_car_hht_test.jsonl`, `evidence/5310_car_live_pid_test.jsonl`, `evidence/5310_car_vci80_test.jsonl`):

| Command | Request Hex | Physical 5310 Reply | Conclusion |
| --- | --- | --- | --- |
| `GET_USB_PRODUCT_ID (0xE7)` | `AD E7 00 94` | `DATA` `e003` (`0x03E0`) | **Works** (`5310 New`) |
| `GET_GUID (0xE5)` | `AD E5 00 92` | `DATA` `bb6cf55e-b8e6-46d5-8b90-71f50a6fca05` | **Works** |
| `GET_TOOL_SETTINGS (0xE1)` | `AD E1 00 8E` / `AD E1 01 01 90` | `DATA` `V18.04.03` / `V18.04.11` | **Works** |
| `GET_STORED_VEHICLES (0x81)` | `AD 81 00 2E` | `DATA` `"1,,,,,"` | **Works** |
| `REGISTER_NOTIFICATION_QFREE (0xCE)` | `AD CE 04 00 01 00 00 80` | `ACK` + **14 `0xDA 0xC1` HHT push frames** in `1.62s` | **Works (HHT report push only)** |
| `START_VEHICLE_DISCOVERY (0x48)` | `AD 48 00 F5` | `NACK (0x04 = ERROR_MSG_NOT_SUPPORTED)` | **Not supported on Handheld** |
| `GET_VIN (0x40)` | `AD 40 00 ED` | `NACK (0x02 = ERROR_NO_VEHICLE_DATA)` | **Not populated via VCI pull** |
| `GET_SUPPORTED_PIDS (0x41)` | `AD 41 00 EE` | `STATUS ACK (0xDD 42 02 00 C1 00)`, no data | **Stub-ACKed on Handheld** |
| `REGISTER_PIDS (0x42)` / `GET_REGISTERED_PID (0x45)` / `STREAM (0x46)` | `AD 42 06 32 00 01 0C 0D 05 46` / `AD 46 01 01 F5` | `STATUS ACK`, zero live PID frames | **Stub-ACKed on Handheld** |
| `VCI_WRAPPER (0x80)` (`ToolGetEcuVoltage`, `Obd2QueryProtocol`, `Obd2LinkVin`, `LinkObd2LiveDataPid`) | `AD 80 0B 04 00 00 00 65 00 00 00 ...` | `STATUS ACK`, no data | **Stub-ACKed on Handheld** |
| `DATA_LOGGING.GET_LOG (0x5A sub 0x04)` | `AD 5A 01 04 0C` | `STATUS ACK`, no data | **Stub-ACKed on Handheld** |

### 6. Handheld Tool (HHT) Push Protocol (`0xCE` -> `0xDA 0xC1`)

RepairSolutions2 classifies `CarScan31` (`0x03E0`) strictly as `type: "Handheld"` (`isHandheld = true`, `isVCIInBluetoothMode = false`). Rather than interactive VCI PID polling, the 5310 uses the **HHT Vehicle Data Notification** push channel:

1. Host writes `RegisterNotificationQFree (0xCE)` with 4-byte LE bitmask `0x00000100` (`VEHICLE_DATA_NOTIFICATION`): `AD CE 04 00 01 00 00 80`.
2. Scanner replies `0xDD 0xCF 02 00 C1 00` (`ACK`) and pushes a sequence of `0xDA 0xC1` frames:
   - `notificationId = 0x11` (`eventData`): `payload[1]` = `0` (`notReady`), `1` (`ready`), `2` (`transferCompleted`).
   - `notificationId = 0x10` (`payloadData`): `payload[1..2]` = LE `eventSubId`, `payload[3]` = `1` (`init` + 4B CRC32), `2` (`payload`), `0` (`complete`).
   - Inside `status == 2` (`payload`): 21-byte header (`total_len:u32, ver:u8, inner_len:u32, rec_type:u32, reserved:u32, enc_flag:u32`) followed by `inner` bytes.
3. **Captured real-car blocks (`evidence/5310_car_hht_test.jsonl`):**
   - `sub=2 (guidAndVin)`: `enc=0` (plaintext ASCII GUID `bb6cf55e-b8e6-46d5-8b90-71f50a6fca05`).
   - `sub=11 (odb2MonitorAndSupportedPid)`: 40B, **`enc=1` (AES-128-ECB encrypted on MCU)**.
   - `sub=13 (obd2Dtcs)`: 534B, **`enc=1` (32 AES-128-ECB blocks, 5 unique; zero-pad block `2fcabc3ca83eedc1a2f33039862caf56`)**.
   - `sub=15 (obd2VehicleInfo)`: 594B, **`enc=1` (35 AES-128-ECB blocks, 7 unique; identical zero-pad block)**.

These encrypted HHT report blocks are designed solely for cloud upload through RepairSolutions2; RS2 does not decrypt HHT report payloads locally on the phone.

```bash
# Reproduce HHT notification capture on the 5310:
innova-bridge ble-hht-pull 8C:CE:4E:BC:D4:86 --duration 10 --log-packets captures/5310-hht.jsonl
```

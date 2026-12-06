# Innova 5310 Bluetooth Low Energy Interface (`CarScan31`)

All advertisement and GATT findings below were **directly captured** from the physical Innova 5310 (`8C:CE:4E:BC:D4:86`) when powered off USB.

## 1. Advertisement & Radio Hardware

- **Address:** `8C:CE:4E:BC:D4:86` (Public)
- **OUI `8C:CE:4E`:** **Espressif Inc.** (classic dual-mode **ESP32** supporting both BLE and BR/EDR)
- **Local Name:** `CarScan31`
- **RSSI / TX Power:** `-65 dBm` / `+4 dBm`
- **Advertising Flags:** `0x0A` (LE General Discoverable + Simultaneous LE and BR/EDR Controller)
- **Advertised Service UUID:** `0000180d-0000-1000-8000-00805f9b34fb` (Heart Rate Service `0x180D`)
- **Manufacturer Data:** Key `0x1720` (5920 decimal — Innova Electronics ID matching USB VID `0x1720`), Value `01 00`

## 2. Linux BlueZ Dual-Mode Connection Workaround

Because `CarScan31` advertises dual-mode flags (`0x0A`) and exposes both `org.bluez.Bearer.LE1` and `org.bluez.Bearer.BREDR1`, calling standard `Device1.Connect()` (used by `BleakClient.connect()` and `bluetoothctl connect`) attempts BR/EDR first and **times out**.

Calling **`org.bluez.Bearer.LE1.Connect()`** directly over system D-Bus connects cleanly in < 1 second with **no pairing, no PIN, and no authentication**, and resolves all GATT services (`ServicesResolved=True`).

## 3. Verified Live GATT Table

From [evidence/carscan31_gatt_dump.json](../evidence/carscan31_gatt_dump.json):

| Service UUID | Characteristic UUID | Handle | Flags | Value / Role |
| --- | --- | --- | --- | --- |
| `00001801-...` (GATT) | `00002a05-...` | `0x0002` | `indicate` | Service Changed |
| `00001800-...` (GAP) | `00002a00-...` | `0x0015` | `read` | Device Name (empty) |
| `00001800-...` (GAP) | `00002a01-...` | `0x0017` | `read` | Appearance (`0000`) |
| `00001800-...` (GAP) | `00002aa6-...` | `0x0019` | `read` | Central Address Resolution (`00`) |
| **`0000ffe0-...`** (Serial) | **`0000ffe4-...`** | **`0x0029`** | **`notify`** | **Scanner → Host RX stream** |
| **`0000ffe0-...`** (Serial) | **`0000ffe9-...`** | **`0x002c`** | **`write`** | **Host → Scanner TX stream** |

## 4. Application-Layer Framing Status (Remaining Blocker)

- **Not verified yet for 5310:** Exact binary request/response opcodes, framing, and checksums written to `0xFFE9` and received on `0xFFE4` have **not** been transmitted or guessed (strictly honoring the safety rule against sending undocumented commands or implementing speculative opcodes).
- **Functional scope note:** Innova's official 5310 documentation indicates that live data viewing/recording is performed on the handheld screen, while RepairSolutions2 BLE sync transfers stored scan reports (OBD2 / ABS / SRS / Network scan snapshots) rather than streaming real-time PIDs.
- **How to capture and decode safely in 2 minutes:**
  1. On your Galaxy S23+, enable **Developer Options → Enable Bluetooth HCI snoop log** (toggle BT off/on once).
  2. Connect the Innova 5310 to the vehicle, run one normal sync in **RepairSolutions2**.
  3. Plug the S23+ into USB and pull the bugreport (`adb bugreport`), extract `btsnoop_hci.log`, and run:
     ```bash
     innova-bridge parse-btsnoop btsnoop_hci.log --out-jsonl captures/rs2-sync.jsonl
     ```
  4. Alternatively, pull `com.innova.rs2` via `adb shell pm path com.innova.rs2` for offline static protocol inspection of the `0xFFE0`/`0xFFE4`/`0xFFE9` handler.

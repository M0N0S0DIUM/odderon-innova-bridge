# odderon-innova-bridge

Isolated, strictly **read-only** USB HID & BLE interoperability bridge and evidence archive for the **Innova 5310 CarScan Inspector** (`VID 0x1720`, `PID 0x03E0`, BLE `CarScan31`).

## Executive Verdict: Can the Innova 5310 Replace a Dedicated OBD-II Adapter?

**USB: No.** **BLE (`CarScan31`): Promising — full `0xAD`/`0xDA`/`0xDD` VCI protocol verified, ready for 1-command live bench probe!**

| Capability | Status on Innova 5310 (`0x1720:0x03E0`) | Evidence |
| --- | --- | --- |
| Live vehicle PID streaming over USB | **Not supported** | USB enters PC-Link/Updater mode (disables BLE) and exposes only HID maintenance commands (`ReadSystemInfo`, `ReadCustomerId`, firmware/DB upload, mass-storage mount). |
| Raw CAN bus passthrough | **Not supported** | No SocketCAN, CDC-ACM, or raw CAN frame endpoint over USB or BLE. |
| BLE connection without pairing/PIN | **Confirmed working** | Connects unauthenticated over Linux BlueZ via `org.bluez.Bearer.LE1.Connect()` to `CarScan31` (`8C:CE:4E:BC:D4:86`). |
| BLE VCI wire protocol (`0xFFE0`) | **Verified (`0xAD`/`0xDA`/`0xDD`)** | Verified from `com.innova.rs2` (`VciFrameCodec`, `VciChecksum`, `VciCommandEnum`, `VciLiveDataFormat`): `ToolMode.HANDHELD` and `ToolMode.DONGLE` both use the `0xAD` VCI frame protocol including `GET_SUPPORTED_PIDS (0x41)`, `REGISTER_PIDS (0x42)`, `READ_REGISTERED_PIDS (0x45)`, and `STREAM (0x46)`. |
| Live PID streaming on physical 5310 firmware | **Ready to test (`innova-bridge ble-probe` / `ble-live`)** | Unplug USB so `CarScan31` advertises BLE, run `innova-bridge ble-probe 8C:CE:4E:BC:D4:86` to confirm whether 5310 firmware accepts `0x41`/`0x42`/`0x46` or returns `NACK (ERROR_MSG_NOT_SUPPORTED)` (limiting it to stored report commands `0x01`/`0x80`/`0x81`). |
| USB System Info read-only query | **Implemented & verified framing** | `ReadSystemInfo (0x04)` & `ReadCustomerId (0x63)` decoded from official OBD Tool Updater `1.4.0`. |

## Quickstart

```bash
cd ~/Projects/odderon-innova-bridge
.venv/bin/pip install -e .

# 1. Discover attached 5310 over USB sysfs (no root needed) and BLE
.venv/bin/innova-bridge discover

# 2. Decode the captured 85-byte USB HID report descriptor offline
.venv/bin/innova-bridge decode-hid evidence/hid_report_descriptor_85b.hex

# 3. Install optional udev rule for non-root /dev/hidraw access, then read FW/BL/DB/GUID
sudo cp udev/99-innova-5310.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
.venv/bin/innova-bridge usb-info --log-packets captures/usb-info.jsonl

# 4. BLE GATT dump (unplug USB first so CarScan31 advertises!)
.venv/bin/innova-bridge ble-gatt 8C:CE:4E:BC:D4:86

# 5. Extract RepairSolutions2 BLE frames from an Android btsnoop_hci.log
.venv/bin/innova-bridge parse-btsnoop /path/to/btsnoop_hci.log --out-jsonl captures/rs2-sync.jsonl
.venv/bin/innova-bridge replay captures/rs2-sync.jsonl
```

## Documentation & Preserved Evidence

- [docs/USB_PROTOCOL.md](docs/USB_PROTOCOL.md) — Verified `1720:03E0` descriptors, 85-byte HID report table, read-only `ReadSystemInfo`/`ReadCustomerId` framing.
- [docs/BLE_PROTOCOL.md](docs/BLE_PROTOCOL.md) — Verified `CarScan31` advertisement, BlueZ `Bearer.LE1` dual-mode workaround, `0xFFE0`/`0xFFE4`/`0xFFE9` GATT layout.
- [docs/RESEARCH_NOTES.md](docs/RESEARCH_NOTES.md) — Clear separation of verified 5310 findings vs. related Innova devices (including USENIX Security '20 *Plug-N-Pwned*).
- [evidence/usb_1720_03e0_descriptors.txt](evidence/usb_1720_03e0_descriptors.txt) — Raw `lsusb -v` capture from physical Innova 5310.
- [evidence/hid_report_descriptor_85b.hex](evidence/hid_report_descriptor_85b.hex) — Raw 85-byte sysfs HID report descriptor.
- [evidence/carscan31_gatt_dump.json](evidence/carscan31_gatt_dump.json) — Live BLE GATT dump captured from physical `CarScan31`.

## Safety Constraints

- Strictly read-only: no firmware flashing, bootloader jumping, soft resets, mass-storage writes, DTC clearing, or undocumented commands are implemented or sent.

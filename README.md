# odderon-innova-bridge

Isolated, strictly **read-only** USB HID & BLE interoperability bridge and evidence archive for the **Innova 5310 CarScan Inspector** (`VID 0x1720`, `PID 0x03E0`, BLE `CarScan31`).

## Executive Verdict: Can the Innova 5310 Replace a Dedicated OBD-II Adapter?

**No — not for live streaming telemetry into Odderon Drive Recorder / Olsa / Android Auto.**

| Capability | Status on Innova 5310 (`0x1720:0x03E0`) | Evidence |
| --- | --- | --- |
| Live vehicle PID streaming over USB | **Not supported** | USB enters PC-Link/Updater mode (disables BLE) and exposes only HID maintenance commands (`ReadSystemInfo`, `ReadCustomerId`, firmware/DB upload, mass-storage mount). |
| Raw CAN bus passthrough | **Not supported** | No SocketCAN, CDC-ACM, or raw CAN frame endpoint over USB or BLE. |
| BLE connection without pairing/PIN | **Confirmed working** | Connects unauthenticated over Linux BlueZ via `org.bluez.Bearer.LE1.Connect()` to `CarScan31` (`8C:CE:4E:BC:D4:86`). |
| BLE GATT serial channel | **Confirmed (`0xFFE0`)** | Exposes `0xFFE4` (`notify`, handle `0x0029`) and `0xFFE9` (`write`, handle `0x002c`) on an Espressif ESP32 radio. |
| Live PID streaming over BLE | **Unlikely / unverified** | Innova's 5310 documentation states Live Data is on-tool only while BLE syncs stored diagnostic reports to RepairSolutions2. Exact binary `0xFFE9`/`0xFFE4` opcodes require a live Android `btsnoop_hci.log` capture or APK analysis of `com.innova.rs2` (not yet captured). |
| USB System Info read-only query | **Implemented & verified framing** | `ReadSystemInfo (0x04)` & `ReadCustomerId (0x63)` decoded from official OBD Tool Updater `1.4.0`. |

**Practical recommendation:** Keep the Innova 5310 for its intended handheld Global OBD2/ABS/SRS inspection and live screen viewing. For live programmatic vehicle telemetry into Odderon Lab, use either your incoming **comma four**, a ~$15–$20 **Veepeak Mini** / **OBDLink** ELM327 adapter, or a ~$6 **`SN65HVD230`** 3.3V CAN transceiver wired to your **ESP32-C5** + OBD-II breakout cable.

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

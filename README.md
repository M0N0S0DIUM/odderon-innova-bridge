# odderon-innova-bridge

Isolated, strictly **read-only** USB HID & BLE interoperability bridge and evidence archive for the **Innova 5310 CarScan Inspector** (`VID 0x1720`, `PID 0x03E0`, BLE `CarScan31`).

## Executive Verdict: Can the Innova 5310 Replace a Dedicated OBD-II Adapter?

**No — neither over USB nor over BLE.** Tested live on physical Innova 5310 hardware (`VID 0x1720`, `PID 0x03E0`, BLE `CarScan31` `8C:CE:4E:BC:D4:86`, FW `V18.04.03`, DB `V18.04.11`) while connected to a **2024 Honda Accord**:

| Capability | Status on Innova 5310 (`0x1720:0x03E0`) | Verified Evidence |
| --- | --- | --- |
| Live vehicle PID streaming over USB | **Not supported** | USB enters PC-Link/Updater mode (disables BLE) and exposes only HID maintenance commands (`ReadSystemInfo`, `ReadCustomerId`, firmware/DB upload, mass-storage mount). |
| Raw CAN bus passthrough | **Not supported** | No SocketCAN, CDC-ACM, or raw CAN frame endpoint over USB or BLE. |
| BLE connection without pairing/PIN | **Confirmed working** | Connects unauthenticated over Linux BlueZ via `org.bluez.Bearer.LE1.Connect()` to `CarScan31` (`8C:CE:4E:BC:D4:86`). |
| BLE Device Identification (`0xE7`, `0xE5`, `0xE1`, `0x81`) | **Confirmed working** | Live replies: PID `0x03E0`, GUID `bb6cf55e-b8e6-46d5-8b90-71f50a6fca05`, FW `V18.04.03`, DB `V18.04.11`, stored vehicles `"1,,,,,"`. |
| Programmatic Mode 01 live PID polling / streaming (`0x41`–`0x46`, `0x48`, `0x80`) | **Not supported on Handheld 5310** | `START_VEHICLE_DISCOVERY (0x48)` returns `NACK (ERROR_MSG_NOT_SUPPORTED)`; `GET_SUPPORTED_PIDS (0x41)`, `REGISTER_PIDS (0x42)`, `GET_REGISTERED_PID (0x45)`, `STREAM (0x46)`, and `VCI_WRAPPER (0x80)` are all stub-ACKed (`0xDD ... C1 00`) with zero live telemetry returned. |
| Handheld (HHT) vehicle report push (`0xCE` -> `0xDA 0xC1`) | **Confirmed working, but report bodies are AES-ECB encrypted** | Sending `RegisterNotificationQFree (0xCE, 0x00000100)` triggers an immediate 14-frame HHT push (`guidAndVin` plaintext + `odb2MonitorAndSupportedPid`, `obd2Dtcs`, `obd2VehicleInfo` encrypted with `enc=1` AES-128-ECB on the MCU for RepairSolutions2 cloud upload). |
| USB System Info read-only query | **Implemented & verified framing** | `ReadSystemInfo (0x04)` & `ReadCustomerId (0x63)` decoded from official OBD Tool Updater `1.4.0`. |

### Practical Path Forward for Odderon Lab Telemetry
Because the Innova 5310 (`CarScan31`, `type: "Handheld"`) locks live OBD-II/CAN behind on-tool UI and encrypts pushed HHT diagnostic reports for Innova's cloud, the lowest-cost ways to get real-time Mode 01 PIDs and raw CAN into **Odderon Vehicle / Odderon Drive Recorder / Olsa / MQTT** are:
1. **~$5–$10 CAN transceiver breakout** (`SN65HVD230` or `TJA1051T/3`, 3.3V) wired to an existing board you already own (**STM32 Nucleo-G491RE** FDCAN or **ESP32-C5** TWAI) — gives both Mode 01 PIDs and full passive raw CAN.
2. **~$15–$25 genuine ELM327 / STN1110 / OBDLink BLE or USB adapter** — plug-and-play standard AT/OBD-II Mode 01 streaming with zero firmware risk to the 5310.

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

# 4. BLE GATT dump, device ID probe, and HHT report pull (unplug USB first so CarScan31 advertises!)
.venv/bin/innova-bridge ble-gatt 8C:CE:4E:BC:D4:86
.venv/bin/innova-bridge ble-probe 8C:CE:4E:BC:D4:86 --log-packets captures/probe.jsonl
.venv/bin/innova-bridge ble-hht-pull 8C:CE:4E:BC:D4:86 --duration 10 --log-packets captures/hht.jsonl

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
- [evidence/5310_ble_probe.jsonl](evidence/5310_ble_probe.jsonl) — Live device ID & VCI probe capture from physical 5310.
- [evidence/5310_car_hht_test.jsonl](evidence/5310_car_hht_test.jsonl) — Live in-car `0xCE` -> `0xDA 0xC1` HHT vehicle data push capture (14 notification frames).
- [evidence/5310_car_live_pid_test.jsonl](evidence/5310_car_live_pid_test.jsonl) — Live in-car proof that `0x42`/`0x45`/`0x46` are stub-ACKed on Handheld 5310.
- [evidence/5310_car_vci80_test.jsonl](evidence/5310_car_vci80_test.jsonl) — Live in-car proof that `VCI_WRAPPER (0x80)` and `DataLogging (0x5A)` are stub-ACKed on Handheld 5310.

## Safety Constraints

- Strictly read-only: no firmware flashing, bootloader jumping, soft resets, mass-storage writes, DTC clearing, or undocumented commands are implemented or sent.

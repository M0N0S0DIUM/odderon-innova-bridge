# Research Notes: Verified 5310 Facts vs. Related Innova Devices

To avoid confusing findings from other Innova products with the **Innova 5310 (`0x1720:0x03E0`)**, every fact below is explicitly tagged with its provenance.

## 1. Verified Directly on This Innova 5310 (`5310 New`)

- **USB VID:PID:** `1720:03E0` (`ScanTool`, `bcdDevice 2.00`, `iSerial 000000000467`).
- **Hardware variant (`deviceCatalog.js`):** `5310 New` (`protocol: v2`, `fileSystemDb: true`). Sibling catalog entries include `gd`-suffixed revisions (`5310v1 gd`, `5310+gd`, `5310X gd`) indicating GigaDevice GD32 vs. non-`gd` STM32 ARM Cortex-M main MCU families.
- **Bluetooth radio:** Espressif OUI `8C:CE:4E` (`CarScan31`, dual-mode LE + BR/EDR → ESP32 module), advertising `0x180D` + Manufacturer Data `0x1720: 0100`, exposing GATT `0xFFE0` (`0xFFE4` notify / `0xFFE9` write) with no link-layer pairing/auth.
- **USB behavior:** Disables BLE advertising while plugged into USB; exposes empty SCSI LUN (`/dev/sda`, mounted only on `0x61`) and Vendor HID `0xFF00` (`/dev/hidraw2`) with 85-byte report descriptor (`0x21` 7B Out, `0x01` 2063B Feat, `0x02` 527B Feat, `0x03` 63B Feat, `0x04` 15B Feat).
- **USB updater (`OBD Tool Updater 1.4.0`):** Electron app (`app.asar`) using `node-hid` Feature Reports for `ReadSystemInfo (0x04)`, `ReadCustomerId (0x63)`, and firmware/bootloader/database maintenance (`v2`).

## 2. Related Innova Devices & Academic Literature (NOT Assumed Identical to 5310)

- **USENIX Security '20 — *"Plug-N-Pwned: Comprehensive Vulnerability Analysis of OBD-II Dongles as A New Over-the-Air Attack Surface in Automotive IoT"*** (Wen, Chen, Lin; `https://www.usenix.org/system/files/sec20-wen.pdf`):
  - Evaluated **Innova 3211a Drive** (a headless BLE OBD-II dongle paired with the earlier *RepairSolutions* app, NOT the 5310 handheld).
  - Found that Innova's 3211a was **not ELM327-based**, used **no application-layer authentication**, and accepted **proprietary binary private commands with appended message checksums** (citing `16557` / `0x40AD` for `readVIN` and `-1895767379` for `BootLoader` in Table 6).
  - **Distinction:** Because the 3211a is an earlier dongle and the 5310 is a newer handheld with an ESP32 BLE bridge (`CarScan31`) and RepairSolutions2, those exact command IDs are treated strictly as **unverified prior-generation references**, never implemented as commands for the 5310.
- **FCC Filings (`2AWLZ` — Innova Electronics, Corp.):**
  - Public FCC filings under Grantee `2AWLZ` cover Android tablet tools (`2AWLZ-7111` SDS tablet) and wireless multimeters (`2AWLZ-DS200`). No dedicated `2AWLZ` FCC teardown filing with internal PCB photos exists for the 5310; the 5310 likely relies on a pre-certified Espressif ESP32 module (consistent with the verified `8C:CE:4E` Espressif OUI).
- **Firmware packages:**
  - Official firmware packages are fetched dynamically by `OBD Tool Updater` from Innova's update backend per Tool GUID/Customer ID and are encrypted/wrapped for device-side handling. Per project safety rules, we did not download, decrypt, modify, or flash any firmware onto the 5310.

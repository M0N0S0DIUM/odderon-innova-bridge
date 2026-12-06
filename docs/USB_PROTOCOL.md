# Innova 5310 USB Interface (`1720:03E0`)

All details below are **directly verified** from the physical Innova 5310 (`Bus 003 Device 017: ID 1720:03e0 ScanTool`) and cross-checked against the official Innova **OBD Tool Updater 1.4.0** (`OBD_Tool_Updater_Setup_1.4.0_live.exe` Electron `app.asar`).

## 1. USB Device Identification

- **VID / PID:** `0x1720` (5920 decimal, Innova Electronics) / `0x03E0`
- **Catalog entry (`deviceCatalog.js`):** `0x03E0` = **`5310 New`**, `upgrade: { protocol: "v2", fileSystemDb: true }`
- **Device strings:** `iProduct = "ScanTool"`, `iSerial = "000000000467"`, `bcdDevice = 2.00`
- **Speed / Power:** USB 2.0 Full Speed (12 Mbps), Bus Powered (`MaxPower = 500 mA`)
- **Side effect when plugged into USB:** BLE advertising (`CarScan31`) turns **OFF** while the scanner is in USB PC-Link / Updater mode.

## 2. Composite USB Interfaces

| Interface | Class / SubClass / Proto | Endpoints | Linux Driver | Observed Behavior |
| --- | --- | --- | --- | --- |
| `0` (`3-6:1.0`) | `08 / 06 / 50` (Mass Storage, SCSI BOT) | `0x81` Bulk IN (64B), `0x01` Bulk OUT (64B) | `usb-storage` (`/dev/sda`) | `Media removed`, size `0B` until updater sends HID command `0x61` (`CMD_ENABLE_MASS_STORAGE`) to mount the internal NAND filesystem for database updates. |
| `1` (`3-6:1.1`) | `03 / 00 / 00` (HID 1.11, Usage Page `0xFF00`) | `0x83` Interrupt IN (64B, `bInterval=255`) | `usbhid` (`/dev/hidraw2`) | No Interrupt OUT endpoint — host→device transfers use USB Control EP0 `SET_REPORT` / `GET_REPORT` Feature Reports. |

## 3. Verified 85-Byte HID Report Descriptor

Captured from `/sys/bus/usb/devices/3-6/3-6:1.1/0003:1720:03E0.*/report_descriptor` ([evidence/hid_report_descriptor_85b.hex](../evidence/hid_report_descriptor_85b.hex)):

| Report ID | Type | Payload Bytes | Total w/ Report ID | Role |
| --- | --- | --- | --- | --- |
| `0x21` | Output | 7 | 8 | Short output control |
| `0x01` | Feature | 2063 (`0x080F`) | 2064 | 2 KiB + 15B header block transfer |
| `0x02` | Feature | 527 (`0x020F`) | 528 (`0x210`) | 512B + 15B header (SystemInfo reply, CustomerId, V2 data packets) |
| `0x03` | Feature | 63 (`0x3F`) | 64 | 64-byte feature block |
| `0x04` | Feature | 15 (`0x0F`) | 16 | 16-byte command request (`ReadSystemInfo`) |

## 4. Verified Read-Only USB HID Commands

### `ReadSystemInfo` (`0x04`)
1. **TX (`HIDIOCSFEATURE`, 16 bytes):**
   - `buf[0] = 0x04` (Report ID `0x04`)
   - `buf[4] = 0x04` (`USB_COMMANDS.ReadSystemInfo`)
   - all remaining bytes `0x00`
2. Wait `250 ms`.
3. **RX (`HIDIOCGFEATURE`, Report ID `0x02`, 528 bytes):**
   - Must have `len >= 98` and NOT match CustomerId echo (`buf[4] == 0x63 && buf[9] == 0xFD`).
   - **Tool GUID (.NET mixed-endian UUID):** bytes `[6..22]`
   - **Firmware Version (ASCII `XX.XX.XX`):** bytes `[58..66]`
   - **Bootloader Version (ASCII `XX.XX.XX`):** bytes `[74..82]`
   - **Database Version (ASCII `XX.XX.XX`):** bytes `[90..98]`

### `ReadCustomerId` (`0x63`)
1. **TX (`HIDIOCSFEATURE`, 16 bytes):**
   - `buf[0] = 0x02`, `buf[4] = 0x63`, `buf[8] = 0x00`, `buf[9] = 0xFD`
2. Wait `100 ms`.
3. **RX (`HIDIOCGFEATURE`, Report ID `0x02`, 528 bytes):**
   - Validated by `buf[4] == 0x63 && buf[9] == 0xFD`.
   - **Customer ID (`int16_le`):** bytes `[16..18]`.

## 5. Why USB Cannot Provide Live Vehicle Telemetry

Every remaining command in the official updater (`0x05`, `0x07`, `0x09`, `0x18`, `0x1E`, `0x2B`/43, `0x2C`/44, `0x50`/80, `0x61`) is strictly for firmware/bootloader/database flashing, soft reset, or mounting the NAND database partition. No live OBD-II PID polling, stored diagnostic report extraction, or raw CAN passthrough exists over the USB HID interface.

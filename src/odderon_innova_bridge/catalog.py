"""Verified Innova Electronics USB VID/PID and BLE GATT identifiers."""

from __future__ import annotations

INNOVA_USB_VID = 0x1720  # Decimal 5920 (also used in BLE ManufacturerData key 0x1720)
INNOVA_5310_NEW_PID = 0x03E0  # Verified on physical hardware ("5310 New", v2, fileSystemDb=True)

# Verified Innova 5310-family PIDs from official OBD Tool Updater 1.4.0 catalog
INNOVA_5310_FAMILY_PIDS: dict[int, str] = {
    0x03B1: "5310 (T3100rs)",
    0x03E0: "5310 New",
    0x03E3: "5310 Plus",
    0x03E5: "3100RS / 5310",
    0x03E6: "3120RS / 5310 / 6100Pv1",
    0x03EF: "3100rsv1 gd / 5310v1 gd",
    0x068B: "3120RSgd / 5310+gd / 6100Pv1 gd",
    0x068D: "5100RS- gd / 5310X gd / 6200Pv1 gd / ZR11S gd",
    0x06A4: "3100RSv4 / 5310v4",
}

# Verified live BLE identifiers from physical Innova 5310 (CarScan31, 8C:CE:4E:BC:D4:86)
BLE_MANUFACTURER_KEY = 0x1720
BLE_ADVERTISED_SERVICE_UUID = "0000180d-0000-1000-8000-00805f9b34fb"
BLE_DATA_SERVICE_UUID = "0000ffe0-0000-1000-8000-00805f9b34fb"
BLE_NOTIFY_CHAR_UUID = "0000ffe4-0000-1000-8000-00805f9b34fb"
BLE_WRITE_CHAR_UUID = "0000ffe9-0000-1000-8000-00805f9b34fb"
BLE_NOTIFY_HANDLE = 0x0029
BLE_WRITE_HANDLE = 0x002C
ESPRESSIF_OUI_PREFIX = "8C:CE:4E"


def model_name_for_pid(pid: int) -> str:
    return INNOVA_5310_FAMILY_PIDS.get(pid, f"Innova USB Device (0x{pid:04X})")

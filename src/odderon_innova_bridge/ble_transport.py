"""Read-only BLE discovery, BlueZ Bearer.LE1 connection, GATT dump, and passive 0xFFE4 listener.

On Linux BlueZ 5.7x+, the Innova 5310 (CarScan31, Espressif dual-mode ESP32) advertises both
LE and BR/EDR bearers (Flags 0x0A), causing standard Device1.Connect() / BleakClient.connect()
to time out attempting BR/EDR. Calling org.bluez.Bearer.LE1.Connect() directly over D-Bus
connects cleanly over BLE without pairing or authentication.

No unverified commands are written to 0xFFE9.
"""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
from typing import Any

from bleak import BleakScanner
from dbus_fast import BusType, Message, MessageType
from dbus_fast.aio import MessageBus

from .capture import PacketLogger
from .catalog import (
    BLE_DATA_SERVICE_UUID,
    BLE_MANUFACTURER_KEY,
    BLE_NOTIFY_CHAR_UUID,
)


@dataclass(frozen=True)
class BleAdvertisement:
    address: str
    name: str
    rssi: int | None
    tx_power: int | None
    service_uuids: list[str]
    manufacturer_data: dict[str, str]

    def to_dict(self) -> dict[str, Any]:
        return {
            "address": self.address,
            "name": self.name,
            "rssi": self.rssi,
            "tx_power": self.tx_power,
            "service_uuids": self.service_uuids,
            "manufacturer_data": self.manufacturer_data,
        }


def _bluez_dev_path(address: str, adapter: str = "hci0") -> str:
    return f"/org/bluez/{adapter}/dev_{address.upper().replace(':', '_')}"


async def scan_innova_ble(timeout: float = 6.0, all_devices: bool = False) -> list[BleAdvertisement]:
    """Scan for advertising Innova BLE devices (key 0x1720 or CarScan/Innova name)."""
    seen: dict[str, BleAdvertisement] = {}

    def on_detect(dev: Any, adv: Any) -> None:
        name = dev.name or adv.local_name or ""
        is_innova = (
            BLE_MANUFACTURER_KEY in adv.manufacturer_data
            or "carscan" in name.lower()
            or "innova" in name.lower()
        )
        if not all_devices and not is_innova:
            return
        seen[dev.address] = BleAdvertisement(
            address=dev.address,
            name=name,
            rssi=adv.rssi,
            tx_power=adv.tx_power,
            service_uuids=list(adv.service_uuids),
            manufacturer_data={f"0x{k:04x}": v.hex() for k, v in adv.manufacturer_data.items()},
        )

    scanner = BleakScanner(detection_callback=on_detect)
    await scanner.start()
    await asyncio.sleep(timeout)
    await scanner.stop()
    return sorted(seen.values(), key=lambda x: x.rssi if x.rssi is not None else -999, reverse=True)


async def _connect_le_bearer(bus: MessageBus, obj_path: str) -> dict[str, Any]:
    """Connect strictly over BlueZ Bearer.LE1 and wait for GATT ServicesResolved."""
    intro = await bus.introspect("org.bluez", obj_path)
    ifaces = [i.name for i in intro.interfaces]
    if "org.bluez.Bearer.LE1" in ifaces:
        reply = await bus.call(
            Message(
                destination="org.bluez",
                path=obj_path,
                interface="org.bluez.Bearer.LE1",
                member="Connect",
            )
        )
    else:
        reply = await bus.call(
            Message(
                destination="org.bluez",
                path=obj_path,
                interface="org.bluez.Device1",
                member="Connect",
            )
        )
    if reply.message_type == MessageType.ERROR:
        raise RuntimeError(f"BlueZ LE connect failed: {reply.body}")

    objs: dict[str, Any] = {}
    for _ in range(25):
        await asyncio.sleep(0.3)
        om = await bus.call(
            Message(
                destination="org.bluez",
                path="/",
                interface="org.freedesktop.DBus.ObjectManager",
                member="GetManagedObjects",
            )
        )
        objs = om.body[0]
        props = objs.get(obj_path, {}).get("org.bluez.Device1", {})
        resolved = props.get("ServicesResolved")
        if resolved and resolved.value:
            return objs
    raise TimeoutError("Timed out waiting for BlueZ GATT ServicesResolved")


async def dump_ble_gatt(address: str, timeout: float = 8.0) -> dict[str, Any]:
    """Read-only BLE GATT service/characteristic enumeration over Bearer.LE1."""
    dev = await BleakScanner.find_device_by_address(address, timeout=timeout)
    if dev is None:
        raise RuntimeError(
            f"BLE device {address} not advertising (note: Innova 5310 disables BLE while plugged into USB)"
        )
    obj_path = _bluez_dev_path(dev.address)
    bus = await MessageBus(bus_type=BusType.SYSTEM).connect()
    try:
        objs = await _connect_le_bearer(bus, obj_path)
        svcs: dict[str, dict[str, Any]] = {}
        chars: list[dict[str, Any]] = []
        for path, ifmap in sorted(objs.items()):
            if not path.startswith(obj_path + "/"):
                continue
            if "org.bluez.GattService1" in ifmap:
                p = ifmap["org.bluez.GattService1"]
                svcs[path] = {"uuid": p["UUID"].value, "primary": p["Primary"].value, "characteristics": []}
            elif "org.bluez.GattCharacteristic1" in ifmap:
                p = ifmap["org.bluez.GattCharacteristic1"]
                flags = list(p["Flags"].value)
                val_hex = None
                if "read" in flags:
                    r = await bus.call(
                        Message(
                            destination="org.bluez",
                            path=path,
                            interface="org.bluez.GattCharacteristic1",
                            member="ReadValue",
                            signature="a{sv}",
                            body=[{}],
                        )
                    )
                    if r.message_type == MessageType.METHOD_RETURN and r.body:
                        val_hex = bytes(r.body[0]).hex()
                chars.append(
                    {
                        "path": path,
                        "service": p["Service"].value,
                        "uuid": p["UUID"].value,
                        "flags": flags,
                        "value_hex": val_hex,
                    }
                )
        for ch in chars:
            if ch["service"] in svcs:
                svcs[ch["service"]]["characteristics"].append(ch)
        return {"address": dev.address, "name": dev.name, "services": list(svcs.values())}
    finally:
        try:
            await bus.call(
                Message(destination="org.bluez", path=obj_path, interface="org.bluez.Device1", member="Disconnect")
            )
        except Exception:
            pass
        bus.disconnect()


async def passive_ble_listen(
    address: str,
    duration_s: float = 10.0,
    logger: PacketLogger | None = None,
) -> list[dict[str, Any]]:
    """Subscribe passively to 0xFFE4 notifications (writes zero bytes to 0xFFE9)."""
    dev = await BleakScanner.find_device_by_address(address, timeout=8.0)
    if dev is None:
        raise RuntimeError(f"BLE device {address} not advertising")
    obj_path = _bluez_dev_path(dev.address)
    bus = await MessageBus(bus_type=BusType.SYSTEM).connect()
    captured: list[dict[str, Any]] = []
    notify_path: str | None = None
    try:
        objs = await _connect_le_bearer(bus, obj_path)
        for path, ifmap in objs.items():
            if not path.startswith(obj_path + "/"):
                continue
            ch = ifmap.get("org.bluez.GattCharacteristic1")
            if ch and ch["UUID"].value.lower() == BLE_NOTIFY_CHAR_UUID:
                notify_path = path
                break
        if notify_path is None:
            raise RuntimeError(f"Notify characteristic {BLE_NOTIFY_CHAR_UUID} not found under {BLE_DATA_SERVICE_UUID}")

        def on_msg(msg: Message) -> None:
            if msg.path == notify_path and msg.member == "PropertiesChanged" and len(msg.body) >= 2:
                changed = msg.body[1]
                if "Value" in changed:
                    raw = bytes(changed["Value"].value)
                    evt = logger.log("ble_gatt", "rx", BLE_NOTIFY_CHAR_UUID, raw, "passive_notify") if logger else None
                    captured.append(
                        evt.to_dict() if evt else {"channel": BLE_NOTIFY_CHAR_UUID, "payload_hex": raw.hex()}
                    )

        bus.add_message_handler(on_msg)
        await bus.call(
            Message(
                destination="org.freedesktop.DBus",
                path="/org/freedesktop/DBus",
                interface="org.freedesktop.DBus",
                member="AddMatch",
                signature="s",
                body=[f"type='signal',interface='org.freedesktop.DBus.Properties',path='{notify_path}'"],
            )
        )
        await bus.call(
            Message(
                destination="org.bluez",
                path=notify_path,
                interface="org.bluez.GattCharacteristic1",
                member="StartNotify",
            )
        )
        await asyncio.sleep(duration_s)
        await bus.call(
            Message(
                destination="org.bluez",
                path=notify_path,
                interface="org.bluez.GattCharacteristic1",
                member="StopNotify",
            )
        )
        return captured
    finally:
        try:
            await bus.call(
                Message(destination="org.bluez", path=obj_path, interface="org.bluez.Device1", member="Disconnect")
            )
        except Exception:
            pass
        bus.disconnect()

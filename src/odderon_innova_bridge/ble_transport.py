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
    BLE_WRITE_CHAR_UUID,
)
from .vci_protocol import (
    HHT_NOTIFY_FLAG_VEHICLE_DATA,
    VciFrame,
    VciReadOnlyCommand,
    VciStreamAssembler,
    build_hht_register_payload,
    build_register_pids_payload,
    decode_hht_notification,
    decode_mode01_value,
    encode_vci_request,
    parse_live_pid_payload,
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


class VciBleSession:
    """Async context manager for strictly read-only Innova VCI BLE commands over BlueZ Bearer.LE1."""

    def __init__(self, address: str, logger: PacketLogger | None = None, timeout: float = 8.0) -> None:
        self.address = address
        self.logger = logger
        self.timeout = timeout
        self._bus: MessageBus | None = None
        self._obj_path: str = ""
        self._notify_path: str = ""
        self._write_path: str = ""
        self._assembler = VciStreamAssembler()
        self._queue: asyncio.Queue[VciFrame] = asyncio.Queue()

    async def __aenter__(self) -> "VciBleSession":
        dev = await BleakScanner.find_device_by_address(self.address, timeout=self.timeout)
        if dev is None:
            raise RuntimeError(
                f"BLE device {self.address} not advertising (unplug USB so CarScan31 advertises BLE)"
            )
        self._obj_path = _bluez_dev_path(dev.address)
        self._bus = await MessageBus(bus_type=BusType.SYSTEM).connect()
        objs = await _connect_le_bearer(self._bus, self._obj_path)
        for path, ifmap in objs.items():
            if not path.startswith(self._obj_path + "/"):
                continue
            ch = ifmap.get("org.bluez.GattCharacteristic1")
            if not ch:
                continue
            u = ch["UUID"].value.lower()
            if u == BLE_NOTIFY_CHAR_UUID:
                self._notify_path = path
            elif u == BLE_WRITE_CHAR_UUID:
                self._write_path = path
        if not self._notify_path or not self._write_path:
            raise RuntimeError(f"Missing 0xFFE4/0xFFE9 characteristics on {self.address}")

        def on_msg(msg: Message) -> None:
            if msg.path == self._notify_path and msg.member == "PropertiesChanged" and len(msg.body) >= 2:
                changed = msg.body[1]
                if "Value" in changed:
                    raw = bytes(changed["Value"].value)
                    if self.logger:
                        self.logger.log("ble_gatt", "rx", BLE_NOTIFY_CHAR_UUID, raw, "vci_fragment")
                    for frame in self._assembler.feed(raw):
                        self._queue.put_nowait(frame)

        self._bus.add_message_handler(on_msg)
        await self._bus.call(
            Message(
                destination="org.freedesktop.DBus",
                path="/org/freedesktop/DBus",
                interface="org.freedesktop.DBus",
                member="AddMatch",
                signature="s",
                body=[f"type='signal',interface='org.freedesktop.DBus.Properties',path='{self._notify_path}'"],
            )
        )
        await self._bus.call(
            Message(
                destination="org.bluez",
                path=self._notify_path,
                interface="org.bluez.GattCharacteristic1",
                member="StartNotify",
            )
        )
        return self

    async def __aexit__(self, *exc: Any) -> None:
        if self._bus is not None:
            try:
                if self._notify_path:
                    await self._bus.call(
                        Message(
                            destination="org.bluez",
                            path=self._notify_path,
                            interface="org.bluez.GattCharacteristic1",
                            member="StopNotify",
                        )
                    )
            except Exception:
                pass
            try:
                await self._bus.call(
                    Message(
                        destination="org.bluez",
                        path=self._obj_path,
                        interface="org.bluez.Device1",
                        member="Disconnect",
                    )
                )
            except Exception:
                pass
            self._bus.disconnect()
            self._bus = None

    async def _write_raw(self, data: bytes, note: str = "") -> None:
        assert self._bus is not None
        if self.logger:
            self.logger.log("ble_gatt", "tx", BLE_WRITE_CHAR_UUID, data, note)
        # Chunk conservatively to 20-byte BLE ATT writes unless negotiated higher
        for i in range(0, len(data), 20):
            chunk = data[i : i + 20]
            reply = await self._bus.call(
                Message(
                    destination="org.bluez",
                    path=self._write_path,
                    interface="org.bluez.GattCharacteristic1",
                    member="WriteValue",
                    signature="aya{sv}",
                    body=[chunk, {}],
                )
            )
            if reply.message_type == MessageType.ERROR:
                raise RuntimeError(f"BLE WriteValue failed: {reply.body}")

    async def send_command(
        self,
        cmd: VciReadOnlyCommand,
        payload: bytes = b"",
        timeout_s: float = 5.0,
    ) -> VciFrame:
        while not self._queue.empty():
            self._queue.get_nowait()
        self._assembler.reset()
        frame_bytes = encode_vci_request(int(cmd), payload)
        await self._write_raw(frame_bytes, note=cmd.name)

        deadline = asyncio.get_running_loop().time() + timeout_s
        while True:
            rem = deadline - asyncio.get_running_loop().time()
            if rem <= 0:
                raise TimeoutError(f"Timed out waiting for VCI reply to {cmd.name} (0x{int(cmd):02x})")
            frame = await asyncio.wait_for(self._queue.get(), timeout=rem)
            if frame.kind in ("busy", "request_ack", "multi_frame_ack"):
                # Progress frame renews wait
                deadline = asyncio.get_running_loop().time() + timeout_s
                continue
            if frame.kind in ("notify", "tool_status"):
                continue
            return frame

    async def next_stream_frame(self, timeout_s: float = 2.0) -> VciFrame | None:
        try:
            return await asyncio.wait_for(self._queue.get(), timeout=timeout_s)
        except TimeoutError:
            return None


async def probe_ble_readonly(address: str, logger: PacketLogger | None = None) -> dict[str, Any]:
    """Run strictly read-only, SDK-verified VCI commands to verify exact 5310 capabilities."""
    cmds = [
        VciReadOnlyCommand.GET_USB_PRODUCT_ID,
        VciReadOnlyCommand.GET_GUID,
        VciReadOnlyCommand.GET_TOOL_SETTINGS,
        VciReadOnlyCommand.GET_STORED_VEHICLES,
        VciReadOnlyCommand.GET_VIN,
        VciReadOnlyCommand.GET_SUPPORTED_PIDS,
    ]
    results: dict[str, Any] = {"address": address, "probes": {}}
    async with VciBleSession(address, logger=logger) as sess:
        for cmd in cmds:
            try:
                reply = await sess.send_command(cmd, timeout_s=4.0)
                results["probes"][cmd.name] = reply.to_dict()
            except Exception as exc:
                results["probes"][cmd.name] = {"error": str(exc)}
    return results


async def stream_ble_live_pids(
    address: str,
    pids: list[int],
    interval_ms: int = 500,
    duration_s: float = 10.0,
    logger: PacketLogger | None = None,
) -> dict[str, Any]:
    """Execute verified SDK read-only live PID streaming sequence (0x43 -> 0x42 -> 0x46)."""
    samples_out: list[dict[str, Any]] = []
    reg_set = {p & 0xFF for p in pids}
    async with VciBleSession(address, logger=logger) as sess:
        unreg_reply = await sess.send_command(VciReadOnlyCommand.UNREGISTER_PIDS, timeout_s=4.0)
        reg_payload = build_register_pids_payload(pids, interval_ms=interval_ms, stream=True)
        reg_reply = await sess.send_command(VciReadOnlyCommand.REGISTER_PIDS, reg_payload, timeout_s=5.0)
        if reg_reply.kind == "status" and reg_reply.error_code is not None:
            return {
                "address": address,
                "supported": False,
                "unregister_reply": unreg_reply.to_dict(),
                "register_reply": reg_reply.to_dict(),
                "samples": [],
            }
        start_reply = await sess.send_command(VciReadOnlyCommand.STREAM, b"\x01", timeout_s=4.0)
        try:
            end_time = asyncio.get_running_loop().time() + duration_s
            while asyncio.get_running_loop().time() < end_time:
                frame = await sess.next_stream_frame(timeout_s=1.0)
                if frame is None:
                    continue
                if frame.kind == "data" and frame.command_id == int(VciReadOnlyCommand.READ_REGISTERED_PIDS):
                    decoded = [
                        decode_mode01_value(pid, raw)
                        for pid, raw in parse_live_pid_payload(frame.payload, registered=reg_set)
                    ]
                    samples_out.append({"raw_hex": frame.payload.hex(), "decoded": decoded})
        finally:
            try:
                await sess.send_command(VciReadOnlyCommand.STREAM, b"\x00", timeout_s=2.0)
                await sess.send_command(VciReadOnlyCommand.UNREGISTER_PIDS, timeout_s=2.0)
            except Exception:
                pass
    return {
        "address": address,
        "supported": True,
        "register_reply": reg_reply.to_dict(),
        "stream_start_reply": start_reply.to_dict(),
        "sample_count": len(samples_out),
        "samples": samples_out,
    }


async def pull_hht_notifications(
    address: str,
    duration_s: float = 10.0,
    bit_flags: int = HHT_NOTIFY_FLAG_VEHICLE_DATA,
    logger: PacketLogger | None = None,
) -> dict[str, Any]:
    """Register for Handheld Tool (HHT) vehicle data push notifications (0xCE) and decode 0xDA 0xC1 blocks."""
    notifications: list[dict[str, Any]] = []
    async with VciBleSession(address, logger=logger) as sess:
        reg_payload = build_hht_register_payload(bit_flags)
        reg_reply = await sess.send_command(
            VciReadOnlyCommand.REGISTER_NOTIFICATION_QFREE,
            reg_payload,
            timeout_s=5.0,
        )
        end_time = asyncio.get_running_loop().time() + duration_s
        while asyncio.get_running_loop().time() < end_time:
            frame = await sess.next_stream_frame(timeout_s=0.5)
            if frame is None:
                continue
            decoded = decode_hht_notification(frame)
            if decoded is not None:
                notifications.append(decoded)
            else:
                notifications.append({"raw_frame": frame.to_dict()})
    return {
        "address": address,
        "bit_flags": f"0x{bit_flags:08x}",
        "register_reply": reg_reply.to_dict(),
        "notification_count": len(notifications),
        "notifications": notifications,
    }

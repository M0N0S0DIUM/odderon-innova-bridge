"""Linux USB sysfs discovery and strictly read-only HID Feature Report transport for Innova 5310."""

from __future__ import annotations

import fcntl
import glob
import os
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .capture import PacketLogger
from .catalog import INNOVA_USB_VID, model_name_for_pid
from .hid_protocol import (
    REPORT_ID_FEATURE_527,
    SYSTEM_INFO_READ_LEN,
    HidReportSpec,
    SystemInfo,
    build_read_customer_id_request,
    build_read_system_info_request,
    decode_hid_report_descriptor,
    is_customer_id_report,
    is_system_info_report,
    parse_customer_id,
    parse_system_info,
)

# Linux ioctl helpers for hidraw HIDIOCSFEATURE / HIDIOCGFEATURE
_IOC_WRITE = 1
_IOC_READ = 2
_IOC_NRBITS = 8
_IOC_TYPEBITS = 8
_IOC_SIZEBITS = 14
_IOC_NRSHIFT = 0
_IOC_TYPESHIFT = _IOC_NRSHIFT + _IOC_NRBITS
_IOC_SIZESHIFT = _IOC_TYPESHIFT + _IOC_TYPEBITS
_IOC_DIRSHIFT = _IOC_SIZESHIFT + _IOC_SIZEBITS


def _ioc(direction: int, ioc_type: int, nr: int, size: int) -> int:
    return (
        (direction << _IOC_DIRSHIFT)
        | (ioc_type << _IOC_TYPESHIFT)
        | (nr << _IOC_NRSHIFT)
        | (size << _IOC_SIZESHIFT)
    )


def _hidiocsfeature(length: int) -> int:
    return _ioc(_IOC_WRITE | _IOC_READ, ord("H"), 0x06, length)


def _hidiocgfeature(length: int) -> int:
    return _ioc(_IOC_WRITE | _IOC_READ, ord("H"), 0x07, length)


@dataclass(frozen=True)
class UsbDeviceInfo:
    sysfs_path: str
    vendor_id: int
    product_id: int
    model_name: str
    product_string: str
    serial: str
    bcd_device: str
    hidraw_path: str | None
    hid_descriptor_hex: str | None
    hid_reports: list[HidReportSpec]
    interfaces: list[dict[str, str]]

    def to_dict(self) -> dict[str, Any]:
        return {
            "sysfs_path": self.sysfs_path,
            "vendor_id": f"0x{self.vendor_id:04x}",
            "product_id": f"0x{self.product_id:04x}",
            "model_name": self.model_name,
            "product_string": self.product_string,
            "serial": self.serial,
            "bcd_device": self.bcd_device,
            "hidraw_path": self.hidraw_path,
            "hid_reports": [
                {"report_id": f"0x{r.report_id:02x}", "kind": r.kind, "payload_bytes": r.payload_bytes}
                for r in self.hid_reports
            ],
            "interfaces": self.interfaces,
        }


def _read_text(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8", errors="ignore").strip()
    except OSError:
        return ""


def discover_usb_devices(vendor_id: int = INNOVA_USB_VID) -> list[UsbDeviceInfo]:
    """Read-only sysfs discovery of connected Innova USB devices (requires zero root privileges)."""
    found: list[UsbDeviceInfo] = []
    for dev_dir in sorted(Path("/sys/bus/usb/devices").iterdir()):
        vid_file = dev_dir / "idVendor"
        if not vid_file.exists():
            continue
        try:
            vid = int(_read_text(vid_file), 16)
            pid = int(_read_text(dev_dir / "idProduct"), 16)
        except ValueError:
            continue
        if vid != vendor_id:
            continue

        interfaces: list[dict[str, str]] = []
        hidraw_path: str | None = None
        hid_desc_hex: str | None = None
        hid_reports: list[HidReportSpec] = []

        for iface_dir in sorted(dev_dir.glob("*:*")):
            if not iface_dir.is_dir():
                continue
            driver = ""
            drv_link = iface_dir / "driver"
            if drv_link.is_symlink():
                driver = os.path.basename(os.readlink(drv_link))
            interfaces.append(
                {
                    "interface": iface_dir.name,
                    "class": _read_text(iface_dir / "bInterfaceClass"),
                    "subclass": _read_text(iface_dir / "bInterfaceSubClass"),
                    "protocol": _read_text(iface_dir / "bInterfaceProtocol"),
                    "driver": driver,
                }
            )
            for hr in glob.glob(str(iface_dir / "*" / "hidraw" / "hidraw*")):
                hidraw_path = "/dev/" + os.path.basename(hr)
            for rd in glob.glob(str(iface_dir / "*" / "report_descriptor")):
                try:
                    raw_desc = Path(rd).read_bytes()
                    hid_desc_hex = raw_desc.hex()
                    hid_reports = decode_hid_report_descriptor(raw_desc)
                except OSError:
                    pass

        found.append(
            UsbDeviceInfo(
                sysfs_path=str(dev_dir),
                vendor_id=vid,
                product_id=pid,
                model_name=model_name_for_pid(pid),
                product_string=_read_text(dev_dir / "product"),
                serial=_read_text(dev_dir / "serial"),
                bcd_device=_read_text(dev_dir / "bcdDevice"),
                hidraw_path=hidraw_path,
                hid_descriptor_hex=hid_desc_hex,
                hid_reports=hid_reports,
                interfaces=interfaces,
            )
        )
    return found


def _send_feature(fd: int, payload: bytes) -> None:
    buf = bytearray(payload)
    fcntl.ioctl(fd, _hidiocsfeature(len(buf)), buf)


def _get_feature(fd: int, report_id: int, length: int) -> bytes:
    buf = bytearray(length)
    buf[0] = report_id
    fcntl.ioctl(fd, _hidiocgfeature(length), buf)
    return bytes(buf)


def read_usb_system_info(
    hidraw_path: str | None = None,
    logger: PacketLogger | None = None,
) -> SystemInfo:
    """Query verified read-only ReadSystemInfo (0x04) & ReadCustomerId (0x63) via Linux hidraw."""
    if hidraw_path is None:
        devs = discover_usb_devices()
        if not devs or not devs[0].hidraw_path:
            raise FileNotFoundError("No Innova USB HID device found (check USB data cable)")
        hidraw_path = devs[0].hidraw_path

    try:
        fd = os.open(hidraw_path, os.O_RDWR)
    except PermissionError as exc:
        raise PermissionError(
            f"Cannot open {hidraw_path} (permission denied). Install udev/99-innova-5310.rules or run with uaccess."
        ) from exc

    try:
        req = build_read_system_info_request()
        if logger:
            logger.log("usb_hid", "tx", f"feature:0x{req[0]:02x}", req, "ReadSystemInfo")
        _send_feature(fd, req)
        time.sleep(0.25)

        sys_buf: bytes | None = None
        for _ in range(5):
            reply = _get_feature(fd, REPORT_ID_FEATURE_527, SYSTEM_INFO_READ_LEN)
            if logger:
                logger.log("usb_hid", "rx", f"feature:0x{REPORT_ID_FEATURE_527:02x}", reply, "ReadSystemInfo")
            if is_system_info_report(reply):
                sys_buf = reply
                break
            time.sleep(0.1)
        if sys_buf is None:
            raise RuntimeError("Scanner did not return a valid ReadSystemInfo report")

        customer_id: int | None = None
        try:
            cid_req = build_read_customer_id_request()
            if logger:
                logger.log("usb_hid", "tx", f"feature:0x{cid_req[0]:02x}", cid_req, "ReadCustomerId")
            _send_feature(fd, cid_req)
            time.sleep(0.1)
            for _ in range(3):
                cid_reply = _get_feature(fd, REPORT_ID_FEATURE_527, SYSTEM_INFO_READ_LEN)
                if logger:
                    logger.log("usb_hid", "rx", f"feature:0x{REPORT_ID_FEATURE_527:02x}", cid_reply, "ReadCustomerId")
                if is_customer_id_report(cid_reply):
                    customer_id = parse_customer_id(cid_reply)
                    break
                time.sleep(0.1)
        except OSError:
            customer_id = None

        return parse_system_info(sys_buf, customer_id=customer_id)
    finally:
        os.close(fd)

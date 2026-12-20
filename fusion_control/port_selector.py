# -*- coding: utf-8 -*-
"""基于历史实测档案与会话记忆的串口智能识别与排序模块。

历史设备指纹依据 ``diagnostics/archive/2026-12-05/serial/ch9102_com9_after_fix.json``：
- 底盘主控：``COM9``，``USB-Enhanced-SERIAL CH9102``，``VID:PID=1A86:55D4``，序列号 ``5A37020565``
- 贯入/剪切机构：``COM5``，``USB-Enhanced-SERIAL-B CH344``，``VID:PID=1A86:55D5``，通道 ``SERIAL-B`` / ``MI_02``
- RS485 二维传感器：``COM8``，``USB-Enhanced-SERIAL-C CH344``，``VID:PID=1A86:55D5``，通道 ``SERIAL-C`` / ``MI_04``
- 蓝牙虚拟串口（如 ``COM3/COM4`` ``BTHENUM``）排在末尾且绝不作为自动默认端口。
"""

from __future__ import annotations

from dataclasses import dataclass
import re
from typing import Iterable

CHASSIS_VID_PID = (0x1A86, 0x55D4)
CHASSIS_SERIAL_HISTORICAL = "5A37020565"
CHASSIS_PORT_HISTORICAL = "COM9"

PEN_VID_PID = (0x1A86, 0x55D5)
PEN_PORT_HISTORICAL = "COM5"
SENSOR_PORT_HISTORICAL = "COM8"


@dataclass(frozen=True)
class PortRecord:
    device: str
    description: str
    hwid: str
    vid: int | None
    pid: int | None
    serial_number: str

    @classmethod
    def from_comport(cls, port) -> "PortRecord":
        return cls(
            device=str(getattr(port, "device", "") or ""),
            description=str(getattr(port, "description", "") or ""),
            hwid=str(getattr(port, "hwid", "") or ""),
            vid=getattr(port, "vid", None),
            pid=getattr(port, "pid", None),
            serial_number=str(getattr(port, "serial_number", "") or ""),
        )

    @property
    def is_bluetooth(self) -> bool:
        desc_u = self.description.upper()
        return (
            "BTHENUM" in self.hwid.upper()
            or "BLUETOOTH" in desc_u
            or "蓝牙" in self.description
        )

    @property
    def is_serial_b(self) -> bool:
        return "SERIAL-B" in self.description.upper() or "MI_02" in self.hwid.upper()

    @property
    def is_serial_c(self) -> bool:
        return "SERIAL-C" in self.description.upper() or "MI_04" in self.hwid.upper()

    @property
    def is_ch9102(self) -> bool:
        return (self.vid, self.pid) == CHASSIS_VID_PID or "CH9102" in self.description.upper()

    @property
    def is_historical_chassis(self) -> bool:
        return (
            (self.vid, self.pid) == CHASSIS_VID_PID
            and self.serial_number.strip().upper() == CHASSIS_SERIAL_HISTORICAL
        )

    @property
    def is_historical_pen(self) -> bool:
        return (self.vid, self.pid) == PEN_VID_PID and self.is_serial_b

    @property
    def is_historical_sensor(self) -> bool:
        return (self.vid, self.pid) == PEN_VID_PID and self.is_serial_c

    @property
    def display_label(self) -> str:
        badge = ""
        if self.is_bluetooth:
            badge = " [蓝牙]"
        elif self.is_historical_chassis or self.is_ch9102:
            badge = " [★底盘]"
        elif self.is_historical_pen or self.is_serial_b:
            badge = " [★机构]"
        elif self.is_historical_sensor or self.is_serial_c:
            badge = " [★传感器]"
        return f"{self.device} · {self.description}{badge}"


def _extract_serial_from_hwid(hwid: str) -> str:
    match = re.search(r"SER=([0-9A-Za-z_-]+)", hwid or "", re.IGNORECASE)
    return match.group(1).upper() if match else ""


def _com_sort_key(rec: PortRecord) -> tuple[int, int, str]:
    num_match = re.match(r"^COM(\d+)$", rec.device.strip().upper())
    num = int(num_match.group(1)) if num_match else 9999
    return (1 if rec.is_bluetooth else 0, num, rec.device.upper())


def score_chassis_port(rec: PortRecord, last_port: str = "", last_hwid: str = "") -> int:
    if rec.is_bluetooth:
        return -100
    last_port_u = (last_port or "").strip().upper()
    last_hwid_u = (last_hwid or "").strip().upper()
    rec_hwid_u = rec.hwid.strip().upper()

    # P1: 会话记忆（精确 HWID 或历史端口 + 唯一序列号匹配）
    if last_hwid_u and rec_hwid_u and rec_hwid_u == last_hwid_u:
        return 500
    last_sn = _extract_serial_from_hwid(last_hwid_u)
    if (
        last_sn
        and last_sn != "0123456789"
        and rec.serial_number.strip().upper() == last_sn
    ):
        return 480
    if last_port_u and rec.device.strip().upper() == last_port_u:
        if not last_hwid_u or not rec_hwid_u:
            return 460
        if not rec.is_serial_b:
            return 450

    # P2-P5: 历史指纹与通用 USB 匹配
    if rec.is_historical_chassis:
        return 400
    if rec.is_ch9102:
        return 300
    if rec.device.strip().upper() == CHASSIS_PORT_HISTORICAL:
        return 200
    return 50 if rec.is_serial_b else 100


def score_pen_port(
    rec: PortRecord,
    exclude_port: str = "",
    last_port: str = "",
    last_hwid: str = "",
) -> int:
    if exclude_port and rec.device.strip().upper() == exclude_port.strip().upper():
        return -1000
    if rec.is_bluetooth:
        return -100

    last_port_u = (last_port or "").strip().upper()
    last_hwid_u = (last_hwid or "").strip().upper()
    rec_hwid_u = rec.hwid.strip().upper()

    if last_hwid_u and rec_hwid_u and rec_hwid_u == last_hwid_u:
        return 500
    if last_port_u and rec.device.strip().upper() == last_port_u:
        return 460

    if rec.is_historical_pen:
        return 400
    if rec.is_serial_b:
        return 300
    if rec.device.strip().upper() == PEN_PORT_HISTORICAL:
        return 200
    return 50 if rec.is_ch9102 else 100


def score_sensor_port(
    rec: PortRecord,
    exclude_ports: Iterable[str] = (),
    last_port: str = "",
    last_hwid: str = "",
) -> int:
    excluded = {p.strip().upper() for p in exclude_ports if p and p.strip()}
    if rec.device.strip().upper() in excluded:
        return -1000
    if rec.is_bluetooth:
        return -100

    last_port_u = (last_port or "").strip().upper()
    last_hwid_u = (last_hwid or "").strip().upper()
    rec_hwid_u = rec.hwid.strip().upper()

    if last_hwid_u and rec_hwid_u and rec_hwid_u == last_hwid_u:
        return 500
    if last_port_u and rec.device.strip().upper() == last_port_u:
        return 460

    if rec.is_historical_sensor:
        return 400
    if rec.is_serial_c:
        return 300
    if rec.device.strip().upper() == SENSOR_PORT_HISTORICAL:
        return 200
    return 50 if (rec.is_ch9102 or rec.is_serial_b) else 100


def choose_chassis_port(
    ports: Iterable, last_port: str = "", last_hwid: str = ""
) -> str | None:
    records = [PortRecord.from_comport(p) for p in ports]
    best_score = 0
    best_device: str | None = None
    for rec in sorted(records, key=_com_sort_key):
        score = score_chassis_port(rec, last_port=last_port, last_hwid=last_hwid)
        if score > best_score:
            best_score = score
            best_device = rec.device
    return best_device


def choose_pen_port(
    ports: Iterable,
    exclude_port: str = "",
    last_port: str = "",
    last_hwid: str = "",
) -> str | None:
    records = [PortRecord.from_comport(p) for p in ports]
    best_score = 0
    best_device: str | None = None
    for rec in sorted(records, key=_com_sort_key):
        score = score_pen_port(
            rec, exclude_port=exclude_port, last_port=last_port, last_hwid=last_hwid
        )
        if score > best_score:
            best_score = score
            best_device = rec.device
    return best_device


def choose_sensor_port(
    ports: Iterable,
    exclude_ports: Iterable[str] = (),
    last_port: str = "",
    last_hwid: str = "",
) -> str | None:
    records = [PortRecord.from_comport(p) for p in ports]
    best_score = 0
    best_device: str | None = None
    for rec in sorted(records, key=_com_sort_key):
        score = score_sensor_port(
            rec,
            exclude_ports=exclude_ports,
            last_port=last_port,
            last_hwid=last_hwid,
        )
        if score > best_score:
            best_score = score
            best_device = rec.device
    return best_device


def rank_and_format_ports(ports: Iterable) -> list[tuple[str, str, PortRecord]]:
    records = sorted((PortRecord.from_comport(p) for p in ports), key=_com_sort_key)
    return [(rec.device, rec.display_label, rec) for rec in records]

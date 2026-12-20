# -*- coding: utf-8 -*-
"""只读四轮 CAN SDO 全在线自检脚本（零 TX 发送，安全旁路监听）。

用法示例：
  & "C:\\Users\\www61\\anaconda3\\envs\\common\\python.exe" scripts\\check_four_wheel_sdo_online.py --port COM9 --seconds 2.5
  & "C:\\Users\\www61\\anaconda3\\envs\\common\\python.exe" scripts\\check_four_wheel_sdo_online.py --json
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from chassis_control import ControlSession
from chassis_diagnostic import inventory, select_port

WHEEL_NAMES = ("A", "B", "C", "D")
DYNAMIC_FIELDS = (
    "POSITION",
    "VELOCITY",
    "CURRENT",
    "VOLTAGE",
    "TEMPERATURE",
    "STATUS",
    "ALARM",
)


def _is_field_fresh(field: dict | None) -> bool:
    if not isinstance(field, dict):
        return False
    if not field.get("valid") or not field.get("fresh") or field.get("unsupported"):
        return False
    val = field.get("value")
    return isinstance(val, (int, float)) and math.isfinite(float(val))


def evaluate_four_wheel_sdo_snapshot(snapshot: dict) -> dict:
    """校验 ControlSession.snapshot() 是否满足 A/B/C/D 全在线、sdo_velocity 与四轮电流可读。"""
    sdo_frames = int(snapshot.get("sdo_frames", 0) or 0)
    valid_frames = int(snapshot.get("valid_frames", 0) or 0)
    monitoring = snapshot.get("motor_monitoring") or {}
    vel_info = snapshot.get("chassis_velocity")
    issues: list[str] = []

    if sdo_frames <= 0:
        issues.append("未收到任何 CAN SDO 监测帧 (sdo_frames == 0)")

    wheels_report: dict[str, dict] = {}
    fresh_wheels: list[str] = []
    stale_wheels: list[str] = []

    for wheel in WHEEL_NAMES:
        row = monitoring.get(wheel) or {}
        fields = row.get("fields") or {}
        node_id = row.get("node_id")
        fresh_count = sum(1 for key in DYNAMIC_FIELDS if _is_field_fresh(fields.get(key)))

        vel_field = fields.get("VELOCITY")
        cur_field = fields.get("CURRENT")
        volt_field = fields.get("VOLTAGE")
        temp_field = fields.get("TEMPERATURE")
        pos_field = fields.get("POSITION")
        status_field = fields.get("STATUS")
        alarm_field = fields.get("ALARM")

        vel_ok = _is_field_fresh(vel_field)
        cur_ok = _is_field_fresh(cur_field)
        wheel_ok = (node_id is not None) and vel_ok and cur_ok and (fresh_count == len(DYNAMIC_FIELDS))

        if vel_ok and cur_ok:
            fresh_wheels.append(wheel)
        else:
            stale_wheels.append(wheel)

        if node_id is None:
            issues.append(f"{wheel} 轮缺少 node_id")
        if not vel_ok:
            issues.append(f"{wheel} 轮 VELOCITY 不可读或已过期/不支持")
        if not cur_ok:
            issues.append(f"{wheel} 轮 CURRENT 电流字段不可读或已过期/不支持")
        elif fresh_count < len(DYNAMIC_FIELDS):
            missing = [k for k in DYNAMIC_FIELDS if not _is_field_fresh(fields.get(k))]
            issues.append(f"{wheel} 轮其余字段未全部新鲜: {','.join(missing)}")

        wheels_report[wheel] = {
            "node_id": int(node_id) if node_id is not None else None,
            "fresh_fields": fresh_count,
            "total_fields": len(DYNAMIC_FIELDS),
            "velocity_rpm": float(vel_field["value"]) if vel_ok else None,
            "velocity_fresh": vel_ok,
            "current_a": float(cur_field["value"]) if cur_ok else None,
            "current_fresh": cur_ok,
            "voltage_v": float(volt_field["value"]) if _is_field_fresh(volt_field) else None,
            "temperature_c": float(temp_field["value"]) if _is_field_fresh(temp_field) else None,
            "position_count": int(pos_field["value"]) if _is_field_fresh(pos_field) else None,
            "status_word": int(status_field["value"]) if _is_field_fresh(status_field) else None,
            "alarm_code": int(alarm_field["value"]) if _is_field_fresh(alarm_field) else None,
            "ok": wheel_ok,
        }

    vel_source = str(vel_info.get("source")) if isinstance(vel_info, dict) and vel_info.get("source") else None
    vel_stale = list(vel_info.get("stale_wheels") or ()) if isinstance(vel_info, dict) else list(WHEEL_NAMES)
    if vel_source != "sdo_velocity":
        issues.append(f"车速数据源为 {vel_source!r}，未达到四轮全在线 'sdo_velocity'")
    if vel_stale:
        issues.append(f"车速合成存在过期轮: {','.join(str(w) for w in vel_stale)}")

    overall_ok = (
        sdo_frames > 0
        and vel_source == "sdo_velocity"
        and not vel_stale
        and all(wheels_report[w]["ok"] for w in WHEEL_NAMES)
    )
    return {
        "ok": overall_ok,
        "sdo_frames": sdo_frames,
        "valid_frames": valid_frames,
        "velocity_source": vel_source,
        "vx_m_s": float(vel_info["vx_m_s"]) if isinstance(vel_info, dict) and vel_info.get("vx_m_s") is not None else None,
        "wz_rad_s": float(vel_info["wz_rad_s"]) if isinstance(vel_info, dict) and vel_info.get("wz_rad_s") is not None else None,
        "fresh_wheels": fresh_wheels,
        "stale_wheels": stale_wheels,
        "wheels": wheels_report,
        "issues": issues,
    }


def probe_four_wheel_sdo_port(
    port: str,
    *,
    baud: int = 115200,
    seconds: float = 2.5,
) -> dict:
    """打开串口被动监听（严格零 TX），返回四轮 SDO 全在线自检报告。"""
    import serial

    session = ControlSession()
    link = serial.Serial(port=None, baudrate=int(baud), timeout=0.1, write_timeout=0.5)
    link.dtr = False
    link.rts = False
    link.port = port
    rx_bytes = 0
    try:
        link.open()
        deadline = time.monotonic() + max(0.3, float(seconds))
        while time.monotonic() < deadline:
            chunk = link.read(min(link.in_waiting or 1, 4096))
            if chunk:
                rx_bytes += len(chunk)
                session.receive(chunk)
    finally:
        if link.is_open:
            link.close()

    snap = session.snapshot()
    report = evaluate_four_wheel_sdo_snapshot(snap)
    report.update(
        {
            "port": port,
            "baud": int(baud),
            "seconds": float(seconds),
            "rx_bytes": rx_bytes,
            "tx_bytes": int(snap.get("tx_bytes", 0) or 0),
        }
    )
    return report


def _format_report_text(report: dict) -> str:
    lines = [
        f"串口: {report.get('port', '--')} ({report.get('baud', '--')} baud, RX={report.get('rx_bytes', 0)} B, TX={report.get('tx_bytes', 0)} B)",
        f"SDO 帧数: {report['sdo_frames']} | 24B 标准帧数: {report['valid_frames']} | 车速来源: {report['velocity_source']}",
        f"新鲜轮: {','.join(report['fresh_wheels']) or '无'} | 缺/过期轮: {','.join(report['stale_wheels']) or '无'}",
        "轮/Node | 项数 | 转速(rpm) | 电流(A) | 电压(V) | 温度(C) | 状态字 | 结论",
        "-" * 74,
    ]
    for wheel in WHEEL_NAMES:
        row = report["wheels"][wheel]
        node_s = str(row["node_id"]) if row["node_id"] is not None else "--"
        vel_s = f"{row['velocity_rpm']:+.1f}" if row["velocity_rpm"] is not None else "--"
        cur_s = f"{row['current_a']:+.3f}" if row["current_a"] is not None else "--"
        volt_s = f"{row['voltage_v']:.2f}" if row["voltage_v"] is not None else "--"
        temp_s = f"{row['temperature_c']:g}" if row["temperature_c"] is not None else "--"
        st_s = f"0x{row['status_word']:04X}" if row["status_word"] is not None else "--"
        flag = "OK" if row["ok"] else "FAIL"
        lines.append(
            f"  {wheel}/{node_s:<4} | {row['fresh_fields']}/{row['total_fields']}  | {vel_s:>9} | {cur_s:>7} | {volt_s:>7} | {temp_s:>7} | {st_s:>6} | {flag}"
        )
    if report["ok"]:
        lines.append("结论: PASS - A/B/C/D 四轮 SDO 全在线 (fresh=True), 速度源为 sdo_velocity, 四轮 CURRENT 可正常读取。")
    else:
        lines.append("结论: FAIL - " + "；".join(report["issues"]))
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=None, help="底盘串口号（默认自动选择唯一 CH9102）")
    parser.add_argument("--baud", type=int, default=115200, help="串口波特率，默认 115200")
    parser.add_argument("--seconds", type=float, default=2.5, help="被动监听时长 (s)，默认 2.5")
    parser.add_argument("--json", action="store_true", help="以 JSON 格式输出结果")
    args = parser.parse_args(argv)

    port = select_port(inventory(), requested=args.port)
    report = probe_four_wheel_sdo_port(port, baud=args.baud, seconds=args.seconds)
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        print(_format_report_text(report))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

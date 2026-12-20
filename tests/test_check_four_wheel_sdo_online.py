"""Offline tests for the read-only four-wheel SDO online self-check helper."""

from __future__ import annotations

import struct
import sys
import unittest
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parents[1]
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from can_sdo_feedback import OBJECTS, crc16_ccitt
from chassis_control import ControlSession
from chassis_diagnostic import xor_checksum
from scripts.check_four_wheel_sdo_online import (
    _format_report_text,
    evaluate_four_wheel_sdo_snapshot,
)


def _std_zero_frame() -> bytes:
    body = bytes((0x7B, 0)) + struct.pack(">10h", 0, 0, 0, 0, 0, 0, 0, 0, 0, 24000)
    return body + bytes((xor_checksum(body), 0x7D))


def _e2_frame(
    *,
    velocity_raws=(100, 100, -100, -100),
    current_raws=(2000, 1500, 1000, 500),
    valid_masks=(0xFFF, 0xFFF, 0xFFF, 0xFFF),
    fresh_masks=(0xFFF, 0xFFF, 0xFFF, 0xFFF),
    unsupported_masks=(0, 0, 0, 0),
) -> bytes:
    nodes = (1, 3, 2, 4)
    vel_idx = next(i for i, item in enumerate(OBJECTS[:12]) if item["name"] == "VELOCITY")
    cur_idx = next(i for i, item in enumerate(OBJECTS[:12]) if item["name"] == "CURRENT")
    base_values = [-100, -123, 2000, 0x37, 0, 6540, 28, -1638, 3, 3, 600, 5000]
    frame = bytearray(250)
    frame[:5] = b"\x7e\xe2\x01\xfa\x00"
    struct.pack_into("<II", frame, 5, 11, 123456)
    frame[13:15] = bytes((12, 4))
    widths = sum((OBJECTS[i]["width"] - 1) << (i * 2) for i in range(12))
    for target, node in enumerate(nodes):
        offset = 15 + target * 58
        struct.pack_into(
            "<BHHH",
            frame,
            offset,
            node,
            valid_masks[target],
            fresh_masks[target],
            unsupported_masks[target],
        )
        frame[offset + 7 : offset + 10] = widths.to_bytes(3, "little")
        vals = list(base_values)
        vals[vel_idx] = velocity_raws[target]
        vals[cur_idx] = current_raws[target]
        for i, val in enumerate(vals):
            struct.pack_into("<I", frame, offset + 10 + i * 4, int(val) & 0xFFFFFFFF)
    struct.pack_into("<H", frame, len(frame) - 3, crc16_ccitt(frame[:-3]))
    frame[-1] = 0x7F
    return bytes(frame)


class FourWheelSdoOnlineCheckTests(unittest.TestCase):
    def test_all_four_wheels_fresh_passes_with_sdo_velocity_and_currents(self) -> None:
        session = ControlSession(clock=lambda: 100.0)
        session.receive(_std_zero_frame() + _e2_frame())
        snap = session.snapshot()
        self.assertEqual(snap["tx_bytes"], 0)

        report = evaluate_four_wheel_sdo_snapshot(snap)
        self.assertTrue(report["ok"])
        self.assertEqual(report["velocity_source"], "sdo_velocity")
        self.assertEqual(report["fresh_wheels"], ["A", "B", "C", "D"])
        self.assertEqual(report["stale_wheels"], [])
        self.assertGreater(report["vx_m_s"], 0.0)
        self.assertAlmostEqual(report["wheels"]["A"]["current_a"], 1.0, places=3)
        self.assertAlmostEqual(report["wheels"]["B"]["current_a"], 0.75, places=3)
        self.assertAlmostEqual(report["wheels"]["C"]["current_a"], 0.5, places=3)
        self.assertAlmostEqual(report["wheels"]["D"]["current_a"], 0.25, places=3)

        summary = _format_report_text(dict(report, port="COM9", baud=115200, rx_bytes=274, tx_bytes=0))
        self.assertIn("PASS", summary)
        self.assertIn("sdo_velocity", summary)

    def test_stale_wheel_d_keeps_partial_fallback_and_fails_full_check(self) -> None:
        session = ControlSession(clock=lambda: 100.0)
        session.receive(
            _std_zero_frame()
            + _e2_frame(fresh_masks=(0xFFF, 0xFFF, 0xFFF, 0))
        )
        report = evaluate_four_wheel_sdo_snapshot(session.snapshot())
        self.assertFalse(report["ok"])
        self.assertEqual(report["velocity_source"], "sdo_velocity_partial")
        self.assertEqual(report["fresh_wheels"], ["A", "B", "C"])
        self.assertEqual(report["stale_wheels"], ["D"])
        self.assertFalse(report["wheels"]["D"]["ok"])

    def test_unsupported_current_field_fails_with_clear_issue(self) -> None:
        cur_idx = next(i for i, item in enumerate(OBJECTS[:12]) if item["name"] == "CURRENT")
        cur_bit = 1 << cur_idx
        session = ControlSession(clock=lambda: 100.0)
        session.receive(
            _std_zero_frame()
            + _e2_frame(
                valid_masks=(0xFFF, 0xFFF, 0xFFF, 0xFFF & ~cur_bit),
                fresh_masks=(0xFFF, 0xFFF, 0xFFF, 0xFFF & ~cur_bit),
                unsupported_masks=(0, 0, 0, cur_bit),
            )
        )
        report = evaluate_four_wheel_sdo_snapshot(session.snapshot())
        self.assertFalse(report["ok"])
        self.assertTrue(report["wheels"]["D"]["velocity_fresh"])
        self.assertFalse(report["wheels"]["D"]["current_fresh"])
        self.assertTrue(any("CURRENT" in issue and "D" in issue for issue in report["issues"]))


if __name__ == "__main__":
    unittest.main()
